"""One command: D435i (stereo IR + IMU) -> OpenVINS stereo MSCKF -> vio_guard (+ optional mapper, RViz).

ros2 launch vio_bringup vio.launch.py                     # VIO only
ros2 launch vio_bringup vio.launch.py mapping:=true rviz:=true
ros2 launch vio_bringup vio.launch.py dual:=true rviz:=true     # + D435 (hw-synced), video/depth/clouds of both
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

ARGS = {
    'width': ('640', 'IR image width (640x360 calibration shipped; regenerate calibration if changed)'),
    'height': ('360', 'IR image height'),
    'fps': ('60', 'IR camera fps (D435i: 6/15/30/60/90 at 640x360)'),
    'track_hz': ('30.0', 'OpenVINS feature-tracking rate (<= fps). Raise to 60 if CPU allows'),
    'imu_hz': ('400', 'gyro+accel rate (D435i FW5.17 BMI085: 200/400)'),
    'emitter': ('0', '0 = projector off (clean VIO, passive depth); alternate = projector toggles per frame: '
                     'clean frames -> VIO (fps/2), dotted frames -> dense depth for mapping (fps/2)'),
    'auto_exposure': ('true', 'false => manual exposure (recommended for fast motion, see README)'),
    'exposure_us': ('4000', 'manual exposure in microseconds when auto_exposure:=false'),
    'gain': ('48', 'manual gain when auto_exposure:=false'),
    'mapping': ('false', 'start depth stream + vio_mapper (2D/3D map)'),
    'rviz': ('false', 'start RViz'),
    'config_dir': ('', 'dir with estimator_config.yaml + kalibr yaml (default: vio_bringup/config/d435i)'),
    'verbosity': ('WARNING', 'OpenVINS verbosity: ALL DEBUG INFO WARNING ERROR SILENT'),
    'camera_cpus': ('', 'taskset cpu list for the camera driver, e.g. "0-3" (Q6A little cores)'),
    'vio_cpus': ('', 'taskset cpu list for OpenVINS, e.g. "4-6" (Q6A big A78 cores); empty = no pinning'),
    'auto_restart': ('true', 'guard restarts OpenVINS after prolonged loss'),
    # ---- dual-camera mode: D435i (USB3, master, VIO) + D435 (USB2, slave), hardware-synced via trigger pin ----
    'dual': ('false', 'true = also start the D435, sync D435i=master/D435=slave, colour+depth+point cloud from both, '
                      'dual RViz layout (no mapper). Forces fps=30 (D435 on USB2 cannot do 640x360@60)'),
    'cam1_serial': ('261222076604', 'D435i serial (VIO camera, master)'),
    'cam2_serial': ('830112070107', 'D435 serial (second camera, slave)'),
    'cam1_sync_mode': ('0', 'D435i inter_cam_sync_mode: 1 = master (drives the trigger pin), 0 = off'),
    'cam2_sync_mode': ('0', 'D435 inter_cam_sync_mode: 2 = slave (triggered by D435i), 0 = free-running'),
    'cam2_color': ('true', 'D435 colour stream (USB2 bandwidth is shared with its depth)'),
    'cam2_exposure_us': ('0', 'D435 manual depth exposure in us (0 = auto exposure)'),
    'cam2_emitter': ('0', 'D435 projector: keep 0. Its dots land in the D435i IR images and break VIO'),
    'color_profile1': ('640x360x30', 'D435i colour profile (dual mode)'),
    'color_profile2': ('640x480x30', 'D435 colour profile (D435 has no 640x360 colour mode; 640x480 is the nearest)'),
    'pc_decimation': ('2', 'decimation of depth before the point cloud (dual mode); 1 = full 640x360 (drops frames on this laptop)'),
}


def setup(context):
    share = get_package_share_directory('vio_bringup')
    cfg_dir = LC('config_dir').perform(context) or os.path.join(share, 'config', 'd435i')
    b2c = yaml.safe_load(open(os.path.join(cfg_dir, 'base_to_camera.yaml')))['base_to_camera_xyz']
    lc = lambda n: LC(n).perform(context)
    mapping = lc('mapping') == 'true'
    prefix = lambda cpus: f'taskset -c {cpus}' if cpus else ''
    dual = lc('dual') == 'true'
    fps = '30' if dual else lc('fps')
    prof = f"{lc('width')}x{lc('height')}x{fps}"
    alternate = lc('emitter') == 'alternate'
    if dual and (alternate or mapping):
        raise RuntimeError('dual:=true is visualisation only: use it without mapping:=true / emitter:=alternate')
    deci = int(lc('pc_decimation'))
    # visualisation streams shared by both cameras in dual mode: colour, depth, coloured point cloud
    viz = {
        'enable_color': True, 'enable_depth': True,
        'pointcloud.enable': True, 'pointcloud.stream_filter': 2, 'pointcloud.ordered_pc': False,
        'decimation_filter.enable': deci > 1, 'decimation_filter.filter_magnitude': max(deci, 1),
        'depth_module.global_time_enabled': True, 'rgb_camera.global_time_enabled': True,
    }

    # realsense2_camera_node is launched directly: rs_launch.py silently drops parameters that are not on its
    # whitelist (emitter_enabled, global_time_enabled ...), which left the IR projector ON and broke tracking.
    rs_params = {
        'camera_name': 'camera',
        'enable_color': False, 'enable_depth': mapping,
        'enable_infra1': True, 'enable_infra2': True,
        'enable_gyro': True, 'enable_accel': True, 'unite_imu_method': 2,
        'gyro_fps': int(lc('imu_hz')), 'accel_fps': int(lc('imu_hz')),
        'depth_module.infra_profile': prof,
        'depth_module.depth_profile': prof,
        'depth_module.emitter_enabled': 1 if alternate else int(lc('emitter')),
        'depth_module.emitter_on_off': alternate,
        'depth_module.enable_auto_exposure': lc('auto_exposure') == 'true',
        'depth_module.exposure': int(lc('exposure_us')),
        'depth_module.gain': int(lc('gain')),
        'depth_module.global_time_enabled': True,
        'publish_tf': True, 'tf_publish_rate': 0.0,
        'initial_reset': False,
    }
    if dual:
        rs_params.update(viz)
        rs_params.update({'serial_no': lc('cam1_serial'), 'rgb_camera.color_profile': lc('color_profile1'),
                          'depth_module.inter_cam_sync_mode': int(lc('cam1_sync_mode'))})      # master: drives the trigger pin
    rs = Node(package='realsense2_camera', executable='realsense2_camera_node', name='camera', namespace='camera',
              output='screen', respawn=True, respawn_delay=2.0, prefix=prefix(lc('camera_cpus')),
              parameters=[rs_params])

    ov = Node(
        package='ov_msckf', executable='run_subscribe_msckf', namespace='ov_msckf', output='screen',
        respawn=True, respawn_delay=1.0, prefix=prefix(lc('vio_cpus')),
        parameters=[{
            'verbosity': lc('verbosity'), 'use_stereo': True, 'max_cameras': 2, 'save_total_state': False,
            'publish_global_to_imu_tf': False, 'publish_calibration_tf': False,
            'track_frequency': float(lc('track_hz')),
            'config_path': os.path.join(cfg_dir, 'estimator_config.yaml')}],
        remappings=[('/camera/camera/infra1/image_rect_raw', '/vio/infra1/image_rect_raw'),
                    ('/camera/camera/infra2/image_rect_raw', '/vio/infra2/image_rect_raw')] if alternate else [])

    guard = Node(
        package='vio_core', executable='vio_guard', output='screen', respawn=True, respawn_delay=1.0,
        parameters=[{'base_to_camera_xyz': b2c, 'auto_restart': lc('auto_restart') == 'true'}])

    actions = [rs, ov, guard]
    if dual:
        cam2_params = dict(viz)
        cam2_params.update({
            'camera_name': 'camera2', 'serial_no': lc('cam2_serial'),
            'enable_infra1': False, 'enable_infra2': False, 'enable_gyro': False, 'enable_accel': False,
            'depth_module.depth_profile': prof, 'rgb_camera.color_profile': lc('color_profile2'),
            'enable_color': lc('cam2_color') == 'true',
            'pointcloud.stream_filter': 2 if lc('cam2_color') == 'true' else 0,
            'depth_module.emitter_enabled': int(lc('cam2_emitter')),
            'depth_module.enable_auto_exposure': int(lc('cam2_exposure_us')) == 0,
            **({'depth_module.exposure': int(lc('cam2_exposure_us')), 'depth_module.gain': int(lc('gain'))}
               if int(lc('cam2_exposure_us')) > 0 else {}),
            'depth_module.inter_cam_sync_mode': int(lc('cam2_sync_mode')),                      # slave: frames triggered by the D435i
            'publish_tf': True, 'tf_publish_rate': 0.0, 'initial_reset': False,
        })
        actions.append(Node(package='realsense2_camera', executable='realsense2_camera_node', name='camera2',
                            namespace='camera2', output='screen', respawn=True, respawn_delay=2.0,
                            prefix=prefix(lc('camera_cpus')), parameters=[cam2_params]))
        ext = yaml.safe_load(open(os.path.join(cfg_dir, 'cam2_extrinsics.yaml')))
        xyz, rpy = ext['camera_link_to_camera2_link_xyz'], ext['camera_link_to_camera2_link_rpy_deg']
        import math
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher', name='cam2_extrinsics',
                            arguments=['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                                       '--roll', str(math.radians(rpy[0])), '--pitch', str(math.radians(rpy[1])),
                                       '--yaw', str(math.radians(rpy[2])),
                                       '--frame-id', 'camera_link', '--child-frame-id', 'camera2_link']))
    if alternate:
        actions.append(Node(package='vio_mapper', executable='emitter_splitter', output='screen', respawn=True))
    if mapping:
        map_over = {'depth_topic': '/vio/depth/image_rect_raw', 'ir_topic': '/vio/infra1/image_rect_raw'} if alternate else {}
        actions.append(Node(package='vio_mapper', executable='vio_mapper', output='screen', respawn=True,
                            parameters=[os.path.join(share, 'config', 'mapper.yaml'), map_over]))
    actions.append(Node(package='rviz2', executable='rviz2', condition=IfCondition(LC('rviz')),
                        arguments=['-d', os.path.join(share, 'rviz', 'dual.rviz' if dual else 'vio.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v[0], description=v[1]) for k, v in ARGS.items()]
                             + [OpaqueFunction(function=setup)])
