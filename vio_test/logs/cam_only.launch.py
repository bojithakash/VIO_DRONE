# test-only: start one or both RealSense nodes with the dual-mode stream set, no VIO
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
def setup(ctx):
    which = LC('which').perform(ctx); c2col = LC('c2col').perform(ctx)
    viz = {'enable_color': True, 'enable_depth': True, 'pointcloud.enable': True, 'pointcloud.stream_filter': 2,
           'decimation_filter.enable': True, 'decimation_filter.filter_magnitude': 2,
           'depth_module.global_time_enabled': True, 'depth_module.emitter_enabled': 0,
           'depth_module.inter_cam_sync_mode': 0, 'initial_reset': False, 'depth_module.depth_profile': '640x360x30'}
    a = []
    if which in ('1', 'both'):
        p = dict(viz, camera_name='camera', serial_no='261222076604', enable_infra1=True, enable_infra2=True,
                 enable_gyro=True, enable_accel=True, unite_imu_method=2, gyro_fps=400, accel_fps=400,
                 **{'depth_module.infra_profile': '640x360x30', 'rgb_camera.color_profile': '640x360x30'})
        a.append(Node(package='realsense2_camera', executable='realsense2_camera_node', name='camera', namespace='camera', parameters=[p]))
    if which in ('2', 'both'):
        p = dict(viz, camera_name='camera2', serial_no='830112070107', **{'rgb_camera.color_profile': c2col})
        a.append(Node(package='realsense2_camera', executable='realsense2_camera_node', name='camera2', namespace='camera2', parameters=[p]))
    return a
def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('which', default_value='both'),
                              DeclareLaunchArgument('c2col', default_value='424x240x30'), OpaqueFunction(function=setup)])
