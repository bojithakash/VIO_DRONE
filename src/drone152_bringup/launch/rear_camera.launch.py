"""OPTIONAL rear D435 (run_drone.sh REAR=1). Off by default - drone_1.5.2 flies and maps with the front D435i only.

Starts: realsense2_camera_node 'rear_camera' (params = config/rear_camera.yaml driver block), the original drone_three camera_sync_node (colour+depth health),
and the static TF base_link -> rear_camera_link. base_link of the VIO is the FRONT camera's body frame (vio_guard), not the drone centre, so the rear mount
is computed from config/camera_extrinsics.yaml:  T_vio_base^-1 = inverse(T_drone_front) applied to T_drone_rear (front pitched down, rear straight back).
UNTESTED on hardware (no rear camera was available when this was written)."""
import os

import numpy as np
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _T(xyz, rpy_deg):
    r, p, y = np.radians(rpy_deg)
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = Rz @ Ry @ Rx, xyz
    return T


def _quat(R):
    w = np.sqrt(max(1 + R[0, 0] + R[1, 1] + R[2, 2], 0)) / 2
    if w > 1e-6:
        return (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w), w
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(1 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = [0.0] * 4
    q[i], q[3] = s / 4, (R[k, j] - R[j, k]) / s
    q[j], q[k] = (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s
    return tuple(q)


def _nodes(ctx):
    cfg = LC('config_dir').perform(ctx) or os.environ.get('DRONE_THREE_CONFIG_DIR', '')
    cam = yaml.safe_load(open(os.path.join(cfg, 'rear_camera.yaml')))['rear_camera']
    ext = yaml.safe_load(open(os.path.join(cfg, 'camera_extrinsics.yaml')))
    drv = {k: v for k, v in cam['driver'].items() if v != '' and k != 'camera_namespace'}
    serial = LC('serial').perform(ctx)
    drv['serial_no'] = '_' + serial.lstrip('_')
    drv['camera_name'] = 'rear_camera'
    drv['enable_gyro'] = drv['enable_accel'] = False
    T_D_F, T_D_R = (_T(ext[k]['xyz'], ext[k]['rpy_deg']) for k in ('front_camera', 'rear_camera'))
    T = np.linalg.inv(T_D_F) @ T_D_R
    qx, qy, qz, qw = _quat(T[:3, :3])
    return [
        Node(package='realsense2_camera', executable='realsense2_camera_node', name='rear_camera', namespace='', output='screen', respawn=True, respawn_delay=2.0, parameters=[drv]),
        Node(package='drone_three_camera', executable='camera_sync_node', name='rear_camera_sync', output='screen',
             parameters=[{'camera': 'rear_camera', 'config_file': os.path.join(cfg, 'rear_camera.yaml')}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_to_rear_camera', output='screen',
             arguments=['--x', str(T[0, 3]), '--y', str(T[1, 3]), '--z', str(T[2, 3]), '--qx', str(qx), '--qy', str(qy), '--qz', str(qz), '--qw', str(qw),
                        '--frame-id', 'base_link', '--child-frame-id', cam['frames']['link']]),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config_dir', default_value=''),
                              DeclareLaunchArgument('serial', default_value='830112070107', description='rear D435 serial'),
                              OpaqueFunction(function=_nodes)])
