"""Launch helper shared by SITL and the real drone. vio_test's vio_guard calls the D435i IMU 'base_link'. That IMU sits in front of the drone centre and looks 10 deg down (mount.yaml), while the Pixhawk is
level in the middle. Through vio_guard's own `base_frame` parameter (vio_test is not edited) the IMU frame is named vio_imu_link, and base_link becomes the level drone centre:
    map -> odom -> vio_imu_link -> { camera_link -> optical frames ,  base_link }"""
import math
import os

import yaml
from launch_ros.actions import Node, SetParameter


def mount():
    return yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mount.yaml')))


def body_frame_actions():
    m = mount(); (x, y, z), a = m['d435i_imu_xyz'], math.radians(m['d435i_pitch_down_deg']); c, s = math.cos(a), math.sin(a)         # inverse of T_body_imu = (xyz, Ry(+a))
    return [SetParameter(name='base_frame', value='vio_imu_link'),
            Node(package='tf2_ros', executable='static_transform_publisher', name='body_tf', arguments=[
                '--x', str(-(c * x - s * z)), '--y', str(-y), '--z', str(-(s * x + c * z)), '--pitch', str(-a), '--frame-id', 'vio_imu_link', '--child-frame-id', 'base_link'])]
