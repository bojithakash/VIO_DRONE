"""vio_test's VIO, UNCHANGED, fed from a recorded bag instead of a camera (for resource measurement without hardware): same vio.launch.py setup(), only the realsense driver
(+ vio_test's own mapper and RViz) are dropped from the action list. Feed it with:  ros2 bag play bags/motion2 --topics <infra1 infra2 imu camera_infos /tf_static>"""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

DROP = {'realsense2_camera', 'vio_mapper', 'rviz2'}


def _vio():
    p = os.path.join(get_package_share_directory('vio_bringup'), 'launch', 'vio.launch.py')
    spec = importlib.util.spec_from_file_location('vio_test_vio_launch', p); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


def _setup(ctx):
    return [a for a in _vio().setup(ctx) if getattr(a, 'node_package', None) not in DROP]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in _vio().ARGS.items()] + [OpaqueFunction(function=_setup)])
