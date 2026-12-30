"""The vio_test VIO, UNCHANGED, on SIMULATED sensors: vio_bringup's own vio.launch.py setup() (OpenVINS + vio_guard + its static TF), minus the RealSense driver / vio_test's mapper / RViz,
on simulation time, with vio_test's own configuration. Same filtering idea as drone152_bringup/vio_front.launch.py; the only differences are SetParameter(use_sim_time) and
the body frame of px4_link/body_frame.py (camera 10 deg down in front, base_link = level drone centre), which the real drone uses too."""
import importlib.util
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import SetParameter

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'px4_link'))
from body_frame import body_frame_actions  # noqa: E402

DROP = {'realsense2_camera', 'vio_mapper', 'rviz2'}


def _vio():
    p = os.path.join(get_package_share_directory('vio_bringup'), 'launch', 'vio.launch.py')
    spec = importlib.util.spec_from_file_location('vio_test_vio_launch', p); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


def _setup(ctx):
    return [a for a in _vio().setup(ctx) if getattr(a, 'node_package', None) not in DROP]


def generate_launch_description():
    return LaunchDescription([SetParameter(name='use_sim_time', value=True)] + body_frame_actions() + [DeclareLaunchArgument(k, default_value=d, description=h) for k, (d, h) in _vio().ARGS.items()] + [OpaqueFunction(function=_setup)])
