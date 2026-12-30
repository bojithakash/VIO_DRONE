"""REAL DRONE with a Pixhawk (run_drone.sh, PX4=1): drone152_bringup's vio_front.launch.py, unchanged, plus the body frame of body_frame.py. The same frames as in SITL."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from body_frame import body_frame_actions  # noqa: E402


def generate_launch_description():
    return LaunchDescription(body_frame_actions() + [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('drone152_bringup'), 'launch', 'vio_front.launch.py')))])
