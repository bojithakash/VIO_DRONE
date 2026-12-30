"""Publishes /robot_description and the static TF tree (robot_state_publisher) for drone_three.

Simulation:  ros2 launch drone_three_description description.launch.py
Hardware:    ... include_camera_internal_frames:=false  (realsense-ros publishes the D435i internal frames itself)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('drone_three_description')
    xacro_file = os.path.join(share, 'urdf', 'drone_three.urdf.xacro')
    cfg = LaunchConfiguration('config_dir')
    internal = LaunchConfiguration('include_camera_internal_frames')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' config_dir:=', cfg, ' include_camera_internal_frames:=', internal]),
        value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=os.path.join(share, 'config')),
        DeclareLaunchArgument('include_camera_internal_frames', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             output='screen',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
