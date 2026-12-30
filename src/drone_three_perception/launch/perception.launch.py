"""Level 7 dynamic perception. Needs /mapping/{front,rear}_scan (mapping_node) and TF map->base_link."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drone_three_perception')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='drone_three_perception', executable='perception_node', name='perception_node', output='screen',
             parameters=[{'config_dir': os.path.join(share, 'config'), 'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
