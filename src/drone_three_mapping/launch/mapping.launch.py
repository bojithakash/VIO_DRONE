"""Level 5 mapping. Simulation: use_sim_time:=true (default false = hardware). Requires TF map->base_link from a pose source (VIO bridge on hardware;
sim_pose_tf in simulation until Level 4's adapter exists) plus the static camera TF from the description package."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drone_three_mapping')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='drone_three_mapping', executable='mapping_node', name='mapping_node', output='screen',
             parameters=[{'config_dir': os.path.join(share, 'config'), 'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
