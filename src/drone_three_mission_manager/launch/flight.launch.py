"""Level 11: PX4 bridge + mission manager (simulation: use_sim_time:=true). Needs the XRCE agent + PX4 running (scripts/run_simulation.sh) and, for navigation, mapping + planners."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('drone_three_mission_manager'); cfg = os.path.join(share, 'config')
    t = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('hover_seconds', default_value='3.0'),
        Node(package='drone_three_px4_bridge', executable='px4_bridge_node', name='px4_bridge', output='screen', parameters=[{'config_dir': cfg, 'use_sim_time': t}]),
        Node(package='drone_three_mission_manager', executable='mission_manager_node', name='mission_manager', output='screen',
             parameters=[{'config_dir': cfg, 'use_sim_time': t, 'hover_seconds': LaunchConfiguration('hover_seconds')}]),
    ])
