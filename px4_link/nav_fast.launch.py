"""REAL DRONE: drone152_bringup's nav.launch.py, unchanged, but the nodes that only need the latest pose read /tf_nav, a 100 Hz copy of /tf (C++ tf_relay).
mapping_node keeps the full ~399 Hz /tf: it needs the pose at the exact image stamp. run_drone.sh uses this file when px4_link_cpp is built."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node, SetRemap

ARGS = {'config_dir': '', 'px4': 'false', 'explore': 'false', 'autostart_on_goal': 'false'}
NODES = ('global_planner', 'local_planner', 'perception_node', 'voa', 'explorer2d', 'map2d_global', 'px4_bridge')


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('drone152_bringup'), 'launch', 'nav.launch.py')
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
        + [Node(package='px4_link_cpp', executable='tf_relay', name='tf_relay', output='screen', respawn=True, respawn_delay=0.2)]
        + [SetRemap(src=n + ':/tf', dst='/tf_nav') for n in NODES]
        + [IncludeLaunchDescription(PythonLaunchDescriptionSource(nav), launch_arguments={k: LC(k) for k in ARGS}.items())])
