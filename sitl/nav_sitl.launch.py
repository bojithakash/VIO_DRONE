"""The drone_1.5.2 navigation stack (px4:=true: px4_bridge, mission_manager, ekf_origin, hflow monitor) on SIMULATION time, for the SITL run. Same launch file as the real drone.
The nodes read TF from /tf_nav, a 50 Hz copy of vio_guard's /tf (400 Hz, which stays as it is): they are single-threaded Python, and next to Gazebo on this laptop mapping_node could not keep up with the full rate (its poses lagged, every depth frame was dropped).
mapping_node alone reads a 10 Hz, slightly delayed copy of the depth images (sim_camera_adapter.py), as run_sim.sh's rig does."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node, SetParameter, SetRemap


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('drone152_bringup'), 'launch', 'nav.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('config_dir', default_value=''),
        SetParameter(name='use_sim_time', value=True),
        Node(package='topic_tools', executable='throttle', name='clock_nav_throttle', arguments=['messages', '/clock', '100.0', '/clock_nav'], parameters=[{'use_sim_time': False}]),
        Node(package='topic_tools', executable='throttle', name='tf_nav_throttle', arguments=['messages', '/tf', '50.0', '/tf_nav']),
        SetRemap(src='/tf', dst='/tf_nav'),
        SetRemap(src='/clock', dst='/clock_nav'),                      # 100 Hz: at 390 Hz every idle Python node spent ~1/4 core only on reading the clock
        SetRemap(src='mapping_node:/camera/camera/depth/image_rect_raw', dst='/sim/depth_map'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav), launch_arguments={'config_dir': LC('config_dir'), 'px4': 'true', 'autostart_on_goal': 'true', 'explore': 'false'}.items())])
