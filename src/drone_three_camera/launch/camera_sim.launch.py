"""SIMULATION camera layer: one camera_sync_node (sync + health) per enabled camera. The cameras themselves come from Gazebo + the bridge/sensor model
(drone_three_bringup simulation.launch.py). Use sim time. NEVER use on hardware (camera_hardware.launch.py)."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory('drone_three_camera')
    cfgdir = os.path.join(share, 'config')
    sw = yaml.safe_load(open(os.path.join(cfgdir, 'drone_three.yaml')))['feature_switches']
    out = []
    for cam, key in (('front_camera', 'use_front_camera'), ('rear_camera', 'use_rear_camera')):
        if not sw.get(key, True):
            out.append(LogInfo(msg='%s DISABLED by feature switch %s: no monitor started and nothing may depend on this camera' % (cam, key)))
            continue
        out.append(Node(package='drone_three_camera', executable='camera_sync_node', name='%s_sync' % cam, output='screen',
                        parameters=[{'camera': cam, 'config_file': os.path.join(cfgdir, cam + '.yaml'), 'use_sim_time': True}]))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('use_sim_time', default_value='true'), OpaqueFunction(function=_nodes)])
