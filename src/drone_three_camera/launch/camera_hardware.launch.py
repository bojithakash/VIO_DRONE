"""REAL cameras: one realsense2_camera_node per enabled camera (own process, own USB device => a failure of one does not touch the other),
each with respawn, plus the per-camera camera_sync_node (health). Refuses to start without the device serial numbers.

Hardware only: this file never publishes or accepts simulated data and never sets use_sim_time. UNTESTED on real devices in Level 3 (no camera attached to the
development PC); see docs/SENSOR_CALIBRATION.md and docs/HARDWARE_DEPLOYMENT.md for the bring-up procedure."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node


class ConfigError(RuntimeError):
    pass


def driver_parameters(cam_cfg):
    """Driver parameter dict from config/<camera>.yaml; raises ConfigError for anything unsafe on real hardware."""
    p = dict(cam_cfg['driver'])
    if not str(p.get('serial_no', '')).strip("_' "):
        raise ConfigError('%s: driver.serial_no is empty. Set the camera serial (rs-enumerate-devices -s) in config/%s.yaml - '
                          'refusing to auto-pick a device because the front and rear camera must never be swapped.' % (cam_cfg['frames']['link'], cam_cfg['frames']['link'].replace('_link', '')))
    p['serial_no'] = str(p['serial_no'])
    return p


def build_nodes(cfgs, switches, cfgdir):
    """cfgs: {camera: config dict}. Pure function (testable): returns the launch actions or raises ConfigError."""
    nodes, serials = [], []
    for cam, key in (('front_camera', 'use_front_camera'), ('rear_camera', 'use_rear_camera')):
        if not switches.get(key, True):
            continue
        cfg = cfgs[cam]
        params = driver_parameters(cfg)
        serials.append(params['serial_no'])
        nodes.append(Node(package='realsense2_camera', executable='realsense2_camera_node', namespace=params['camera_namespace'], name=params['camera_name'],
                          parameters=[params], output='screen', emulate_tty=True, respawn=bool(cfg.get('respawn', True)),
                          respawn_delay=float(cfg.get('respawn_delay_s', 2.0)), arguments=['--ros-args', '--log-level', str(params.get('log_level', 'info'))]))
        nodes.append(Node(package='drone_three_camera', executable='camera_sync_node', name='%s_sync' % cam, output='screen',
                          parameters=[{'camera': cam, 'config_file': os.path.join(cfgdir, cam + '.yaml'), 'use_sim_time': False}]))
    if len(set(serials)) != len(serials):
        raise ConfigError('front and rear camera share a serial number: %s' % serials)
    return nodes


def _nodes(context):
    cfgdir = os.path.join(get_package_share_directory('drone_three_camera'), 'config')
    sw = yaml.safe_load(open(os.path.join(cfgdir, 'drone_three.yaml')))['feature_switches']
    cfgs = {c: yaml.safe_load(open(os.path.join(cfgdir, c + '.yaml')))[c] for c in ('front_camera', 'rear_camera')}
    return build_nodes(cfgs, sw, cfgdir)


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_nodes)])
