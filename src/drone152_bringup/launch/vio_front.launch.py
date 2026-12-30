"""The vio_test VIO, UNCHANGED, for use under the drone_three navigation stack.

This file does not copy any VIO node definition: it loads vio_bringup's own vio.launch.py (from the vio_test workspace underlay), declares the SAME
arguments, and runs ITS setup() - so camera driver, OpenVINS, vio_guard, calibration and tuning are exactly the validated ones.
Differences, all by arguments or by filtering, none by editing:
  * mapping:=true by default  -> the driver also streams depth (the drone_three mapping_node needs it)
  * vio_test's own vio_mapper (a second, redundant mapper) and its RViz are dropped from the action list
Result: /camera/camera/{infra1,infra2,depth,imu}, /vio/odometry (400 Hz), /vio/status, TF map->odom->base_link->camera_link->optical frames."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction

DROP_PACKAGES = {'vio_mapper', 'rviz2'}


def _load_vio_launch():
    path = os.path.join(get_package_share_directory('vio_bringup'), 'launch', 'vio.launch.py')
    spec = importlib.util.spec_from_file_location('vio_test_vio_launch', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _setup(context):
    vio = _load_vio_launch()
    return [a for a in vio.setup(context) if getattr(a, 'node_package', None) not in DROP_PACKAGES]


def generate_launch_description():
    vio = _load_vio_launch()
    decl = []
    for k, (default, desc) in vio.ARGS.items():
        decl.append(DeclareLaunchArgument(k, default_value='true' if k == 'mapping' else default, description=desc))
    return LaunchDescription(decl + [OpaqueFunction(function=_setup)])
