from glob import glob
from setuptools import setup

package_name = 'drone152_bringup'
setup(
    name=package_name, version='1.5.2', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml']),
                ('share/' + package_name + '/launch', glob('launch/*.py'))],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'front_health_node = drone152_bringup.front_health_node:main',
        'vio_adapter_node = drone152_bringup.vio_adapter_node:main',
        'goal_relay_node = drone152_bringup.goal_relay_node:main',
        'frame_marker_node = drone152_bringup.frame_marker_node:main',
        'hflow_monitor_node = drone152_bringup.hflow_monitor_node:main',
        'vision_bridge_node = drone152_bringup.vision_bridge_node:main',
        'ekf_origin_node = drone152_bringup.ekf_origin_node:main',
        'map_viz_node = drone152_bringup.map_viz_node:main']},
)
