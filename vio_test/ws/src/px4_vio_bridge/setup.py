from setuptools import setup
package_name = 'px4_vio_bridge'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': ['px4_vio_bridge = px4_vio_bridge.bridge:main']},
)
