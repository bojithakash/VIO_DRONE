from setuptools import setup
package_name = 'vio_validation'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'stream_check = vio_validation.stream_check:main',
        'cpu_monitor = vio_validation.cpu_monitor:main',
        'imu_allan = vio_validation.imu_allan:main',
        'drift_check = vio_validation.drift_check:main',
        'motion_test = vio_validation.motion_test:main']},
)
