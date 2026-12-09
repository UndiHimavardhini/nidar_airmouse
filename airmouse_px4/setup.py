import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'airmouse_px4'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='B. Sharana Basava',
    maintainer_email='b.sharanabasava2006@gmail.com',
    description='PX4 MicroXRCE-DDS bridge, ENU odometry, and offboard control nodes for NIDAR AirMouse',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'px4_state_node = airmouse_px4.px4_state_node:main',
            'vehicle_odometry_node = airmouse_px4.vehicle_odometry_node:main',
            'gz_vio_bridge_node = airmouse_px4.gz_vio_bridge_node:main',
            'offboard_control_node = airmouse_px4.offboard_control_node:main',
        ],
    },
)
