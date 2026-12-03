from setuptools import setup
import os
from glob import glob

package_name = 'airmouse_bringup'

setup(
    name=package_name,
    version='1.0.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='THUMBALAM-GUTTI-VARUN-KUMAR',
    maintainer_email='varuntg4567@gmail.com',
    description='Package 5: Master Launch Files & 360 LiDAR SLAM Configuration for NIDAR AirMouse',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={},
)
