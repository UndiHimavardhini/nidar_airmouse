
from setuptools import find_packages, setup

package_name = 'airmouse_perception'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            'share/' + package_name + '/config',
            ['config/perception_params.yaml']
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himavardhini',
    maintainer_email='hima@example.com',
    description='Perception nodes for NIDAR AirMouse',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'rangefinder_node = airmouse_perception.rangefinder_node:main',
            'obstacle_detection_node = airmouse_perception.obstacle_detection_node:main',
            'obstacle_fusion_node = airmouse_perception.obstacle_fusion_node:main',
            'camera_driver_node = airmouse_perception.camera_driver_node:main',
            'survivor_detection_node = airmouse_perception.survivor_detection_node:main',
        ],
    },
)
