from setuptools import find_packages, setup

package_name = 'airmouse_gcs'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'requests'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='ankita292006',
    maintainer_email='ankita292006@todo.todo',
    description='NIDAR ROS 2 to FastAPI GCS bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'gcs_bridge = airmouse_gcs.gcs_bridge:main',
            'map_exporter = airmouse_gcs.map_exporter:main',
            'mission_status = airmouse_gcs.mission_status_node:main',
            'gcs_mission_bridge = airmouse_gcs.gcs_mission_bridge:main',
        ],
    },
)
