from setuptools import setup

name = 'airmouse_navigation'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', ['config/nav_params.yaml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'obstacle_avoidance_node = airmouse_navigation.obstacle_avoidance_node:main',
        'mission_manager_node = airmouse_navigation.mission_manager_node:main',
        'path_planning_node = airmouse_navigation.path_planning_node:main',
        'waypoint_follower_node = airmouse_navigation.waypoint_follower_node:main',
    ]},
)
