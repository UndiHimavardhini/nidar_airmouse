"""Start the whole AirMouse system with one command.

Only my two nodes (default, works before teammates finish):
    ros2 launch airmouse_bringup full_mission.launch.py
Everything:
    ros2 launch airmouse_bringup full_mission.launch.py full:=true
Everything in simulation:
    ros2 launch airmouse_bringup full_mission.launch.py full:=true use_sim_time:=true
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OTHER_NODES = {
    'airmouse_px4': ['px4_state_node', 'offboard_control_node', 'vehicle_odometry_node', 'gz_vio_bridge_node'],
    'airmouse_perception': ['camera_driver_node', 'rangefinder_node',
                            'obstacle_detection_node', 'obstacle_fusion_node',
                            'survivor_detection_node'],
    'airmouse_navigation': ['path_planning_node','waypoint_follower_node',],
    'airmouse_gcs': ['map_manager_node', 'grid_exporter_node',
                     'mission_status_node', 'telemetry_node'],
}
CONFIGS = {
    'airmouse_px4': 'px4_params.yaml',
    'airmouse_perception': 'perception_params.yaml',
    'airmouse_navigation': 'nav_params.yaml',
}


def share(package, *parts):
    return '/'.join([get_package_share_directory(package), *parts])


def build(context):
    full = LaunchConfiguration('full').perform(context).lower() == 'true'
    sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'

    def node(package, executable):
        params = [{'use_sim_time': sim}]
        if package in CONFIGS:
            params.insert(0, share(package, 'config', CONFIGS[package]))
        return Node(package=package, executable=executable, name=executable,
                    parameters=params, output='screen')

    actions = [node('airmouse_navigation', 'obstacle_avoidance_node'),
               node('airmouse_navigation', 'mission_manager_node')]
    if not full:
        return actions

    for package, executables in OTHER_NODES.items():
        actions += [node(package, e) for e in executables]

    # Sensor positions (Teammate 2)
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
        share('airmouse_bringup', 'launch', 'drone_tf.launch.py'))))

    # 2D mapping: reuse slam_toolbox's own launch file with our settings
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share('slam_toolbox', 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': share('airmouse_bringup', 'config', 'slam_params.yaml'),
            'use_sim_time': 'true' if sim else 'false',
        }.items()))

    # NOT included yet: the real LD19 driver (ldlidar_stl_ros2, Teammate 2)
    # and the Gazebo-to-ROS bridge used in simulation.
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('full', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=build),
    ])
