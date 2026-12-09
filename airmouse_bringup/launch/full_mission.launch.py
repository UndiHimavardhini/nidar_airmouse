from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OTHER = {
    'airmouse_px4': ['px4_state_node', 'offboard_control_node', 'vehicle_odometry_node', 'gz_vio_bridge_node'],
    'airmouse_perception': ['camera_driver_node', 'rangefinder_node', 'obstacle_detection_node', 'obstacle_fusion_node', 'survivor_detection_node'],
    'airmouse_navigation': ['path_planning_node', 'waypoint_follower_node'],
    'airmouse_gcs': ['gcs_bridge', 'map_exporter', 'mission_status', 'gcs_mission_bridge'],
}
CFG = {'airmouse_px4': 'px4_params.yaml', 'airmouse_perception': 'perception_params.yaml', 'airmouse_navigation': 'nav_params.yaml'}
REMAP = {'gcs_bridge': [('/airmouse/px4/telemetry', '/airmouse/px4_state')]}
def share(p, *parts): return '/'.join([get_package_share_directory(p), *parts])

def build(ctx):
    full = LaunchConfiguration('full').perform(ctx).lower() == 'true'
    sim = LaunchConfiguration('use_sim_time').perform(ctx).lower() == 'true'
    gcs_url = LaunchConfiguration('gcs_url').perform(ctx).rstrip('/')
    def node(p, e):
        pr = [{'use_sim_time': sim}]
        if p in CFG: pr.insert(0, share(p, 'config', CFG[p]))
        if e == 'gcs_bridge': pr.append({'backend_url': f'{gcs_url}/telemetry'})
        if e == 'mission_status': pr.append({'backend_url': f'{gcs_url}/mission'})
        return Node(package=p, executable=e, name=e, parameters=pr, remappings=REMAP.get(e, []), output='screen')
    acts = [node('airmouse_navigation', 'obstacle_avoidance_node'), node('airmouse_navigation', 'mission_manager_node')]
    if not full: return acts
    for p, exs in OTHER.items(): acts += [node(p, e) for e in exs]
    acts.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('airmouse_bringup', 'launch', 'drone_tf.launch.py')),
        launch_arguments={'use_sim_time': 'true' if sim else 'false'}.items()
    ))
    acts.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('slam_toolbox', 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': share('airmouse_bringup', 'config', 'slam_params.yaml'), 'use_sim_time': 'true' if sim else 'false'}.items()
    ))
    return acts

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('full', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('gcs_url', default_value='http://127.0.0.1:8000'),
        OpaqueFunction(function=build)
    ])
