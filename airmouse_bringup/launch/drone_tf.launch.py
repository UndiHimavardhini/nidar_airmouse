#!/usr/bin/env python3
"""Static TF Transform Broadcaster — NIDAR AirMouse Sensor Mounting Offsets."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use /clock simulation time'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    tf_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_laser',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.26',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link', '--child-frame-id', 'laser_link',
        ]
    )

    tf_gz_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_gz_link',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.26',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link', '--child-frame-id', 'link',
        ]
    )

    tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_camera',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.12', '--y', '0.0', '--z', '0.02',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
        ]
    )

    tf_rangefinder = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_to_rangefinder',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '-0.03',
            '--roll', '0.0', '--pitch', '1.5708', '--yaw', '0.0',
            '--frame-id', 'base_link', '--child-frame-id', 'rangefinder_link',
        ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        tf_lidar,
        tf_gz_lidar,
        tf_camera,
        tf_rangefinder,
    ])
