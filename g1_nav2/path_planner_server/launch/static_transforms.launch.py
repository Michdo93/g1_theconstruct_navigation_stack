#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Static transform from camera_init to odom
    camera_init_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_init_to_odom',
        arguments=[
            '0', '0', '0',  # x, y, z translation
            '0', '0', '0', '1',  # x, y, z, w quaternion rotation
            'odom',  # parent frame
            'camera_init'  # child frame
        ],
        output='screen'
    )
    
    # Static transform from body to base_link
    body_to_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='body_to_base_link',
        arguments=[
            '0', '0', '0',  # x, y, z translation
            '0', '0', '0', '1',  # x, y, z, w quaternion rotation
            'body',  # parent frame
            'base_link'  # child frame
        ],
        output='screen'
    )

    # Static transform from base_link to livox_frame
    base_link_to_livox_frame = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_livox_frame',
            arguments=[
                '0', '0', '0', # x, y, z translation
                '0', '0', '0', '1', # x, y, z, w quaternion rotation
                'base_link',  # parent frame
                'livox_frame',  # child frame
            ],
            output='screen'
        )
    
    return LaunchDescription([
        camera_init_to_odom,
        body_to_base_link,
        base_link_to_livox_frame,
    ])
