from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = 'open3d_global_localization'
    pkg_share = get_package_share_directory(pkg)

    cfg_path = os.path.join(pkg_share, 'config', 'loc_param_g1_recovery.yaml')

    return LaunchDescription([
        # --- Static TFs (identity) ---

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_init2odom',
            arguments=[
                '0', '0', '0',
                '0', '0', '0', '1',
                'odom', 'camera_init'
            ],
            output='screen',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imulink2baselink',
            arguments=[
                '0', '0', '0',
                '0', '0', '0', '1',
                'base_link', 'imu_link'
            ],
            output='screen',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='motionlink2baselink',
            arguments=[
                '0', '0', '0',
                '0', '0', '0', '1',
                'motion_link', 'base_link'
            ],
            output='screen',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='body2motionlink',
            arguments=[
                '0', '0', '0',
                '0', '0', '0', '1',
                'body', 'motion_link'
            ],
            output='screen',
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imulink2livoxframe',
            arguments=[
                '0', '0', '0',
                '0', '0', '0', '1',
                'imu_link', 'livox_frame'
            ],
            output='screen',
        ),

        # --- Global localization node (recovery version) ---
        Node(
            package=pkg,
            executable='global_localization_node_recovery',
            # IMPORTANT: this must match the key in the YAML
            name='open3d_global_localization',
            parameters=[
                cfg_path,
                {'use_sim_time': True},
            ],
            output='screen',
        ),
    ])
