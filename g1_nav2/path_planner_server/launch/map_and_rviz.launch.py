# map_and_rviz.launch.py
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # --- Arguments ---
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([
            FindPackageShare('path_planner_server'),
            'rviz',
            'g1_nav2.rviz'
        ]),
        description='Path to an RViz config file'
    )

    parent_frame_arg = DeclareLaunchArgument(
        'parent_frame', default_value='map',
        description='Parent frame for static TF (usually "map").'
    )
    child_frame_arg = DeclareLaunchArgument(
        'child_frame', default_value='odom',
        description='Child frame for static TF (e.g., "odom" or "base_link").'
    )
    x_arg = DeclareLaunchArgument('x', default_value='0.0')
    y_arg = DeclareLaunchArgument('y', default_value='0.0')
    z_arg = DeclareLaunchArgument('z', default_value='0.0')
    roll_arg  = DeclareLaunchArgument('roll',  default_value='0.0')
    pitch_arg = DeclareLaunchArgument('pitch', default_value='0.0')
    yaw_arg   = DeclareLaunchArgument('yaw',   default_value='0.0')

    # --- Map server (uses your existing launch) ---
    map_server_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('map_server'),
            'launch',
            'map_server.launch.py'
        ]))
    )

    # --- Fake map TF: map -> odom (or base_link), zero transform by default ---
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_map_tf',
        output='screen',
        arguments=[
            LaunchConfiguration('x'),
            LaunchConfiguration('y'),
            LaunchConfiguration('z'),
            LaunchConfiguration('roll'),
            LaunchConfiguration('pitch'),
            LaunchConfiguration('yaw'),
            LaunchConfiguration('parent_frame'),
            LaunchConfiguration('child_frame'),
        ],
    )

    # --- RViz ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')]
    )

    return LaunchDescription([
        rviz_config_arg,
        parent_frame_arg, child_frame_arg,
        x_arg, y_arg, z_arg, roll_arg, pitch_arg, yaw_arg,
        map_server_launch,
        static_tf,
        rviz
    ])
