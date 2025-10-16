# g1_bringup.launch.py
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # --- RViz config (looks for rviz/g1_nav2.rviz in the g1_nav2 package) ---
    rviz_config = PathJoinSubstitution([
        FindPackageShare('path_planner_server'),
        'rviz',
        'g1_nav2.rviz'
    ])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config]
    )

    # --- map_server ---
    map_server_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('map_server'),
            'launch',
            'map_server.launch.py'
        ]))
    )

    # # --- path_planner_server ---
    # path_planner_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(PathJoinSubstitution([
    #         FindPackageShare('path_planner_server'),
    #         'launch',
    #         'pathplanner.launch.py'
    #     ]))
    # )

    # --- open3d_global_localization ---
    open3d_gl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('open3d_global_localization'),
            'launch',
            'global_localization_g1.launch.py'
        ]))
    )

    # --- fast_lio with use_sim_time:=true ---
    fast_lio_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('fast_lio'),
            'launch',
            'odometry_only.launch.py'
        ])),
        launch_arguments={'use_sim_time': 'true', 'rviz': 'false'}.items()
    )

    return LaunchDescription([
        map_server_launch,
        #path_planner_launch,
        open3d_gl_launch,
        fast_lio_launch,
        rviz
    ])
