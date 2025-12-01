# map_server.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    #map_file = os.path.join(get_package_share_directory('map_server'), 'config', 'map_oct15.yaml')
    map_file = os.path.join(get_package_share_directory('map_server'), 'config', 'map_nov26.yaml')

    return LaunchDescription([
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                {'use_sim_time': True},
                {'yaml_filename': map_file},
            ],
            remappings=[
                ('/map', '/mapserver_map'),
                ('/map_updates', '/mapserver_map_updates'),   # <-- add this
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_mapper',
            output='screen',
            parameters=[
                {'use_sim_time': True},
                {'autostart': True},
                {'node_names': ['map_server']},
            ],
        ),
    ])
