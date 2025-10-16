#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get the path to this package
    pkg_share = FindPackageShare(package='path_planner_server').find('path_planner_server')
    
    # Path to the launch files
    static_transforms_launch_file = os.path.join(pkg_share, 'launch', 'static_transforms.launch.py')
    pathplanner_launch_file = os.path.join(pkg_share, 'launch', 'pathplanner.launch.py')
    
    # Include static transforms launch file
    static_transforms_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(static_transforms_launch_file)
    )
    
    # Include pathplanner launch file  
    pathplanner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(pathplanner_launch_file)
    )
    
    return LaunchDescription([
        static_transforms_launch,
        pathplanner_launch,
    ])
