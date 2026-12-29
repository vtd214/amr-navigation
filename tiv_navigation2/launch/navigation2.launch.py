#!/usr/bin/env python3
"""Navigation2 for the TIV AMR (remote PC), like turtlebot3_navigation2/navigation2.launch.py.

  ros2 launch tiv_navigation2 navigation2.launch.py map:=$HOME/maps/tiv_room4.yaml
Then in RViz: 2D Pose Estimate, then Nav2 Goal.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tiv_navigation2')
    nav2 = get_package_share_directory('nav2_bringup')
    map_yaml = LaunchConfiguration('map')
    params = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/maps/tiv_room4.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'param', 'tiv.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
            launch_arguments={'map': map_yaml, 'params_file': params,
                              'use_sim_time': use_sim_time, 'autostart': 'true'}.items()),
        # lone stray lidar points out before the costmaps see them (/scan -> /scan_filtered)
        Node(package='tiv_navigation2', executable='scan_filter.py', name='scan_filter', output='screen',
             parameters=[{'use_sim_time': use_sim_time}], respawn=True, respawn_delay=1.0),
        # stuck in a narrow spot: drive to the nearest place wide enough and turn there (action /turn_room)
        Node(package='tiv_navigation2', executable='turn_room.py', name='turn_room', output='screen',
             parameters=[{'use_sim_time': use_sim_time}], respawn=True, respawn_delay=1.0),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')],
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
