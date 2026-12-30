#!/usr/bin/env python3
"""Cartographer SLAM for the TIV AMR (remote PC). Adapted from
turtlebot3_cartographer/launch/cartographer.launch.py (ROBOTIS, Apache-2.0).

  ros2 launch tiv_cartographer cartographer.launch.py
  ros2 run nav2_map_server map_saver_cli -f ~/maps/tiv_room
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tiv_cartographer')
    use_sim_time = LaunchConfiguration('use_sim_time')
    resolution = LaunchConfiguration('resolution')
    publish_period_sec = LaunchConfiguration('publish_period_sec')
    config_dir = LaunchConfiguration('cartographer_config_dir')
    basename = LaunchConfiguration('configuration_basename')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('publish_period_sec', default_value='1.0'),
        DeclareLaunchArgument('cartographer_config_dir', default_value=os.path.join(share, 'config')),
        DeclareLaunchArgument('configuration_basename', default_value='tiv_lds_2d.lua'),
        DeclareLaunchArgument('use_rviz', default_value='true'),

        Node(package='cartographer_ros', executable='cartographer_node',
             name='cartographer_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}],
             # used only if use_odometry = true in the .lua: take the EKF output
             remappings=[('odom', '/odometry/filtered')],
             arguments=['-configuration_directory', config_dir,
                        '-configuration_basename', basename]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen',
             parameters=[{'use_sim_time': use_sim_time}],
             arguments=['-resolution', resolution, '-publish_period_sec', publish_period_sec]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
