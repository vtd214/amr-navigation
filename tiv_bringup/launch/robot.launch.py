#!/usr/bin/env python3
"""TIV robot bringup, the counterpart of turtlebot3_bringup/robot.launch.py.

Runs on the Pi: robot_state_publisher (urdf/tiv.urdf), pi_amr_controller (UART to the
STM32, /odom, /imu/data, /cmd_vel), robot_localization EKF (publishes odom->base_footprint,
so the controller's own TF is off) and the SICK TiM5xx driver (/scan, laser_frame).

  ros2 launch tiv_bringup robot.launch.py
  ros2 launch tiv_bringup robot.launch.py use_lidar:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tiv_bringup')
    with open(os.path.join(share, 'urdf', 'tiv.urdf'), 'r') as f:
        robot_description = f.read()

    controller_params = LaunchConfiguration('controller_params')
    ekf_params = LaunchConfiguration('ekf_params')
    lidar_params = LaunchConfiguration('lidar_params')
    use_lidar = LaunchConfiguration('use_lidar')

    return LaunchDescription([
        DeclareLaunchArgument('controller_params',
                              default_value=os.path.join(share, 'config', 'pi_amr_controller.yaml')),
        DeclareLaunchArgument('ekf_params', default_value=os.path.join(share, 'config', 'ekf.yaml')),
        DeclareLaunchArgument('lidar_params',
                              default_value=os.path.join(share, 'config', 'sick_tim_5xx.yaml')),
        DeclareLaunchArgument('use_lidar', default_value='true'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),
        Node(package='pi_amr_controller', executable='pi_amr_controller',
             name='pi_amr_controller', output='screen',
             parameters=[controller_params, {'publish_tf': False}]),
        Node(package='robot_localization', executable='ekf_node',
             name='ekf_filter_node', output='screen',
             parameters=[ekf_params],
             ),
        Node(package='sick_scan2', executable='sick_generic_caller',
             name='sick_tim_5xx', output='screen',
             parameters=[lidar_params], condition=IfCondition(use_lidar)),
    ])
