#!/usr/bin/env python3
"""TEST launch (feature/imu-tf-base-link): pi_amr_controller + robot_state_publisher
(amr_imu_test.urdf) + robot_localization EKF. pi_amr_controller does not publish
odom->base_footprint here; the EKF does."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    urdf_path = LaunchConfiguration('urdf').perform(context)
    with open(urdf_path, 'r') as f:
        robot_description = f.read()
    share = get_package_share_directory('pi_amr_controller')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),
        Node(package='pi_amr_controller', executable='pi_amr_controller',
             name='pi_amr_controller', output='screen',
             parameters=[os.path.join(share, 'config', 'config_imu_tf_test.yaml'),
                         {'publish_tf': False}]),
        Node(package='robot_localization', executable='ekf_node',
             name='ekf_filter_node', output='screen',
             parameters=[os.path.join(share, 'config', 'ekf_olayout_test.yaml')]),
    ]


def generate_launch_description():
    default_urdf = os.path.expanduser(
        '~/amr_nav_test/src/amr-navigation/amr_description/urdf/amr_imu_test.urdf')
    return LaunchDescription([
        DeclareLaunchArgument('urdf', default_value=default_urdf,
                              description='URDF with base_footprint, base_link, laser_frame, imu_link'),
        OpaqueFunction(function=_nodes),
    ])
