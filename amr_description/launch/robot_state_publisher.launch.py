#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    urdf_path = LaunchConfiguration('urdf_file_name').perform(context)
    with open(urdf_path, 'r', encoding='utf-8') as infp:
        robot_desc = infp.read()

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'robot_description': ParameterValue(robot_desc, value_type=str),
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'urdf_file_name',
            default_value=os.path.join(
                os.environ.get('CONFIG_FOLDER', '/var/amr/config'),
                'amr.urdf'),
            description='URDF containing the base and lidar frames'
        ),

        OpaqueFunction(function=launch_setup)
    ])

