# Copyright 2018 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    print ("##########################################################################")
    print ("# ROS2 Driver for SICK SCANNER (SET YOUR SETTING ACCORDING TO YOUR SETUP!")
    print ("##########################################################################")
    print ("Your Settings:")
    hostname = '192.168.1.100'
    port = "2112";
    name = "sick_tim_5xx"

    print ("hostname [IP-address of scanner   ]: " + hostname)
    print ("port     [IP-port    of scanner   ]: " + port)
    print ("name     [to identify scanner type]: " + name)
    print ("##########################################################################")
    print ("# STARTING NODE")
    print ("##########################################################################")



    config_folder_arg = DeclareLaunchArgument(
        'config_folder', 
        default_value=EnvironmentVariable('CONFIG_FOLDER', default_value='/var/amr/config'),
        description="Path to the directory containing configuration files"
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([LaunchConfiguration('config_folder'), 'sick_tim_5xx.yaml']),
        description="Path to ros2 parameters of sick tim lidar yaml file"
    )

    params_file = LaunchConfiguration('params_file');

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_transform_publisher',
        arguments=['0','0','0','0','0','0','world','laser'],
        output='screen'
    )

    sick_scan_node = Node(
        package='sick_scan2',
        executable='sick_generic_caller',
        name='sick_tim_5xx',
        parameters=[params_file],
        output='screen'
    )

    return LaunchDescription([
        config_folder_arg,
        params_file_arg,
        LogInfo(msg=['Loading SICK configuration from: ', params_file]),
        # static_tf,
        sick_scan_node
    ])

