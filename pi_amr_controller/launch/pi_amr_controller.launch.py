#!/usr/env/bin python3

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

	ld = LaunchDescription();

	default_config = os.path.join(get_package_share_directory('app_controller'), 'config', 'config.yaml')

	params_file = LaunchConfiguration('params_file');

	params_file_cmd = DeclareLaunchArgument(
		'params_file',
		default_value= default_config
	)

	node = Node(
		package='pi_amr_controller',
		name='app_controller_node',
		executable='app_controller_node',
		parameters=[params_file]
	)

	ld.add_action(params_file_cmd)
	ld.add_action(node)

	return ld


