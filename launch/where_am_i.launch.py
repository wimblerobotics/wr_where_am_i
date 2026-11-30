# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Start where_am_i alone (it reports; it does not move AMCL).

Launch arguments:
    params_file: YAML with where_am_i's parameters (default: the package's
        config/where_am_i.yaml; copy and edit it for your robot).
    use_sim_time: use the /clock topic (true in simulation).
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Build the launch description."""
    share = Path(get_package_share_directory('wr_where_am_i'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(share / 'config' / 'where_am_i.yaml'),
            description='where_am_i parameters'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Use simulation time'),
        Node(
            package='wr_where_am_i',
            executable='where_am_i',
            name='where_am_i',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                value_type=bool)},
            ],
        ),
    ])
