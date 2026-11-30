# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Start where_am_i and the localization watchdog together.

This is the complete kidnapped-robot / start-anywhere setup: where_am_i
searches the whole map and the watchdog reseeds AMCL from its confident
verdicts (and handles local localization failures). Start it after AMCL
and the map server.

Launch arguments:
    where_am_i_params: where_am_i parameter file (default: package config).
    watchdog_params: localization_watchdog parameter file (default: the
        wr_localization_watchdog package config).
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
    where_am_i_share = Path(get_package_share_directory('wr_where_am_i'))
    watchdog_share = Path(get_package_share_directory('wr_localization_watchdog'))
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument(
            'where_am_i_params',
            default_value=str(where_am_i_share / 'config' / 'where_am_i.yaml'),
            description='where_am_i parameters'),
        DeclareLaunchArgument(
            'watchdog_params',
            default_value=str(watchdog_share / 'config' / 'localization_watchdog.yaml'),
            description='localization_watchdog parameters'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Use simulation time'),
        Node(
            package='wr_where_am_i', executable='where_am_i', name='where_am_i',
            output='screen',
            parameters=[LaunchConfiguration('where_am_i_params'), sim_time],
        ),
        Node(
            package='wr_localization_watchdog', executable='localization_watchdog',
            name='localization_watchdog', output='screen',
            parameters=[LaunchConfiguration('watchdog_params'), sim_time],
        ),
    ])
