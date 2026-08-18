"""
Launch file for cargo path recording.

Launches:
  1. gps_node                    – publishes GPS fixes to /gps/gps_plugin/out
  2. cargo_path_perimeter_node   – records waypoints from GPS into CSV + plot
  3. discord_status_test_node    – Discord bot for remote start/stop commands

Usage:
  export DISCORD_BOT_TOKEN="your-token-here"
  ros2 launch bunker_core cargo_record.launch.py
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='bunker_core',
            executable='gps_node',
            name='gps_node',
            output='screen',
        ),
        Node(
            package='bunker_core',
            executable='cargo_path_perimeter_node',
            name='cargo_haul_path_recorder',
            output='screen',
        ),
        Node(
            package='bunker_core',
            executable='discord_status_test_node',
            name='discord_multimode_node',
            output='screen',
            additional_env={'DISCORD_BOT_TOKEN': os.environ.get('DISCORD_BOT_TOKEN', '')},
        ),
    ])
