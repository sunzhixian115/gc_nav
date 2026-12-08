"""Simulated radar upstream for running navigation without a MID360.

fake_livox -> FAST-LIO2 -> /Odometry

The navigation bringup is started separately with ``sensors:=false`` so that
it owns the single lio_odom_bridge instance.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    fast = get_package_share_directory('fast_lio')
    return LaunchDescription([
        Node(
            package='carry_nav', executable='fake_livox.py', name='fake_livox',
            output='screen'),
        Node(
            package='fast_lio', executable='fastlio_mapping', name='fastlio_mapping',
            parameters=[os.path.join(fast, 'config', 'mid360.yaml'),
                        {'use_sim_time': False}], output='screen'),
    ])
