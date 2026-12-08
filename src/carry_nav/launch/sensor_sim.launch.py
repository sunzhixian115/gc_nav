"""Test the real FAST-LIO2 chain without a MID360.

fake_livox -> FAST-LIO2 -> lio_odom_bridge -> /odom and TF
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    carry = get_package_share_directory('carry_nav')
    fast = get_package_share_directory('fast_lio')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(
            package='carry_nav', executable='fake_livox.py', name='fake_livox',
            output='screen'),
        Node(
            package='fast_lio', executable='fastlio_mapping', name='fastlio_mapping',
            parameters=[os.path.join(fast, 'config', 'mid360.yaml'),
                        {'use_sim_time': False}], output='screen'),
        Node(
            package='carry_nav', executable='lio_odom_bridge', name='lio_odom_bridge',
            parameters=[os.path.join(carry, 'config', 'carry_nav.yaml')], output='screen'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', os.path.join(fast, 'rviz', 'fastlio.rviz')],
            condition=IfCondition(rviz), output='screen'),
    ])
