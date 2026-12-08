"""第 2 部分测试：在第 1 部分基础上加 global costmap + A*（planner_server）。

用法：
  ros2 launch carry_nav planner_test.launch.py
  RViz 里用 "2D Goal Pose" 点目标，看 /plan；终端打印规划结果。
  想让车动起来看起点变化：另开终端 ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('carry_nav')
    params = os.path.join(pkg, 'config', 'carry_nav.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    map_yaml = os.path.join(pkg, 'maps', 'field.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'nav.rviz')

    fake_lio = LaunchConfiguration('fake_lio')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('fake_lio', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(
            package='carry_nav', executable='fake_lio.py', name='fake_lio',
            parameters=[params], output='screen', condition=IfCondition(fake_lio)),
        Node(
            package='carry_nav', executable='lio_odom_bridge', name='lio_odom_bridge',
            parameters=[params], output='screen'),

        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            parameters=[{'yaml_filename': map_yaml}], output='screen'),
        Node(
            package='nav2_planner', executable='planner_server', name='planner_server',
            parameters=[nav2_params], output='screen'),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{'autostart': True, 'node_names': ['map_server', 'planner_server']}]),

        Node(
            package='carry_nav', executable='goal_to_plan.py', name='goal_to_plan',
            output='screen'),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_cfg], condition=IfCondition(rviz)),
    ])
