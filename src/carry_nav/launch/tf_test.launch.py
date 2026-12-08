"""第 1 部分测试：fake_lio -> lio_odom_bridge -> TF，map_server 加载地图，RViz 查看。

用法：
  ros2 launch carry_nav tf_test.launch.py
  另开终端：ros2 run teleop_twist_keyboard teleop_twist_keyboard   （按 Shift 可横移）
接真雷达时：fake_lio:=false，并另行启动 livox 驱动和 FAST-LIO。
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
    map_yaml = os.path.join(pkg, 'maps', 'field.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'tf_test.rviz')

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
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_map', output='screen',
            parameters=[{'autostart': True, 'node_names': ['map_server']}]),

        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_cfg], condition=IfCondition(rviz)),
    ])
