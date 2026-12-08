"""串口节点单独测试。

接真电控：ros2 launch carry_nav serial_test.launch.py port:=/dev/ttyUSB0
无硬件：  先运行 ros2 run carry_nav fake_mcu.py，再 ros2 launch carry_nav serial_test.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('carry_nav'), 'config', 'carry_nav.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/tmp/carry_mcu'),
        Node(
            package='carry_nav', executable='chassis_serial', name='chassis_serial',
            parameters=[params, {'port': LaunchConfiguration('port')}], output='screen'),
    ])
