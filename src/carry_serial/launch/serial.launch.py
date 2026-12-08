from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('carry_serial'), 'config', 'serial.yaml')
    return LaunchDescription([
        Node(
            package='carry_serial',
            executable='chassis_serial',
            name='chassis_serial',
            parameters=[config],
            output='screen'),
    ])
