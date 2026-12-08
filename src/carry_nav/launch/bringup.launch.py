"""实车导航栈：Livox/FAST-LIO2 + 地形分析 + 持久障碍物 + Nav2。

串口通信独立启动：
  ros2 launch carry_serial serial.launch.py port:=/dev/ttyUSB0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('carry_nav')
    params = os.path.join(pkg, 'config', 'carry_nav.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    points = os.path.join(pkg, 'config', 'points.yaml')
    map_yaml = os.path.join(pkg, 'maps', 'field.yaml')
    bt_pose = os.path.join(pkg, 'behavior_trees', 'navigate_to_pose.xml')
    bt_poses = os.path.join(pkg, 'behavior_trees', 'navigate_through_poses.xml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'nav.rviz')

    sensors = LaunchConfiguration('sensors')
    rviz = LaunchConfiguration('rviz')
    runner = LaunchConfiguration('runner')
    nav_nodes = ['map_server', 'planner_server', 'controller_server', 'bt_navigator']

    livox_share = get_package_share_directory('livox_ros_driver2')
    fast_share = get_package_share_directory('fast_lio')

    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value='true',
                              description='启动真实 Livox 和 FAST-LIO2'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('runner', default_value='true', description='启动比赛点位流程'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(livox_share, 'launch_ROS2', 'msg_MID360_launch.py')),
            condition=IfCondition(sensors)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(fast_share, 'launch', 'mapping.launch.py')),
            launch_arguments={'config_file': 'mid360.yaml', 'rviz': 'false'}.items(),
            condition=IfCondition(sensors)),

        Node(
            package='carry_nav', executable='lio_odom_bridge', name='lio_odom_bridge',
            parameters=[params], output='screen'),

        # FAST-LIO2 的 camera_init/body 输出转换成 terrain_analysis 需要的
        # odom/registered_scan 和 lidar_odometry 接口。
        Node(
            package='loam_interface', executable='loam_interface_node',
            name='loam_interface', output='screen',
            parameters=[{
                'state_estimation_topic': '/Odometry',
                'registered_scan_topic': '/cloud_registered',
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'lidar_frame': 'body',
            }]),

        Node(
            package='terrain_analysis', executable='terrainAnalysis',
            name='terrain_analysis', output='screen',
            parameters=[{
                'scanVoxelSize': 0.05,
                'decayTime': 600.0,
                'noDecayDis': 0.0,
                'clearingDis': 8.0,
                'useSorting': True,
                'quantileZ': 0.25,
                'considerDrop': False,
                'limitGroundLift': False,
                'maxGroundLift': 0.15,
                'clearDyObs': False,
                'minDyObsDis': 0.3,
                'minDyObsAngle': 0.0,
                'minDyObsRelZ': -0.3,
                'absDyObsRelZThre': 0.2,
                'minDyObsVFOV': -28.0,
                'maxDyObsVFOV': 33.0,
                'minDyObsPointNum': 1,
                'noDataObstacle': False,
                'noDataBlockSkipNum': 0,
                'minBlockPointNum': 10,
                'vehicleHeight': 1.5,
                'voxelPointUpdateThre': 100,
                'voxelTimeUpdateThre': 0.5,
                'minRelZ': -1.5,
                'maxRelZ': 0.3,
                'disRatioZ': 0.2,
            }]),
        Node(
            package='terrain_analysis_ext', executable='terrainAnalysisExt',
            name='terrain_analysis_ext', output='screen',
            parameters=[{
                'scanVoxelSize': 0.1,
                'decayTime': 600.0,
                'noDecayDis': 0.0,
                'clearingDis': 30.0,
                'useSorting': True,
                'quantileZ': 0.1,
                'vehicleHeight': 1.5,
                'voxelPointUpdateThre': 100,
                'voxelTimeUpdateThre': 0.5,
                'lowerBoundZ': -2.5,
                'upperBoundZ': 1.0,
                'disRatioZ': 0.1,
                'checkTerrainConn': False,
                'terrainConnThre': 0.5,
                'terrainUnderVehicle': -0.75,
                'ceilingFilteringThre': 2.0,
                'localTerrainMapRadius': 4.0,
            }]),
        Node(
            package='carry_nav', executable='persistent_terrain_memory.py',
            name='persistent_terrain_memory', output='screen',
            parameters=[{
                'input_topics': ['/terrain_map', '/terrain_map_ext'],
                'output_topic': '/persistent_terrain_map',
                'memory_resolution': 0.03,
                'min_z': 0.03,
                'max_z': 0.50,
            }]),

        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            parameters=[{'yaml_filename': map_yaml}], output='screen'),
        Node(
            package='nav2_planner', executable='planner_server', name='planner_server',
            parameters=[nav2_params], output='screen'),
        Node(
            package='nav2_controller', executable='controller_server', name='controller_server',
            parameters=[nav2_params], output='screen'),
        Node(
            package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
            parameters=[nav2_params, {
                'default_nav_to_pose_bt_xml': bt_pose,
                'default_nav_through_poses_bt_xml': bt_poses}],
            output='screen'),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{'autostart': True, 'node_names': nav_nodes, 'bond_timeout': 4.0}]),

        Node(
            package='carry_nav', executable='point_runner.py', name='point_runner',
            parameters=[points], output='screen', condition=IfCondition(runner)),
        Node(
            package='rviz2', executable='rviz2', name='rviz2',
            arguments=['-d', rviz_cfg], condition=IfCondition(rviz)),
    ])
