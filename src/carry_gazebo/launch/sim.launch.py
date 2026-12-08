"""Run the competition navigation demo on Humble / Gazebo Fortress."""

import importlib.util
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


spec = importlib.util.spec_from_file_location('carry_sim_scene', Path(__file__).with_name('sim_scene.py'))
scene = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scene)


def configure(context, resources):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    sim = Path(get_package_share_directory('carry_gazebo'))
    nav = Path(get_package_share_directory('carry_nav'))
    with (sim / 'config/slots.yaml').open() as stream:
        slots = yaml.safe_load(stream)
    selected = scene.choose_slots(slots, arg('scenario'), int(arg('seed')),
                                  int(arg('obstacle_count')), arg('slots'), int(arg('start')))
    resources.append(TemporaryDirectory(prefix='carry_gazebo_'))
    directory = Path(resources[-1].name)
    world = scene.write_world(slots, selected, int(arg('start')), directory)
    lane_map = scene.write_lane_map(sim / 'models/competition_field/model.sdf', directory)
    print(f'仿真场景 {arg("scenario")}，种子 {arg("seed")}，障碍位：{", ".join(selected) or "无"}')

    paths = os.pathsep.join(filter(None, [str(sim / 'models'), os.environ.get('IGN_GAZEBO_RESOURCE_PATH')]))
    command = ['ign', 'gazebo', '-r']
    if arg('gui') == 'false':
        command += ['-s', '--headless-rendering']
    command.append(str(world))

    sim_time = {'use_sim_time': True}
    config = str(nav / 'config/nav2_params.yaml')
    named_nodes = ['map_server', 'planner_server', 'controller_server', 'bt_navigator']
    action_remaps = [('cmd_vel', '/sim/nav_cmd_vel')]
    return [
        ExecuteProcess(cmd=command, additional_env={'IGN_GAZEBO_RESOURCE_PATH': paths},
                       name='gazebo_fortress', output='screen', on_exit=Shutdown()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sim_bridge', output='screen',
             arguments=['/world/carry_arena/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                        '/sim/ground_truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
                        '/sim/lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
                        '/sim/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist'],
             remappings=[('/world/carry_arena/clock', '/clock')]),
        Node(package='carry_gazebo', executable='sim_adapter.py', output='screen', parameters=[sim_time]),
        Node(package='terrain_analysis', executable='terrainAnalysis', name='terrain_analysis',
             output='screen', parameters=[sim_time, {'scanVoxelSize': 0.02, 'clearDyObs': False,
                 'decayTime': 1.0, 'noDecayDis': 0.0, 'noDataObstacle': False,
                 'useSorting': True, 'quantileZ': 0.25, 'minBlockPointNum': 5,
                 'voxelTimeUpdateThre': 0.25}]),
        Node(package='carry_nav', executable='persistent_terrain_memory.py', output='screen',
             parameters=[sim_time, {'input_topics': ['/terrain_map'], 'max_z': 0.16,
                                    'memory_resolution': 0.01}]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[sim_time, {'yaml_filename': str(lane_map)}]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[config, sim_time]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[config, sim_time], remappings=action_remaps),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[config, sim_time, {
                 'default_nav_to_pose_bt_xml': str(nav / 'behavior_trees/navigate_to_pose.xml'),
                 'default_nav_through_poses_bt_xml': str(nav / 'behavior_trees/navigate_through_poses.xml'),
             }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen', parameters=[sim_time, {
                 'autostart': True, 'node_names': named_nodes, 'bond_timeout': 4.0,
             }]),
        Node(package='rviz2', executable='rviz2', output='screen', parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration('rviz')), arguments=['-d', str(sim / 'config/sim.rviz')]),
    ]


def generate_launch_description():
    resources = []  # Keep generated assets alive until launch exits.
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='detour', choices=['empty', 'detour', 'random', 'manual']),
        DeclareLaunchArgument('seed', default_value='2027'),
        DeclareLaunchArgument('obstacle_count', default_value='2', description='仅 random 模式'),
        DeclareLaunchArgument('slots', default_value='', description='manual 模式，例如 R2,R7,R10'),
        DeclareLaunchArgument('start', default_value='2', choices=['1', '2']),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=lambda context: configure(context, resources)),
    ])
