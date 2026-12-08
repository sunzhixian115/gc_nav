"""Generate the Fortress world and its obstacle-free lane mask from one geometry."""

import math
import random
from xml.etree import ElementTree as ET

import yaml


STARTS = {1: (2.125, 2.125, -math.pi / 2), 2: (2.125, 0.275, math.pi / 2)}
RES = 0.01
PADDING = 5


def choose_slots(config, scenario, seed, count, manual, start):
    # Always leave the robot's spawn footprint free.
    sx, sy, _ = STARTS[start]
    allowed = [key for key, (x, y) in config.items()
               if math.hypot(x - sx, y - sy) > 0.24]
    if scenario == 'empty':
        return []
    if scenario == 'detour':
        return ['R8' if start == 2 else 'R1']
    if scenario == 'random':
        if not 1 <= count <= len(allowed):
            raise ValueError(f'obstacle_count 必须在 1–{len(allowed)} 范围内')
        return random.Random(seed).sample(allowed, count)
    if scenario == 'manual':
        slots = [item.strip().upper() for item in manual.split(',') if item.strip()]
        if not slots or len(slots) != len(set(slots)) or not set(slots).issubset(allowed):
            raise ValueError('slots 必须是逗号分隔的有效编号且无重复，不能占据出发位置')
        return slots
    raise ValueError(f'未知 scenario: {scenario}')


def write_lane_map(model_path, output):
    link = ET.parse(model_path).find('./model/link')
    ground = link.find("collision[@name='ground_collision']")
    center = list(map(float, ground.findtext('pose').split()))
    size = list(map(float, ground.findtext('geometry/box/size').split()))
    x_min, y_min = [center[i] - size[i] / 2 for i in (0, 1)]
    width, height = [round(size[i] / RES) + 2 * PADDING for i in (0, 1)]
    x0, y0 = x_min - PADDING * RES, y_min - PADDING * RES
    yellow = []
    for visual in link.findall('visual'):
        if visual.get('name', '').startswith('yellow_'):
            x, y, *_ = map(float, visual.findtext('pose').split())
            w, h, *_ = map(float, visual.findtext('geometry/box/size').split())
            yellow.append((x - w / 2, x + w / 2, y - h / 2, y + h / 2))
    if len(yellow) != 4:
        raise ValueError('场地模型缺少四个黄色禁行区')
    pixels = bytearray()
    for row in range(height - 1, -1, -1):
        y = y0 + (row + 0.5) * RES
        for col in range(width):
            x = x0 + (col + 0.5) * RES
            free = (PADDING <= col < width - PADDING and PADDING <= row < height - PADDING
                    and not any(a <= x < b and c <= y < d for a, b, c, d in yellow))
            pixels.append(254 if free else 0)
    (output / 'field.pgm').write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels)
    map_file = output / 'field.yaml'
    map_file.write_text(yaml.safe_dump(dict(image='field.pgm', resolution=RES,
                                          origin=[x0, y0, 0.0], negate=0, mode='trinary',
                                          occupied_thresh=0.65, free_thresh=0.196)))
    return map_file


def robot(start):
    x, y, yaw = STARTS[start]
    wheels = ''
    for name, wx, wy, friction in (
        ('front_left', .097, .105, -1), ('front_right', .097, -.105, 1),
        ('back_left', -.097, .105, 1), ('back_right', -.097, -.105, -1),
    ):
        wheels += f'''
      <link name="{name}">
        <pose>{wx} {wy} 0.035 -1.57079632679 0 0</pose>
        <inertial><mass>0.1</mass><inertia><ixx>0.00005</ixx><iyy>0.00005</iyy><izz>0.00005</izz></inertia></inertial>
        <visual name="wheel"><geometry><sphere><radius>0.035</radius></sphere></geometry>
          <material><diffuse>0.08 0.08 0.08 1</diffuse></material></visual>
        <collision name="wheel"><geometry><sphere><radius>0.035</radius></sphere></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>0.0</mu2>
            <fdir1 ignition:expressed_in="chassis">1 {friction} 0</fdir1>
          </ode></friction></surface></collision>
      </link>
      <joint name="{name}_joint" type="revolute">
        <parent>chassis</parent><child>{name}</child><axis><xyz>0 0 1</xyz></axis>
      </joint>'''
    return f'''
    <model name="carry_robot" xmlns:ignition="http://ignitionrobotics.org/schema">
      <pose>{x} {y} 0.002 0 0 {yaw}</pose>
      <link name="chassis">
        <inertial><pose>0 0 0.065 0 0 0</pose><mass>2.0</mass>
          <inertia><ixx>0.014</ixx><iyy>0.014</iyy><izz>0.026</izz></inertia></inertial>
        <visual name="body"><pose>0 0 0.065 0 0 0</pose>
          <geometry><box><size>0.28 0.28 0.055</size></box></geometry>
          <material><diffuse>0.12 0.45 0.85 1</diffuse></material></visual>
        <collision name="body"><pose>0 0 0.065 0 0 0</pose>
          <geometry><box><size>0.28 0.28 0.055</size></box></geometry></collision>
        <visual name="nose"><pose>0.108 0 0.095 0 0 0</pose>
          <geometry><box><size>0.05 0.10 0.015</size></box></geometry>
          <material><diffuse>1 0.45 0.05 1</diffuse></material></visual>
        <sensor name="lidar" type="gpu_lidar">
          <pose>0 0 0.14 0 0 0</pose><topic>/sim/lidar</topic>
          <update_rate>10</update_rate><always_on>true</always_on>
          <lidar><scan>
            <horizontal><samples>451</samples><resolution>1</resolution><min_angle>-1.5708</min_angle><max_angle>1.5708</max_angle></horizontal>
            <vertical><samples>20</samples><resolution>1</resolution><min_angle>-0.53</min_angle><max_angle>0.14</max_angle></vertical>
          </scan><range><min>0.05</min><max>4.0</max><resolution>0.005</resolution></range></lidar>
        </sensor>
      </link>
      {wheels}
      <plugin filename="ignition-gazebo-mecanum-drive-system" name="ignition::gazebo::systems::MecanumDrive">
        <front_left_joint>front_left_joint</front_left_joint><front_right_joint>front_right_joint</front_right_joint>
        <back_left_joint>back_left_joint</back_left_joint><back_right_joint>back_right_joint</back_right_joint>
        <wheel_radius>0.035</wheel_radius><wheel_separation>0.21</wheel_separation><wheelbase>0.194</wheelbase>
        <topic>/sim/cmd_vel</topic><odom_publish_frequency>0</odom_publish_frequency>
      </plugin>
      <plugin filename="ignition-gazebo-odometry-publisher-system" name="ignition::gazebo::systems::OdometryPublisher">
        <odom_topic>/sim/ground_truth</odom_topic><odom_frame>odom</odom_frame>
        <robot_base_frame>base_link</robot_base_frame><odom_publish_frequency>50</odom_publish_frequency>
        <dimensions>3</dimensions>
      </plugin>
    </model>'''


def write_world(config, selected, start, output):
    cylinders = ''.join(
        f'<include><uri>model://cylinder_obstacle</uri><name>obstacle_{slot}</name>'
        f'<pose>{config[slot][0]} {config[slot][1]} 0 0 0 0</pose></include>'
        for slot in selected)
    world = output / 'arena.sdf'
    world.write_text(f'''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="carry_arena">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.7 0.7 0.7 1</ambient><background>0.18 0.21 0.25 1</background><shadows>false</shadows></scene>
    <light name="sun" type="directional"><direction>-0.3 0.2 -1</direction><diffuse>0.85 0.85 0.85 1</diffuse></light>
    <include><uri>model://competition_field</uri></include>
    {cylinders}
    {robot(start)}
  </world>
</sdf>
''')
    return world
