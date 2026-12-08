#!/usr/bin/env python3
"""Keep confirmed terrain obstacles in a world-frame point-cloud memory.

terrain_analysis publishes a rolling local terrain cloud. This node keeps a
quantized union of every non-ground point it has received, so a point remains
available to the costmap after the lidar's field of view moves away.
"""

import math
from typing import Dict, Tuple

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2


class PersistentTerrainMemory(Node):
    def __init__(self):
        super().__init__('persistent_terrain_memory')
        self.input_topics = list(self.declare_parameter(
            'input_topics', ['/terrain_map', '/terrain_map_ext']).value)
        self.output_topic = str(self.declare_parameter(
            'output_topic', '/persistent_terrain_map').value)
        self.resolution = float(self.declare_parameter(
            'memory_resolution', 0.03).value)
        self.min_z = float(self.declare_parameter('min_z', 0.03).value)
        self.max_z = float(self.declare_parameter('max_z', 0.50).value)
        self.memory: Dict[Tuple[int, int, int], Tuple[float, float, float, float]] = {}
        self.frame_id = 'odom'
        self.pub = self.create_publisher(PointCloud2, self.output_topic, 2)
        self.subs_ = [
            self.create_subscription(PointCloud2, topic, self.cloud_callback, 10)
            for topic in self.input_topics
        ]
        self.create_timer(0.2, self.publish_memory)
        self.get_logger().info(
            f'持久地形记忆启动，输入={self.input_topics}，输出={self.output_topic}')

    def cloud_callback(self, msg: PointCloud2):
        if msg.header.frame_id:
            self.frame_id = msg.header.frame_id
        names = {field.name for field in msg.fields}
        if not {'x', 'y', 'z'}.issubset(names):
            return
        has_intensity = 'intensity' in names
        for item in point_cloud2.read_points(
                msg, field_names=('x', 'y', 'z', 'intensity') if has_intensity
                else ('x', 'y', 'z'), skip_nans=True):
            x, y, z = float(item[0]), float(item[1]), float(item[2])
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            if z < self.min_z or z > self.max_z:
                continue
            intensity = float(item[3]) if has_intensity else 0.1
            key = (
                math.floor(x / self.resolution),
                math.floor(y / self.resolution),
                math.floor(z / self.resolution))
            self.memory[key] = (x, y, z, intensity)

    def publish_memory(self):
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        header = self.get_clock().now().to_msg()
        cloud_header = Header()
        cloud_header.stamp = header
        cloud_header.frame_id = self.frame_id
        points = list(self.memory.values())
        cloud = point_cloud2.create_cloud(cloud_header, fields, points)
        self.pub.publish(cloud)


def main():
    rclpy.init()
    node = PersistentTerrainMemory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
