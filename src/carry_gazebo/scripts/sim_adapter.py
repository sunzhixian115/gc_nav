#!/usr/bin/env python3
"""Adapt Fortress pose and visible lidar returns to carry_nav's ROS interfaces."""

from collections import deque
import copy
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


FIELDS = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(('x', 'y', 'z', 'intensity'))]


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
                     [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
                     [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)]])


class SimAdapter(Node):
    def __init__(self):
        super().__init__('sim_adapter')
        self.lidar_height = self.declare_parameter('lidar_height', 0.14).value
        self.history = deque(maxlen=100)
        self.pending_cloud = None
        self.last_command = None
        self.command_time = None
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.terrain_odom_pub = self.create_publisher(Odometry, '/lidar_odometry', 10)
        self.scan_pub = self.create_publisher(PointCloud2, '/registered_scan', 5)
        self.drive_pub = self.create_publisher(Twist, '/sim/cmd_vel', 10)
        self.create_subscription(Odometry, '/sim/ground_truth', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/sim/lidar/points', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Twist, '/sim/nav_cmd_vel', self.on_cmd, 10)
        self.create_timer(0.05, self.drive)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        alignment = TransformStamped()
        alignment.header.frame_id, alignment.child_frame_id = 'map', 'odom'
        alignment.transform.rotation.w = 1.0
        self.static_tf.sendTransform(alignment)

    def on_cmd(self, msg):
        self.last_command, self.command_time = msg, self.get_clock().now()

    def drive(self):
        elapsed = (self.get_clock().now() - self.command_time).nanoseconds if self.command_time else -1
        self.drive_pub.publish(self.last_command if 0 <= elapsed < 250_000_000 else Twist())

    def on_odom(self, msg):
        stamp = msg.header.stamp
        time_ns = stamp_ns(stamp)
        if self.history and time_ns <= self.history[-1][0]:
            return
        self.history.append((time_ns, msg.pose.pose))
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        flat = copy.deepcopy(msg)
        flat.header.frame_id, flat.child_frame_id = 'odom', 'base_link'
        flat.pose.pose.position.z = 0.0
        flat.pose.pose.orientation.x = flat.pose.pose.orientation.y = 0.0
        flat.pose.pose.orientation.z = math.sin(yaw / 2)
        flat.pose.pose.orientation.w = math.cos(yaw / 2)
        self.odom_pub.publish(flat)
        self.terrain_odom_pub.publish(flat)
        tf = TransformStamped(header=flat.header, child_frame_id=flat.child_frame_id)
        tf.transform.translation.x, tf.transform.translation.y = pose.position.x, pose.position.y
        tf.transform.rotation = flat.pose.pose.orientation
        self.tf.sendTransform(tf)
        self.project_cloud()

    def on_cloud(self, msg):
        self.pending_cloud = msg
        self.project_cloud()

    def project_cloud(self):
        cloud = self.pending_cloud
        if cloud is None or not self.history:
            return
        time_ns = stamp_ns(cloud.header.stamp)
        if self.history[-1][0] < time_ns:
            return  # Wait for odometry at (or immediately after) the acquisition time.
        self.pending_cloud = None
        pose_ns, pose = min(self.history, key=lambda sample: abs(sample[0] - time_ns))
        if abs(pose_ns - time_ns) > 50_000_000:
            return
        rows = point_cloud2.read_points(cloud, field_names=('x', 'y', 'z'), skip_nans=False)
        points = np.column_stack((rows['x'], rows['y'], rows['z']))
        points = points[np.isfinite(points).all(axis=1)]
        points[:, 2] += self.lidar_height
        # Reject reflected points on the simulated chassis before accumulation.
        own = ((np.abs(points[:, 0]) < 0.145) & (np.abs(points[:, 1]) < 0.145)
               & (points[:, 2] > 0.015))
        xyz = points[~own] @ rotation(pose.orientation).T
        xyz += [pose.position.x, pose.position.y, pose.position.z]
        data = np.zeros((len(xyz), 4), dtype=np.float32)
        data[:, :3] = xyz
        self.scan_pub.publish(point_cloud2.create_cloud(
            Header(stamp=cloud.header.stamp, frame_id='odom'), FIELDS, data))


def main():
    rclpy.init()
    node = SimAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
