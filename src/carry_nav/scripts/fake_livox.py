#!/usr/bin/env python3
"""Minimal MID360 upstream simulator for FAST-LIO2 integration tests.

Publishes the same two topics used by the real Livox driver:
  /livox/lidar  livox_ros_driver2/msg/CustomMsg
  /livox/imu    sensor_msgs/msg/Imu

The point cloud is a fixed indoor box around the sensor.  This is intended to
verify message types, timestamps, FAST-LIO2 startup and the downstream
lio_odom_bridge.  It is not a physics or sensor-noise simulator.
"""

import math

import rclpy
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rclpy.node import Node
from sensor_msgs.msg import Imu


class FakeLivox(Node):
    def __init__(self):
        super().__init__('fake_livox')
        self.lidar_rate = float(self.declare_parameter('lidar_rate', 10.0).value)
        self.imu_rate = float(self.declare_parameter('imu_rate', 200.0).value)
        self.frame_id = str(self.declare_parameter('frame_id', 'livox_frame').value)
        self.range_m = float(self.declare_parameter('wall_range', 3.0).value)

        self.lidar_pub = self.create_publisher(CustomMsg, '/livox/lidar', 20)
        self.imu_pub = self.create_publisher(Imu, '/livox/imu', 100)
        self.points = self._make_scene()
        self.timebase = 0
        self.lidar_timer = self.create_timer(1.0 / self.lidar_rate, self.publish_lidar)
        self.imu_timer = self.create_timer(1.0 / self.imu_rate, self.publish_imu)
        self.get_logger().info(
            f'fake_livox: {len(self.points)} points at {self.lidar_rate:g} Hz, '
            f'IMU at {self.imu_rate:g} Hz')

    def _make_scene(self):
        """Return (x, y, z, line) points in the LiDAR frame."""
        r = self.range_m
        out = []
        # Four vertical walls.  Four scan lines make the message look like a
        # Livox CustomMsg and give FAST-LIO several geometric constraints.
        for i in range(40):
            z = -0.30 + 0.04 * i
            for j in range(20):
                t = -2.0 + 4.0 * j / 19.0
                out.extend(((r, t, z, j % 4), (-r, t, z, j % 4),
                            (t, r, z, (j + 1) % 4),
                            (t, -r, z, (j + 1) % 4)))
        # Floor points.  Keep a sparse grid to avoid making Python the
        # bottleneck while still providing a dominant horizontal plane.
        for ix in range(31):
            x = -r + 2.0 * r * ix / 30.0
            for iy in range(31):
                y = -r + 2.0 * r * iy / 30.0
                out.append((x, y, -0.30, (ix + iy) % 4))
        return out

    def publish_lidar(self):
        now = self.get_clock().now()
        stamp_ns = now.nanoseconds
        msg = CustomMsg()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        msg.timebase = stamp_ns
        msg.lidar_id = 1
        msg.point_num = len(self.points)
        msg.rsvd = [0, 0, 0]
        step_ns = int(1.0e9 / self.lidar_rate / max(len(self.points), 1))
        msg.points = []
        for i, (x, y, z, line) in enumerate(self.points):
            p = CustomPoint()
            p.offset_time = i * step_ns
            p.x = float(x)
            p.y = float(y)
            p.z = float(z)
            p.reflectivity = 100
            p.tag = 0
            p.line = int(line)
            msg.points.append(p)
        self.lidar_pub.publish(msg)

    def publish_imu(self):
        now = self.get_clock().now().to_msg()
        msg = Imu()
        msg.header.stamp = now
        msg.header.frame_id = 'imu_link'
        msg.orientation.w = 1.0
        msg.linear_acceleration.z = 9.81
        # Zero angular velocity and x/y acceleration describe a stationary
        # sensor.  Covariances are left at zero, as with many Livox drivers.
        self.imu_pub.publish(msg)


def main():
    rclpy.init()
    node = FakeLivox()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
