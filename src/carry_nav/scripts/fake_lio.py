#!/usr/bin/python3
"""没有雷达时代替 FAST-LIO。

订阅 /cmd_vel，按麦轮全向模型积分出车体中心的真实位姿（odom 系），
再按安装外参换算成 IMU 位姿，以 FAST-LIO 的格式发布：
  /Odometry          frame_id=camera_init, child_frame_id=body
  TF camera_init -> body
另外发布 /fake_lio/ground_truth（odom 系车体真值），用来和 lio_odom_bridge 的 /odom 对比。
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def rpy_to_rot(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def make_tf(rot, trans):
    t = np.eye(4)
    t[:3, :3] = rot
    t[:3, 3] = trans
    return t


def rot_to_quat(r):
    # 返回 (x, y, z, w)
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


class FakeLio(Node):
    SIM_DT = 0.005  # 内部积分步长

    def __init__(self):
        super().__init__('fake_lio')
        self.rate = self.declare_parameter('rate', 10.0).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.3).value
        self.vel_tau = self.declare_parameter('vel_tau', 0.05).value
        self.pos_noise = self.declare_parameter('pos_noise', 0.0).value
        self.yaw_noise = self.declare_parameter('yaw_noise', 0.0).value
        xyz = self.declare_parameter('base_to_imu_xyz', [0.0, 0.0, 0.0]).value
        rpy = self.declare_parameter('base_to_imu_rpy', [0.0, 0.0, 0.0]).value

        self.T_base_imu = make_tf(rpy_to_rot(*rpy), xyz)
        self.T_imu_base = np.linalg.inv(self.T_base_imu)

        self.x = self.y = self.yaw = 0.0          # 真值，odom 系
        self.vx = self.vy = self.wz = 0.0          # 实际速度，车体系
        self.cmd = (0.0, 0.0, 0.0)
        self.last_cmd_time = None
        self.rng = np.random.default_rng()

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.odom_pub = self.create_publisher(Odometry, '/Odometry', 10)
        self.gt_pub = self.create_publisher(Odometry, '/fake_lio/ground_truth', 10)
        self.tf_pub = TransformBroadcaster(self)

        self.create_timer(self.SIM_DT, self.step)
        self.create_timer(1.0 / self.rate, self.publish)
        self.get_logger().info(
            f'fake_lio 启动：{self.rate:.0f} Hz，噪声 pos={self.pos_noise} yaw={self.yaw_noise}')

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.last_cmd_time = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        target = self.cmd
        if self.last_cmd_time is None or \
                (now - self.last_cmd_time).nanoseconds * 1e-9 > self.cmd_timeout:
            target = (0.0, 0.0, 0.0)
        k = min(1.0, self.SIM_DT / max(self.vel_tau, 1e-6))
        self.vx += k * (target[0] - self.vx)
        self.vy += k * (target[1] - self.vy)
        self.wz += k * (target[2] - self.wz)

        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (c * self.vx - s * self.vy) * self.SIM_DT
        self.y += (s * self.vx + c * self.vy) * self.SIM_DT
        self.yaw = math.atan2(math.sin(self.yaw + self.wz * self.SIM_DT),
                              math.cos(self.yaw + self.wz * self.SIM_DT))

    def publish(self):
        stamp = self.get_clock().now().to_msg()

        # 带噪声的车体位姿 -> IMU 位姿（camera_init 系）
        nx = self.x + self.rng.normal(0.0, self.pos_noise) if self.pos_noise > 0 else self.x
        ny = self.y + self.rng.normal(0.0, self.pos_noise) if self.pos_noise > 0 else self.y
        nyaw = self.yaw + self.rng.normal(0.0, self.yaw_noise) if self.yaw_noise > 0 else self.yaw
        T_odom_base = make_tf(rpy_to_rot(0.0, 0.0, nyaw), [nx, ny, 0.0])
        T_ci_body = self.T_imu_base @ T_odom_base @ self.T_base_imu

        qx, qy, qz, qw = rot_to_quat(T_ci_body[:3, :3])
        px, py, pz = T_ci_body[:3, 3]

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'camera_init'
        odom.child_frame_id = 'body'
        odom.pose.pose.position.x = float(px)
        odom.pose.pose.position.y = float(py)
        odom.pose.pose.position.z = float(pz)
        odom.pose.pose.orientation.x = float(qx)
        odom.pose.pose.orientation.y = float(qy)
        odom.pose.pose.orientation.z = float(qz)
        odom.pose.pose.orientation.w = float(qw)
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = 'body'
        tf.transform.translation.x = float(px)
        tf.transform.translation.y = float(py)
        tf.transform.translation.z = float(pz)
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf_pub.sendTransform(tf)

        gt = Odometry()
        gt.header.stamp = stamp
        gt.header.frame_id = 'odom'
        gt.child_frame_id = 'base_link'
        gt.pose.pose.position.x = self.x
        gt.pose.pose.position.y = self.y
        gt.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        gt.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        gt.twist.twist.linear.x = self.vx
        gt.twist.twist.linear.y = self.vy
        gt.twist.twist.angular.z = self.wz
        self.gt_pub.publish(gt)


def main():
    rclpy.init()
    node = FakeLio()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # Humble 下 Ctrl-C 时 context 先被关闭，spin 会抛 RCLError；正常运行中的异常照常抛出
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
