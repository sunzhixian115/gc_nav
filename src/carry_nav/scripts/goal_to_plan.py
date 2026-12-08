#!/usr/bin/python3
"""只做规划不走：把 RViz 的 2D Goal Pose (/goal_pose) 交给 planner_server 的 A*，打印结果。

路径由 planner_server 自己发布在 /plan，RViz 里直接看。
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GoalToPlan(Node):
    def __init__(self):
        super().__init__('goal_to_plan')
        self.client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.get_logger().info('等待 RViz 2D Goal Pose ...')

    def on_goal(self, goal: PoseStamped):
        if not self.client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('compute_path_to_pose 不可用，planner_server 起来了吗？')
            return
        p = goal.pose.position
        self.get_logger().info(
            f'目标 ({p.x:.3f}, {p.y:.3f}, {math.degrees(yaw_of(goal.pose.orientation)):.1f}°)，规划中')
        req = ComputePathToPose.Goal()
        req.goal = goal
        req.use_start = False          # 起点取 TF map->base_link
        self.client.send_goal_async(req).add_done_callback(self.on_accepted)

    def on_accepted(self, fut):
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error('规划请求被拒绝')
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        res = fut.result().result
        poses = res.path.poses
        if not poses:
            self.get_logger().error('规划失败：没有路径（目标或起点在障碍/膨胀区内？）')
            return
        length = sum(
            math.hypot(b.pose.position.x - a.pose.position.x, b.pose.position.y - a.pose.position.y)
            for a, b in zip(poses, poses[1:]))
        t = res.planning_time.sec + res.planning_time.nanosec * 1e-9
        self.get_logger().info(f'规划成功：{len(poses)} 个点，长度 {length:.3f} m，耗时 {t * 1000:.1f} ms')


def main():
    rclpy.init()
    node = GoalToPlan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
