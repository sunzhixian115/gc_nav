#!/usr/bin/python3
"""点位执行：按 point_idx 1~8 依次导航，到点后与电控握手。

流程（每个点 k）：
  NAV     发 NavigateToPose(points[k])，/nav_cmd = (k, arrive=0)
  ARRIVE  导航成功 -> /nav_cmd = (k, arrive=1)，速度由串口节点强制为 0
  WAIT    等 /mcu_status：point_idx == k 且 state==1(成功) 或 3(失败->跳过)
  -> k+1
导航失败（重试后仍失败）：直接跳过该点，不发 arrive。
电控断线（link_ok=false）：取消导航、停下，恢复后继续当前点。
"""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from carry_interfaces.msg import McuStatus, NavCmd
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

WAIT_START, NAV, ARRIVED, FINISHED, PAUSED = 'WAIT_START', 'NAV', 'ARRIVED', 'FINISHED', 'PAUSED'


class PointRunner(Node):
    def __init__(self):
        super().__init__('point_runner')
        p = lambda n, v: self.declare_parameter(n, v).value
        self.names = p('names', [''])
        self.xs = p('xs', [0.0])
        self.ys = p('ys', [0.0])
        self.yaws = p('yaws', [0.0])
        self.end_at_start_zone = p('end_at_start_zone', True)
        self.zx = p('start_zones_x', [0.0])
        self.zy = p('start_zones_y', [0.0])
        self.zone_r = p('start_zone_radius', 0.3)
        self.end_inset = p('end_zone_inset', 0.05)
        self.nav_retry = p('nav_retry', 1)
        self.nav_timeout = p('nav_timeout', 30.0)
        self.done_timeout = p('mcu_done_timeout', 60.0)
        self.wait_start = p('wait_start', True)
        n = len(self.names)
        if not (n == len(self.xs) == len(self.ys) == len(self.yaws)) or n == 0:
            raise ValueError('names / xs / ys / yaws 长度必须一致且非空')
        self.n = n

        self.nav_cmd_pub = self.create_publisher(NavCmd, '/nav_cmd', 10)
        self.create_subscription(McuStatus, '/mcu_status', self.on_mcu, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)

        self.mcu = None
        self.state = WAIT_START
        self.k = 1
        self.tries = 0
        self.goal_handle = None
        self.goal_future = None
        self.result_future = None
        self.t_state = time.time()
        self.t_run = None
        self.paused_from = None
        self.start_zone = None
        self.t_point = time.time()
        self.log = []

        self.create_timer(0.02, self.tick)
        self.create_timer(0.1, self.publish_cmd)
        self.get_logger().info(f'点位共 {n} 个：{" -> ".join(self.names)}')

    # ---------- 工具 ----------
    def publish_cmd(self):
        m = NavCmd()
        m.point_idx = self.k if self.state != WAIT_START else 0
        m.arrive = 1 if self.state == ARRIVED else 0
        if self.state == FINISHED:
            m.point_idx, m.arrive = self.n, 1
        self.nav_cmd_pub.publish(m)

    def on_mcu(self, msg):
        self.mcu = msg

    def robot_xy(self):
        try:
            t = self.tf_buf.lookup_transform('map', 'base_link', Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def goal_of(self, k):
        x, y, yaw = self.xs[k - 1], self.ys[k - 1], self.yaws[k - 1]
        if k == self.n and self.end_at_start_zone and self.start_zone is not None:
            zx, zy = self.zx[self.start_zone], self.zy[self.start_zone]
            # 启停区在场地角上：往场地中心方向各挪 end_inset
            x = zx - self.end_inset if zx > 1.2 else zx + self.end_inset
            y = zy - self.end_inset if zy > 1.2 else zy + self.end_inset
        g = PoseStamped()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.pose.position.x = float(x)
        g.pose.position.y = float(y)
        g.pose.orientation.z = math.sin(math.radians(yaw) / 2)
        g.pose.orientation.w = math.cos(math.radians(yaw) / 2)
        return g

    def set_state(self, s):
        self.state = s
        self.t_state = time.time()

    def elapsed(self):
        return time.time() - self.t_state

    def record(self, result):
        self.log.append((self.k, self.names[self.k - 1], result, time.time() - self.t_point))
        self.get_logger().info(
            f'[{self.k}/{self.n}] {self.names[self.k - 1]}：{result}（本点 {time.time() - self.t_point:.1f}s）')

    # ---------- 导航 ----------
    def send_goal(self):
        if not self.client.server_is_ready():
            return False
        g = NavigateToPose.Goal()
        g.pose = self.goal_of(self.k)
        p = g.pose.pose.position
        self.get_logger().info(
            f'[{self.k}/{self.n}] 去 {self.names[self.k - 1]} ({p.x:.2f}, {p.y:.2f})，第 {self.tries + 1} 次')
        self.goal_future = self.client.send_goal_async(g)
        self.result_future = None
        self.goal_handle = None
        self.set_state(NAV)
        return True

    def cancel_goal(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.goal_future = None
        self.result_future = None

    def start_point(self, k):
        self.k = k
        self.tries = 0
        self.t_point = time.time()
        if k > self.n:
            self.finish()
            return
        if not self.send_goal():
            self.set_state(NAV)  # 等 action server，tick 里重试

    def next_point(self):
        self.start_point(self.k + 1)

    def finish(self):
        self.set_state(FINISHED)
        total = time.time() - self.t_run if self.t_run else 0.0
        self.get_logger().info(f'===== 全部结束，用时 {total:.1f}s =====')
        for k, name, res, dt in self.log:
            self.get_logger().info(f'  {k}. {name:6s} {res}  {dt:.1f}s')

    # ---------- 主循环 ----------
    def tick(self):
        link_ok = self.mcu is not None and self.mcu.link_ok

        if self.state == WAIT_START:
            if not self.wait_start:
                self.begin()
            elif link_ok and self.mcu.state != 0:
                self.begin()
            return

        if self.state == FINISHED:
            return

        # 电控断线：停下等待
        if not link_ok and self.state != PAUSED:
            self.get_logger().error('电控断线，暂停')
            self.cancel_goal()
            self.paused_from = self.state
            self.set_state(PAUSED)
            return
        if self.state == PAUSED:
            if link_ok:
                self.get_logger().info('电控恢复，继续当前点')
                if self.paused_from == ARRIVED:
                    self.set_state(ARRIVED)
                else:
                    self.tries = 0
                    self.send_goal()
            return

        if self.state == NAV:
            self.tick_nav()
        elif self.state == ARRIVED:
            self.tick_arrived()

    def begin(self):
        xy = self.robot_xy()
        self.start_zone = None
        if xy is not None:
            d = [math.hypot(xy[0] - x, xy[1] - y) for x, y in zip(self.zx, self.zy)]
            i = min(range(len(d)), key=d.__getitem__)
            if d[i] <= self.zone_r:
                self.start_zone = i
        if self.start_zone is None:
            self.get_logger().warn(f'出发位置 {xy} 不在任何启停区内，终点用点位表第 {self.n} 个点')
        else:
            self.get_logger().info(f'出发于启停区 {self.start_zone + 1}，终点回到这里')
        self.t_run = time.time()
        self.get_logger().info('===== 开始 =====')
        self.start_point(1)

    def tick_nav(self):
        if self.goal_future is None:
            self.send_goal()
            return
        if self.goal_handle is None:
            if not self.goal_future.done():
                return
            gh = self.goal_future.result()
            if not gh.accepted:
                self.nav_failed('目标被拒绝')
                return
            self.goal_handle = gh
            self.result_future = gh.get_result_async()
            return
        if self.elapsed() > self.nav_timeout:
            self.cancel_goal()
            self.nav_failed(f'超时 {self.nav_timeout:.0f}s')
            return
        if not self.result_future.done():
            return
        status = self.result_future.result().status
        self.goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'[{self.k}/{self.n}] 到点，通知电控')
            self.set_state(ARRIVED)
        else:
            self.nav_failed(f'status={status}')

    def nav_failed(self, why):
        self.tries += 1
        self.goal_future = None
        if self.tries <= self.nav_retry:
            self.get_logger().warn(f'[{self.k}/{self.n}] 导航失败（{why}），重试')
            self.send_goal()
        else:
            self.get_logger().error(f'[{self.k}/{self.n}] 导航失败（{why}），跳过此点')
            self.record('导航失败-跳过')
            self.next_point()

    def tick_arrived(self):
        m = self.mcu
        if m.point_idx == self.k and m.state in (McuStatus.IDLE, McuStatus.FAILED):
            self.record('完成' if m.state == McuStatus.IDLE else '电控失败-跳过')
            self.next_point()
            return
        if self.elapsed() > self.done_timeout:
            self.get_logger().error(f'[{self.k}/{self.n}] 电控 {self.done_timeout:.0f}s 未完成，跳过')
            self.record('电控超时-跳过')
            self.next_point()


def main():
    rclpy.init()
    node = PointRunner()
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
