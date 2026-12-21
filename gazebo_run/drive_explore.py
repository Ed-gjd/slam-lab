#!/usr/bin/env python3
"""站5：让 TB3 自主探索 turtlebot3_world，喂 slam_toolbox 建图。

策略＝反应式避障漫游（不依赖已知场地几何）：
  前方 0.7m 内有东西 -> 原地左转
  前方 1.2m 内有东西 -> 边走边转
  否则               -> 直行
再叠加一个"周期性大转向"，用来逼出回环（SLAM 的 loop closure 需要重访）。

用法: python3 drive_explore.py --duration 180
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        self.front = 99.0
        self.left = 99.0
        self.right = 99.0
        self.pos = None
        self.path_len = 0.0
        self._last_xy = None

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def on_scan(self, m):
        n = len(m.ranges)
        # angle_min=0, angle_max≈2pi ⇒ 索引 i 的角度 = i*2pi/n
        # 前方(+x) = 索引 0 两侧；用 ±35° 扇区
        def sector(center_deg, half_deg):
            c = int(center_deg / 360.0 * n) % n
            h = int(half_deg / 360.0 * n)
            vals = []
            for k in range(-h, h + 1):
                r = m.ranges[(c + k) % n]
                if m.range_min < r < m.range_max and math.isfinite(r):
                    vals.append(r)
            return min(vals) if vals else m.range_max

        self.front = min(sector(0, 35), sector(359, 35))
        self.left = sector(90, 30)
        self.right = sector(270, 30)

    def on_odom(self, m):
        x = m.pose.pose.position.x
        y = m.pose.pose.position.y
        self.pos = (x, y)
        if self._last_xy is not None:
            self.path_len += math.hypot(x - self._last_xy[0], y - self._last_xy[1])
        self._last_xy = (x, y)

    def step(self, t):
        """通畅就直行，遇障才果断原地转。
        第一版栽在这：阈值 front<1.2 就 v=0.1/w=0.6 ⇒ 曲率半径 16cm 原地画圈。"""
        cmd = Twist()
        hold = getattr(self, 'turn_until', 0.0)

        if t < hold:
            cmd.linear.x = 0.0
            cmd.angular.z = 1.3          # 转够时间再走，避免贴墙抖
        elif self.front < 0.55:
            cmd.linear.x = 0.0
            cmd.angular.z = 1.3
            self.turn_until = t + 0.9    # 至少转 0.9s（约 67°）
        elif self.front < 0.95:
            cmd.linear.x = 0.10
            cmd.angular.z = 0.30         # 擦边微调
        else:
            cmd.linear.x = 0.25
            cmd.angular.z = 0.0          # ★ 通畅时零角速度，真直行

        self.pub.publish(cmd)
        return cmd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=180.0)
    args = ap.parse_args()

    rclpy.init()
    n = Explorer()
    # 等 /scan 和 /clock
    t_wait = time.time()
    while time.time() - t_wait < 5 and n.front > 90:
        rclpy.spin_once(n, timeout_sec=0.1)

    t0 = time.time()
    last = 0
    while time.time() - t0 < args.duration:
        cmd = n.step(time.time() - t0)
        rclpy.spin_once(n, timeout_sec=0.05)
        el = time.time() - t0
        if el - last >= 15:
            last = el
            p = f"({n.pos[0]:+.2f},{n.pos[1]:+.2f})" if n.pos else "(?)"
            print(f"[{el:6.1f}s] pos={p} 里程={n.path_len:6.2f}m  "
                  f"front={n.front:5.2f} L={n.left:5.2f} R={n.right:5.2f}  "
                  f"v={cmd.linear.x:.2f} w={cmd.angular.z:+.2f}", flush=True)

    n.pub.publish(Twist())  # 停车
    rclpy.spin_once(n, timeout_sec=0.2)
    print(f"\n完成: 行驶 {time.time()-t0:.1f}s, 里程 {n.path_len:.2f} m, 终点 {n.pos}")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
