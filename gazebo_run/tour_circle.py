#!/usr/bin/env python3
"""站5 补测：绕六边形场地中心跑圈，把柱子背后的"未观测阴影"填掉，并逼出回环。

世界几何（从 wall.dae 解析，inch→m ×0.0254，SDF scale 0.25）：
  六边形内接圆(平边) 2.54 m，顶点 2.933 m，顶点朝 ±X
  九柱 3x3 @ (±1.1, ±1.1) r=0.15  ⇒ 外圈柱面半径 1.706 m
  自由环带 ≈ [1.71, 2.54] m  ⇒ 取航线半径 2.12 m（两侧各留 ~0.2 m）

坐标系：odom 原点 = robot 出生点 = 世界 (-2.0, -0.5)
        ⇒ 世界(0,0) 即 odom (2.0, 0.5)

用法: python3 tour_circle.py --laps 2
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

CX, CY = 2.0, 0.5      # 场地中心（odom 系）
R = 2.12               # 航线半径


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Tour(Node):
    def __init__(self):
        super().__init__('tour')
        self.x = self.y = self.yaw = None
        self.front = 99.0
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def on_scan(self, m):
        n = len(m.ranges)
        h = int(35 / 360.0 * n)
        vals = [r for k in range(-h, h + 1)
                for r in [m.ranges[k % n]]
                if m.range_min < r < m.range_max and math.isfinite(r)]
        self.front = min(vals) if vals else m.range_max

    def on_odom(self, m):
        p = m.pose.pose
        self.x, self.y = p.position.x, p.position.y
        q = p.orientation
        # 四元数 -> yaw
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))

    def target(self):
        """机器人当前方位角往前 28° 的航线点（纯追踪）"""
        th = math.atan2(self.y - CY, self.x - CX)
        th2 = th + math.radians(28)
        return CX + R * math.cos(th2), CY + R * math.sin(th2), th

    def step(self):
        cmd = Twist()
        if self.front < 0.40:                 # 安全兜底：太近就原地转
            cmd.linear.x = 0.0
            cmd.angular.z = 1.0
            self.pub.publish(cmd)
            return cmd
        tx, ty, th = self.target()
        err = wrap(math.atan2(ty - self.y, tx - self.x) - self.yaw)
        cmd.angular.z = max(-1.0, min(1.0, 1.6 * err))
        cmd.linear.x = 0.18 * max(0.0, math.cos(err))
        self.pub.publish(cmd)
        return cmd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--laps', type=float, default=2.0)
    args = ap.parse_args()

    rclpy.init()
    n = Tour()
    t = time.time()
    while time.time() - t < 6 and n.x is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f"起点 odom=({n.x:.2f},{n.y:.2f}) 半径={math.hypot(n.x-CX, n.y-CY):.2f}m "
          f"(场地中心 odom=({CX},{CY}))")

    t0 = time.time()
    start_th = None
    total = 0.0
    last_th = None
    last = 0
    while True:
        r = n.step()
        rclpy.spin_once(n, timeout_sec=0.05)
        el = time.time() - t0
        if n.x is None:
            continue
        th = math.atan2(n.y - CY, n.x - CX)
        if last_th is not None:
            total += abs(wrap(th - last_th))
        last_th = th
        laps = total / (2 * math.pi)
        if el - last >= 20:
            last = el
            print(f"[{el:6.1f}s] {laps:5.2f} 圈  pos=({n.x:+.2f},{n.y:+.2f}) "
                  f"r={math.hypot(n.x-CX,n.y-CY):.2f} front={n.front:.2f}", flush=True)
        if laps >= args.laps:
            print(f"\n跑满 {laps:.2f} 圈，用时 {el:.1f}s")
            break
        if el > 600:
            print("超时退出")
            break

    n.pub.publish(Twist())
    for _ in range(10):
        rclpy.spin_once(n, timeout_sec=0.05)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
