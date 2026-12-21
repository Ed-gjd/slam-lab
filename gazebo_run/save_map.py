#!/usr/bin/env python3
"""抓一帧 /map 存成 pgm+yaml（绕开 map_saver_cli 的 QoS/时间坑）"""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid


class MapGrab(Node):
    def __init__(self, prefix, topic="/map"):
        super().__init__("map_grab")
        self.prefix = prefix
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, topic, self.cb, qos)
        self.done = False

    def cb(self, msg):
        if self.done:
            return
        self.done = True
        w, h = msg.info.width, msg.info.height
        data = msg.data
        with open(self.prefix + ".pgm", "wb") as f:
            f.write(f"P5\n{w} {h}\n255\n".encode())
            for y in range(h):
                row = bytearray()
                for x in range(w):
                    v = data[y * w + x]
                    row.append(205 if v < 0 else (0 if v > 65 else 254))
                f.write(bytes(row))
        with open(self.prefix + ".yaml", "w") as f:
            f.write(f"image: {self.prefix}.pgm\nresolution: {msg.info.resolution}\n"
                    f"origin: [{msg.info.origin.position.x}, {msg.info.origin.position.y}, 0]\n"
                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
        print(f"存图: {w}x{h} @ {msg.info.resolution}m/px -> {self.prefix}.pgm")
        sys.exit(0)


rclpy.init()
n = MapGrab(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "/map")
rclpy.spin(n)
