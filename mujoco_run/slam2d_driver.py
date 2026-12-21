#!/usr/bin/env python3
"""MuJoCo 2D 激光数据生成器 → /scan + /tf（供 slam_toolbox）
纯运动学：mocap 画圆轨迹，mj_multiRay 出 360 线 2D 扫描
用法（需 source ROS）: python3 slam2d_driver.py
"""
import math
import time

import numpy as np
import mujoco
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

XML = "slam-lab/mujoco_run/room2d.xml"
RADIUS = 6.0            # 轨迹圆半径（房间 20x20，墙在 ±10）
NRAY = 360              # 2D 激光束数
DT = 0.1                # 帧间隔（wall 秒）
T_TOTAL = 90.0          # 轨迹总时长 → 一整圈
CUTOFF = 30.0           # 最远量程


def main():
    rclpy.init()
    node = Node("mujoco_lidar")
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                     reliability=ReliabilityPolicy.RELIABLE)
    pub_scan = node.create_publisher(LaserScan, "/scan", qos)
    tf_br = TransformBroadcaster(node)
    tf_static = StaticTransformBroadcaster(node)

    st = TransformStamped()
    st.header.frame_id = "base_footprint"
    st.child_frame_id = "base_scan"
    st.transform.translation.z = 0.15
    st.transform.rotation.w = 1.0
    tf_static.sendTransform(st)

    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot")
    site_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "lidar")

    geomid = np.full(NRAY, -1, dtype=np.int32)
    dist = np.zeros(NRAY)
    angles = np.linspace(-math.pi, math.pi, NRAY, endpoint=False)

    n = int(T_TOTAL / DT)
    t0 = time.time()
    for i in range(n):
        if not rclpy.ok():
            break
        th = 2 * math.pi * (i * DT) / T_TOTAL
        x, y = RADIUS * math.cos(th), RADIUS * math.sin(th)
        h = th + math.pi / 2  # 切线朝向
        d.mocap_pos[0] = [x, y, 0.0]
        d.mocap_quat[0] = [math.cos(h / 2), 0.0, 0.0, math.sin(h / 2)]  # wxyz
        mujoco.mj_kinematics(m, d)
        pnt = d.site_xpos[site_id].copy()

        world_ang = angles + h
        vec = np.stack([np.cos(world_ang), np.sin(world_ang),
                        np.zeros(NRAY)], axis=1)
        mujoco.mj_multiRay(m, d, pnt, vec.ravel(), None, True, bid,
                           geomid, dist, None, NRAY, CUTOFF)
        rng = np.clip(np.where(np.isfinite(dist), dist, CUTOFF),
                      0.05, CUTOFF).astype(np.float32)

        stamp = node.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "base_scan"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = 2 * math.pi / NRAY
        scan.range_min = 0.05
        scan.range_max = CUTOFF
        scan.ranges = rng.tolist()
        pub_scan.publish(scan)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.transform.translation.x = x - RADIUS
        tf.transform.translation.y = y
        tf.transform.rotation.z = math.sin(h / 2)
        tf.transform.rotation.w = math.cos(h / 2)
        tf_br.sendTransform(tf)

        time.sleep(DT)
        if (i + 1) % 100 == 0:
            print(f"[{i+1}/{n}] th={math.degrees(th):.0f}°")
    print(f"轨迹完成，用时 {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
