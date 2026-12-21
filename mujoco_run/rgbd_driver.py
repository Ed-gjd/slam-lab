#!/usr/bin/env python3
"""MuJoCo RGB-D 数据生成器 → rtabmap
640x480 RGB+Depth@10Hz + camera_info + odom TF；航点控制同 IMU 站
用法（需 source ROS，GL 走 EGL 失败自动回退 WSLg）: python3 rgbd_driver.py
"""
import math
import os
import time

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
try:
    import mujoco
    from mujoco import Renderer
except Exception as e:  # EGL 不通则回退 WSLg 窗口系统
    print(f"EGL 失败({e})，回退 GLFW/WSLg")
    os.environ["MUJOCO_GL"] = "glfw"
    import mujoco
    from mujoco import Renderer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

XML = "slam-lab/mujoco_run/room2d_rgbd.xml"
W, H = 640, 480
FOVY = 60.0
DT = 0.1
T_TOTAL = 60.0

FY = (H / 2) / math.tan(math.radians(FOVY / 2))
FX = FY  # 方形像素


def main():
    rclpy.init()
    node = Node("mujoco_rgbd")
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                     reliability=ReliabilityPolicy.RELIABLE)
    pub_rgb = node.create_publisher(Image, "/rgb/image", qos)
    pub_dep = node.create_publisher(Image, "/depth/image", qos)
    pub_info = node.create_publisher(CameraInfo, "/rgb/camera_info", qos)
    tf_br = TransformBroadcaster(node)
    tf_static = StaticTransformBroadcaster(node)
    st = TransformStamped()
    st.header.frame_id = "base_link"
    st.child_frame_id = "camera_link"
    st.transform.translation.x = 0.2
    st.transform.translation.z = 0.1
    st.transform.rotation.x = -0.5
    st.transform.rotation.y = 0.5
    st.transform.rotation.z = 0.5
    st.transform.rotation.w = 0.5
    tf_static.sendTransform(st)

    m = mujoco.MjModel.from_xml_path(XML)
    d = mujoco.MjData(m)
    cam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "cam")
    renderer = Renderer(m, H, W)

    wp = [(4, 2), (-4, 2), (-4, -2), (4, -2), (4, 2)]
    wpi = 1

    info = CameraInfo()
    info.width, info.height = W, H
    info.distortion_model = "plumb_bob"
    info.k = [FX, 0.0, W / 2, 0.0, FY, H / 2, 0.0, 0.0, 1.0]

    n = int(T_TOTAL / DT)
    n_pub = 0
    t0 = time.time()
    for i in range(n):
        if not rclpy.ok():
            break
        x, y, yaw = d.qpos[0], d.qpos[1], d.qpos[2]
        dx, dy = wp[wpi][0] - x, wp[wpi][1] - y
        dist = math.hypot(dx, dy)
        if dist < 0.3:
            wpi = (wpi + 1) % len(wp)
        d.ctrl[0] = 1.0 * dx / max(dist, 1e-6)
        d.ctrl[1] = 1.0 * dy / max(dist, 1e-6)
        d.ctrl[2] = max(-1.5, min(1.5, 2.0 * math.remainder(
            math.atan2(dy, dx) - yaw, 2 * math.pi)))
        mujoco.mj_step(m, d)

        if i % 10 != 0:  # 10Hz 发布
            time.sleep(DT)
            continue

        mujoco.mj_forward(m, d)
        renderer.update_scene(d, camera=cam_id)
        rgb = renderer.render()                      # HxWx3 uint8
        renderer.enable_depth_rendering = True
        depth = renderer.render()                    # HxW float32 米
        renderer.enable_depth_rendering = False

        stamp = node.get_clock().now().to_msg()
        msg_rgb = Image()
        msg_rgb.header.stamp = stamp
        msg_rgb.header.frame_id = "camera_link"
        msg_rgb.height, msg_rgb.width = H, W
        msg_rgb.encoding = "rgb8"
        msg_rgb.step = W * 3
        msg_rgb.data = rgb.tobytes()
        pub_rgb.publish(msg_rgb)

        msg_d = Image()
        msg_d.header.stamp = stamp
        msg_d.header.frame_id = "camera_link"
        msg_d.height, msg_d.width = H, W
        msg_d.encoding = "32FC1"
        msg_d.step = W * 4
        msg_d.data = np.clip(depth, 0.05, 30.0).astype(np.float32).tobytes()
        pub_dep.publish(msg_d)

        info.header.stamp = stamp
        info.header.frame_id = "camera_link"
        pub_info.publish(info)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x = x - 6.0
        tf.transform.translation.y = y
        tf.transform.rotation.z = math.sin(yaw / 2)
        tf.transform.rotation.w = math.cos(yaw / 2)
        tf_br.sendTransform(tf)

        n_pub += 1
        if n_pub % 50 == 0:
            print(f"[{n_pub}] pose=({x:.1f},{y:.1f}) yaw={math.degrees(yaw):.0f}°")
        time.sleep(DT)
    print(f"完成 {n_pub} 帧，用时 {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
