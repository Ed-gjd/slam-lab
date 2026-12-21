#!/usr/bin/env python3
"""第8站 B 方案：MuJoCo RGB-D 渲染 + 深度反投影 → 世界系点云融合
无 ROS 依赖。沿圆周取 8 个视角，各渲染 RGB+Depth，反投影到世界系拼一张全屋点云。
输出: rgb 视角图 / 全屋点云 PCD / 俯视投影 PNG
"""
import math
import os

os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
import mujoco
from mujoco import Renderer

XML = "slam-lab/mujoco_run/room2d_rgbd.xml"
W, H = 640, 480
FOVY = 60.0
FX = FY = (H / 2) / math.tan(math.radians(FOVY / 2))
CX, CY = W / 2, H / 2
OUT = "slam-lab/logs"

m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
cam_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "cam")
renderer = Renderer(m, H, W)

all_pts = []
for view in range(8):
    th = 2 * math.pi * view / 8
    x, y = 6.0 * math.cos(th), 6.0 * math.sin(th)
    yaw = th  # MuJoCo 相机沿体轴 -x 看(OpenGL 系)，yaw=th 时 -x 指向圆心
    d.mocap_pos[:] = 0              # (本模型无 mocap，防呆)
    d.qpos[0], d.qpos[1], d.qpos[2] = x, y, yaw
    mujoco.mj_forward(m, d)
    renderer.update_scene(d, camera=cam_id)
    rgb = renderer.render()
    renderer.enable_depth_rendering = True
    depth = renderer.render()
    renderer.enable_depth_rendering = False
    depth = np.asarray(depth).reshape(H, W, -1)[..., 0]  # 3通道取第0通道

    if view == 0:
        try:
            from PIL import Image as PImage
            PImage.fromarray(rgb).save(f"{OUT}/mujoco_rgb_view0.png")
        except Exception as e:
            print("rgb 存图跳过:", e)

    # 反投影: OpenGL 相机系(u右,v下,看-z): x=(u-CX)z/F, y=-(v-CY)z/F, z前向=-z
    v, u = np.mgrid[0:H, 0:W]
    z = depth.astype(np.float32).ravel()
    u = u.ravel()
    v = v.ravel()
    valid = (z > 0.05) & (z < 25.0) & (np.isfinite(z))
    zc = z[valid]
    xc = (u[valid] - CX) * zc / FX
    yc = -(v[valid] - CY) * zc / FY
    zcf = -zc
    n_valid = int(valid.sum())
    pts_cam = np.stack([xc, yc, zcf], axis=1)  # Nx3

    # 相机->体: 相机轴在体系下 x_cam=(0,1,0) y_cam=(0,0,1) z_cam=(1,0,0)
    R_cb = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=np.float64)
    pts_body = pts_cam @ R_cb.T
    # 体->世界
    c, s = math.cos(yaw), math.sin(yaw)
    R_wb = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    pts = pts_body @ R_wb.T + np.array([x, y, 0.15])
    # 世界先验裁剪: 房间 ±10.2m、高度 0~1.2m —— 滤掉远平面/掠射幽灵射线
    keep = (np.abs(pts[:, 0]) < 10.2) & (np.abs(pts[:, 1]) < 10.2) & \
           (pts[:, 2] > -0.1) & (pts[:, 2] < 1.3)
    pts = pts[keep]
    all_pts.append(pts[::7])  # 抽稀
    print(f"view{view}: 有效像素 {n_valid}")

cloud = np.concatenate(all_pts, axis=0)
print(f"融合点云: {cloud.shape[0]} 点")

# PCD (ASCII)
pcd_path = f"{OUT}/mujoco_room_cloud.pcd"
with open(pcd_path, "w") as f:
    f.write(f"# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
            f"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {cloud.shape[0]}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
            f"POINTS {cloud.shape[0]}\nDATA ascii\n")
    for p in cloud:
        f.write(f"{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}\n")
print("PCD ->", pcd_path)

# 俯视投影
try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.figure(figsize=(8, 8))
    plt.scatter(cloud[:, 0], cloud[:, 1], s=0.2, c=-cloud[:, 2], cmap="viridis")
    plt.xlabel("x (m)"); plt.ylabel("y (m)"); plt.axis("equal")
    plt.title("MuJoCo RGB-D fused cloud (top view, 8 views)")
    plt.colorbar(label="height")
    plt.savefig(f"{OUT}/mujoco_room_cloud_topview.png", dpi=110, bbox_inches="tight")
    print("俯视图 ->", f"{OUT}/mujoco_room_cloud_topview.png")
except Exception as e:
    print("俯视图跳过:", e)
