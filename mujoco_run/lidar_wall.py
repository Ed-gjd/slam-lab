#!/usr/bin/env python3
"""第 9 站 A：MuJoCo CPU 光线投射吞吐墙实测
2D(360线) vs 3D(64x1024=65536线) 每帧耗时，100 帧平均
"""
import math
import os

import time

import numpy as np
import mujoco

XML = "slam-lab/mujoco_run/room2d.xml"
m = mujoco.MjModel.from_xml_path(XML)
d = mujoco.MjData(m)
bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "robot")
site_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "lidar")
mujoco.mj_kinematics(m, d)
pnt = d.site_xpos[site_id].copy()


print(f'MuJoCo 纯 CPU 光线投射（本机 {os.cpu_count()} 线程）')
def bench(nbeam_rows, nbeam_cols, frames=100, label=""):
    """rows x cols 射线锥：rows 份垂直角，cols 份方位角"""
    n = nbeam_rows * nbeam_cols
    geomid = np.full(n, -1, dtype=np.int32)
    dist = np.zeros(n)
    elev = np.linspace(-math.pi / 6, math.pi / 6, max(nbeam_rows, 1))
    azi = np.linspace(-math.pi, math.pi, nbeam_cols, endpoint=False)
    dirs = []
    for e in elev:
        dirs.append(np.stack([np.cos(azi) * math.cos(e),
                              np.sin(azi) * math.cos(e),
                              np.full(nbeam_cols, math.sin(e))], axis=1))
    vec = np.concatenate(dirs, axis=0).ravel() if nbeam_rows > 1 else \
        np.stack([np.cos(azi), np.sin(azi), np.zeros(nbeam_cols)], axis=1).ravel()
    # 预热
    mujoco.mj_multiRay(m, d, pnt, vec, None, True, bid, geomid, dist, None, n, 60.0)
    t0 = time.perf_counter()
    for _ in range(frames):
        mujoco.mj_multiRay(m, d, pnt, vec, None, True, bid, geomid, dist, None, n, 60.0)
    el = (time.perf_counter() - t0) / frames
    print(f"{label:>14} | {n:>6} 线/帧 | {el*1000:8.2f} ms/帧 | {n/el/1e6:6.2f} M线/s | 10Hz 预算{'✅' if el < 0.1 else '❌超支'}")



bench(1, 360, 200, "2D 单线")
bench(16, 512, 50, "3D 小雷达")
bench(64, 1024, 30, "3D 64线满配")
bench(128, 1024, 20, "3D 128线")
