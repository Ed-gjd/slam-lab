#!/usr/bin/env python3
"""TartanAir depth .npy → KISS-ICP 里程计 → TUM 格式轨迹。
用法: python3 ta_kissicp.py --seq <P001目录> --out traj.txt
深度图: .npy float32, 单位米; 分辨率 640x480; 内参: fx=fy=320, c=(320,240) (TartanAir 90° hfov)
"""
import argparse
import glob
import os
import time

import numpy as np
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP

FX = FY = 320.0
CX, CY = 320.0, 240.0
STRIDE = 2           # 480x640→240x320 抽稀
FPS = 30.0           # 与 GT 转换保持同一时间基准


def depth_to_cloud(path):
    d = np.load(path).astype(np.float32)[::STRIDE, ::STRIDE]  # 米
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    u = (u * STRIDE).astype(np.float32)
    v = (v * STRIDE).astype(np.float32)
    valid = d > 0
    z = d[valid]
    x = (u[valid] - CX) * z / FX
    y = (v[valid] - CY) * z / FY
    return np.column_stack([x, y, z]).astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seq", required=True, help="如 .../Easy/P001 (含 depth_left/)")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    frames = sorted(glob.glob(os.path.join(args.seq, "depth_left", "*.npy")))
    print(f"{len(frames)} 帧深度图")

    # 深度相机点云没有 pipeline 给的默认值，构造前手动定标
    cfg = KISSConfig()
    cfg.data.max_range = 50.0        # 焊装车间尺度 ~30m
    cfg.mapping.voxel_size = 0.5
    odometry = KissICP(cfg)
    t0 = time.time()
    with open(args.out, "w") as out:
        out.write("# timestamp tx ty tz qx qy qz qw\n")
        for i, f in enumerate(frames):
            cloud = depth_to_cloud(f)
            # 帧内时间戳 0→1（全零会让 deskew 做 0/0=NaN，SO3::exp 直接 abort）
            ts = np.linspace(0.0, 1.0, len(cloud), dtype=np.float32)
            odometry.register_frame(cloud, ts)
            T = odometry.last_pose  # 4x4
            R, t = T[:3, :3], T[:3, 3]
            qw = np.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
            qx = (R[2, 1] - R[1, 2]) / (4 * qw)
            qy = (R[0, 2] - R[2, 0]) / (4 * qw)
            qz = (R[1, 0] - R[0, 1]) / (4 * qw)
            out.write(f"{i/FPS:.6f} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} "
                      f"{qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n")
            if (i + 1) % 100 == 0:
                el = time.time() - t0
                print(f"[{i+1}/{len(frames)}] {el:.1f}s ({(i+1)/el:.1f} fps)")
    print(f"完成: {args.out}，耗时 {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
