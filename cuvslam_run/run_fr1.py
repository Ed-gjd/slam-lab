#!/usr/bin/env python3
"""cuVSLAM RGB-D 模式跑 TUM fr1 序列，输出 TUM 格式轨迹（供 evo 评测）。
改造自官方 examples/tum/track_tum.py：去掉 rerun 可视化，加轨迹落盘。
用法: python3 run_fr1.py --dataset <rgbd_dataset_freiburg1_desk> --rig <rig.yaml> --out traj.txt
"""
import argparse
import os
import sys
import time

sys.path.insert(0, "slam-lab/cuVSLAM/examples/tum")
import yaml
import numpy as np
import cuvslam
from dataset_utils import load_frame, get_matched_rgbd_pairs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--rig", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    with open(args.rig) as f:
        cfg = yaml.safe_load(f)

    pairs = get_matched_rgbd_pairs(args.dataset, max_time_diff=0.02, max_gap=0.5)
    print(f"匹配到 {len(pairs)} 对 RGB-D")

    camera = cuvslam.Camera()
    camera.size = (cfg["rgb_camera"]["image_width"], cfg["rgb_camera"]["image_height"])
    camera.principal = cfg["rgb_camera"]["principal_point"]
    camera.focal = cfg["rgb_camera"]["focal_length"]

    # wheel v17.0.0 的 API：嵌套类挂在 Tracker 上（官方例子照仓库 HEAD 写，与 wheel 脱节）
    rgbd = cuvslam.Tracker.OdometryRGBDSettings()
    rgbd.depth_scale_factor = cfg["depth_camera"]["scale"]
    rgbd.depth_camera_id = 0
    rgbd.enable_depth_stereo_tracking = False

    odom_cfg = cuvslam.Tracker.OdometryConfig(
        odometry_mode=cuvslam.Tracker.OdometryMode.RGBD,
        async_sba=True,
        rgbd_settings=rgbd,
    )
    tracker = cuvslam.Tracker(cuvslam.Rig([camera]), odom_config=odom_cfg)

    t0 = time.time()
    n_ok = 0
    with open(args.out, "w") as out:
        out.write("# timestamp tx ty tz qx qy qz qw\n")
        for i, (rgb_time, rgb_path, depth_path) in enumerate(pairs):
            try:
                color = load_frame(rgb_path)
                depth = load_frame(depth_path)
            except Exception as e:
                print(f"[{i}] 读图失败: {e}")
                continue
            est, _ = tracker.track(int(rgb_time * 1e9), images=[color], depths=[depth])
            pose = est.world_from_rig.pose if est.world_from_rig is not None else None
            if pose is None:
                print(f"[{i}] 跟丢")
                continue
            r = pose.rotation  # (x, y, z, w)
            t = pose.translation
            out.write(f"{rgb_time:.6f} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} "
                      f"{r[0]:.6f} {r[1]:.6f} {r[2]:.6f} {r[3]:.6f}\n")
            n_ok += 1
            if n_ok % 100 == 0:
                el = time.time() - t0
                print(f"[{n_ok}/{len(pairs)}] {el:.1f}s ({n_ok/el:.1f} fps)")
    print(f"完成: {n_ok} 帧写入 {args.out}，耗时 {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
