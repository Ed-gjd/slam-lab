#!/usr/bin/env python3
"""站4 重赛：cuVSLAM 开启 SLAM(回环) 跑 TUM fr1_desk

对照 run_fr1.py —— 那个是 slam_config=None（Tracker 构造时压根没传），即纯里程计，
上一次 ATE RMSE 5.41cm。本脚本唯一变量 = 多传一个 slam_config。

产物四份（前缀由 --out 给）:
  <out>_odom.txt     逐帧里程计位姿      —— 复现基线 5.41cm
  <out>_slam_live.txt 逐帧 SLAM 位姿      —— 带回环跳变的"实时"输出（看跳变）
  <out>_slam.txt     get_all_slam_poses() —— 回环后重算的平滑轨迹【评测主产物】
  <out>_events.log   回环事件 + 位姿图统计 + SLAM metrics

用法: python3 run_fr1_slam.py --dataset <fr1_desk> --rig freiburg1_rig.yaml --out /path/prefix
"""
import argparse
import sys
import time

sys.path.insert(0, "slam-lab/cuVSLAM/examples/tum")
import yaml
import cuvslam
from dataset_utils import load_frame, get_matched_rgbd_pairs


def write_pose(f, ts, pose):
    r = pose.rotation  # (x, y, z, w)
    t = pose.translation
    f.write(f"{ts:.6f} {t[0]:.6f} {t[1]:.6f} {t[2]:.6f} "
            f"{r[0]:.6f} {r[1]:.6f} {r[2]:.6f} {r[3]:.6f}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--rig", required=True)
    ap.add_argument("--out", required=True, help="输出前缀（不含扩展名）")
    args = ap.parse_args()

    with open(args.rig) as f:
        cfg = yaml.safe_load(f)

    # 与 run_fr1.py 完全相同的配对参数 → 同一批帧，保证同条件
    pairs = get_matched_rgbd_pairs(args.dataset, max_time_diff=0.02, max_gap=0.5)
    print(f"匹配到 {len(pairs)} 对 RGB-D")

    camera = cuvslam.Camera()
    camera.size = (cfg["rgb_camera"]["image_width"], cfg["rgb_camera"]["image_height"])
    camera.principal = cfg["rgb_camera"]["principal_point"]
    camera.focal = cfg["rgb_camera"]["focal_length"]

    rgbd = cuvslam.Tracker.OdometryRGBDSettings()
    rgbd.depth_scale_factor = cfg["depth_camera"]["scale"]
    rgbd.depth_camera_id = 0
    rgbd.enable_depth_stereo_tracking = False

    odom_cfg = cuvslam.Tracker.OdometryConfig(
        odometry_mode=cuvslam.Tracker.OdometryMode.RGBD,
        async_sba=True,
        rgbd_settings=rgbd,
    )

    # ★ 与基线唯一的分叉点：多传 slam_config
    slam_cfg = cuvslam.Tracker.SlamConfig(
        use_gpu=True,
        sync_mode=False,          # LC 在独立线程做，track() 调用不被拖慢
        planar_constraints=False,  # fr1_desk 是手持 6DoF，不锁平面
        gt_align_mode=False,       # 不用 GT 对齐（那会作弊）
    )
    tracker = cuvslam.Tracker(cuvslam.Rig([camera]), odom_config=odom_cfg,
                              slam_config=slam_cfg)
    print(f"SLAM 已开: {tracker.slam is not None}  (基线脚本此处为 None)")

    t0 = time.time()
    n_ok = 0
    lc_events = []          # (帧号, 时间, 已见回环次数)
    last_lc_ts = 0
    lc_frame_cnt = 0        # metrics.lc_status 为真的帧数
    pgo_frame_cnt = 0

    with open(f"{args.out}_odom.txt", "w") as fo, \
         open(f"{args.out}_slam_live.txt", "w") as fs:
        fo.write("# timestamp tx ty tz qx qy qz qw\n")
        fs.write("# timestamp tx ty tz qx qy qz qw\n")
        for i, (rgb_time, rgb_path, depth_path) in enumerate(pairs):
            try:
                color = load_frame(rgb_path)
                depth = load_frame(depth_path)
            except Exception as e:
                print(f"[{i}] 读图失败: {e}")
                continue

            ts = int(rgb_time * 1e9)
            est, slam_pose = tracker.track(ts, images=[color], depths=[depth])

            if est.world_from_rig is None:
                print(f"[{i}] 里程计跟丢")
                continue
            write_pose(fo, rgb_time, est.world_from_rig.pose)
            if slam_pose is not None:
                write_pose(fs, rgb_time, slam_pose)
            n_ok += 1

            # 回环事件：last-10 列表里最新一条的时间戳前进 = 发生了新回环
            lcs = tracker.get_loop_closure_poses()
            if lcs:
                newest = max(p.timestamp_ns for p in lcs)
                if newest > last_lc_ts:
                    last_lc_ts = newest
                    lc_events.append((n_ok, rgb_time, len(lcs)))
                    print(f"  ★ 回环 #{len(lc_events)} 于第 {n_ok} 帧 "
                          f"(t={rgb_time:.3f}, 列表{len(lcs)}条)")

            m = tracker.get_slam_metrics()
            if m is not None:
                if m.lc_status:
                    lc_frame_cnt += 1
                if m.pgo_status:
                    pgo_frame_cnt += 1

            if n_ok % 100 == 0:
                el = time.time() - t0
                print(f"[{n_ok}/{len(pairs)}] {el:.1f}s ({n_ok/el:.1f} fps)")

    elapsed = time.time() - t0

    # ── 收尾：回环后重算的平滑轨迹 ──
    all_poses = tracker.get_all_slam_poses()
    with open(f"{args.out}_slam.txt", "w") as f:
        f.write("# timestamp tx ty tz qx qy qz qw\n")
        for p in all_poses:
            write_pose(f, p.timestamp_ns / 1e9, p.pose)

    # ── 位姿图 ──
    pg = tracker.get_pose_graph()
    n_nodes = n_edges = n_lc_edges = 0
    if pg is not None:
        n_nodes = len(pg.nodes)
        n_edges = len(pg.edges)
        n_lc_edges = sum(1 for e in pg.edges if abs(e.node_to - e.node_from) > 1)

    with open(f"{args.out}_events.log", "w") as f:
        f.write(f"# cuVSLAM SLAM 回环重赛日志  fr1_desk\n")
        f.write(f"数据集: {args.dataset}\n")
        f.write(f"帧数: 匹配 {len(pairs)} / 成功 {n_ok} / 耗时 {elapsed:.1f}s ({n_ok/elapsed:.1f} fps)\n")
        f.write(f"slam_config: use_gpu=True sync_mode=False planar_constraints=False gt_align_mode=False\n")
        f.write(f"\n回环事件数: {len(lc_events)}\n")
        for k, (frame, t, cnt) in enumerate(lc_events, 1):
            f.write(f"  #{k}  第 {frame} 帧  t={t:.3f}  列表长度={cnt}\n")
        f.write(f"\nmetrics.lc_status 为真的帧数: {lc_frame_cnt} / {n_ok}\n")
        f.write(f"metrics.pgo_status 为真的帧数: {pgo_frame_cnt} / {n_ok}\n")
        f.write(f"\n位姿图: 节点 {n_nodes} / 边 {n_edges} / 其中回环边(跨度>1) {n_lc_edges}\n")
        f.write(f"\nget_all_slam_poses() 返回 {len(all_poses)} 条\n")

    print(f"\n完成: {n_ok} 帧, {elapsed:.1f}s ({n_ok/elapsed:.1f} fps)")
    print(f"回环事件 {len(lc_events)} 次 | 位姿图 节点{n_nodes}/边{n_edges}(回环边{n_lc_edges})")
    print(f"轨迹: {args.out}_odom.txt / _slam_live.txt / _slam.txt ({len(all_poses)}条)")
    print(f"日志: {args.out}_events.log")


if __name__ == "__main__":
    main()
