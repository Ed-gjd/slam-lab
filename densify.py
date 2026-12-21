#!/usr/bin/env python3
# L6-0 稠密化:关键帧位姿(KeyFrameTrajectory.txt) + depth 图 + 内参 → 世界系彩色点云 PLY
# 用法: python3 densify.py <序列目录> <KeyFrameTrajectory.txt> <输出.ply>
import sys, os, glob, bisect
import numpy as np
import cv2

FX, FY, CX, CY = 517.306408, 516.469215, 318.643040, 255.313989  # TUM1.yaml Camera1.*
DEPTH_FACTOR = 5000.0   # RGBD.DepthMapFactor
VOXEL = 0.05            # 5cm 体素降采样

def quat_to_R(qx, qy, qz, qw):
    # 四元数→旋转矩阵(标准公式)
    return np.array([
        [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
        [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
        [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)]])

seq, traj_file, out_ply = sys.argv[1], sys.argv[2], sys.argv[3]
depths = sorted(glob.glob(os.path.join(seq, "depth", "*.png")))
rgbs   = sorted(glob.glob(os.path.join(seq, "rgb", "*.png")))
dep_ts = [float(os.path.basename(p)[:-4]) for p in depths]
rgb_ts = [float(os.path.basename(p)[:-4]) for p in rgbs]

kfs = [l.split() for l in open(traj_file) if l.strip() and not l.startswith("#")]
print(f"关键帧 {len(kfs)} 个, depth 图 {len(depths)}, rgb 图 {len(rgbs)}")

all_pts = []
used = 0
for k in kfs:
    ts = float(k[0]); t = np.array(list(map(float, k[1:4]))); q = list(map(float, k[4:8]))
    # 时间戳最近匹配(阈值 0.05s)
    i = bisect.bisect_left(dep_ts, ts)
    cand = [j for j in (i-1, i) if 0 <= j < len(dep_ts) and abs(dep_ts[j]-ts) < 0.05]
    if not cand: continue
    j = min(cand, key=lambda x: abs(dep_ts[x]-ts))
    depth = cv2.imread(depths[j], cv2.IMREAD_UNCHANGED).astype(np.float32) / DEPTH_FACTOR
    color = cv2.imread(rgbs[min(bisect.bisect_left(rgb_ts, ts), len(rgbs)-1)])[..., ::-1]
    v, u = np.where((depth > 0) & (depth < 10))          # 有效像素
    z = depth[v, u]
    # 像素→相机系(针孔反投影),再→世界系(Twc: 世界点 = R@Xcam + t)
    Xc = np.stack([(u-CX)*z/FX, (v-CY)*z/FY, z], axis=1)
    Xw = Xc @ quat_to_R(*q).T + t
    all_pts.append(np.column_stack([Xw, color[v, u]]).astype(np.float32))
    used += 1

pts = np.concatenate(all_pts)
print(f"用了 {used} 帧, 反投影总点数 {len(pts):,}")
# 体素降采样:格子内取代表点
key = np.floor(pts[:, :3] / VOXEL).astype(np.int64)
_, idx = np.unique(key, axis=0, return_index=True)
pts = pts[np.sort(idx)]
print(f"5cm 体素降采样后 {len(pts):,} 点")

# 二进制 PLY(x y z r g b)
dt = np.dtype([('x','<f4'),('y','<f4'),('z','<f4'),('r','u1'),('g','u1'),('b','u1')])
arr = np.empty(len(pts), dt)
for c in ('x','y','z'): arr[c] = pts[:, {'x':0,'y':1,'z':2}[c]]
for c in ('r','g','b'): arr[c] = pts[:, {'r':3,'g':4,'b':5}[c]].astype(np.uint8)
with open(out_ply, 'wb') as f:
    f.write(f"""ply
format binary_little_endian 1.0
element vertex {len(pts)}
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
end_header
""".encode())
    arr.tofile(f)
print(f"输出: {out_ply} ({os.path.getsize(out_ply)/1e6:.1f} MB)")
