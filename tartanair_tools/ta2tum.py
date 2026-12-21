#!/usr/bin/env python3
"""TartanAir pose_left.txt (tx ty tz qx qy qz qw, 无时间戳) → TUM 格式
补合成时间戳（假设 30fps，ATE 按最近邻配对，精度足够）"""
import os

BASE = "slam-lab/datasets/tartanair/carwelding"

def convert(pose_file, out_file, fps=30.0):
    with open(pose_file) as f:
        rows = [l.split() for l in f if l.strip()]
    bad = [r for r in rows if len(r) != 7]
    assert not bad, f"期望7列，出现{len(bad)}个异常行，如 {bad[0]}"
    os.makedirs(os.path.dirname(out_file), exist_ok=True)
    with open(out_file, "w") as out:
        out.write("# timestamp tx ty tz qx qy qz qw\n")
        for i, v in enumerate(rows):
            out.write(f"{i/fps:.6f} " + " ".join(v) + "\n")
    print(f"{os.path.relpath(pose_file, BASE)} -> {out_file}  ({len(rows)} 帧)")

if __name__ == "__main__":
    for level in ["Easy", "Hard"]:
        pdir = f"{BASE}/{level}/extracted/carwelding/{level}"
        if not os.path.isdir(pdir):
            print(f"跳过(无目录): {pdir}")
            continue
        for p in sorted(os.listdir(pdir)):
            pf = f"{pdir}/{p}/pose_left.txt"
            if os.path.isfile(pf):
                convert(pf, f"{BASE}/{level}/tum_gt/{level}_{p}_gt.txt")
