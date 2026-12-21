#!/usr/bin/env python3
# L6-2 查询:python3 query_sem.py <前缀> "显示器" "键盘" ...
import sys, json
import numpy as np

prefix = sys.argv[1]; queries = sys.argv[2:]
d = np.load(prefix+"_semantic.npz")
xyz, lab = d["xyz"], d["label_id"]
names = json.load(open(prefix+"_labelnames.json"))   # 名→id
id2name = {i:n for n,i in names.items()}

for q in queries:
    hits = [n for n in names if q in n]
    if not hits:
        print(f"「{q}」: 地图里没有这个类（试试: {', '.join(sorted(set(id2name.values())))[:200]}...）")
        continue
    allpts = np.vstack([xyz[lab==names[h]] for h in hits])
    cen = allpts.mean(0)
    lo, hi = allpts.min(0), allpts.max(0)
    print(f"「{q}」命中类别 {hits} | {len(allpts)} 点")
    print(f"  质心: x={cen[0]:+.2f} y={cen[1]:+.2f} z={cen[2]:+.2f} (米)")
    print(f"  范围: x[{lo[0]:+.2f},{hi[0]:+.2f}] y[{lo[1]:+.2f},{hi[1]:+.2f}] z[{lo[2]:+.2f},{hi[2]:+.2f}]")
