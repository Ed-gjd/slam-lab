#!/usr/bin/env python3
# L6-2 语义投影 v2:反投影点(带帧内九宫格标签) → 体素投票 → npz + 标签表
# 用法: python3 densify_sem.py <序列目录> <KeyFrameTrajectory.txt> <labels.json> <输出前缀>
import sys, os, glob, json, bisect
import numpy as np, cv2

FX, FY, CX, CY = 517.306408, 516.469215, 318.643040, 255.313989
DEPTH_FACTOR = 5000.0
VOXEL = 0.08
GRID = ["左上","上","右上","左中","中","右中","左下","下","右下"]

def quat_to_R(qx,qy,qz,qw):
    return np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)],
                     [2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)],
                     [2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy)]])

seq, traj_file, lab_file, prefix = sys.argv[1:5]
depths=sorted(glob.glob(os.path.join(seq,"depth","*.png")))
rgbs=sorted(glob.glob(os.path.join(seq,"rgb","*.png")))
dep_ts=[float(os.path.basename(p)[:-4]) for p in depths]
rgb_ts=[float(os.path.basename(p)[:-4]) for p in rgbs]
labels=json.load(open(lab_file))
kfs=[l.split() for l in open(traj_file) if l.strip() and not l.startswith("#")]

xyz_parts,rgb_parts,lab_parts=[],[],[]
name2id={"":0}                        # 0=无标签
for k in kfs:
    ts=float(k[0]); t=np.array(list(map(float,k[1:4]))); q=list(map(float,k[4:8]))
    i=bisect.bisect_left(dep_ts,ts); cand=[j for j in (i-1,i) if 0<=j<len(dep_ts) and abs(dep_ts[j]-ts)<0.05]
    if not cand: continue
    j=min(cand,key=lambda x:abs(dep_ts[x]-ts))
    depth=cv2.imread(depths[j],cv2.IMREAD_UNCHANGED).astype(np.float32)/DEPTH_FACTOR
    color=cv2.imread(rgbs[min(bisect.bisect_left(rgb_ts,ts),len(rgbs)-1)])[...,::-1]
    grid2cell={}
    for o in labels.get(str(ts),{}).get("objects",[]):
        g=o.get("grid","")
        if g in GRID:
            c=GRID.index(g)
            grid2cell.setdefault(c,[]).append(o["name"])
    v,u=np.where((depth>0)&(depth<10)); z=depth[v,u]
    Xw=np.stack([(u-CX)*z/FX,(v-CY)*z/FY,z],axis=1)@quat_to_R(*q).T+t
    W3,H3=640//3,480//3
    cellids=((v//H3)*3+(u//W3)).astype(np.int64)
    # 帧内 cell→label_id 查表数组
    lut=np.zeros(9,dtype=np.int64)
    for c,names in grid2cell.items():
        if names[0] not in name2id: name2id[names[0]]=len(name2id)
        lut[c]=name2id[names[0]]
    xyz_parts.append(Xw.astype(np.float32)); rgb_parts.append(color[v,u])
    lab_parts.append(lut[cellids])

xyz=np.concatenate(xyz_parts); rgb=np.concatenate(rgb_parts); lab=np.concatenate(lab_parts)
print(f"总点 {len(xyz):,},有标签 {(lab>0).sum():,}")

# 体素 id
key=np.floor(xyz/VOXEL).astype(np.int64)
uk,inv=np.unique(key,axis=0,return_inverse=True)
nv=len(uk)
# 有标签点:(体素,标签) 组合计数
has=lab>0
combo=inv[has].astype(np.int64)*1000+lab[has]
ucnt,cnt=np.unique(combo,return_counts=True)
vox_of=ucnt//1000; lab_of=ucnt%1000
# 每体素取计数最大的标签
order=np.lexsort((lab_of,-cnt,vox_of))
vs=vox_of[order]
first=np.r_[True, vs[1:]!=vs[:-1]]
win_lab=np.zeros(nv,dtype=np.int32); win_lab[vs[first]]=lab_of[order][first]
# 每体素代表点:体素 k ↔ starts[k] 一一对应,代表行号 = srt[starts]
srt=np.argsort(inv,kind="stable")
starts=np.searchsorted(inv[srt],np.arange(nv))
rep=srt[starts]
# 体素有标签就用胜出标签,否则用代表点原标签(0)
final_lab=np.where(win_lab>0,win_lab,lab[rep])
final_xyz=xyz[rep]; final_rgb=rgb[rep]

np.savez_compressed(prefix+"_semantic.npz",xyz=final_xyz,rgb=final_rgb,
                    label_id=final_lab.astype(np.int32))
json.dump({n:i for n,i in name2id.items() if n},open(prefix+"_labelnames.json","w"),ensure_ascii=False,indent=1)
labeled=(final_lab>0).sum()
print(f"语义点云: {len(final_xyz):,} 点 | 带标签 {labeled:,} ({100*labeled/len(final_xyz):.0f}%) | 类别 {len(name2id)-1}")
print(f"→ {prefix}_semantic.npz + {prefix}_labelnames.json")
