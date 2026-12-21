#!/usr/bin/env python3
# L6-1b 投影:YOLO bbox 版语义投影(点像素落 bbox 内→标签;嵌套时取最小框=最具体)
# 用法: python3 densify_sem_bbox.py <序列目录> <KeyFrameTrajectory.txt> <labels_yolo.json> <输出前缀>
import sys, os, glob, json, bisect
import numpy as np, cv2

FX, FY, CX, CY = 517.306408, 516.469215, 318.643040, 255.313989
DEPTH_FACTOR = 5000.0
VOXEL = 0.08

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

name2id={"":0}
xyz_parts,rgb_parts,lab_parts=[],[],[]
for k in kfs:
    ts=float(k[0]); t=np.array(list(map(float,k[1:4]))); q=list(map(float,k[4:8]))
    i=bisect.bisect_left(dep_ts,ts); cand=[j for j in (i-1,i) if 0<=j<len(dep_ts) and abs(dep_ts[j]-ts)<0.05]
    if not cand: continue
    j=min(cand,key=lambda x:abs(dep_ts[x]-ts))
    depth=cv2.imread(depths[j],cv2.IMREAD_UNCHANGED).astype(np.float32)/DEPTH_FACTOR
    color=cv2.imread(rgbs[min(bisect.bisect_left(rgb_ts,ts),len(rgbs)-1)])[...,::-1]
    v,u=np.where((depth>0)&(depth<10)); z=depth[v,u]
    Xw=np.stack([(u-CX)*z/FX,(v-CY)*z/FY,z],axis=1)@quat_to_R(*q).T+t
    # bbox 判定:像素(n) × 框(m) → 命中矩阵;取命中的最小面积框
    obs=labels.get(str(ts),{}).get("objects",[])
    N=len(u)
    fr_lab=np.zeros(N,dtype=np.int64)
    if obs:
        B=np.array([o["bbox"] for o in obs],dtype=np.float32)          # m×4
        for oi,o in enumerate(obs):
            nm=o["name"]
            if nm not in name2id: name2id[nm]=len(name2id)
        areas=(B[:,2]-B[:,0])*(B[:,3]-B[:,1])
        hit=np.zeros((N,len(obs)),dtype=bool)
        for oi in range(len(obs)):                                      # 逐框向量化
            hit[:,oi]=(u>=B[oi,0])&(u<=B[oi,2])&(v>=B[oi,1])&(v<=B[oi,3])
        any_hit=hit.any(1)
        if any_hit.any():
            ids=np.array([name2id[o["name"]] for o in obs])
            a=np.where(hit,areas[None,:],np.inf)                        # 未命中=inf
            best=np.argmin(a[any_hit],axis=1)                           # 最小面积=最具体
            fr=np.zeros(N,dtype=np.int64)
            fr[np.where(any_hit)[0]]=ids[best]
            fr_lab=fr
    xyz_parts.append(Xw.astype(np.float32)); rgb_parts.append(color[v,u]); lab_parts.append(fr_lab)

xyz=np.concatenate(xyz_parts); rgb=np.concatenate(rgb_parts); lab=np.concatenate(lab_parts)
print(f"总点 {len(xyz):,},有标签 {(lab>0).sum():,}")

key=np.floor(xyz/VOXEL).astype(np.int64)
uk,inv=np.unique(key,axis=0,return_inverse=True)
nv=len(uk)
has=lab>0
combo=inv[has].astype(np.int64)*1000+lab[has]
ucnt,cnt=np.unique(combo,return_counts=True)
vox_of=ucnt//1000; lab_of=ucnt%1000
order=np.lexsort((lab_of,-cnt,vox_of))
vs=vox_of[order]
first=np.r_[True, vs[1:]!=vs[:-1]]
win_lab=np.zeros(nv,dtype=np.int32); win_lab[vs[first]]=lab_of[order][first]
srt=np.argsort(inv,kind="stable")
starts=np.searchsorted(inv[srt],np.arange(nv))
rep=srt[starts]
final_lab=np.where(win_lab>0,win_lab,lab[rep])
final_xyz=xyz[rep]; final_rgb=rgb[rep]

np.savez_compressed(prefix+"_semantic.npz",xyz=final_xyz,rgb=final_rgb,label_id=final_lab.astype(np.int32))
json.dump({n:i for n,i in name2id.items() if n},open(prefix+"_labelnames.json","w"),ensure_ascii=False,indent=1)
labeled=(final_lab>0).sum()
print(f"语义点云: {len(final_xyz):,} 点 | 带标签 {labeled:,} ({100*labeled/len(final_xyz):.0f}%) | 类别 {len(name2id)-1}")
