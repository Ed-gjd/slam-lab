#!/usr/bin/env python3
# L6-1b YOLO-World 本地推理:112 关键帧 → bbox 级开放词汇检测(¥0,离线)
# 用法: ~/yolo-env/bin/python label_yolo.py <序列目录> <KeyFrameTrajectory.txt> <输出.json>
# 说明:CLIP 文本编码器只认英文,内置中英映射;输出与 label_frames.py 同构,objects 多带 bbox 像素坐标
import sys, os, glob, json, bisect

seq, traj_file, out_json = sys.argv[1], sys.argv[2], sys.argv[3]
ZH2EN = {
    "显示器":"computer monitor","键盘":"keyboard","书":"book","鼠标":"computer mouse",
    "纸张":"sheet of paper","电话机":"landline telephone","笔记本电脑":"laptop",
    "椅子":"chair","笔筒":"pen holder","桌子":"desk","书本":"books","鼠标垫":"mouse pad",
    "游戏手柄":"game controller","线缆":"cable","插线板":"power strip","纸盒":"cardboard box",
    "杯子":"cup","信封":"envelope","纸杯":"paper cup","包装盒":"package box",
    "麦片盒":"cereal box","相机":"camera","宣传册":"brochure","计算器":"calculator",
    "台灯":"desk lamp","瓶子":"bottle","耳机":"headphones","手机":"cell phone",
    "显示器底座":"monitor stand","插座":"wall socket","喇叭":"speaker","闹钟":"alarm clock",
    "抽屉":"drawer","柜子":"cabinet","水杯":"water cup","遥控器":"remote control",
    "文件夹":"file folder","笔记本":"notebook","剪刀":"scissors","订书机":"stapler",
}
EN2ZH = {v:k for k,v in ZH2EN.items()}
EN = list(ZH2EN.values())

from ultralytics import YOLO
model = YOLO("slam-lab/yolov8s-worldv2.pt")
model.set_classes(EN)                     # CLIP 文本编码:英文提示词

rgbs = sorted(glob.glob(os.path.join(seq,"rgb","*.png")))
rgb_ts = [float(os.path.basename(p)[:-4]) for p in rgbs]
kfs = [l.split() for l in open(traj_file) if l.strip() and not l.startswith("#")]

results = {}
for k in kfs:
    ts = float(k[0])
    i = bisect.bisect_left(rgb_ts, ts)
    cand = [j for j in (i-1,i) if 0 <= j < len(rgb_ts)]
    if not cand: continue
    j = min(cand, key=lambda x: abs(rgb_ts[x]-ts))
    r = model.predict(rgbs[j], conf=0.05, verbose=False)[0]
    objs = []
    for b in r.boxes:
        en = r.names[int(b.cls)]
        objs.append({"name": EN2ZH.get(en, en), "conf": round(float(b.conf),3),
                     "bbox": [round(float(v),1) for v in b.xyxy[0]]})   # x1 y1 x2 y2 像素
    objs.sort(key=lambda o:-o["conf"])
    results[str(ts)] = {"objects": objs}
    print(f"  ts={ts} 检出 {len(objs)} 框 (top: {objs[0]['name'] if objs else '-'})")

json.dump(results, open(out_json,"w"), ensure_ascii=False, indent=1)
n = sum(len(v["objects"]) for v in results.values())
print(f"完成: {len(results)} 帧 / {n} 框 → {out_json}")
