#!/usr/bin/env python3
# L6-1 语义打标签:关键帧 rgb 图 → qwen3.8-omni-flash(免费额度) → 每帧物体清单 JSON
# 用法: python3 label_frames.py <序列目录> <KeyFrameTrajectory.txt> <输出.json> [帧数上限]
import sys, os, glob, json, base64, bisect, time, urllib.request, concurrent.futures as cf

seq, traj_file, out_json = sys.argv[1], sys.argv[2], sys.argv[3]
LIMIT = int(sys.argv[4]) if len(sys.argv) > 4 else 10**9

cfg = json.load(open(os.path.expanduser("~/.bailian/config.json")))
KEY, URL = cfg["api_key"], "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"
MODEL = "qwen3.8-omni-flash"

PROMPT = """你是SLAM语义标注员。看这张室内照片,列出你确定看到的物体(6-12个)。
严格输出JSON,不要多余文字:
{"objects":[{"name":"物体中文名","grid":"九宫格位置(左上/上/右上/左中/中/右中/左下/下/右下)","color":"颜色"}]}"""

rgbs = sorted(glob.glob(os.path.join(seq, "rgb", "*.png")))
rgb_ts = [float(os.path.basename(p)[:-4]) for p in rgbs]
kfs = [l.split() for l in open(traj_file) if l.strip() and not l.startswith("#")]

def nearest_rgb(ts):
    i = bisect.bisect_left(rgb_ts, ts)
    cand = [j for j in (i-1, i) if 0 <= j < len(rgb_ts)]
    return rgbs[min(cand, key=lambda x: abs(rgb_ts[x]-ts))] if cand else None

def ask(img_path):
    b64 = base64.b64encode(open(img_path, "rb").read()).decode()
    body = json.dumps({
        "model": MODEL,
        "messages": [{"role": "user", "content": [
            {"type": "image_url", "image_url": {"url": f"data:image/png;base64,{b64}"}},
            {"type": "text", "text": PROMPT}]}],
        "temperature": 0.1}).encode()
    req = urllib.request.Request(URL, data=body, headers={
        "Authorization": f"Bearer {KEY}", "Content-Type": "application/json"})
    for attempt in range(3):
        try:
            r = json.load(urllib.request.urlopen(req, timeout=90))
            txt = r["choices"][0]["message"]["content"]
            txt = txt[txt.index("{"): txt.rindex("}")+1]      # 剥掉模型可能裹的废话
            return json.loads(txt)
        except Exception as e:
            if attempt == 2: return {"objects": [], "error": str(e)[:120]}
            time.sleep(3 * (attempt + 1))

jobs = [(float(k[0]), nearest_rgb(float(k[0]))) for k in kfs]
jobs = [(ts, p) for ts, p in jobs if p][:LIMIT]
print(f"待标注 {len(jobs)} 帧,模型 {MODEL}(免费额度)")

results, t0 = {}, time.time()
with cf.ThreadPoolExecutor(max_workers=4) as ex:
    futs = {ex.submit(ask, p): ts for ts, p in jobs}
    for n, f in enumerate(cf.as_completed(futs), 1):
        results[str(futs[f])] = f.result()
        n_obj = len(f.result().get("objects", []))
        print(f"  [{n}/{len(jobs)}] ts={futs[f]} 物体{n_obj}个")
        if n % 20 == 0: json.dump(results, open(out_json, "w"), ensure_ascii=False, indent=1)

json.dump(results, open(out_json, "w"), ensure_ascii=False, indent=1)
objs = sum(len(v.get("objects", [])) for v in results.values())
errs = sum(1 for v in results.values() if v.get("error"))
print(f"完成: {len(results)} 帧 / {objs} 个标签 / {errs} 帧失败 / {time.time()-t0:.0f}秒 → {out_json}")
