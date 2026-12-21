#!/usr/bin/env bash
# repro-lib.sh —— slam-repro 公共库：日志 / 路径 / 幂等谓词 / 报批闸
# 被 source，不直接执行。依赖 repro.env 已 source。

# ── 日志 ──────────────────────────────────────────────
log()  { printf '%s\n' "$*"; }
ok()   { printf '✓ %s\n' "$*"; }
warn() { printf '⚠ %s\n' "$*" >&2; }
err()  { printf '✗ %s\n' "$*" >&2; }
hr()   { printf '%s\n' "────────────────────────────────────────────────────────"; }

# ── 报批闸 ────────────────────────────────────────────
# 危险动作（sudo / apt / pip install / 网络下载 / rm）一律先过此闸。
# 默认拒绝并打印待批命令，返回 10。只有显式 SLAM_REPRO_APPROVED=1 才放行。
require_approval() {
  local desc="$1"; shift
  if [[ "${SLAM_REPRO_APPROVED:-0}" == "1" ]]; then
    warn "已批准执行（$desc）：$*"
    return 0
  fi
  {
    echo "⛔ 报批闸拦截 —— 危险动作不可静默执行"
    echo "   动作：$desc"
    echo "   命令：$*"
    echo "   放行：设 SLAM_REPRO_APPROVED=1 后重跑（须人工确认）"
    echo "   退出码：10"
  } >&2
  return "$RC_GATE"
}

# ── 路径助手 ──────────────────────────────────────────
seq_dir()    { printf '%s/rgbd_dataset_freiburg1_%s\n' "$DATASETS_DIR" "${1#fr1_}"; }
gt_file()    { printf '%s/groundtruth.txt\n' "$(seq_dir "$1")"; }
assoc_file() { printf '%s/Examples/RGB-D/associations/%s.txt\n' "$ORB_ROOT" "$1"; }
run_dir()    { printf '%s/%s/%s\n' "$RUNS_DIR" "$1" "${2:-$DEFAULT_RUN_ID}"; }

# ── 磁盘现算的画像（不写死） ──────────────────────────
# groundtruth 时间窗 → "first last"（跳过 # 注释行）
gt_window() {
  local f; f="$(gt_file "$1")"
  [[ -f "$f" ]] || return 1
  awk '!/^#/ && NF>=8 { if(first=="") first=$1; last=$1 } END{ if(first!="") print first, last }' "$f"
}

# association 行数 = 真正喂进去的帧数（覆盖率分母）
assoc_lines() {
  local f; f="$(assoc_file "$1")"
  [[ -f "$f" ]] || return 1
  wc -l < "$f" | tr -d ' '
}

# 轨迹文件首/末 ts → "first last"
traj_window() {
  [[ -s "$1" ]] || return 1
  awk 'NF>=8 && $1 !~ /^#/ { if(first=="") first=$1; last=$1 } END{ if(first!="") print first, last }' "$1"
}

# ⚠ 大数算术陷阱：awk 的 print 默认 OFMT=%.6g，对 1305031128.7555 这种
# 十位数会退化成 "1.30503e+09"，精度丢到千秒级。凡算术结果一律用 printf。
fadd() { awk -v a="$1" -v b="$2" 'BEGIN{printf "%.4f", a+b}'; }
fsub() { awk -v a="$1" -v b="$2" 'BEGIN{printf "%.4f", a-b}'; }

# 浮点比较：fcmp a op b
fcmp() {
  awk -v a="$1" -v op="$2" -v b="$3" 'BEGIN{
    if(op=="<")  exit !(a<b);
    if(op=="<=") exit !(a<=b);
    if(op==">")  exit !(a>b);
    if(op==">=") exit !(a>=b);
    exit 2 }'
}

# ── 幂等谓词：每个都 echo 一句人话理由，rc=0 表示"已完成" ──

check_s1a() {  # 系统依赖
  local p miss=""
  for p in libepoxy-dev libglew-dev libboost-serialization-dev libssl-dev libeigen3-dev libopencv-dev; do
    dpkg -s "$p" >/dev/null 2>&1 || miss="$miss $p"
  done
  if [[ -z "$miss" ]]; then echo "6/6 dpkg -s 通过"; return 0; fi
  echo "缺:$miss"; return 1
}

check_s1b() {  # Pangolin（点名 6 库 + config，禁宽匹配）
  local l miss=""
  for l in core display video image windowing opengl; do
    [[ -f "/usr/local/lib/libpango_$l.so" ]] || miss="$miss libpango_$l.so"
  done
  [[ -f /usr/local/lib/cmake/Pangolin/PangolinConfig.cmake ]] || miss="$miss PangolinConfig.cmake"
  if [[ -z "$miss" ]]; then echo "libpango_*6 + PangolinConfig.cmake 全在"; return 0; fi
  echo "缺:$miss"; return 1
}

check_s1c() {  # 源码树 + 两处补丁
  [[ -d "$ORB_ROOT" ]] || { echo "源码树不存在"; return 1; }
  grep -q 'std=c++17' "$ORB_ROOT/CMakeLists.txt" 2>/dev/null || { echo "CMakeLists 未改 c++17"; return 1; }
  local n; n="$(grep -c 'mnFullBAIdx = !mnFullBAIdx' "$ORB_ROOT/src/LoopClosing.cc" 2>/dev/null)"
  [[ "$n" == "3" ]] || { echo "LoopClosing 补丁 $n/3 处"; return 1; }
  echo "CMakeLists=c++17 且 LoopClosing.cc 3 处"
  return 0
}

check_s1d() {  # 数据集 + association
  local d f; d="$(seq_dir "$1")"
  for f in groundtruth.txt rgb.txt depth.txt rgb depth; do
    [[ -e "$d/$f" ]] || { echo "$1 缺 $f"; return 1; }
  done
  local a; a="$(assoc_file "$1")"
  [[ -f "$a" ]] || { echo "$1 缺 association $(basename "$a")"; return 1; }
  echo "$1 五件套齐 + assoc $(assoc_lines "$1") 行"
  return 0
}

check_s2() {  # 编译产物 + 新鲜度
  local miss=""
  [[ -f "$ORB_ROOT/lib/libORB_SLAM3.so" ]]            || miss="$miss libORB_SLAM3.so"
  [[ -x "$ORB_ROOT/Examples/RGB-D/rgbd_tum" ]]        || miss="$miss rgbd_tum"
  [[ -f "$ORB_ROOT/Thirdparty/DBoW2/lib/libDBoW2.so" ]] || miss="$miss libDBoW2.so"
  [[ -f "$ORB_ROOT/Thirdparty/g2o/lib/libg2o.so" ]]   || miss="$miss libg2o.so"
  [[ -f "$ORB_ROOT/Vocabulary/ORBvoc.txt" ]]          || miss="$miss ORBvoc.txt"
  [[ -z "$miss" ]] || { echo "缺:$miss"; return 1; }
  local stale
  stale="$(find "$ORB_ROOT/src" "$ORB_ROOT/include" -newer "$ORB_ROOT/lib/libORB_SLAM3.so" 2>/dev/null | wc -l | tr -d ' ')"
  [[ "$stale" == "0" ]] || { echo "源码比 .so 新（$stale 个文件）→ 产物过期"; return 1; }
  echo "5 产物齐 + rgbd_tum 可执行 + 无过期"
  return 0
}

check_s3() {  # 轨迹产物 —— 必须绑序列身份（F8 防线）
  local rd; rd="$(run_dir "$1" "$2")"
  local t="$rd/CameraTrajectory.txt"
  [[ -s "$t" ]] || { echo "缺 $rd/CameraTrajectory.txt"; return 1; }
  local tw t0 gw g0 g1
  tw="$(traj_window "$t")" || { echo "轨迹为空"; return 1; }
  t0="${tw%% *}"
  gw="$(gt_window "$1")" || { echo "$1 真值缺失"; return 1; }
  g0="${gw%% *}"; g1="${gw##* }"
  if fcmp "$t0" ">=" "$(fsub "$g0" "$G3_TS_TOL")" &&
     fcmp "$t0" "<=" "$(fadd "$g1" "$G3_TS_TOL")"; then
    echo "$(wc -l < "$t" | tr -d ' ') 行，首行 ts 落 $1 窗内"
    return 0
  fi
  echo "首行 ts $t0 不在 $1 真值窗 [$g0,$g1] → 不是本序列产物"
  return 1
}

check_s4() {
  local rd; rd="$(run_dir "$1" "$2")"
  [[ -s "$rd/ape.zip" && -s "$rd/evo_ape.log" ]] && { echo "ape.zip + evo_ape.log 在"; return 0; }
  echo "缺 ape.zip 或 evo_ape.log"; return 1
}

check_s5() {
  local rd; rd="$(run_dir "$1" "$2")"
  [[ -s "$rd/verdict.md" ]] && { echo "verdict.md 在"; return 0; }
  echo "缺 verdict.md"; return 1
}

# ── 幂等表 ────────────────────────────────────────────
status_table() {  # $1=seq $2=run-id
  local seq="$1" rid="$2" line st why
  printf '%-5s %-8s %s\n' "段" "状态" "判据"
  hr
  for spec in "S1a:check_s1a:" "S1b:check_s1b:" "S1c:check_s1c:" "S1d:check_s1d:$seq" "S2:check_s2:" "S3:check_s3:$seq $rid" "S4:check_s4:$seq $rid" "S5:check_s5:$seq $rid"; do
    local name="${spec%%:*}"; local rest="${spec#*:}"
    local fn="${rest%%:*}"; local args="${rest#*:}"
    why="$($fn $args 2>/dev/null)" && { st="✓ 已完成"; } || { st="⚠ 未完成"; }
    printf '%-5s %-8s %s\n' "$name" "$st" "$why"
  done
  hr
  printf '序列=%s  运行目录=%s\n' "$seq" "$(run_dir "$seq" "$rid")"
}
