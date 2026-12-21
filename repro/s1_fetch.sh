#!/usr/bin/env bash
# s1_fetch.sh —— S1 下载（取件）：依赖 / Pangolin / 源码+补丁 / 数据集
# 四个子闸各自独立判定、独立跳过。危险动作(sudo/apt/网络下载)一律过报批闸。

set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$HERE/repro.env"; source "$HERE/repro-lib.sh"

SEQ="$DEFAULT_SEQ"; RUN_ID="$DEFAULT_RUN_ID"; FORCE=0
while [[ $# -gt 0 ]]; do case "$1" in
  --seq) SEQ="$2"; shift 2;; --run-id) RUN_ID="$2"; shift 2;; --force) FORCE=1; shift;;
  *) err "未知参数: $1"; exit 2;; esac; done

rc_all="$RC_OK"

# ── S1a 系统依赖 ──────────────────────────────────────
hr; log "S1a 系统依赖"
if [[ "$FORCE" != "1" ]] && why="$(check_s1a)"; then
  ok "已完成，跳过（$why）"
else
  miss=""
  for p in libepoxy-dev libglew-dev libboost-serialization-dev libssl-dev libeigen3-dev libopencv-dev; do
    dpkg -s "$p" >/dev/null 2>&1 || miss="$miss $p"
  done
  if [[ -z "$miss" ]]; then ok "六包已齐"; else
    # shellcheck disable=SC2086
    require_approval "安装系统依赖包" "sudo apt-get install -y$miss" || { rc_all="$RC_GATE"; }
    if [[ "${SLAM_REPRO_APPROVED:-0}" == "1" ]]; then
      # shellcheck disable=SC2086
      sudo apt-get install -y $miss || rc_all="$RC_FAIL"
    fi
  fi
fi

# ── S1b Pangolin ──────────────────────────────────────
hr; log "S1b Pangolin v0.8"
if [[ "$FORCE" != "1" ]] && why="$(check_s1b)"; then
  ok "已完成，跳过（$why）"
else
  require_approval "编译并安装 Pangolin（含 sudo make install / ldconfig）" \
    "cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PANGOLIN_FFMPEG=OFF -DCMAKE_CXX_FLAGS=\"-include cstdint\" && make -j$(nproc) && sudo make install && sudo ldconfig" || rc_all="$RC_GATE"
  if [[ "${SLAM_REPRO_APPROVED:-0}" == "1" ]]; then
    (
      cd "$PANGOLIN_ROOT/build" 2>/dev/null || { mkdir -p "$PANGOLIN_ROOT/build" && cd "$PANGOLIN_ROOT/build"; } || exit 20
      cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
               -DBUILD_PANGOLIN_FFMPEG=OFF -DCMAKE_CXX_FLAGS="-include cstdint" || exit 20
      make -j"$(nproc)" && sudo make install && sudo ldconfig
    ) || rc_all="$RC_FAIL"
  fi
fi

# ── S1c 源码 + 两处补丁 ───────────────────────────────
hr; log "S1c ORB-SLAM3 源码 + 补丁"
if [[ "$FORCE" != "1" ]] && why="$(check_s1c)"; then
  ok "已完成，跳过（$why）"
else
  require_approval "下载 ORB-SLAM3 源码（网络）" \
    "curl -sSL -o slam-lab/src/ORB_SLAM3-master.tar.gz <codeload|ghproxy> && gzip -t && tar xzf" || rc_all="$RC_GATE"
  if [[ "${SLAM_REPRO_APPROVED:-0}" == "1" ]]; then
    warn "下载请照 references/02 三源策略手选源；下完必 gzip -t"
    if [[ -d "$ORB_ROOT" ]]; then
      sed -i 's/-std=c++11/-std=c++17/' "$ORB_ROOT/CMakeLists.txt" || rc_all="$RC_FAIL"
      sed -i 's/mnFullBAIdx++/mnFullBAIdx = !mnFullBAIdx/g' "$ORB_ROOT/src/LoopClosing.cc" || rc_all="$RC_FAIL"
      # shellcheck disable=SC2086
      sha256sum "$SLAM_ROOT/src/ORB_SLAM3-master.tar.gz" 2>/dev/null | tee "$REPRO_DIR/src.sha256"
    else
      err "源码树 $ORB_ROOT 不存在，先手工落源码再重跑本段"
      rc_all="$RC_FAIL"
    fi
  fi
fi

# ── S1d 数据集 ────────────────────────────────────────
hr; log "S1d TUM 数据集 ($SEQ)"
if [[ "$FORCE" != "1" ]] && why="$(check_s1d "$SEQ")"; then
  ok "已完成，跳过（$why）"
else
  tgz="rgbd_dataset_freiburg1_${SEQ#fr1_}.tgz"
  url="https://webshare.cvg.cit.tum.de/g/rgbd/dataset/freiburg1/$tgz"
  require_approval "下载 TUM 数据集（网络）" \
    "aria2c -c -x16 -s16 -k1M -o $tgz \"$url\"" || rc_all="$RC_GATE"
  if [[ "${SLAM_REPRO_APPROVED:-0}" == "1" ]]; then
    (
      cd "$DATASETS_DIR" || exit 20
      aria2c -c -x16 -s16 -k1M --summary-interval=30 --console-log-level=warn -o "$tgz" "$url" || exit 20
      gzip -t "$tgz" || { err "gzip 校验失败（可能被掐流）"; exit 20; }
      want="$(seq_tgz_bytes "$SEQ")"; got="$(stat -c%s "$tgz")"
      [[ "$want" == "$got" ]] || { err "字节数不符 期望 $want 实得 $got"; exit 20; }
      tar -xzf "$tgz"
    ) || rc_all="$RC_FAIL"
  fi
fi

hr
[[ "$rc_all" == "0" ]] && ok "S1 全清" || warn "S1 未全清（rc=$rc_all）"
exit "$rc_all"
