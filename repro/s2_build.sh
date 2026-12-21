#!/usr/bin/env bash
# s2_build.sh —— S2 编译：DBoW2 → g2o → Sophus → 词表 → 主工程
# 顺序不可换。无 sudo，故不过报批闸。

set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$HERE/repro.env"; source "$HERE/repro-lib.sh"

SEQ="$DEFAULT_SEQ"; RUN_ID="$DEFAULT_RUN_ID"; FORCE=0; JOBS="$(nproc)"
while [[ $# -gt 0 ]]; do case "$1" in
  --seq) SEQ="$2"; shift 2;; --run-id) RUN_ID="$2"; shift 2;; --force) FORCE=1; shift;;
  --jobs) JOBS="$2"; shift 2;;
  *) err "未知参数: $1"; exit 2;; esac; done

hr; log "S2 编译（ORB-SLAM3）"
if [[ "$FORCE" != "1" ]] && why="$(check_s2)"; then
  ok "已完成，跳过（$why）"; exit "$RC_OK"
fi

[[ -d "$ORB_ROOT" ]] || { err "源码树不存在: $ORB_ROOT"; exit "$RC_FAIL"; }

# 前置：两处补丁必须先落地，否则必然编译失败
why="$(check_s1c)" || { err "S1c 未就绪（$why）→ 先跑 s1"; exit "$RC_FAIL"; }

build_sub() {  # $1=子目录(相对 ORB_ROOT)  $2=额外 cmake 旗标
  local sub="$1" extra="${2:-}"
  log "  ▸ $sub"
  (
    cd "$ORB_ROOT/$sub" || exit 20
    mkdir -p build && cd build || exit 20
    # shellcheck disable=SC2086
    cmake .. -DCMAKE_BUILD_TYPE=Release $extra || exit 20
    [[ "$extra" == *BUILD_TESTS=OFF* ]] && exit 0   # Sophus 只头文件，不 make
    make -j"$JOBS" || exit 20
  ) || return 20
}

hr; build_sub "Thirdparty/DBoW2" "" || { err "DBoW2 编译失败"; exit "$RC_FAIL"; }
hr; build_sub "Thirdparty/g2o"   "" || { err "g2o 编译失败"; exit "$RC_FAIL"; }
hr; build_sub "Thirdparty/Sophus" "-DBUILD_TESTS=OFF" || { err "Sophus 配置失败"; exit "$RC_FAIL"; }

hr; log "词表解压"
if [[ -f "$ORB_ROOT/Vocabulary/ORBvoc.txt" ]]; then
  ok "ORBvoc.txt 已在"
else
  ( cd "$ORB_ROOT/Vocabulary" && tar -xf ORBvoc.txt.tar.gz ) || { err "词表解压失败"; exit "$RC_FAIL"; }
fi

hr; log "主工程"
(
  cd "$ORB_ROOT" || exit 20
  mkdir -p build && cd build || exit 20
  cmake .. -DCMAKE_BUILD_TYPE=Release || exit 20
  make -j"$JOBS" || exit 20
) || { err "主工程编译失败（查 references/01 五坑）"; exit "$RC_FAIL"; }

hr
if why="$(check_s2)"; then
  ok "S2 完成（$why）"
  # 补一条动态链接健全性检查
  if ldd "$ORB_ROOT/Examples/RGB-D/rgbd_tum" 2>/dev/null | grep -qi "not found"; then
    warn "ldd 报 not found —— 检查 libORB_SLAM3.so 是否在库搜索路径"
  else
    ok "ldd 无 not found"
  fi
  exit "$RC_OK"
fi
err "S2 跑完但判据未过：$why"
exit "$RC_FAIL"
