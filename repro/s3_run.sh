#!/usr/bin/env bash
# s3_run.sh —— S3 演示：在受控 run 目录里跑 rgbd_tum，产出轨迹
#
# 关键：产物文件名是硬编码相对路径（写到 cwd），所以必须先 cd 进 run 目录。
# 幂等判据绑序列身份（F8 防线），不接受裸存在性。

set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$HERE/repro.env"; source "$HERE/repro-lib.sh"

SEQ="$DEFAULT_SEQ"; RUN_ID="$DEFAULT_RUN_ID"; YAML=""; FORCE=0
while [[ $# -gt 0 ]]; do case "$1" in
  --seq) SEQ="$2"; shift 2;; --run-id) RUN_ID="$2"; shift 2;;
  --yaml) YAML="$2"; shift 2;; --force) FORCE=1; shift;;
  *) err "未知参数: $1"; exit 2;; esac; done

RD="$(run_dir "$SEQ" "$RUN_ID")"
hr; log "S3 演示（$SEQ → $RD）"

if [[ "$FORCE" != "1" ]] && why="$(check_s3 "$SEQ" "$RUN_ID")"; then
  ok "已完成，跳过（$why）"; exit "$RC_OK"
fi

why="$(check_s2)" || { err "S2 未就绪（$why）→ 先跑 s2"; exit "$RC_FAIL"; }

YAML="${YAML:-$ORB_ROOT/$DEFAULT_YAML_REL}"
[[ -f "$YAML" ]] || { err "yaml 不存在: $YAML"; exit "$RC_FAIL"; }
case "$(basename "$YAML")" in
  *noloop*) err "TUM1-noloop.yaml 是雷区（loopClosing:0 第一帧段错误，记录本坑#8）"; exit "$RC_FAIL";;
esac

ASSOC="$(assoc_file "$SEQ")"
mkdir -p "$RD" || exit "$RC_FAIL"

log "  yaml        : $YAML"
log "  数据集      : $(seq_dir "$SEQ")"
log "  association : $ASSOC"
log "  ── 开跑（rc=139 属已知无害退出崩，产物已落完）──"

(
  cd "$RD" || exit 20
  # 防串台：进目录先清掉可能残留的同名旧文件
  rm -f CameraTrajectory.txt KeyFrameTrajectory.txt
  set +e
  "$ORB_ROOT/Examples/RGB-D/rgbd_tum" \
    "$ORB_ROOT/Vocabulary/ORBvoc.txt" "$YAML" "$(seq_dir "$SEQ")" "$ASSOC" 2>&1 | tee run.log
  rc="${PIPESTATUS[0]}"
  set -e
  echo "$rc" > run.rc
  exit 0
)

rc="$(cat "$RD/run.rc" 2>/dev/null || echo '?')"
log "  rgbd_tum 退出码 = $rc"
case "$rc" in
  0|139) ok "退出码属正常范围（139=已知无害）" ;;
  *)     warn "退出码 $rc 既非 0 也非 139，请看 run.log（但产物可能已落，继续校验）" ;;
esac

# ── 真判据：轨迹行数 + 序列身份 ──
if ! tw="$(traj_window "$RD/CameraTrajectory.txt")"; then
  err "未生成 CameraTrajectory.txt —— 看 $RD/run.log"
  exit "$RC_FAIL"
fi
n="$(wc -l < "$RD/CameraTrajectory.txt" | tr -d ' ')"
a="$(assoc_lines "$SEQ")"
lo="$(awk -v a="$a" 'BEGIN{printf "%d", a*0.95}')"
hi="$(awk -v a="$a" 'BEGIN{printf "%d", a*1.05}')"
log "  轨迹 $n 行（期望 $lo–$hi，即 $a 帧的 ±5%）"
if fcmp "$n" "<" "$lo" || fcmp "$n" ">" "$hi"; then
  warn "行数越界：跟踪可能大面积丢失，看 run.log 里 [L4] 行"
fi

if why="$(check_s3 "$SEQ" "$RUN_ID")"; then
  hr; ok "S3 完成（$why）"
  log "  Win 路径: slam-lab\\runs\\$SEQ\\$RUN_ID\\"
  exit "$RC_OK"
fi
err "S3 判据未过：$why"
exit "$RC_FAIL"
