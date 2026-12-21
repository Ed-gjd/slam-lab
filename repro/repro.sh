#!/usr/bin/env bash
# repro.sh —— slam-repro 调度器
#
# 用法:
#   ./repro.sh status [--seq fr1_xyz] [--run-id default]
#   ./repro.sh all    [--seq fr1_desk] [--force]
#   ./repro.sh s3     [--seq fr1_xyz] [--yaml <path>] [--force]
#
# 退出码: 0 成功/幂等跳过 · 10 报批闸拦下 · 20 执行失败 · 30 S5判黄 · 40 S5判红

set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$HERE/repro.env"
# shellcheck source=/dev/null
source "$HERE/repro-lib.sh"

# ── 参数解析 ──────────────────────────────────────────
CMD="${1:-status}"; shift || true
SEQ="$DEFAULT_SEQ"; RUN_ID="$DEFAULT_RUN_ID"; YAML=""; FORCE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --seq)    SEQ="$2"; shift 2 ;;
    --run-id) RUN_ID="$2"; shift 2 ;;
    --yaml)   YAML="$2"; shift 2 ;;
    --force)  FORCE=1; shift ;;
    -h|--help)
      sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'
      exit 0 ;;
    *) err "未知参数: $1"; exit 2 ;;
  esac
done

export SEQ RUN_ID YAML FORCE

# --force 透传（注意不能用 ${FORCE:+--force}：FORCE=0 时也会展开）
FARG=(); [[ "$FORCE" == "1" ]] && FARG=(--force)

# ── 幂等包装 ──────────────────────────────────────────
# run_stage <段名> <谓词函数> <执行脚本> [谓词参数...]
run_stage() {
  local name="$1" pred="$2" script="$3"; shift 3
  hr; log "【$name】"
  if [[ "$FORCE" != "1" ]]; then
    local why
    if why="$($pred "$@" 2>/dev/null)"; then
      ok "$name 已完成，跳过（$why）"
      return "$RC_OK"
    fi
  fi
  log "$name 未完成 → 执行"
  bash "$script" --seq "$SEQ" --run-id "$RUN_ID"
  local rc=$?
  case "$rc" in
    0)   ok "$name 完成" ;;
    10)  warn "$name 被报批闸拦下（见上方待批命令）" ;;
    *)   err  "$name 失败（rc=$rc）" ;;
  esac
  return "$rc"
}

# ── 主分派 ────────────────────────────────────────────
case "$CMD" in
  status)
    status_table "$SEQ" "$RUN_ID"
    exit "$RC_OK"
    ;;

  s1)  bash "$HERE/s1_fetch.sh" --seq "$SEQ" --run-id "$RUN_ID" "${FARG[@]}"; exit $? ;;
  s2)  bash "$HERE/s2_build.sh" --seq "$SEQ" --run-id "$RUN_ID" "${FARG[@]}"; exit $? ;;
  s3)  bash "$HERE/s3_run.sh"   --seq "$SEQ" --run-id "$RUN_ID" ${YAML:+--yaml "$YAML"} "${FARG[@]}"; exit $? ;;
  s4)  bash "$HERE/s4_eval.sh"  --seq "$SEQ" --run-id "$RUN_ID" "${FARG[@]}"; exit $? ;;
  s5)  bash "$HERE/s5_verify.sh" --seq "$SEQ" --run-id "$RUN_ID" "${FARG[@]}"; exit $? ;;

  all)
    log "== slam-repro 全链（幂等） =="
    status_table "$SEQ" "$RUN_ID"
    rc="$RC_OK"
    run_stage "S1 下载" check_s1a "$HERE/s1_fetch.sh" || rc=$?
    [[ "$rc" == "10" ]] && { warn "S1 需报批，全链中止"; exit "$RC_GATE"; }
    run_stage "S2 编译" check_s2  "$HERE/s2_build.sh"  || rc=$?
    [[ "$rc" == "20" ]] && exit "$RC_FAIL"
    run_stage "S3 演示" check_s3  "$HERE/s3_run.sh" "$SEQ" "$RUN_ID" || rc=$?
    [[ "$rc" != "0" ]] && exit "$RC_FAIL"
    run_stage "S4 评估" check_s4  "$HERE/s4_eval.sh" "$SEQ" "$RUN_ID" || rc=$?
    [[ "$rc" != "0" ]] && exit "$RC_FAIL"
    bash "$HERE/s5_verify.sh" --seq "$SEQ" --run-id "$RUN_ID"
    exit $?
    ;;

  *) err "未知子命令: $CMD"; exit 2 ;;
esac
