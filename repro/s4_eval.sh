#!/usr/bin/env bash
# s4_eval.sh —— S4 评估：evo_ape（主）+ evo_rpe（旁证）。只出数字，不下结论。

set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$HERE/repro.env"; source "$HERE/repro-lib.sh"

SEQ="$DEFAULT_SEQ"; RUN_ID="$DEFAULT_RUN_ID"; FORCE=0
while [[ $# -gt 0 ]]; do case "$1" in
  --seq) SEQ="$2"; shift 2;; --run-id) RUN_ID="$2"; shift 2;; --force) FORCE=1; shift;;
  *) err "未知参数: $1"; exit 2;; esac; done

RD="$(run_dir "$SEQ" "$RUN_ID")"
hr; log "S4 评估（$SEQ）"

if [[ "$FORCE" != "1" ]] && why="$(check_s4 "$SEQ" "$RUN_ID")"; then
  ok "已完成，跳过（$why）"; exit "$RC_OK"
fi

[[ -s "$RD/CameraTrajectory.txt" ]] || { err "缺 $RD/CameraTrajectory.txt → 先跑 s3"; exit "$RC_FAIL"; }

if [[ ! -x "$EVO_APE" ]]; then
  require_approval "安装 evo（pip）" \
    "pip3 install --user --break-system-packages evo --index-url https://pypi.tuna.tsinghua.edu.cn/simple" || exit "$RC_GATE"
  pip3 install --user --break-system-packages evo --index-url https://pypi.tuna.tsinghua.edu.cn/simple || exit "$RC_FAIL"
fi

GT="$(gt_file "$SEQ")"
[[ -f "$GT" ]] || { err "真值不存在: $GT"; exit "$RC_FAIL"; }

(
  cd "$RD" || exit 20

  # ⚠ evo v1.37.1 起「默认不出图」，`--no_plot` 这个旗标已不存在（传了直接 argparse 报错）。
  #    无显示环境（WSL）什么都不用加；要图才加 -p。别照抄旧文档。
  hr; log "  ▸ evo_ape（-a = SE(3) Umeyama 对齐，无尺度）"
  "$EVO_APE" tum "$GT" CameraTrajectory.txt -a --t_max_diff 0.02 \
      --save_results ape.zip 2>&1 | tee evo_ape.log

  hr; log "  ▸ evo_rpe（旁证，每步相对误差）"
  if [[ -x "$EVO_RPE" ]]; then
    "$EVO_RPE" tum "$GT" CameraTrajectory.txt -a --t_max_diff 0.02 --delta 1 --delta_unit f \
        --save_results rpe.zip 2>&1 | tee evo_rpe.log || warn "evo_rpe 未跑成功（旁证可缺）"
  else
    warn "evo_rpe 不在 $EVO_RPE，跳过旁证"
  fi
) || { err "evo 执行失败（WSL 无显示不用加任何旗标；-p 才会开图窗）"; exit "$RC_FAIL"; }

if grep -qi "rmse" "$RD/evo_ape.log"; then
  hr; ok "S4 完成 —— RMSE 已出，见 $RD/evo_ape.log"
  exit "$RC_OK"
fi
err "evo_ape.log 里没抓到 rmse —— 看日志（常见：漏 --t_max_diff 导致帧对不上）"
exit "$RC_FAIL"
