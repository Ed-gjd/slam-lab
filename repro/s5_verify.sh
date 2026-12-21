#!/usr/bin/env bash
# s5_verify.sh —— S5 验证：三道硬门 + 精度分档 → verdict.md（草稿，永远留盖章空行）
# 退出码: 0 绿 · 30 黄 · 40 红

set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=/dev/null
source "$HERE/repro.env"; source "$HERE/repro-lib.sh"

SEQ="$DEFAULT_SEQ"; RUN_ID="$DEFAULT_RUN_ID"; FORCE=0
while [[ $# -gt 0 ]]; do case "$1" in
  --seq) SEQ="$2"; shift 2;; --run-id) RUN_ID="$2"; shift 2;; --force) FORCE=1; shift;;
  *) err "未知参数: $1"; exit 2;; esac; done

RD="$(run_dir "$SEQ" "$RUN_ID")"
hr; log "S5 验证（$SEQ）"

[[ -s "$RD/evo_ape.log" ]] || { err "缺 $RD/evo_ape.log → 先跑 s4"; exit "$RC_FAIL"; }

# ── 取数 ──────────────────────────────────────────────
rmse="$(awk '/^[[:space:]]*rmse[[:space:]]/ {print $2; exit}' "$RD/evo_ape.log")"
[[ -n "$rmse" ]] || { err "解析不到 rmse"; exit "$RC_FAIL"; }

ASSOC_N="$(assoc_lines "$SEQ")"
matched="$(grep -oE 'Found [0-9]+ of max\. [0-9]+' "$RD/evo_ape.log" | head -1 | awk '{print $2}')"
[[ -n "$matched" ]] || matched="$ASSOC_N"

traj="$(traj_window "$RD/CameraTrajectory.txt")"
t0="${traj%% *}"; t1="${traj##* }"
gw="$(gt_window "$SEQ")"; g0="${gw%% *}"; g1="${gw##* }"

# ── 三道硬门 ──────────────────────────────────────────
g1_ok=✗; cov="$(awk -v m="$matched" -v a="$ASSOC_N" 'BEGIN{printf "%.3f", (a>0)?m/a:0}')"
fcmp "$cov" ">=" "$G1_MIN_COVERAGE" && g1_ok=✓

g2_ok=✗
fcmp "$rmse" ">=" "$G2_RMSE_MIN" && fcmp "$rmse" "<=" "$G2_RMSE_MAX" && g2_ok=✓

g3_ok=✗
lo="$(fsub "$g0" "$G3_TS_TOL")"   # 必须走 fsub/fadd：awk print 对大数退化成科学计数法
hi="$(fadd "$g1" "$G3_TS_TOL")"
fcmp "$t0" ">=" "$lo" && fcmp "$t1" "<=" "$hi" && g3_ok=✓

# ── 精度分档 ──────────────────────────────────────────
base="$(seq_baseline_cm "$SEQ")"
rmse_cm="$(awk -v r="$rmse" 'BEGIN{printf "%.2f", r*100}')"
ratio="$(awk -v r="$rmse_cm" -v b="$base" 'BEGIN{printf "%.2f", (b>0)?r/b:0}')"
if fcmp "$ratio" "<=" "$RATIO_GREEN"; then grade="绿"; gcolor="复现成功（草稿）"; rc="$RC_OK"
elif fcmp "$ratio" "<=" "$RATIO_YELLOW"; then grade="黄"; gcolor="量级一致，待人判"; rc="$RC_YELLOW"
else grade="红"; gcolor="复现失败，须排查"; rc="$RC_RED"; fi

# 偏优可疑
susp=""
if fcmp "$rmse" "<" "0.005" && fcmp "$cov" "<" "0.96"; then
  susp="⚠ 偏优可疑：RMSE 异常低而覆盖率卡线，多半是帧数太少凑出来的，不直接判绿。"
fi

# 任一门不过 → 直接判红
hard_fail=""
[[ "$g1_ok$g2_ok$g3_ok" != "✓✓✓" ]] && { hard_fail="⛔ 硬门未全过 → 结论强制降为【复现失败，须排查】"; rc="$RC_RED"; grade="红"; gcolor="复现失败，须排查"; }

# 旁证
rpe_note="未采"
if [[ -s "$RD/evo_rpe.log" ]]; then
  r="$(awk '/^[[:space:]]*rmse[[:space:]]/ {print $2; exit}' "$RD/evo_rpe.log")"
  [[ -n "$r" ]] && rpe_note="$(awk -v x="$r" 'BEGIN{printf "%.1f", x*1000}') mm/步（基线 5.8）"
fi

# ── 落判决书草稿 ──────────────────────────────────────
TS="$(date '+%Y-%m-%d %H:%M:%S')"
cat > "$RD/verdict.md" <<EOF
# 复现判决书（草稿）—— $SEQ @ $TS

> run-id: \`$RUN_ID\` ｜ 目录: \`slam-lab/runs/$SEQ/$RUN_ID/\`（Win: \`slam-lab\\runs\\$SEQ\\$RUN_ID\\\`）

## 三道硬门

| 门 | 实测 | 判据 | 结果 |
|---|---|---|---|
| G1 覆盖率 | $matched/$ASSOC_N = $cov | ≥ $G1_MIN_COVERAGE | $g1_ok |
| G2 量级 | RMSE = ${rmse} m | 在 [${G2_RMSE_MIN}, ${G2_RMSE_MAX}] m | $g2_ok |
| G3 序列一致 | ts 窗 $t0 – $t1 | ⊆ [$g0, $g1] ±${G3_TS_TOL}s | $g3_ok |

$hard_fail

## 精度分档

RMSE 实测 ${rmse_cm} cm ÷ 基线 ${base} cm = ratio **${ratio}** → **$grade**（$gcolor）

$susp

## 旁证

- 单帧耗时：见 \`run.log\`（基线 16 ms/帧）
- RPE：$rpe_note

## 判决草稿

**草案结论：$gcolor**

> ⚠️ 门禁归人：本结论为 AI 备菜，须人工复核后盖章。
> 基线 ${base} cm 是**单次运行（N=1）实测值**，阈值是**暂定值**。
> 建议连跑 3 次收方差后再收紧阈值，并把 3 次结果一起入档。

盖章人：____________________    日期：____________________
EOF

hr
cat "$RD/verdict.md"
hr
log "已落：$RD/verdict.md（Win: slam-lab\\runs\\$SEQ\\$RUN_ID\\verdict.md）"
warn "判决书为草稿，待人盖章（硬禁 #2：不许自盖章）"
exit "$rc"
