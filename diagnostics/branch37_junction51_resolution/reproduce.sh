#!/usr/bin/env bash
# 复现 49→51 分叉定位、控制器消融与条件恢复实验。
# 前置：Xvfb :99；从 endovascular/ 根目录运行。
# 注意：run_manifest.csv 会从 trajectories/ 重建；从零复现时先清空
#   trajectories/ 与 raw_logs/（不要删除 invalid_*，它们是审计证据）。
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source activate.sh
export DISPLAY=:99
D=diagnostics/branch37_junction51_resolution
OLD=diagnostics/branch37_scripted_feasibility

echo "== D0 offline audit (no simulation) =="
python -u "$D/d0_audit.py"
python -u "$D/build_lcp_timeline.py"

echo "== D1: 3 short marker replays (old runner, preserves C0) =="
python -u "$OLD/run_suite.py" --cases "$D/specs/d1.json" \
  --out-dir "$D/trajectories" --log-dir "$D/raw_logs" \
  --manifest "$D/run_manifest.csv" --workers 3
python -u "$D/d1_analysis.py"
python -u "$D/build_lcp_timeline.py"

echo "== D2: C0/C1/C2 x 3 initial phases (faithful v3 runner) =="
python -u "$D/run_suite_v2.py" --cases "$D/specs/d2.json" --workers 9 \
  --runner "$D/run_case_v3.py"
python -u "$D/analyze_ablation.py"

echo "== D3: conditional recovery (only if D2 has no 51 entry) =="
python -u "$D/run_suite_v2.py" --cases "$D/specs/d3.json" --workers 6 \
  --runner "$D/run_case_v3.py"
python -u "$D/analyze_ablation.py"
python -u "$D/analyze_catheter_v2.py"

echo "== rebuild manifest + LCP timeline + figures =="
python -u "$D/build_manifest.py"
python -u "$D/build_lcp_timeline.py"
python -u "$D/make_figures.py"
echo "done"
