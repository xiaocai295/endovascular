#!/usr/bin/env bash
# 复现 branch_37 脚本可达性实验。
#
# 前置：
#   - Xvfb :99 已启动（SOFA 需要 GL 上下文）
#   - 从 endovascular/ 根目录运行
#
# 注意：run_suite.py 会追加写入 run_manifest.csv。若要从零复现，先备份/清空
#   trajectories/、raw_logs/、run_manifest.csv、entry_summary.*、case_summary.csv。
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/../.."
source activate.sh
export DISPLAY=:99

D=diagnostics/branch37_scripted_feasibility

echo "== freeze config =="
python "$D/make_config.py"

echo "== G0-A (3 non-MP cold starts) + G0-B (MP) =="
python -u "$D/run_suite.py" --cases "$D/specs/g0.json" --workers 4

echo "== G0 analysis (repeatability / MP / safety) =="
python -u "$D/analyze_g0.py"

echo "== G1: no-recovery steering baseline, 3 seeds =="
python -u "$D/run_suite.py" --cases "$D/specs/g1_steer.json" --workers 3

echo "== G1: pure-push phase scan (no steering) =="
python -u "$D/run_suite.py" --cases "$D/specs/g1_purephase.json" --workers 4

echo "== G1: cold-start repeats of the successful seed-2 run =="
python -u "$D/run_suite.py" --cases "$D/specs/g1_repeat.json" --workers 2

echo "== G2: second-junction phase scan =="
python -u "$D/run_suite.py" --cases "$D/specs/g2_j2.json" --workers 8

echo "== G2: 49->51 junction phase scan =="
python -u "$D/run_suite.py" --cases "$D/specs/g2_j3.json" --workers 8

echo "== G2: full-path attempts =="
python -u "$D/run_suite.py" --cases "$D/specs/g2_full.json" --workers 4

echo "== LCP localisation (step markers) =="
python -u "$D/run_suite.py" --cases "$D/specs/lcp_markers.json" --workers 3

echo "== offline entry / overfeed / catheter analysis =="
python -u "$D/analyze_entries.py"
python -u "$D/analyze_catheter.py"
python -u "$D/analyze_lcp.py"
python -u "$D/make_manifest.py"

echo "== figures =="
python -u "$D/make_figures.py"

echo "done"
