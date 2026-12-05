#!/usr/bin/env bash
# 运行本轮允许的离线测试（不启动 SOFA、不写历史 run 目录）。
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
PY="${PYTHON:-/data1/wangtao/envs/rl_sim/bin/python}"
OUT="$ROOT/diagnostics/engineering_consolidation_v1/logs"
mkdir -p "$OUT"
cd "$ROOT"
export PYTHONPATH="$ROOT/repositories/stEVE:$ROOT/repositories/stEVE_bench:$ROOT/repositories/stEVE_rl:$ROOT"

run() {
  local name="$1"; shift
  echo "=== $name ==="
  timeout 900 "$PY" "$@" 2>&1 | tee "$OUT/$name.log" | tail -4
  echo "[exit] $name=${PIPESTATUS[0]}"
}

run consolidation diagnostics/engineering_consolidation_v1/tests/test_consolidation.py
run tal_v31 diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v31_exit_adjust.py
run tal_v32 diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v32_accounting.py
run tal_v33 diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v33_guide.py
run tal_v3_regression diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v3_regression.py
run frozen_baseline diagnostics/engineering_consolidation_v1/tools/frozen_baseline_check.py
