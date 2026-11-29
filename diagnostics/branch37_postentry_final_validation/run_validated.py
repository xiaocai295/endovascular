#!/usr/bin/env python
"""运行带只读仪表化的 case：修正速度记录 + 接触/梁形态侧车文件。

用法与 run_case.py 相同；若设置 PROBE_MODE，则使用 ReplayThenProbePolicy。
输出仍写到 --out-dir，但本脚本用于 diagnostics_validated/ 下的新目录，
不覆盖历史 NPZ。
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
sys.path.insert(0, HERE)

import run_case as R  # noqa: E402
import instrumented as INS  # noqa: E402
from controllers_probe import ReplayThenProbePolicy  # noqa: E402
from controllers_train import PulseTrainPolicy  # noqa: E402


def _arg(name, default=None):
    argv = sys.argv
    if name in argv:
        i = argv.index(name)
        if i + 1 < len(argv):
            return argv[i + 1]
    return default


def main():
    INS.reset_log()
    R.L.read_state = INS.read_state_validated
    R.L.contact_counts = INS.contact_counts_instrumented
    if os.environ.get("TRAIN_REF"):
        R.build_policy = lambda args: PulseTrainPolicy(args)
    elif os.environ.get("PROBE_MODE"):
        R.build_policy = lambda args: ReplayThenProbePolicy(args)
    R.main()
    case_id = _arg("--case-id", "unknown")
    out_dir = _arg("--out-dir", os.path.join(HERE, "trajectories"))
    INS.save_sidecar(os.path.join(out_dir, f"{case_id}.mechanics.npz"))


if __name__ == "__main__":
    main()
