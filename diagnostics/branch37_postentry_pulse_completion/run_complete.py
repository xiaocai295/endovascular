#!/usr/bin/env python
"""运行 51→116 最小补充验证：固定前缀 + 原 4 次脉冲 + 冻结成功判据。

与历史 run_validated.py 的唯一差别：
  - build_policy 换成 PulseCompletePolicy（arc51>=10.4 只做进展标记）；
  - 额外输出 <case>.complete.json（每步几何、每次脉冲、成功/安全事件）。
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
PV = os.path.join(ROOT, "diagnostics", "branch37_postentry_final_validation")
for p in (OLD, PV, HERE):
    if p not in sys.path:
        sys.path.insert(0, p)

import run_case_complete as R  # noqa: E402
import instrumented as INS  # noqa: E402
from controllers_complete import PulseCompletePolicy  # noqa: E402

POLICY = None


def _build(args):
    global POLICY
    POLICY = PulseCompletePolicy(args)
    return POLICY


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
    R.build_policy = _build
    R.main()

    case_id = _arg("--case-id", "unknown")
    out_dir = _arg("--out-dir", os.path.join(HERE, "trajectories"))
    INS.save_sidecar(os.path.join(out_dir, f"{case_id}.mechanics.npz"))
    if POLICY is not None:
        os.environ["COMPLETE_CASE"] = case_id
        import json
        jpath = os.path.join(out_dir, f"{case_id}.json")
        stopped_by = None
        if os.path.exists(jpath):
            stopped_by = json.load(open(jpath, encoding="utf-8")).get("stopped_by")
        with open(os.path.join(out_dir, f"{case_id}.complete.json"), "w",
                  encoding="utf-8") as f:
            json.dump(POLICY.export(stopped_by=stopped_by), f, indent=1,
                      ensure_ascii=False)


if __name__ == "__main__":
    main()
