"""按控制模式分段统计（机制分解）：把一次 run 拆成连续同模式段，逐段给
ds_w / dl_T / dd_T / dx_w / dx_c / d_expo / eta_s / eta_T / min_gap。

用途：把“回撤 / 滚转 / 重推 / 导管后置”各自对尖端真实推进的贡献分开，
不把组合效果归因于单一动作（任务 §5.2 的严格要求）。
"""
from __future__ import annotations

import json
import sys
from collections import OrderedDict
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "analysis"))
for _p in (ROOT, ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from entry_eval import junction_geoms                      # noqa: E402
from mech_metrics import step_table                        # noqa: E402

TASK = ROOT / "diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json"


def segments(rows, lo, hi):
    segs = []
    cur = None
    for r in rows:
        if r["step"] < lo or r["step"] > hi:
            continue
        key = (r["mode"] or "-")
        if cur is None or cur["mode"] != key:
            if cur is not None:
                segs.append(cur)
            cur = {"mode": key, "i0": rows.index(r), "i1": rows.index(r)}
        else:
            cur["i1"] = rows.index(r)
    if cur is not None:
        segs.append(cur)
    out = []
    for s in segs:
        a, b = rows[s["i0"]], rows[s["i1"]]
        dxw = b["x_w"] - a["x_w"]
        dxc = b["x_c"] - a["x_c"]
        dlT = (None if (a["l_T"] is None or b["l_T"] is None) else b["l_T"] - a["l_T"])
        gaps = [r["min_gap"] for r in rows[s["i0"]:s["i1"] + 1] if r["min_gap"] is not None]
        out.append(OrderedDict([
            ("mode", s["mode"]), ("steps", f"{a['step']}-{b['step']}"),
            ("n", s["i1"] - s["i0"] + 1),
            ("s_w", f"{a['s_w']:.2f}->{b['s_w']:.2f}"), ("ds_w", round(b["s_w"] - a["s_w"], 3)),
            ("l_T", f"{'-' if a['l_T'] is None else round(a['l_T'],2)}"
                    f"->{'-' if b['l_T'] is None else round(b['l_T'],2)}"),
            ("dl_T", None if dlT is None else round(dlT, 3)),
            ("dx_w", round(dxw, 3)), ("dx_c", round(dxc, 3)),
            ("expo", f"{a['expo']:.2f}->{b['expo']:.2f}"),
            ("s_c", f"{a['s_c']:.2f}->{b['s_c']:.2f}"),
            ("eta_s", None if dxw < 0.10 else round((b["s_w"] - a["s_w"]) / dxw, 2)),
            ("eta_T", None if (dxw < 0.10 or dlT is None) else round(dlT / dxw, 2)),
            ("min_gap", None if not gaps else round(min(gaps), 4)),
        ]))
    return out


def main() -> None:
    task = json.loads(TASK.read_text())
    geoms = junction_geoms(task)
    run = Path(sys.argv[1]) if len(sys.argv) > 1 else \
        ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal"
    if not run.is_absolute():
        run = ROOT / run
    lo = int(sys.argv[2]) if len(sys.argv) > 2 else 170
    hi = int(sys.argv[3]) if len(sys.argv) > 3 else 270
    rows = step_table(run, task, geoms)
    segs = segments(rows, lo, hi)
    keys = ["mode", "steps", "n", "s_w", "ds_w", "l_T", "dl_T", "dx_w", "dx_c",
            "expo", "s_c", "eta_s", "eta_T", "min_gap"]
    print("\t".join(keys))
    for s in segs:
        print("\t".join("" if s[k] is None else str(s[k]) for k in keys))


if __name__ == "__main__":
    main()
