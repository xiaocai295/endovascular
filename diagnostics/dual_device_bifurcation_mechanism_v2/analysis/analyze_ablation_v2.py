"""v2 B/D 小回撤消融分析（与 v1 的 A/C 组对照）。

复用 `rebuild_mech_summary.build_windows/seg_metrics`（按 mode 序列重建段与窗口），
但只读 v2 的 run，并对齐"同一起点、同一推进窗口"。

输出 analysis/ablation_v2.{json,md}
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "analysis"))
for _p in (ROOT, ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
           ROOT / "diagnostics/multi_path_long_range_validation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import rebuild_mech_summary as RB          # noqa: E402

TASK = HERE / "tasks/task_A_branch_137.json"
PAIRS = [("V2_B2", "B_small_retract_only"), ("V2_D2", "D_small_retract_roll")]


def run_metrics(run: Path, spec, grp) -> Dict:
    d = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in d["records"] if int(r["step"]) >= 0]
    segs, marks = RB.build_windows(recs)
    out = {"run": run.name, "stop": d["summary"].get("stop_reason"),
           "steps": d["summary"].get("n_env_steps"),
           "arc": d["summary"].get("max_safe_arc_mm"),
           "min_gap": d["summary"].get("min_surface_gap_all_substeps_mm"),
           "below_tol": d["summary"].get("n_substeps_below_minus_tol"),
           "segments": [], "trials": []}
    for k, s in enumerate(segs):
        m = RB.seg_metrics(recs, s["i0"], s["i1"], spec, grp)
        m["seg_index"] = k
        m["kind"] = s["tag"]
        out["segments"].append(m)
    for i in range(len(marks) - 1):
        a, b = marks[i], marks[i + 1]
        m = RB.seg_metrics(recs, a["i"], b["i"], spec, grp)
        inner = [x for x in out["segments"]
                 if a["i"] <= segs[x["seg_index"]]["i0"]
                 and segs[x["seg_index"]]["i1"] <= b["i"]]
        # 逐步归属（闭合）
        buckets = {"roll": 0.0, "push": 0.0, "retract": 0.0, "zero": 0.0}
        lt_prev = None
        for k in range(a["i"], b["i"] + 1):
            pk = RB.parse_mode(recs[k].get("mode"))["tag"]
            pr = grp["b153"].project(np.asarray(recs[k]["tip_pos_mm"], float))
            lt = float(pr["depth_mm"])
            if lt_prev is not None:
                dv = lt - lt_prev
                if pk == "roll":
                    buckets["roll"] += dv
                elif pk == "push":
                    buckets["push"] += dv
                elif pk == "retract_material":
                    buckets["retract"] += dv
                else:
                    buckets["zero"] += dv
            lt_prev = lt
        m.update({"label": a["label"], "kinds": [x["kind"] for x in inner],
                  "parts": {k2: round(v2, 4) for k2, v2 in buckets.items()},
                  "closure": round(m["dl_T"] - sum(buckets.values()), 6),
                  "terms": [{"kind": x["kind"], "steps": x["n_steps"],
                             "expo0": x["expo0"], "dx_w": x["dx_w"],
                             "dl_T": x["dl_T"]} for x in inner]})
        out["trials"].append(m)
    return out


def main() -> None:
    task = json.loads(TASK.read_text())
    spec, grp = RB.j2_geoms(task)
    res = []
    for name, label in PAIRS:
        run = HERE / "runs" / name
        if not (run / "run_nav.json").exists():
            print(f"skip {name}")
            continue
        r = run_metrics(run, spec, grp)
        r["group"] = label
        res.append(r)
    (HERE / "analysis/ablation_v2.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    lines = ["# v2 B/D 小回撤消融（自动生成）", "",
             "| run | 组 | stop | 步 | 段序列 | 窗口 Δl_T | roll | push | retract | zero | 残差 |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in res:
        for t in r["trials"]:
            lines.append(
                f"| {r['run']} | {r['group']} | {r['stop']} | {r['steps']} | "
                f"{'->'.join([k for k in t['kinds'] if k != 'mark'])} | {t['dl_T']} | "
                f"{t['parts']['roll']} | {t['parts']['push']} | {t['parts']['retract']} | "
                f"{t['parts']['zero']} | {t['closure']} |")
    lines += ["", "## 段明细", "",
              "| run | seg | kind | 步 | 起点 l_e | Δs_w | Δl_T | Δx_w | 段末 d_T | 自由段转角 | 最低间隙 |",
              "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in res:
        for s in r["segments"]:
            lines.append(
                f"| {r['run']} | {s['seg_index']} | {s['kind']} | {s['n_steps']} | "
                f"{s['expo0']} | {s['ds_w']} | {s['dl_T']} | {s['dx_w']} | {s['d_T1']} | "
                f"{'-' if s['free_turn'] is None else round(s['free_turn'])} | {s['min_gap']} |")
    (HERE / "analysis/ablation_v2.md").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
