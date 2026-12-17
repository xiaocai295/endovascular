"""回撤后候选起点的真实空间状态（计划书 §7.2 / Q3）。

对 v3 的 35 个“零目标深度增量”候选，逐候选计算：
- 候选开始时的尖端到分岔点 3D 距离；
- 目标支局部深度、目标支距离、该处管腔半径、是否在走廊内；
- 是否处于有效选支区；
- 候选期间的材料进给与真实弧长变化（窗口位移）。

数据来源：run_nav.json（records）、research_events.jsonl（candidate_begin）、
tasks/task_branch_*.json（junction point_mm）。缺失字段保留 null。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

ENDO = Path(__file__).resolve().parents[3]
UNI = ENDO / "diagnostics/unified_long_range_navigation_v1"

RUNS = {
    "v3_reg_b49_B": ("task_branch_49.json", "J1"),
    "v3_reg_b116_A": ("task_branch_116.json", "J2"),
    "v3_reg_b22_A": ("task_branch_22.json", "J3"),
    "v3_full_b116": ("task_branch_116.json", "J2"),
    "v3_full_b22": ("task_branch_22.json", "J3"),
}


def _jpts(task_name):
    t = json.loads((UNI / "tasks" / task_name).read_text(encoding="utf-8"))
    return {j["name"]: j["point_mm"] for j in t["junctions"]}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(
        ENDO / "diagnostics/branch_recovery_research_v3/results"))
    ap.add_argument("--out", default=str(
        ENDO / "diagnostics/branch_recovery_research_v4/audit/"
        "reapproach_candidate_starts.csv"))
    args = ap.parse_args()
    rows = []
    for run, (task, jname) in RUNS.items():
        d = Path(args.root) / run
        nav = json.loads((d / "run_nav.json").read_text(encoding="utf-8"))
        recs = {int(r["step"]): r for r in nav["records"]
                if r.get("step") is not None}
        jp = _jpts(task)[jname]
        ev = []
        for line in (d / "research_events.jsonl").read_text(
                encoding="utf-8").splitlines():
            try:
                ev.append(json.loads(line))
            except Exception:
                pass
        begins = [e for e in ev if e.get("event") == "m2r_candidate_begin"]
        for e in begins:
            cs = e.get("control_step")
            r = recs.get(int(cs)) or {}
            c = r.get("controller") or {}
            j2 = c.get("j2") or {}
            tip = r.get("tip_pos_mm")
            dj = (None if tip is None else float(math.sqrt(sum(
                (float(a) - float(b)) ** 2 for a, b in zip(tip, jp)))))
            dT = j2.get("d_target")
            rad = j2.get("radius")
            inside = (None if dT is None or rad is None
                      else bool(float(dT) <= float(rad)))
            sel = bool((inside is True) or (
                j2.get("depth") is not None and float(j2["depth"]) >= 0.25
                and dT is not None and rad is not None
                and float(dT) <= float(rad) + 0.15))
            rows.append({
                "run": run, "junction": jname,
                "candidate": e.get("candidate"),
                "theta_deg": e.get("theta_deg"),
                "begin_step": cs,
                "s_w": (c.get("s_w") if c.get("s_w") is not None
                        else r.get("arc_mm")),
                "junction_arc_mm": next(
                    (float(j["arc_on_reference_mm"]) for j in json.loads(
                        (UNI / "tasks" / task).read_text(
                            encoding="utf-8"))["junctions"]
                     if j["name"] == jname), None),
                "tip_junction_mm": dj,
                "depth_mm": j2.get("depth"),
                "d_target_mm": dT,
                "d_sib_mm": j2.get("d_sib"),
                "radius_mm": rad,
                "inside": inside,
                "in_selection_region": sel,
                "nearest": (r.get("branch") or {}).get("nearest"),
                "xtip_w": (r.get("xtips_mm") or [None])[0],
                "mode": r.get("mode"),
            })
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    n_zero = sum(1 for r in rows
                 if r["depth_mm"] is not None
                 and abs(float(r["depth_mm"])) < 1e-12)
    n_sel = sum(1 for r in rows if r["in_selection_region"])
    dists = [r["tip_junction_mm"] for r in rows
             if r["tip_junction_mm"] is not None]
    print(json.dumps({
        "n_candidates": len(rows), "n_depth_zero": n_zero,
        "n_in_selection_region": n_sel,
        "tip_junction_mm_min": min(dists) if dists else None,
        "tip_junction_mm_max": max(dists) if dists else None,
        "out": str(out)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
