"""TAL run 分析：分支归属时间线 + 唯一确认 + 错误分支四事件链。

严格口径与容差口径**并列**给出（计划书 §3.3 末）：
  strict  : d ≤ R（无容差）
  control : d ≤ R + 0.10（控制口径，且必须安全通过）
输出 analysis/tal_<run>.json 与控制台摘要。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
for _p in (HERE / "controllers", ROOT,
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
           ROOT / "diagnostics/multi_path_long_range_validation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import BranchSet                       # noqa: E402
from branch_entry import EntryLimits, JunctionEntryMonitor, build_junction_geoms  # noqa: E402
from branch_state import (COMPETITOR, TARGET, JUNCTION_UNKNOWN,     # noqa: E402
                          OBSERVATION_INVALID, OUTSIDE_LOCAL_REGION,
                          JunctionStateEvaluator)


def key_of(n: str) -> str:
    return n.replace("brain_branch_", "b")


def build(task):
    bs = BranchSet(list(task["branch_set"]))
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    evs = {}
    for j in task["junctions"]:
        spec = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"], "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []]}
        grp = build_junction_geoms(spec, lines, radii)
        evs[j["name"]] = (JunctionStateEvaluator(spec, grp, {"tol_mm": 0.10}), spec, grp)
    return evs


def analyze(run: Path, task, evs) -> Dict:
    d = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in d["records"] if int(r["step"]) >= 0]
    tal_events = []
    if (run / "tal_events.json").exists():
        tal_events = json.loads((run / "tal_events.json").read_text(encoding="utf-8"))
    out = {"run": run.name, "summary": {k: d["summary"].get(k) for k in (
        "stop_reason", "n_env_steps", "n_substeps", "max_safe_arc_mm",
        "final_goal_distance_mm", "min_surface_gap_all_substeps_mm",
        "n_substeps_below_minus_tol", "n_refinement_failed_substeps")},
        "junctions": {}, "tal_events": [e.get("event") for e in tal_events],
        "event_detail": tal_events}

    # 归属时间线（严格/控制双口径）
    for name, (ev, spec, grp) in evs.items():
        arc = spec["arc"]
        rows = []
        prev = None
        for r in recs:
            if abs(float(r["arc_mm"]) - arc) > 12.0:
                continue
            p = np.asarray(r["tip_pos_mm"], float)
            u = None
            if prev is not None:
                dv = p - prev
                n = float(np.linalg.norm(dv))
                if n > 1e-6:
                    u = dv / n
            prev = p
            js = ev.evaluate(p, float(r["arc_mm"]),
                             bool((r.get("safety") or {}).get("ok") is True),
                             u_tip=u, step=int(r["step"]))
            js["safety_ok"] = bool((r.get("safety") or {}).get("ok") is True)
            t = grp[spec["target"]].project(p)
            js["strict_inside"] = bool(float(t["d_mm"]) <= float(t["radius_mm"]))
            rows.append(js)
        # 首次连续 4 帧 TARGET（严格/控制）
        def first_window(rows, need=4, strict=False):
            for i in range(len(rows) - need + 1):
                w = rows[i:i + need]
                if any(int(w[k + 1]["step"]) != int(w[k]["step"]) + 1
                       for k in range(need - 1)):
                    continue
                ok = True
                for x in w:
                    if x["state"] != TARGET or not x["safety_ok"]:
                        ok = False
                        break
                    if strict and not x["strict_inside"]:
                        ok = False
                        break
                if ok:
                    d0, d1 = w[0]["depth_target"], w[-1]["depth_target"]
                    if d0 is not None and d1 is not None and d1 - d0 >= 0.20:
                        return {"step": w[-1]["step"], "depth": d1, "adv": d1 - d0}
            return None
        comp_max = max([(x["competitors"].get((spec["competitors"] or [""])[0]) or {})
                        .get("depth_mm") or 0.0 for x in rows] or [0.0])
        out["junctions"][name] = {
            "arc": arc, "target": spec["target"],
            "competitors": spec["competitors"],
            "n_frames": len(rows),
            "strict_pass": first_window(rows, 4, strict=True),
            "control_pass": first_window(rows, 4, strict=False),
            "max_depth_target": max([x["depth_target"] or 0.0 for x in rows] or [0.0]),
            "max_depth_competitor": comp_max,
            "states": {k: sum(1 for x in rows if x["state"] == k)
                       for k in (TARGET, COMPETITOR, JUNCTION_UNKNOWN,
                                 OUTSIDE_LOCAL_REGION, OBSERVATION_INVALID)},
        }
    # 四事件链
    chain = {}
    for e in tal_events:
        ev = e.get("event")
        if ev == "tal_begin":
            chain.setdefault(e.get("junction"), {}).setdefault(
                "t_enter_competitor",
                e.get("step") if e.get("reason") == "competitor_entry" else None)
        elif ev == "competitor_exited":
            chain.setdefault(e.get("junction"), {})["t_exit_competitor"] = e.get("step")
        elif ev == "tal_success":
            c = e.get("chain") or {}
            chain.setdefault(e.get("junction"), {}).update(c)
            chain[e.get("junction")]["ordered"] = e.get("ordered")
        elif ev == "tal_failed":
            chain.setdefault(e.get("junction"), {}).update(
                {"failed": e.get("why"), "t_enter_competitor": e.get("t_enter_comp")})
    out["chain"] = chain
    return out


def main() -> None:
    task = json.loads((HERE / "tasks/task_A_branch_137.json").read_text())
    evs = build(task)
    names = sys.argv[1:] or ["V2_TAL", "V2_WRONG"]
    res = []
    for n in names:
        run = HERE / "runs" / n
        if not (run / "run_nav.json").exists():
            print(f"skip {n}（无 run_nav.json）")
            continue
        r = analyze(run, task, evs)
        res.append(r)
        s = r["summary"]
        print(f"\n=== {n}: {s['stop_reason']} steps={s['n_env_steps']} "
              f"arc={s['max_safe_arc_mm']} below_tol={s['n_substeps_below_minus_tol']}")
        for j, v in r["junctions"].items():
            print(f"  {j}: strict={v['strict_pass']} control={v['control_pass']} "
                  f"max_depth_T={v['max_depth_target']:.2f} "
                  f"max_depth_C={v['max_depth_competitor']:.2f} states={v['states']}")
        print(f"  events: {r['tal_events'][:14]}")
        for j, c in r["chain"].items():
            print(f"  chain {j}: {c}")
    (HERE / "analysis").mkdir(exist_ok=True)
    for r in res:
        (HERE / f"analysis/tal_{r['run']}.json").write_text(
            json.dumps(r, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
