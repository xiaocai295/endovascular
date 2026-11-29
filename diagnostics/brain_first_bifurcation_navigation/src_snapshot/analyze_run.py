"""汇总 R1/R2 运行结果：物理安全 / 路径执行 / 分叉可控性 / 计算成本。

输入：results/main_R1R2/{run_R1R2.json, run_R1R2.npz, safety_trace.csv, checkpoints.json}
输出：results/summary_metrics.{json,csv}、results/checkpoints.csv、results/entry_evaluation.csv
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def _finite(xs):
    return [float(x) for x in xs if isinstance(x, (int, float)) and np.isfinite(x)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rundir", default="results/main_R1R2")
    ap.add_argument("--outdir", default="results")
    args = ap.parse_args()
    rundir = Path(args.rundir)
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    d = json.loads((rundir / "run_R1R2.json").read_text(encoding="utf-8"))
    s = d["summary"]
    recs = d["records"]
    trace = d["safety_trace"]
    cps = json.loads((rundir / "checkpoints.json").read_text(encoding="utf-8"))

    gaps = _finite([t.get("min_surface_gap") for t in trace])
    caps = _finite([(t.get("capsule_check") or {}).get("min_gap") for t in trace])
    spac = _finite([t.get("adjacent_spacing_max_mm") for t in trace])
    inact = _finite([t.get("inactive_min_gap") for t in trace])
    n_amb = sum(int(t.get("n_ambiguous") or 0) for t in trace)
    n_out = sum(int(t.get("n_outside_wall") or 0) for t in trace)
    n_below = sum(int(t.get("n_below_tol") or 0) for t in trace)

    steps = [r for r in recs if r["step"] >= 0]
    arcs = np.array([r["arc_mm"] for r in steps])
    lats = np.array([r["lateral_mm"] for r in steps])
    xtips = np.array([r["xtips_mm"][0] for r in steps])
    acts = np.array([[0.0, 0.0] if r["action"] is None else r["action"] for r in steps])
    progress = np.diff(np.concatenate([[0.0], arcs]))
    feed = np.diff(np.concatenate([[0.1], xtips]))
    advancing = acts[:, 0] > 0
    transfer = np.divide(progress, feed, out=np.zeros_like(progress),
                         where=np.abs(feed) > 1e-9)

    checkpoints = {}
    for key, cp in cps.items():
        checkpoints[key] = {k: v for k, v in cp.items() if k != "frame"}

    # 分叉：滚转事件前后目标分支横向距离变化
    roll_events = s.get("controller_roll_events", [])
    entry = s.get("entry_records", [])
    entry_sat = [e for e in entry if e.get("satisfied")]
    first_entry = entry_sat[0] if entry_sat else None
    max_target_arc = max([e["target_arc_mm"] for e in entry], default=None)
    min_target_lat = min([e["target_lateral_mm"] for e in entry], default=None)
    attribution_counts = {}
    for e in entry:
        attribution_counts[e["nearest_branch"]] = attribution_counts.get(e["nearest_branch"], 0) + 1

    # 每次滚转步的实际尖端方向变化（用相邻记录的真实尖端切向）
    roll_effect_table = []
    for i in range(1, len(steps)):
        a = steps[i]["action"]
        if a is None or abs(a[1]) < 1e-9:
            continue
        prev = steps[i - 1]
        cur = steps[i]
        ang = float(np.degrees(np.arccos(np.clip(
            np.dot(np.asarray(prev["tip_tangent"], float),
                   np.asarray(cur["tip_tangent"], float)), -1, 1))))
        roll_effect_table.append({
            "step": cur["step"],
            "arc_mm": cur["arc_mm"],
            "omega_cmd": float(a[1]),
            "roll_cmd_rad": float(a[1] * (1.0 / 7.5)),
            "tip_tangent_change_deg": ang,
            "lateral_before_mm": prev["lateral_mm"],
            "lateral_after_mm": cur["lateral_mm"],
            "v_cmd": float(a[0]),
        })

    # 分叉后时间线
    s_j = s["reference_path"]["junction_arc_mm"]
    entry_timeline = []
    for e in entry:
        entry_timeline.append(e)
    retract_events = [
        {"step": r["step"], "arc_mm": r["arc_mm"], "action": r["action"]}
        for r in steps if r["action"] is not None and r["action"][0] < 0]

    # 推进效率随深度变化：10 mm 弧长分箱的中位转移率
    bins = []
    for lo in range(0, int(np.ceil((arcs[-1] if len(arcs) else 0) / 10.0)) * 10, 10):
        sel = (arcs >= lo) & (arcs < lo + 10)
        vals = transfer[sel & advancing]
        bins.append({"arc_bin_mm": [lo, lo + 10],
                     "n": int(sel.sum()),
                     "median_transfer": float(np.median(vals)) if len(vals) else None,
                     "median_step_arc_mm": float(np.median(progress[sel])) if sel.any() else None})
    # 低速段（连续 2 步推进 < 0.2 mm）
    slow_runs = []
    i = 1
    while i < len(steps):
        if advancing[i] and progress[i] < 0.2:
            j = i
            while j + 1 < len(steps) and advancing[j + 1] and progress[j + 1] < 0.2:
                j += 1
            if j > i:
                slow_runs.append({"step_start": steps[i]["step"], "step_end": steps[j]["step"],
                                  "arc_start_mm": float(arcs[i - 1]),
                                  "arc_end_mm": float(arcs[j]),
                                  "n_steps": j - i + 1})
            i = j + 1
        else:
            i += 1

    summary = {
        "run": {
            "n_env_steps": len(steps),
            "n_substeps": len(trace),
            "stop_reason": s.get("stop_reason"),
            "error": s.get("error"),
            "safety_stopped": s.get("safety_stopped"),
            "max_arc_mm": float(arcs.max()) if len(arcs) else None,
            "final_arc_mm": float(arcs[-1]) if len(arcs) else None,
            "max_xtip_mm": float(xtips.max()) if len(xtips) else None,
            "junction_arc_mm": s["reference_path"]["junction_arc_mm"],
            "junction_reached": s.get("junction_reached"),
            "entry_success": s.get("entry_success"),
        },
        "A_physical_safety": {
            "min_surface_gap_all_substeps_mm": min(gaps) if gaps else None,
            "min_capsule_gap_all_substeps_mm": min(caps) if caps else None,
            "n_substeps_below_minus_tol": int(sum(g < -0.02 for g in gaps)),
            "n_outside_wall_points_total": int(n_out),
            "n_below_tol_points_total": int(n_below),
            "n_ambiguous_points_total": int(n_amb),
            "max_adjacent_spacing_mm": max(spac) if spac else None,
            "inactive_min_gap_mm": min(inact) if inact else None,
            "inactive_audit_ok": all(t.get("inactive_violation") is not True for t in trace),
            "initial_safety": s.get("initial_safety"),
        },
        "B_path_execution": {
            "lateral_mean_mm": float(np.mean(lats)) if len(lats) else None,
            "lateral_p95_mm": float(np.percentile(lats, 95)) if len(lats) else None,
            "lateral_max_mm": float(lats.max()) if len(lats) else None,
            "total_arc_progress_mm": float(arcs[-1]) if len(arcs) else None,
            "total_base_feed_mm": float(xtips[-1] - 0.1) if len(xtips) else None,
            "net_transfer_ratio": (float(arcs[-1] / (xtips[-1] - 0.1))
                                   if len(xtips) and xtips[-1] > 0.2 else None),
            "advance_step_transfer_median": float(np.median(transfer[advancing]))
            if advancing.any() else None,
            "n_retract_steps": int(np.sum(acts[:, 0] < 0)),
            "n_zero_steps": int(np.sum(np.abs(acts[:, 0]) < 1e-12)),
            "final_feed_excess_mm": (float(xtips[-1] - arcs[-1]) if len(arcs) else None),
            "transfer_by_arc_bin": bins,
            "slow_progress_runs": slow_runs,
            "stall_events": s.get("controller_stall_events", []),
            "checkpoints": checkpoints,
        },
        "C_bifurcation": {
            "roll_events": roll_events,
            "roll_effects": roll_effect_table,
            "roll_probe_events": s.get("controller_roll_probe_events", []),
            "entry_records_n": len(entry),
            "entry_satisfied_n": len(entry_sat),
            "first_satisfied": first_entry,
            "max_target_arc_mm": max_target_arc,
            "min_target_lateral_mm": min_target_lat,
            "attribution_counts": attribution_counts,
            "other_branch_156_entry_mm": max([e["other_lateral_mm"] for e in entry], default=None),
            "entry_timeline": entry_timeline,
            "retract_events": retract_events,
        },
        "D_compute_cost": s.get("timing"),
        "meta": {
            "device_profile": s.get("device_profile"),
            "physics_profile": s.get("physics_profile"),
            "seed": s.get("seed"),
            "reference_path": s.get("reference_path"),
        },
    }
    (outdir / "summary_metrics.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")

    with open(outdir / "checkpoints.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["checkpoint", "step", "arc_mm", "lateral_mm", "s_junction_mm"])
        for k, v in checkpoints.items():
            w.writerow([k, v.get("step"), v.get("arc_mm"), v.get("lateral_mm"),
                        v.get("s_junction_mm", summary["run"]["junction_arc_mm"])])

    with open(outdir / "entry_evaluation.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["step", "target_arc_mm", "target_lateral_mm", "other_lateral_mm",
                    "nearest", "alignment", "d_target_arc_mm", "satisfied"])
        for e in entry:
            w.writerow([e["step"], e["target_arc_mm"], e["target_lateral_mm"],
                        e["other_lateral_mm"], e["nearest_branch"],
                        e["tip_target_alignment"], e["d_target_arc_mm"], e["satisfied"]])

    with open(outdir / "summary_metrics.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["section", "metric", "value"])
        for sec in ("run", "A_physical_safety", "B_path_execution", "C_bifurcation",
                    "D_compute_cost"):
            for k, v in summary[sec].items():
                if isinstance(v, (dict, list)):
                    w.writerow([sec, k, json.dumps(v, ensure_ascii=False)[:2000]])
                else:
                    w.writerow([sec, k, v])

    print(json.dumps({k: summary[k] for k in ("run", "A_physical_safety")},
                     ensure_ascii=False, indent=1)[:3000])


if __name__ == "__main__":
    main()
