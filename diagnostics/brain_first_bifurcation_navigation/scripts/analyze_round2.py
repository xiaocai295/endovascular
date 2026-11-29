"""Round 2 结果分析：从 run_round2.json 生成报告所需的全部表格与判定。

只读取本轮结果，不修改任何运行产物。
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def _load(p):
    return json.loads(Path(p).read_text())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default="../results/round2_bifurcation/run_round2.json")
    ap.add_argument("--outdir", default="../results/round2_bifurcation")
    args = ap.parse_args()
    d = _load(args.run)
    s = d["summary"]
    recs = d["records"]
    trace = d["safety_trace"]
    out = Path(args.outdir)

    gaps = [t.get("min_surface_gap") for t in trace
            if isinstance(t.get("min_surface_gap"), (int, float))]
    gaps = [float(g) for g in gaps if np.isfinite(g)]
    caps = [(t.get("capsule_check") or {}).get("min_gap") for t in trace]
    caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]
    caps_old = [(t.get("capsule_check") or {}).get("min_gap_old_slack") for t in trace]
    caps_old = [float(g) for g in caps_old if isinstance(g, (int, float)) and np.isfinite(g)]
    near = [t.get("near_wall_segments") for t in trace
            if isinstance(t.get("near_wall_segments"), (int, float))]
    samples = [(t.get("capsule_check") or {}).get("n_samples") for t in trace]
    samples = [int(x) for x in samples if isinstance(x, (int, float))]
    stretch = [(t.get("capsule_check") or {}).get("curve_stretch") for t in trace]
    stretch = [float(x) for x in stretch if isinstance(x, (int, float)) and np.isfinite(x)]
    reasons = {}
    for t in trace:
        r = t.get("reason")
        if r:
            reasons[r] = reasons.get(r, 0) + 1

    t = s["timing"]
    sim = t["sim_internal"]
    n_sub = max(1, s["n_substeps"])
    timing = {
        "n_env_steps": s["n_env_steps"],
        "n_substeps": s["n_substeps"],
        "replay_s": t.get("replay_s"),
        "bifurcation_s": t.get("bifurcation_s"),
        "step_wall_mean_s": t["step_wall_s"]["mean"],
        "step_wall_p95_s": t["step_wall_s"]["p95"],
        "animate_s": sim.get("animate_s"),
        "animate_per_substep_s": (sim.get("animate_s") or 0) / n_sub,
        "safety_s": sim.get("safety_s"),
        "safety_per_substep_s": (sim.get("safety_s") or 0) / n_sub,
        "capsule_s": sim.get("safety_capsule_s"),
        "capsule_per_substep_s": (sim.get("safety_capsule_s") or 0) / n_sub,
        "sphere_s": sim.get("safety_sphere_s"),
        "inactive_s": sim.get("safety_inactive_s"),
        "tip_reconstruct_s": sim.get("tip_reconstruct_s"),
        "python_distribution_s": sim.get("python_distribution_s"),
    }

    # 回放一致性（逐步）
    r1_steps = {}
    for r in recs:
        if r["phase"] == "replay" and r["step"] >= 0:
            r1_steps[r["step"]] = r
    replay_cmp = s.get("replay_mismatch", {})
    cps = s["checkpoint_keys"]

    # 分叉阶段方向/进度表
    bif_rows = []
    for r in recs:
        if r["phase"] != "bifurcation":
            continue
        c = r.get("controller") or {}
        e = r.get("entry") or {}
        bif_rows.append({
            "step": r["step"], "mode": r["mode"],
            "arc_mm": r["arc_mm"], "dJ_mm": (s["reference_path"]["junction_arc_mm"]
                                             - r["arc_mm"]),
            "v_cmd": c.get("v_cmd"), "omega_cmd": c.get("omega_cmd"),
            "ds_mm": r.get("ds_mm"), "d_material_mm": r.get("d_material_mm"),
            "advance_efficiency": r.get("advance_efficiency"),
            "recovery_stage": c.get("recovery_stage"),
            "ang_deg": c.get("target_angle_deg"),
            "roll_abs_total": c.get("roll_abs_total_rad"),
            "pure_roll_total": c.get("pure_roll_total"),
            "t_arc_mm": e.get("target_arc_mm"), "t_lat_mm": e.get("target_lateral_mm"),
            "o_lat_mm": e.get("other_lateral_mm"), "margin_mm": e.get("margin_mm"),
            "tip_angle_deg": e.get("tip_target_angle_deg"),
            "travel_dot": e.get("travel_dot"),
            "sat": e.get("satisfied"),
            "gap": r["safety"].get("min_surface_gap"),
            "cap": r.get("capsule"),
        })
    (out / "tables").mkdir(exist_ok=True)
    if bif_rows:
        with open(out / "tables" / "bifurcation_steps.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(bif_rows[0].keys()))
            w.writeheader()
            w.writerows(bif_rows)

    roll_rows = []
    for e in s.get("bifurcation_events") or []:
        roll_rows.append(e)
    if roll_rows:
        with open(out / "tables" / "roll_bursts.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(roll_rows[0].keys()))
            w.writeheader()
            w.writerows(roll_rows)

    cp_rows = []
    for k in cps:
        pass
    cp_file = out / "checkpoints.json"
    if cp_file.exists():
        cpsj = _load(cp_file)
        for k, v in cpsj.items():
            row = {"checkpoint": k}
            row.update({kk: vv for kk, vv in v.items()})
            cp_rows.append(row)
        with open(out / "tables" / "checkpoints.csv", "w", newline="") as fh:
            keys = sorted({kk for r in cp_rows for kk in r})
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            for r in cp_rows:
                w.writerow({k: r.get(k) for k in keys})

    entry = s.get("entry_records") or []
    sat_steps = [e for e in entry if e["satisfied"]]
    analysis = {
        "stop_reason": s["stop_reason"],
        "error": s["error"],
        "max_arc_mm": s["max_arc_mm"],
        "max_arc_step": s.get("max_arc_step"),
        "final_arc_mm": s.get("final_arc_mm"),
        "max_ds_mm": s.get("max_ds_mm"),
        "n_stall_events": s.get("n_stall_events"),
        "recovery_events": s.get("recovery_events"),
        "roll_cmd_total_rad": s.get("roll_cmd_total_rad"),
        "roll_abs_budget_used_rad": s.get("roll_abs_budget_used_rad"),
        "anomaly_beams": s.get("anomaly_beams"),
        "max_xtip_mm": s["max_xtip_mm"],
        "junction_reached": s["junction_reached"],
        "entry_started": s["entry_started"],
        "entry_success": s["entry_success"],
        "entry_max_target_arc_mm": s["entry_max_target_arc_mm"],
        "entry_max_arc_with_lateral_le_0_65": s["entry_max_target_arc_at_lateral_le_mm"],
        "entry_satisfied_steps": len(sat_steps),
        "entry_best": (min(entry, key=lambda e: (e["target_lateral_mm"]
                                                 if e["target_arc_mm"] > 0 else 9e9))
                       if entry else None),
        "safety": {
            "min_sphere_gap_mm": min(gaps) if gaps else None,
            "min_capsule_gap_mm_strict": min(caps) if caps else None,
            "min_capsule_gap_mm_old_slack": min(caps_old) if caps_old else None,
            "n_substeps_below_minus_tol": s["n_substeps_below_minus_tol"],
            "n_capsule_below_minus_tol": s["n_capsule_below_minus_tol"],
            "max_adjacent_spacing_mm": s["max_adjacent_spacing_mm"],
            "max_curve_stretch": max(stretch) if stretch else None,
            "near_wall_segments_mean": float(np.mean(near)) if near else 0.0,
            "near_wall_segments_max": int(np.max(near)) if near else 0,
            "capsule_samples_mean": float(np.mean(samples)) if samples else 0.0,
            "reasons": reasons,
            "safety_stopped": s["safety_stopped"],
        },
        "timing": timing,
        "replay": {
            "n_replay_steps": s["n_replay_steps"],
            "per_step_max": replay_cmp.get("per_step"),
            "checkpoint_max_delta_mm": (max((v.get("replay_compare", {})
                                             .get("tip_pos_delta_mm", 0.0))
                                            for v in _load(cp_file).values()
                                            if isinstance(v, dict)) if cp_file.exists() else None),
            "first_exceed": replay_cmp.get("first_exceed"),
        },
        "controller": {
            "roll_bursts": len(s.get("bifurcation_events") or []),
            "roll_abs_total_rad": (s.get("bifurcation_events") or [{}])[-1].get(
                "roll_abs_total_rad") if s.get("bifurcation_events") else 0.0,
            "roll_disabled": any(e.get("roll_disabled") for e in
                                 (s.get("bifurcation_events") or [])),
            "events": s.get("bifurcation_events") or [],
            "probe": s.get("controller_roll_probe_events") or [],
            "stalls": s.get("controller_stall_events") or [],
        },
    }
    (out / "analysis_summary.json").write_text(
        json.dumps(analysis, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: analysis[k] for k in (
        "stop_reason", "max_arc_mm", "entry_started", "entry_success",
        "entry_max_target_arc_mm", "entry_max_arc_with_lateral_le_0_65")},
        ensure_ascii=False, indent=1))
    print(json.dumps(analysis["safety"], ensure_ascii=False, indent=1))
    print(json.dumps(analysis["timing"], ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
