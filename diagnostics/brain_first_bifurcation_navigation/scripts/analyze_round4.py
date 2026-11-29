"""Round 4 双器械运行结果分析（只读，不推进物理）。

输出：
- analysis_summary.json（验收 P1–P5、干预前后效率、四类长度指标、安全与旋转统计）
- tables/checkpoints_round4.csv
- tables/intervention_timeline.csv
- tables/efficiency_windows.csv
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parent
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else _ROOT / "results/round4_dual_support"
RUN = OUT / "run_round4.json"


def _f(x, fmt="{:.4f}"):
    return "" if x is None else fmt.format(float(x))


def main():
    data = json.loads(RUN.read_text())
    s = data["summary"]
    recs = data["records"]
    tables = OUT / "tables"
    tables.mkdir(exist_ok=True)

    # ---------------- P1 检查点 ----------------
    p1 = []
    for key in ("arc_25mm", "arc_40mm", "arc_55mm"):
        cp = (s.get("checkpoint_boundary_audit") and key in s["checkpoint_boundary_audit"])
        c = None
        for k in s.get("checkpoint_keys", []):
            if k == key:
                c = k
                break
        p1.append({"checkpoint": key, "present": bool(c)})
    cps = s.get("checkpoint_keys", [])
    ck = json.loads((OUT / "checkpoints.json").read_text()) if (OUT / "checkpoints.json").exists() else {}

    def _cp(key):
        return ck.get(key, {})

    p1 = []
    for key, thr in (("arc_25mm", 25.0), ("arc_40mm", 40.0), ("arc_55mm", 55.0)):
        c = _cp(key)
        p1.append({
            "checkpoint": key, "reached": bool(c),
            "step": c.get("step"), "arc_mm": c.get("arc_mm"),
            "cath_arc_mm": c.get("cath_arc_mm"),
            "exposure_material_mm": c.get("exposure_material_mm"),
            "spatial_distance_mm": c.get("spatial_distance_mm"),
            "round3_reference": c.get("round3_reference"),
            "threshold_mm": thr,
        })

    # ---------------- P2/P4 ----------------
    max_arc = s.get("max_arc_mm")
    p2 = {"stall_region_threshold_mm": s.get("history_stall_arc_mm", 61.25),
          "max_arc_mm": max_arc,
          "reached": bool(max_arc is not None and max_arc >= 61.25),
          "stall_region_checkpoint": bool(_cp("stall_region"))}
    p4 = {"threshold_mm": 64.0, "max_arc_mm": max_arc,
          "passed": bool(max_arc is not None and max_arc > 64.0),
          "bend_exit_checkpoint": bool(_cp("bend_exit"))}

    # ---------------- 干预与 P3 ----------------
    ivs = s.get("interventions") or []
    stalls = s.get("stall_events") or []
    for k, st in enumerate(stalls):
        st["_eff"] = (float(st["window_ds_mm"]) / float(st["window_material_mm"])
                      if st.get("window_material_mm") else None)
        if k < len(ivs) and ivs[k].get("trigger_eff") is None:
            ivs[k]["trigger_eff"] = st["_eff"]
    # 若干预在 trial 阶段被安全锁存中断，用已执行部分补出“部分试探”指标
    for iv in ivs:
        if iv.get("wire_trial_gain_mm") is None and iv.get("trial_anchor"):
            anchor = iv["trial_anchor"]
            end = iv.get("end_state")
            if end is None:
                cand = [r for r in recs
                        if r["step"] is not None
                        and int(r["step"]) >= int(anchor.get("step", 1e9))]
                if cand:
                    end = {"s_w": float(cand[-1]["arc_mm"]),
                           "xtip_w": float(cand[-1]["material_mm"]),
                           "step": int(cand[-1]["step"])}
            if end is not None:
                gain = float(end["s_w"]) - float(anchor["s_w"])
                material = float(end["xtip_w"]) - float(anchor["xtip_w"])
                iv["partial_trial_gain_mm"] = gain
                iv["partial_trial_material_mm"] = material
                iv["partial_trial_efficiency"] = (gain / material
                                                  if abs(material) > 1e-12 else None)
                iv["partial_trial_end_step"] = end.get("step")
    eff_rows = []
    for i, r in enumerate(recs):
        dmat = r.get("d_material_mm")
        ds = r.get("ds_mm")
        if dmat not in (None, 0.0) and ds is not None:
            eff_rows.append({
                "step": r["step"], "mode": r["mode"],
                "d_material_mm": dmat, "ds_mm": ds,
                "efficiency": ds / dmat,
                "arc_mm": r["arc_mm"],
                "exposure_material_mm": r.get("exposure_material_mm"),
                "spatial_mm": r.get("tip_spatial_distance_mm"),
            })
    with open(tables / "efficiency_windows.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(eff_rows[0].keys()) if eff_rows else
                           ["step", "mode", "d_material_mm", "ds_mm", "efficiency",
                            "arc_mm", "exposure_material_mm", "spatial_mm"])
        w.writeheader()
        w.writerows(eff_rows)

    iv_timeline = []
    for iv in ivs:
        for st in iv.get("stages", []):
            stt = st.get("state", {})
            iv_timeline.append({
                "intervention_index": iv.get("intervention_index"),
                "stage": st.get("stage"),
                "step": stt.get("step"),
                "s_w": stt.get("s_w"), "s_c": stt.get("s_c"),
                "xtip_w": stt.get("xtip_w"), "xtip_c": stt.get("xtip_c"),
                "exposure": stt.get("exposure"),
                "spatial": stt.get("spatial"),
                "tip_angle_deg": stt.get("tip_angle_deg"),
            })
    with open(tables / "intervention_timeline.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(iv_timeline[0].keys()) if iv_timeline else
                           ["intervention_index", "stage", "step", "s_w", "s_c",
                            "xtip_w", "xtip_c", "exposure", "spatial", "tip_angle_deg"])
        w.writeheader()
        w.writerows(iv_timeline)

    p3 = []
    for iv in ivs:
        pre_eff = iv.get("trigger_eff")
        trial_eff = iv.get("wire_trial_efficiency")
        if trial_eff is None:
            trial_eff = iv.get("partial_trial_efficiency")
        trial_gain = iv.get("wire_trial_gain_mm")
        if trial_gain is None:
            trial_gain = iv.get("partial_trial_gain_mm")
        after_obs = (iv.get("after_observe") or {}).get("s_w")
        after_cath = (iv.get("after_cath_follow") or {}).get("s_w")
        after_hold = (iv.get("after_hold") or {}).get("s_w")
        after_trial = (iv.get("after_trial") or {}).get("s_w")
        ratio = (None if (pre_eff in (None, 0) or trial_eff is None)
                 else float(trial_eff) / float(pre_eff))
        meaningful = (trial_gain is not None
                      and float(trial_gain) >= 0.05
                      and ratio is not None and ratio >= 5.0)
        p3.append({
            "intervention_index": iv.get("intervention_index"),
            "trigger_step": iv.get("trigger_step"),
            "trigger_arc_mm": iv.get("trigger_arc_mm"),
            "trigger_eff": pre_eff,
            "trigger_exposure_mm": iv.get("trigger_exposure_mm"),
            "cath_advance_cmd_mm": iv.get("cath_advance_cmd_mm"),
            "cath_blocked": bool(iv.get("cath_blocked")),
            "arc_after_observe_mm": after_obs,
            "arc_after_cath_follow_mm": after_cath,
            "arc_after_hold_mm": after_hold,
            "arc_after_trial_mm": after_trial,
            "cath_follow_arc_delta_mm": (None if (after_obs is None or after_cath is None)
                                         else float(after_cath) - float(after_obs)),
            "trial_material_mm": iv.get("wire_trial_material_mm",
                                        iv.get("partial_trial_material_mm")),
            "trial_gain_mm": trial_gain,
            "trial_eff": trial_eff,
            "eff_ratio_vs_trigger": ratio,
            "roll_used_rad": iv.get("roll_used_rad"),
            "trial2_material_mm": iv.get("wire_trial2_material_mm"),
            "trial2_gain_mm": iv.get("wire_trial2_gain_mm"),
            "trial2_eff": iv.get("wire_trial2_efficiency"),
            "ok": iv.get("ok"),
            "stage_reached_end": iv.get("end_step"),
            "meaningful_per_frozen_rule": bool(meaningful),
        })

    # ---------------- P5 ----------------
    entry_max = s.get("entry_max_target_arc_mm")
    entry_near_max = None
    if s.get("entry_records"):
        vals = [e["target_arc_mm"] for e in s["entry_records"]
                if e.get("target_lateral_mm", 9e9) <= 0.65]
        entry_near_max = float(max(vals)) if vals else 0.0
    p5 = {"entry_started": s.get("entry_started"),
          "entry_success": s.get("entry_success"),
          "entry_max_target_arc_mm": entry_max,
          "entry_max_target_arc_at_lateral_le_0p65_mm": entry_near_max,
          "entry_success_streak": s.get("entry_success_streak"),
          "reached_2mm": bool(s.get("entry_started") and entry_max is not None
                              and float(entry_max) >= 2.0),
          "note": "未到达分叉时 target_arc 只是分支端点吸附，不能作为进入进度"}

    # ---------------- 四类长度指标（关键窗口） ----------------
    def _nearest_arc(target):
        best = None
        for r in recs:
            if r["arc_mm"] is None:
                continue
            d = abs(float(r["arc_mm"]) - target)
            if best is None or d < best[0]:
                best = (d, r)
        return best[1] if best else None

    metrics = []
    for tgt in (25.0, 40.0, 55.0, 60.0, 61.3, 62.0, 63.0, 64.0):
        r = _nearest_arc(tgt)
        if r is None:
            continue
        metrics.append({
            "target_arc_mm": tgt, "step": r["step"],
            "wire_arc_mm": r["arc_mm"], "cath_arc_mm": r["cath_arc_mm"],
            "material_protrusion_mm": r.get("exposure_material_mm"),
            "spatial_tip_distance_mm": r.get("tip_spatial_distance_mm"),
            "exposed_wire_arc_mm": r.get("exposure_arc_mm"),
            "cath_lateral_mm": r.get("cath_lateral_mm"),
        })

    summary = {
        "stop_reason": s.get("stop_reason"),
        "error": s.get("error"),
        "n_env_steps": s.get("n_env_steps"),
        "n_substeps": s.get("n_substeps"),
        "max_arc_mm": max_arc,
        "final_arc_mm": s.get("final_arc_mm"),
        "final_cath_arc_mm": s.get("final_cath_arc_mm"),
        "max_xtip_mm": (s.get("max_xtip_mm")
                        if s.get("max_xtip_mm") is not None
                        else (float(max(r["material_mm"] for r in recs)) if recs else None)),
        "min_exposure_material_mm": s.get("min_exposure_material_mm"),
        "max_exposure_material_mm": s.get("max_exposure_material_mm"),
        "P1_checkpoints": p1,
        "P2_stall_region": p2,
        "P3_efficiency": p3,
        "P4_bend_exit": p4,
        "P5_branch_entry": p5,
        "four_length_metrics": metrics,
        "safety": {
            "min_surface_gap_all_substeps_mm": s.get("min_surface_gap_all_substeps_mm"),
            "min_capsule_gap_all_substeps_mm": s.get("min_capsule_gap_all_substeps_mm"),
            "n_substeps_below_minus_tol": s.get("n_substeps_below_minus_tol"),
            "n_capsule_below_minus_tol": s.get("n_capsule_below_minus_tol"),
            "safety_stopped": s.get("safety_stopped"),
            "max_adjacent_spacing_mm": s.get("max_adjacent_spacing_mm"),
            "anomaly_beams": len(s.get("anomaly_beams") or []),
        },
        "rotation": {
            "trajectory_rad": s.get("roll_total_trajectory_rad"),
            "controller_rad": s.get("roll_total_controller_rad"),
            "by_stage_rad": s.get("roll_by_stage_rad"),
            "normal_roll_used_rad": s.get("normal_roll_used_rad"),
            "normal_roll_events": s.get("normal_roll_events"),
            "pre_takeover_rad": s.get("pre_takeover_roll_rad"),
            "local_roll_used_rad": s.get("local_roll_used_rad"),
        },
        "timing": s.get("timing"),
        "preflight": {
            "hard_gate_ok": (s.get("preflight") or {}).get("hard_gate_ok"),
            "max_abs_radius_diff_mm": (s.get("preflight") or {}).get("max_abs_radius_diff_mm"),
            "synthetic_boundary_ok": (s.get("preflight") or {}).get("synthetic_boundary_ok"),
            "wire_initial_rotation_matches_round3": (
                s.get("preflight") or {}).get("wire_initial_rotation_matches_round3"),
        },
        "checkpoint_boundary_audit": s.get("checkpoint_boundary_audit"),
    }
    (OUT / "analysis_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")

    # ---------------- 打印 ----------------
    print(json.dumps({k: summary[k] for k in (
        "stop_reason", "n_env_steps", "max_arc_mm", "final_arc_mm",
        "final_cath_arc_mm", "max_xtip_mm", "min_exposure_material_mm",
        "max_exposure_material_mm")}, ensure_ascii=False, indent=1))
    print("\nP1:", json.dumps(p1, ensure_ascii=False, indent=1))
    print("\nP2:", p2)
    print("\nP3:", json.dumps(p3, ensure_ascii=False, indent=1))
    print("\nP4:", p4)
    print("\nP5:", p5)
    print("\nfour metrics:", json.dumps(metrics, ensure_ascii=False, indent=1))
    print("\nsafety:", summary["safety"])
    print("\nrotation:", json.dumps(summary["rotation"], ensure_ascii=False))


if __name__ == "__main__":
    main()
