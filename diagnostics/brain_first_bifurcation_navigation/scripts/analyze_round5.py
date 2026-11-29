"""Round 5 结果分析（只读）。

输出 analysis_summary.json + tables/*.csv：
- 回放一致性（25/40/55/62/64 mm）
- 局部连续认证统计与原锁存区间复核
- branch_155 进入判据与持续进度
- 安全、旋转、成本
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parent
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else _ROOT / "results/round5_replay_entry"
RUN = OUT / "run_round5.json"
LATCH_A, LATCH_B = 65.04, 65.15     # 原 Round 4 最危险区间（全局材料）


def main():
    data = json.loads(RUN.read_text())
    s = data["summary"]
    recs = data["records"]
    tables = OUT / "tables"
    tables.mkdir(exist_ok=True)

    # ---------------- 回放一致性 ----------------
    replay = s.get("replay") or {}
    check = replay.get("check") or []
    maxd = replay.get("max_delta") or {}
    checkpoints = {}
    ck_path = OUT / "checkpoints.json"
    if ck_path.exists():
        checkpoints = json.loads(ck_path.read_text())
    cp_rows = []
    for key in ("arc_25mm", "arc_40mm", "arc_55mm", "arc_62mm", "arc_64mm",
                "round4_latch_recheck", "junction_approach"):
        c = checkpoints.get(key) or {}
        cp_rows.append({
            "checkpoint": key, "present": bool(c),
            "step": c.get("step"), "arc_mm": c.get("arc_mm"),
            "cath_arc_mm": c.get("cath_arc_mm"),
            "round4_step": c.get("round4_step"),
            "round4_arc_mm": c.get("round4_arc_mm"),
            "delta_tip_mm": c.get("delta_tip_mm"),
        })
    with open(tables / "checkpoints_round5.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(cp_rows[0].keys()))
        w.writeheader()
        w.writerows(cp_rows)

    # ---------------- 局部连续认证 ----------------
    events = s.get("refinement_events") or []
    latch_events = []
    for ev in events:
        for seg in ev.get("segments") or []:
            m0, m1 = seg.get("m0"), seg.get("m1")
            if m0 is None or m1 is None:
                continue
            if not (m1 < LATCH_A or m0 > LATCH_B):
                latch_events.append({
                    "substep": ev.get("substep"),
                    "m0": m0, "m1": m1,
                    "passed": seg.get("passed"),
                    "bound_mm": seg.get("bound_mm"),
                    "pieces": seg.get("pieces"),
                })
    refinement = {
        "n_substeps": s.get("n_refinement_substeps"),
        "n_passed": s.get("n_refinement_passed_substeps"),
        "n_failed": s.get("n_refinement_failed_substeps"),
        "n_events_total": s.get("n_refinement_events_total"),
        "latch_interval_events": latch_events[-20:],
        "latch_interval_n_events": len(latch_events),
    }

    # ---------------- 进入判据 ----------------
    entry_started = s.get("entry_started")
    entry_success = s.get("entry_success")
    entry_recs = s.get("entry_records") or []
    entry_rows = []
    for e in entry_recs:
        entry_rows.append({k: e.get(k) for k in (
            "step", "target_arc_mm", "target_lateral_mm", "other_lateral_mm",
            "margin_mm", "nearest_branch", "tip_target_angle_deg", "travel_dot",
            "d_target_arc_mm", "safety_ok", "satisfied")})
    with open(tables / "entry_records.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(entry_rows[0].keys()) if entry_rows else
                           ["step", "target_arc_mm"])
        w.writeheader()
        w.writerows(entry_rows)
    sat_steps = [e["step"] for e in entry_recs if e.get("satisfied")]
    # 连续满足的最大长度
    best = cur = 0
    for e in entry_recs:
        cur = cur + 1 if e.get("satisfied") else 0
        best = max(best, cur)
    entry = {
        "started": entry_started, "success": entry_success,
        "success_streak": s.get("entry_success_streak"),
        "max_consecutive_satisfied": int(best),
        "satisfied_steps": sat_steps,
        "max_target_arc_mm": s.get("entry_max_target_arc_mm"),
        "min_target_lateral_mm": (float(min(e["target_lateral_mm"] for e in entry_recs))
                                  if entry_recs else None),
        "max_target_arc_at_lateral_le_0p65_mm": (
            float(max([e["target_arc_mm"] for e in entry_recs
                       if e["target_lateral_mm"] <= 0.65] or [0.0]))
            if entry_recs else None),
        "final": entry_recs[-1] if entry_recs else None,
    }

    # ---------------- 进入阶段动作效率 ----------------
    act_path = OUT / "dual_actions.csv"
    act_rows = []
    if act_path.exists():
        with open(act_path, encoding="utf-8") as fh:
            act_rows = list(csv.DictReader(fh))
    entry_eff = []
    for r in act_rows:
        if r.get("phase") != "entry":
            continue
        try:
            dm = float(r["d_xtip_w"])
            ds = float(r["response_ds_w"])
        except Exception:
            continue
        if abs(dm) > 1e-9:
            entry_eff.append({"step": int(r["step"]), "mode": r["mode"],
                              "dm": dm, "ds": ds, "eff": ds / dm})
    with open(tables / "entry_efficiency.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=["step", "mode", "dm", "ds", "eff"])
        w.writeheader()
        w.writerows(entry_eff)

    gaps = [t.get("min_surface_gap") for t in data["safety_trace"]
            if isinstance(t.get("min_surface_gap"), (int, float))]
    gaps = [float(g) for g in gaps if np.isfinite(g)]
    caps = [(t.get("capsule_check") or {}).get("min_gap") for t in data["safety_trace"]]
    caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]

    summary = {
        "stop_reason": s.get("stop_reason"),
        "error": s.get("error"),
        "n_env_steps": s.get("n_env_steps"),
        "n_substeps": s.get("n_substeps"),
        "max_arc_mm": s.get("max_arc_mm"),
        "final_arc_mm": s.get("final_arc_mm"),
        "final_cath_arc_mm": s.get("final_cath_arc_mm"),
        "replay": {"max_delta": maxd, "n_checked": len(check),
                   "roll_sign": replay.get("roll_sign"),
                   "roll_probe": replay.get("roll_probe"),
                   "roll_total_rad": replay.get("roll_total_rad")},
        "checkpoints": cp_rows,
        "refinement": refinement,
        "entry": entry,
        "safety": {
            "min_surface_gap_mm": float(min(gaps)) if gaps else None,
            "min_capsule_gap_mm": float(min(caps)) if caps else None,
            "n_substeps_below_minus_tol_sphere": s.get("n_substeps_below_minus_tol"),
            "n_substeps_below_minus_tol_capsule": s.get("n_capsule_below_minus_tol"),
            "safety_stopped": s.get("safety_stopped"),
            "safety_reason": (s.get("safety_info") or {}).get("reason"),
        },
        "rotation": {
            "controller_rad": s.get("roll_total_controller_rad"),
            "by_stage_rad": s.get("roll_by_stage_rad"),
            "normal_roll_used_rad": s.get("normal_roll_used_rad"),
            "pre_takeover_rad": s.get("pre_takeover_roll_rad"),
            "local_roll_used_rad": s.get("local_roll_used_rad"),
        },
        "interventions": s.get("interventions"),
        "timing": s.get("timing"),
    }
    (OUT / "analysis_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: summary[k] for k in (
        "stop_reason", "n_env_steps", "n_substeps", "max_arc_mm", "final_arc_mm",
        "final_cath_arc_mm")}, ensure_ascii=False, indent=1))
    print("\nreplay max delta:", maxd)
    print("\ncheckpoints:", json.dumps(cp_rows, ensure_ascii=False, indent=1))
    print("\nrefinement:", json.dumps(refinement, ensure_ascii=False)[:2500])
    print("\nentry:", json.dumps(entry, ensure_ascii=False, indent=1))
    print("\nsafety:", summary["safety"])
    print("\nrotation:", json.dumps(summary["rotation"], ensure_ascii=False))
    print("\ninterventions:", json.dumps(summary["interventions"], ensure_ascii=False)[:1500])
    t = summary["timing"]
    print("\ntiming:", json.dumps({k: t.get(k) for k in ("build_s", "replay_s", "run_s")},
                                  ensure_ascii=False),
          t.get("step_wall_s"))


if __name__ == "__main__":
    main()
