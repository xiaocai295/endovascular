"""汇总各运行的关键结果（供报告使用）。"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V1 = HERE.parent / "long_range_dual_nav_v1"
SPEC = json.loads((V1 / "path_spec.json").read_text())
JN = {j["name"]: float(j["arc_on_reference_mm"]) for j in SPEC["task"]["junctions"]}


def summarize(run: Path) -> dict:
    out = {"run": run.name}
    if (run / "run_nav.json").exists():
        d = json.loads((run / "run_nav.json").read_text())
        S = d["summary"]
        recs = [r for r in d["records"] if r["step"] >= 0]
        out.update({
            "tip": S.get("tip"), "mode": S.get("mode"),
            "stop_reason": S.get("stop_reason"), "arrived": S.get("arrived"),
            "n_env_steps": S.get("n_env_steps"), "n_substeps": S.get("n_substeps"),
            "max_arc_mm": S.get("max_arc_mm"), "final_arc_mm": S.get("final_arc_mm"),
            "final_cath_arc_mm": S.get("final_cath_arc_mm"),
            "final_goal_distance_mm": S.get("final_goal_distance_mm"),
            "final_tip_mm": S.get("final_tip_mm"),
            "min_surface_gap_mm": S.get("min_surface_gap_all_substeps_mm"),
            "n_substeps_below_tol": S.get("n_substeps_below_minus_tol"),
            "n_capsule_below_tol": S.get("n_capsule_below_minus_tol"),
            "n_refinement": S.get("n_refinement_substeps"),
            "n_refinement_failed": S.get("n_refinement_failed_substeps"),
            "roll_total_rad": S.get("roll_total_rad"),
            "timing": {k: S["timing"].get(k) for k in ("build_s", "replay_s", "run_s")},
            "stall_events": S.get("stall_events"),
            "junction_retry_events": S.get("junction_retry_events"),
            "controller_events": S.get("controller_events"),
            "probe": (S.get("preflight") or {}).get("tip_variant"),
        })
        arr = np.asarray([r["arc_mm"] for r in recs])
        out["crossings"] = {n: (int(np.argmax(arr >= a)) if np.any(arr >= a) else None)
                            for n, a in JN.items()}
        out["cross_step"] = {n: (int(recs[int(np.argmax(arr >= a))]["step"])
                                 if np.any(arr >= a) else None) for n, a in JN.items()}
        out["max_cath_arc_mm"] = float(max(r["cath_arc_mm"] for r in recs))
        out["final_branch"] = recs[-1]["branch"]["nearest"] if recs else None
        out["modes"] = {}
        for r in recs:
            out["modes"][r["mode"]] = out["modes"].get(r["mode"], 0) + 1
    elif (run / "progress.json").exists():
        d = json.loads((run / "progress.json").read_text())
        recs = [r for r in d["records"] if r["step"] >= 0]
        out.update({"stop_reason": "killed", "arrived": False,
                    "n_env_steps": len(recs),
                    "max_arc_mm": max(r["arc_mm"] for r in recs),
                    "final_arc_mm": recs[-1]["arc_mm"],
                    "final_goal_distance_mm": recs[-1]["goal_distance_mm"],
                    "final_tip_mm": recs[-1]["tip_pos_mm"],
                    "final_branch": recs[-1]["branch"]["nearest"]})
        arr = np.asarray([r["arc_mm"] for r in recs])
        out["cross_step"] = {n: (int(recs[int(np.argmax(arr >= a))]["step"])
                                 if np.any(arr >= a) else None) for n, a in JN.items()}
        out["max_cath_arc_mm"] = float(max(r["cath_arc_mm"] for r in recs))
    return out


def main():
    rows = {}
    for name in sys.argv[1:] or ["runA_attempt1", "runB_attempt1", "runB_attempt2",
                                 "runA", "runB", "runB2", "runC"]:
        p = HERE / name
        if p.is_dir():
            rows[name] = summarize(p)
    (HERE / "summary_all.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1))
    for k, v in rows.items():
        print(f"{k:16s} stop={str(v.get('stop_reason')):34s} arc={v.get('final_arc_mm') or 0:7.2f} "
              f"max={v.get('max_arc_mm') or 0:7.2f} gd={v.get('final_goal_distance_mm') or 0:6.2f} "
              f"arrived={v.get('arrived')} steps={v.get('n_env_steps')}")


if __name__ == "__main__":
    main()
