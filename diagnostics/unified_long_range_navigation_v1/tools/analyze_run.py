"""统一长程运行判定与 MULTI_PATH_RESULTS.csv 生成。

只读 run_nav.json，按冻结判据给出 PASS/FAIL/NOT_RUN/UNVERIFIED。
不修改运行产物。
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent


def analyze(run_dir: Path) -> dict:
    p = run_dir / "run_nav.json"
    if not p.is_file():
        return {"run": run_dir.name, "status": "NOT_RUN",
                "why": "run_nav.json missing"}
    s = json.loads(p.read_text(encoding="utf-8"))["summary"]
    arr = s.get("arrival") or {}
    arrival_cfg = s.get("arrival_criteria") or {}
    target = (arrival_cfg.get("target_branch") or "").replace(
        "brain_branch_", "b")
    if not target:
        target = (te_probe := (arr.get("topology_evidence") or {})).get(
            "target_branch") or ""
    if not target:
        return {
            "run": run_dir.name, "task_id": s.get("task_id"),
            "evidence_kind": ("current_run" if s.get("case")
                              == "unified_long_range_navigation_v1"
                              else "historical_artifact"),
            "status": "UNVERIFIED",
            "why": "missing_target_branch_evidence",
            "n_steps": s.get("n_env_steps"),
            "final_arc_mm": s.get("final_arc_mm"),
            "goal_distance_mm": s.get("final_goal_distance_mm"),
            "stop_reason": s.get("stop_reason"),
        }
    branch = (arr.get("branch") or {}).get("nearest")
    te = arr.get("topology_evidence") or {}
    topology_ok = (te.get("nearest") == target
                   and te.get("margin_mm") is not None
                   and float(te["margin_mm"]) >= 0.20)
    checks = {
        "goal_distance_ok": (s.get("final_goal_distance_mm") is not None
                             and float(s["final_goal_distance_mm"]) <= 2.0),
        "arc_progress_ok": (s.get("final_arc_mm") is not None
                            and s.get("preflight", {}).get(
                                "reference_path_length_mm") is not None
                            and float(s["final_arc_mm"])
                            >= float(s["preflight"]["reference_path_length_mm"]) - 2.0),
        "lateral_ok": (arr.get("lateral_mm") is not None
                       and float(arr["lateral_mm"]) <= 1.0),
        "branch_ok": (target != "" and branch == target),
        "topology_ok": bool(topology_ok),
        "safety_ok": (int(s.get("n_substeps_below_minus_tol", 1)) == 0
                      and int(s.get("n_refinement_failed_substeps", 1)) == 0
                      and float(s.get("min_surface_gap_all_substeps_mm", -1)) >= -0.02),
        "no_safety_latch": not bool(s.get("safety_stopped", False)),
        "no_sim_error": not bool((s.get("preflight") or {}).get(
            "simulation_error", False)),
        "goal_reached": s.get("stop_reason") == "goal_reached",
    }
    ok = all(checks.values()) and bool(s.get("arrived"))
    return {
        "run": run_dir.name,
        "task_id": s.get("task_id"),
        "controller": s.get("controller_class"),
        "evidence_kind": ("current_run" if s.get("case")
                          == "unified_long_range_navigation_v1"
                          else "historical_artifact"),
        "n_steps": s.get("n_env_steps"),
        "n_substeps": s.get("n_substeps"),
        "final_arc_mm": s.get("final_arc_mm"),
        "goal_distance_mm": s.get("final_goal_distance_mm"),
        "lateral_mm": arr.get("lateral_mm"),
        "branch": branch,
        "target_branch": target,
        "min_gap_mm": s.get("min_surface_gap_all_substeps_mm"),
        "stop_reason": s.get("stop_reason"),
        "state_counts": s.get("state_counts"),
        "checks": checks,
        "status": "PASS" if ok else "FAIL",
        "why": "" if ok else ",".join(k for k, v in checks.items() if not v),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--outdir", default=str(UNIFIED))
    args = ap.parse_args(argv)
    run_dir = Path(args.run_dir)
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    row = analyze(run_dir)
    (run_dir / "verdict.json").write_text(
        json.dumps(row, ensure_ascii=False, indent=1), encoding="utf-8")
    csv_path = outdir / "MULTI_PATH_RESULTS.csv"
    fields = ["run", "task_id", "controller", "evidence_kind", "n_steps",
              "n_substeps", "final_arc_mm", "goal_distance_mm", "lateral_mm",
              "branch", "target_branch", "min_gap_mm", "stop_reason",
              "status", "why"]
    rows = []
    if csv_path.is_file():
        with open(csv_path, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
    rows = [r for r in rows if r.get("run") != row["run"]]
    rows.append({k: row.get(k) for k in fields})
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(json.dumps({"run": row["run"], "status": row["status"],
                      "why": row["why"]}, ensure_ascii=False))
    return 0 if row["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
