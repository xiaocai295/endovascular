"""方法对照汇总（C0 冻结 v9 vs V4 各干预）。

只读取归档；不改变任何结果。输出：
  summary/compare_methods.csv
  summary/compare_methods.json
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

ENDO = Path(__file__).resolve().parents[3]
V9 = ENDO / "diagnostics/unified_long_range_navigation_v1/results"
V9_RUNS = {
    "b137": "final_b137_b3_v9",
    "b75": None,
    "b116": "final_b116_v9",
    "b22": "final_b22_v9",
    "b49": "final_b49_v6",
    "b131": "final_b131_v6",
}


def _json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _row_from_analysis(a: dict) -> dict:
    led = a.get("ledger") or {}
    cum = led.get("cum") or {}
    rec = [s.get("status") for s in (a.get("strict_sustained") or [])]
    counts = a.get("event_counts") or {}
    return {
        "intervention": a.get("intervention"),
        "task_id": a.get("task_id"),
        "stop_reason": a.get("stop_reason"),
        "arrived": a.get("arrived"),
        "final_arc_mm": a.get("final_arc_mm"),
        "final_goal_distance_mm": a.get("final_goal_distance_mm"),
        "n_control_steps": a.get("n_control_steps"),
        "wire_retract_mm": cum.get("wire_retract_mm"),
        "cath_retract_mm": cum.get("cath_retract_mm"),
        "wire_roll_rad": cum.get("wire_roll_rad"),
        "recovery_steps": cum.get("steps"),
        "captures": counts.get("v4_competitor_captured", 0),
        "exit_certified": counts.get("v4_exit_certified", 0),
        "releases": counts.get("v4_release_begin", 0),
        "over_retract_guard": counts.get("v4_over_retract_guard", 0),
        "phase_search_exhausted": counts.get("v4_phase_search_exhausted", 0),
        "strict_sustained": "|".join([s for s in rec if s]) or None,
        "policy_hash_v4": a.get("policy_hash_v4"),
        "consistency_pass": (a.get("consistency") or {}).get("pass"),
    }


def _row_from_v9(name: str, run_dir: Path) -> dict:
    nav = _json(run_dir / "run_nav.json", {}) or {}
    s = nav.get("summary") or {}
    return {
        "intervention": "C0_v9",
        "task_id": s.get("task_id"),
        "stop_reason": s.get("stop_reason"),
        "arrived": s.get("arrived"),
        "final_arc_mm": s.get("final_arc_mm"),
        "final_goal_distance_mm": s.get("final_goal_distance_mm"),
        "n_control_steps": s.get("n_control_steps"),
        "wire_retract_mm": None,
        "cath_retract_mm": None,
        "wire_roll_rad": s.get("roll_total_rad"),
        "recovery_steps": None,
        "captures": None,
        "exit_certified": None,
        "releases": None,
        "over_retract_guard": None,
        "phase_search_exhausted": None,
        "strict_sustained": None,
        "policy_hash_v4": None,
        "consistency_pass": None,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--v4-root", default=str(
        ENDO / "diagnostics/branch_recovery_research_v4/results"))
    ap.add_argument("--out-dir", default=str(
        ENDO / "diagnostics/branch_recovery_research_v4/summary"))
    args = ap.parse_args()
    rows = []
    for key, name in V9_RUNS.items():
        if not name:
            continue
        d = V9 / name
        if (d / "run_nav.json").is_file():
            r = _row_from_v9(key, d)
            r.update({"run": f"v9_{name}", "path": key})
            rows.append(r)
    root = Path(args.v4_root)
    if root.is_dir():
        for run in sorted(p for p in root.iterdir() if p.is_dir()):
            a = _json(run / "analysis_v4.json")
            if not a:
                continue
            r = _row_from_analysis(a)
            r.update({"run": run.name, "path": (a.get("task_id") or "").replace(
                "A_branch_", "b").replace("B_branch_", "b")})
            rows.append(r)
    cols = ["run", "path", "intervention", "task_id", "stop_reason", "arrived",
            "final_arc_mm", "final_goal_distance_mm", "n_control_steps",
            "wire_retract_mm", "cath_retract_mm", "wire_roll_rad",
            "recovery_steps", "captures", "exit_certified", "releases",
            "over_retract_guard", "phase_search_exhausted",
            "strict_sustained", "policy_hash_v4", "consistency_pass"]
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    with (out_dir / "compare_methods.csv").open("w", newline="",
                                                encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in cols})
    (out_dir / "compare_methods.json").write_text(
        json.dumps({"schema": "branch_recovery_compare_methods_v4",
                    "rows": rows}, ensure_ascii=False, indent=1),
        encoding="utf-8")
    print(json.dumps({"n_rows": len(rows),
                      "v4_runs": [r["run"] for r in rows
                                  if r.get("policy_hash_v4")]},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
