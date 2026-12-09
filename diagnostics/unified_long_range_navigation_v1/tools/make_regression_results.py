"""汇总统一导航的离线/前缀/动作/长程结果为 REGRESSION_RESULTS.json。"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
RESULTS = UNIFIED / "results"


def _load(p: Path):
    return json.loads(p.read_text(encoding="utf-8")) if p.is_file() else None


def _verdict(d: Path):
    for name in ("verdict.json", "verification_strict.json",
                 "verification.json"):
        p = d / name
        if p.is_file():
            v = json.loads(p.read_text(encoding="utf-8"))
            if name == "verdict.json":
                return v
            return {"status": v.get("status"), "why": ",".join(
                v.get("reasons") or [])}
    return {}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(UNIFIED / "REGRESSION_RESULTS.json"))
    args = ap.parse_args(argv)

    offline = _load(RESULTS / "offline_tests.json")
    replay = _load(RESULTS / "offline_replay_regression.json")
    prefix = _load(RESULTS / "d2_prefix20.json")
    parity = _load(RESULTS / "dev20_vs_history_D2.json")
    capability = _load(RESULTS / "action_capability_entry_v2/action_capability.json")
    capability_v1 = _load(RESULTS / "action_capability_entry/action_capability.json")

    runs = []
    for d in sorted(RESULTS.iterdir()):
        p = d / "run_nav.json"
        if not d.is_dir() or not p.is_file():
            continue
        s = json.loads(p.read_text(encoding="utf-8")).get("summary") or {}
        if s.get("case") != "unified_long_range_navigation_v1":
            continue
        if not (d.name.startswith("formal_")
                or d.name.startswith("dev_branch_")
                or d.name.startswith("final_")):
            continue
        v = _verdict(d)
        # 控制步只统计真实动作周期；旧归档回退到 n_env_steps 并标注
        n_steps = s.get("n_control_steps")
        src = "n_control_steps"
        if n_steps is None:
            n_steps = s.get("n_env_steps")
            src = "n_env_steps(fallback)"
        runs.append({
            "run": d.name,
            "task_id": s.get("task_id"),
            "n_steps": n_steps,
            "n_steps_source": src,
            "n_substeps": s.get("n_substeps"),
            "arrived": s.get("arrived"),
            "stop_reason": s.get("stop_reason"),
            "final_arc_mm": s.get("final_arc_mm"),
            "final_goal_distance_mm": s.get("final_goal_distance_mm"),
            "min_surface_gap_mm": s.get("min_surface_gap_all_substeps_mm"),
            "n_capsule_below_tol": s.get("n_capsule_below_minus_tol"),
            "n_refinement_passed": s.get("n_refinement_passed_substeps"),
            "n_substeps_below_minus_tol": s.get("n_substeps_below_minus_tol"),
            "state_counts": s.get("state_counts"),
            "entry_classes": ((s.get("entry_eval") or {}).get("summary")
                              or {}).get("classes"),
            "policy_hash": s.get("policy_hash"),
            "policy_config_hash": s.get("policy_config_hash"),
            "status": v.get("status", "UNVERIFIED"),
            "why": v.get("why", "verdict/verification missing"),
        })

    out = {
        "schema": "unified_navigation_regression_v2",
        "offline": offline,
        "replay_regression": replay,
        "prefix_regression": {
            "d2_20steps": None if prefix is None else {
                "status": prefix.get("status"),
                "steps_requested": prefix.get("steps_requested"),
                "steps_completed": prefix.get("steps_completed"),
                "pass": prefix.get("pass"),
                "fail": prefix.get("fail"),
                "stop_reason": prefix.get("stop_reason"),
                "substeps": sum(int(s.get("n_substeps", 0))
                                for s in prefix.get("steps", [])),
                "evidence_kind": prefix.get("evidence_kind"),
            },
            "dev20_vs_history": parity,
        },
        "action_capability": None if capability is None else {
            "status": capability.get("status"),
            "n_control_steps": capability.get("n_control_steps"),
            "n_substeps": capability.get("n_substeps"),
            "segments": [{k: s.get(k) for k in (
                "name", "classification", "material_delta_mm",
                "tip_delta_mm", "n_substeps", "all_substeps_safe")}
                for s in capability.get("segments", [])],
        },
        "action_capability_negative": None if capability_v1 is None else {
            "status": capability_v1.get("status"),
            "stop_reason": capability_v1.get("stop_reason"),
            "note": "导管极小插入(<0.01mm)时尖端重建边界；未修改冻结模型",
        },
        "long_runs": runs,
        "summary": {
            "n_long_runs": len(runs),
            "n_pass": sum(1 for r in runs if r["status"] == "PASS"),
            "n_fail": sum(1 for r in runs if r["status"] == "FAIL"),
            "n_incomplete": sum(1 for r in runs
                                if r["status"] == "INCOMPLETE"),
            "n_unverified": sum(1 for r in runs
                                if r["status"] == "UNVERIFIED"),
            "n_version_mismatch": sum(1 for r in runs
                                      if r["status"] == "VERSION_MISMATCH"),
            "n_not_run": sum(1 for r in runs if r["status"] == "NOT_RUN"),
        },
    }
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    print(json.dumps(out["summary"], ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
