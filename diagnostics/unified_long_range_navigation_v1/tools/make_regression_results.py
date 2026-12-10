"""汇总统一导航的离线/前缀/动作/长程结果为 REGRESSION_RESULTS.json。"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
RESULTS = UNIFIED / "results"

METRICS_DEFINITIONS = {
    "control_step": "真实下发并执行动作的控制周期数；记录 step 从 1 开始，0 为接管、-1 为初始",
    "n_control_steps": "控制步权威字段（n_env_steps 为同值兼容字段）",
    "substeps": "safety_trace 行数；每控制步 44（44×0.003 s）",
    "entry_step_alignment": "分岔观测的 control_step 与 runner 控制步按物理状态对齐（历史运行偏移 1）",
    "min_surface_gap": "离散采样点到网格的最小有符号距离，判据 >= -tol",
    "capsule_min_gap": "胶囊离散采样+slack 的保守下界，仅用于触发精化，不得解释为穿壁",
    "capsule_refined_bound": "局部连续精化界；安全认证以它为准（>= -tol 且 refined_pass）",
    "n_below_tol": "子步内低于容差的采样点数，必须为 0",
    "cum_retract": "按器械 sum(max(0,-Δxtip))；负命令周期数单列为回撤周期",
    "junction_certification": "sustained_target（监测器）或 traversed_target（深度≥2.0+优势≥0.05+越过分岔≥1.0+拓扑一致）",
    "version_config": ("policy_hash 绑定源码+全配置+任务声明；policy_hash_legacy 为 v9 口径；"
                       "policy_config_hash 为同任务配置；config_digest 跨路径可比；"
                       "physical_config_hash 为物理环境指纹"),
}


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
        "schema": "unified_navigation_regression_v3",
        "metrics_definitions": METRICS_DEFINITIONS,
        "test_kinds": {
            "recovery": (offline or {}).get("by_kind"),
            "replay": (replay or {}).get("by_kind"),
            "contract": (offline or {}).get("by_kind"),
            "note": "known_defect 的 PASS 表示缺陷仍存在且被复现，不代表已修复",
        },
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
