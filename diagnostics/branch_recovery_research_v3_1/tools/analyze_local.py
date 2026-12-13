"""局部实验七项验收指标（只读归档，不在线控制）。

用法：
  python tools/analyze_local.py --run-dir results/m1_b116_A_s195 \
      --out results/m1_b116_A_s195/analysis.json

七项（任务 §8）：
  1 target_first_entry      接管后首次正确目标支进入
  2 competitor_topology_exit 最后一次竞争支进入后的拓扑一致退出
  3 effective_push_recovery  退出后的有效推进恢复（3 步因果窗）
  4 target_reentry           最后一次竞争支之后的目标支重进入
  5 continued_push           重进入后的持续弧长推进（默认 20 步）
  6 full_target_arrival      完整目标到达（arrived 且距离≤2 mm）
  7 safety_recovery_cost     安全/恢复代价（间隙、回撤、滚转、恢复步数）
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Dict, List, Optional


def _load_json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _finite(x) -> Optional[float]:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if abs(v) != float("inf") and v == v else None


def _records(run: Path) -> List[Dict]:
    d = _load_json(run / "run_nav.json", {}) or {}
    return [r for r in (d.get("records") or []) if r.get("step") is not None]


def _actions(run: Path) -> List[Dict]:
    p = run / "actions.csv"
    if not p.is_file():
        return []
    out = []
    for r in csv.DictReader(open(p, encoding="utf-8")):
        try:
            s = int(float(r.get("step")))
        except (TypeError, ValueError):
            continue
        out.append({"step": s, **r})
    return out


def _manifest(run: Path) -> Dict:
    return _load_json(run / "research_manifest.json", {}) or {}


def _entry_eval(run: Path) -> Dict:
    return _load_json(run / "entry_eval.json", {}) or {}


def _pick_junction(run: Path, evald: Dict, handover_arc) -> Optional[str]:
    """按接管弧长选择本实验实际测试的分岔（不是从 tag 猜）。"""
    try:
        task = _load_json(run / "task_used.json", {}) or {}
        juncs = task.get("junctions") or []
    except Exception:
        juncs = []
    names = set((evald.get("junctions") or {}).keys())
    cands = []
    for j in juncs:
        n = str(j.get("name"))
        if n not in names:
            continue
        try:
            a = float(j.get("arc_on_reference_mm"))
        except (TypeError, ValueError):
            continue
        if handover_arc is not None and a > float(handover_arc) + 3.5:
            continue
        cands.append((abs(a - float(handover_arc or a)), n))
    if cands:
        return min(cands)[1]
    return next(iter(names), None)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--out", default=None)
    ap.add_argument("--tag", default="")
    ap.add_argument("--continued-window", type=int, default=20)
    args = ap.parse_args()
    run = Path(args.run_dir).resolve()
    man = _manifest(run)
    prefix = man.get("prefix") or {}
    handover = int(prefix.get("handover_step") or 0)
    recs = _records(run)
    acts = _actions(run)
    evald = _entry_eval(run)
    tag = args.tag or run.name

    exp_recs = [r for r in recs if int(r["step"]) >= handover] if handover else recs
    pre_recs = [r for r in recs if int(r["step"]) < handover] if handover else []
    exp_acts = [r for r in acts if int(r["step"]) >= handover] if handover else acts

    # 初始状态（接管后第一条有动作记录之前的状态 = 前缀末状态）
    init = None
    if handover and pre_recs:
        last = pre_recs[-1]
        init = {"step": int(last["step"]), "arc_mm": last.get("arc_mm"),
                "tip_pos_mm": last.get("tip_pos_mm"),
                "material_mm": last.get("material_mm")}
    first_exp = exp_recs[0] if exp_recs else None
    junction = (_pick_junction(run, evald, init.get("arc_mm") if init else None)
                if evald else None)

    summary = _load_json(run / "run_nav.json", {}).get("summary", {}) or {}
    jr = ((evald.get("junctions") or {}).get(junction or "", {}) or {})
    events = jr.get("events") or {}
    cr = jr.get("competitor_recovery") or {}
    start_arc = (_finite(init.get("arc_mm")) if init else None)
    final_arc = _finite(summary.get("final_arc_mm"))
    if final_arc is None and exp_recs:
        final_arc = _finite(exp_recs[-1].get("arc_mm"))
    goal_d = _finite(summary.get("final_goal_distance_mm"))
    if goal_d is None and exp_recs:
        goal_d = _finite(exp_recs[-1].get("goal_distance_mm"))
    reached = bool(goal_d is not None and goal_d <= 2.0)
    arrived = bool(summary.get("arrived")) and reached

    # 持续推进：重进入记录步之后的 arc 增量
    cont = None
    re_rec = events.get("reenter_record_step")
    if re_rec is not None:
        after = [r for r in recs if int(r["step"]) > int(re_rec)]
        if after:
            a0 = _finite(after[0].get("arc_mm"))
            a1 = _finite(after[min(len(after) - 1,
                                   args.continued_window - 1)].get("arc_mm"))
            if a0 is not None and a1 is not None:
                cont = {"window": min(len(after), args.continued_window),
                        "arc_gain_mm": a1 - a0}

    # 恢复代价
    def _neg(v):
        f = _finite(v)
        return max(0.0, -f) if f is not None else 0.0

    retract_w = sum(_neg(r.get("v_w_cmd")) * 0.132 for r in exp_acts)
    retract_c = sum(_neg(r.get("v_c_cmd")) * 0.132 for r in exp_acts)
    roll_rad = sum(abs(_finite(r.get("w_w_cmd")) or 0.0) * 0.132
                   for r in exp_acts)
    modes: Dict[str, int] = {}
    for r in exp_acts:
        m = str(r.get("mode") or "")
        key = m.split("[")[0].split(":")[0]
        modes[key] = modes.get(key, 0) + 1

    entry_class = jr.get("entry_class")
    certified = bool(jr.get("certified"))
    target_first = None
    if certified:
        target_first = {"class": entry_class,
                        "record_step": jr.get("certified_at_record_step"),
                        "decision_step": jr.get("certified_at_step"),
                        "frames": jr.get("confirmation_frames")}

    out = {
        "schema": "branch_recovery_local_analysis_v2",
        "tag": tag,
        "run_dir": str(run),
        "mode": man.get("mode"),
        "variant": man.get("variant"),
        "m2r_flip": man.get("m2r_flip"),
        "junction": junction,
        "handover_step": handover,
        "prefix_n": prefix.get("n_prefix"),
        "status": {
            "stop_reason": summary.get("stop_reason"),
            "arrived": arrived,
            "partial": summary.get("partial"),
            "n_control_steps": summary.get("n_control_steps"),
            "n_substeps": summary.get("n_substeps"),
            "guard_events": summary.get("guard_events"),
        },
        "initial_state": init,
        "first_experiment_record": first_exp,
        "criteria": {
            "1_target_first_entry": target_first,
            "2_competitor_topology_exit": {
                "exit_confirmed_record_step":
                    events.get("exit_confirmed_record_step"),
                "exit_topology": events.get("exit_topology"),
                "last_competitor_record_step":
                    cr.get("last_entered_competitor_record_step"),
            },
            "3_effective_push_recovery": {
                "record_step": events.get("resume_confirmed_record_step"),
                "evidence": events.get("resume_confirmed_evidence"),
            },
            "4_target_reentry": {
                "record_step": events.get("reenter_record_step"),
                "decision_step": events.get("reenter_decision_step"),
                "after_last_competitor":
                    events.get("reentry_after_last_competitor"),
            },
            "5_continued_push": cont,
            "6_full_target_arrival": {
                "arrived": arrived,
                "goal_distance_mm": goal_d,
                "final_arc_mm": final_arc,
                "start_arc_mm": start_arc,
                "experiment_arc_gain_mm": (
                    (final_arc - start_arc)
                    if final_arc is not None and start_arc is not None else None),
            },
            "7_safety_recovery_cost": {
                "min_surface_gap_all_substeps_mm":
                    summary.get("min_surface_gap_all_substeps_mm"),
                "n_substeps_below_minus_tol":
                    summary.get("n_substeps_below_minus_tol"),
                "n_refinement_failed_substeps":
                    summary.get("n_refinement_failed_substeps"),
                "wire_retract_mm": retract_w,
                "cath_retract_mm": retract_c,
                "roll_rad": roll_rad,
                "mode_counts": modes,
            },
        },
        "entry_eval_summary": evald.get("summary"),
        "research_events": _load_json(run / "research_events.jsonl", None),
    }
    # jsonl 不是单个 JSON；单独保留计数
    evp = run / "research_events.jsonl"
    if evp.is_file():
        lines = open(evp, encoding="utf-8").read().splitlines()
        out["research_events"] = {
            "n": len(lines),
            "m2r_candidate_begin": sum(
                1 for line in lines if '"m2r_candidate_begin"' in line),
            "m2r_candidate_eval": sum(
                1 for line in lines if '"m2r_candidate_eval"' in line),
            "m2r_candidate_noop": sum(
                1 for line in lines
                if '"m2r_candidate_noop_phase"' in line),
            "m2r_support_begin": sum(
                1 for line in lines if '"m2r_support_begin"' in line),
            "m2r_support_end": sum(
                1 for line in lines if '"m2r_support_end"' in line),
            "j2_success": sum(
                1 for line in lines if '"j2_success"' in line),
        }
    dest = Path(args.out) if args.out else (run / "analysis.json")
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1),
                    encoding="utf-8")
    print(json.dumps({"tag": tag, "out": str(dest),
                      "criteria": out["criteria"]},
                     ensure_ascii=False, default=float)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
