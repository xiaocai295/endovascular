"""人工停止后的离线归档：把 A/B 已落盘记录整理成带 `partial=true` 的对照数据。

背景：A_branch_137 / B_branch_37 在 J1 进入 `jr_*` 重试循环，用户要求停止无效循环。
停止方式为 SIGINT（正常用户中断），**不是**安全锁存、**不是** wall_budget、**不是**到达。
runner 的 `_finalize()` 未执行，因此：
- 逐步记录（progress.json，最多落后 4 步）、全子步安全日志（safety_trace.csv）、
  health.jsonl、run_meta.json 均已保存；
- 检查点 DOF 快照（内存中的 `checkpoints[*].frame`）未落盘——这是本次人工停止的
  唯一数据损失，在此显式记录，不做补造。

本脚本不修改任何原始文件，只新增 `run_nav_partial.json` 与 `MANUAL_STOP.json`。
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TOL = 0.02
RUNS = ["A_branch_137", "B_branch_37"]


def load_json(p: Path):
    return json.loads(p.read_text())


def safety_rows(p: Path):
    rows = []
    with open(p, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            def f(k):
                v = r.get(k)
                try:
                    return float(v) if v not in (None, "", "None") else None
                except ValueError:
                    return None
            rows.append({"gap": f("min_surface_gap"), "cap": f("capsule_min_gap"),
                         "ok": r.get("ok") == "True", "reason": r.get("reason") or ""})
    return rows


def jr_events(recs):
    out = {"n_backout_steps": 0, "n_ok_settle": 0, "n_retry": 0,
           "n_stall_detected": 0, "cycles": []}
    in_ep = False
    for r in recs:
        m = str(r.get("mode") or "")
        if m.startswith("jr_backout"):
            out["n_backout_steps"] += 1
        if m.startswith("jr_ok_settle"):
            out["n_ok_settle"] += 1
        if m.startswith("jr_retry"):
            out["n_retry"] += 1
        if m.startswith("stall_detected"):
            out["n_stall_detected"] += 1
        if m.startswith("jr_") and not in_ep:
            out["cycles"].append({"step": r["step"], "arc": r["arc_mm"], "mode": m})
            in_ep = True
        elif not m.startswith("jr_"):
            in_ep = False
    return out


def junction_state(recs, task):
    out = []
    for j in task["junctions"]:
        a = float(j["arc_on_reference_mm"])
        tgt = j["outgoing_branch"].replace("brain_branch_", "b")
        sib = (j.get("primary_competitor") or "").replace("brain_branch_", "b")
        first = next((r for r in recs if r["arc_mm"] >= a), None)
        post = [r for r in recs if r["arc_mm"] > a + 0.3]
        hold, entered = 0, False
        k = 0
        for r in post:
            nb = (r.get("branch") or {}).get("nearest")
            k = k + 1 if nb == tgt else 0
            if k >= 3:
                entered = True
                break
        for r in post:
            if (r.get("branch") or {}).get("nearest") == tgt:
                hold += 1
        out.append({"name": j["name"], "arc": a, "target": tgt, "sibling": sib,
                    "first_cross": (None if first is None else
                                    {"step": first["step"], "arc": first["arc_mm"],
                                     "lateral": first["lateral_mm"]}),
                    "entered_target_sustained": bool(entered),
                    "target_hold_steps": hold,
                    "n_post_steps": len(post)})
    return out


def main():
    for name in RUNS:
        d = HERE / "runs" / name
        task = load_json(d / "task_used.json")
        meta = load_json(d / "run_meta.json")
        prog = load_json(d / "progress_at_stop.json")
        recs = [r for r in prog["records"] if int(r.get("step", -1)) >= 0]
        saf = safety_rows(d / "safety_trace_at_stop.csv")
        gaps = [x["gap"] for x in saf if x["gap"] is not None]
        caps = [x["cap"] for x in saf if x["cap"] is not None]
        health = [json.loads(x) for x in
                  (d / "health_at_stop.jsonl").read_text().strip().splitlines() if x.strip()]
        arcs = [r["arc_mm"] for r in recs]
        gds = [r["goal_distance_mm"] for r in recs]
        last = recs[-1]
        partial = {
            "case": "multi_path_long_range_validation_v1",
            "task_id": task["task_id"],
            "partial": True,
            "stop_reason": "manual_stop_user_request",
            "stop_note": ("用户要求停止 J1 无效恢复循环；SIGINT 正常中断。"
                          "不是安全锁存、不是 wall_budget、不是到达；"
                          "runner._finalize() 未执行。"),
            "archive_limitations": [
                "检查点 DOF/碰撞点快照（内存中的 checkpoints[*].frame）未落盘；",
                "progress 记录最多落后实际步数 4 步（每 5 步落盘一次）；",
                "summary 由 offline 归档脚本重算，不是 runner 原生输出的 summary。",
            ],
            "task_file": str(d / "task_used.json"),
            "task_sha256": meta.get("task_sha256"),
            "pid": meta.get("pid"),
            "argv": meta.get("argv"),
            "seed": meta.get("seed"),
            "tip": meta.get("tip"),
            "started_at": meta.get("started_at"),
            "max_nav_steps_declared": meta.get("max_nav_steps"),
            "max_wall_min_declared": meta.get("max_wall_min"),
            "n_env_steps": len(recs),
            "n_substeps": len(saf),
            "max_arc_mm": float(max(arcs)) if arcs else None,
            "max_safe_arc_mm": float(max(
                [r["arc_mm"] for r in recs
                 if (r.get("safety") or {}).get("ok") is True] or [np.nan])),
            "final_arc_mm": float(last["arc_mm"]),
            "final_goal_distance_mm": float(last["goal_distance_mm"]),
            "final_lateral_mm": float(last["lateral_mm"]),
            "final_tip_mm": last["tip_pos_mm"],
            "final_cath_tip_mm": last["cath_tip_pos_mm"],
            "final_xtips_mm": last["xtips_mm"],
            "final_rotations_rad": last["rotations_rad"],
            "final_branch": last.get("branch"),
            "goal_mm": task["reference_path"]["goal_mm"],
            "length_mm": task["reference_path"]["length_mm"],
            "route": task["route"],
            "junctions": junction_state(recs, task),
            "jr_events": jr_events(recs),
            "safety": {
                "min_gap_mm": float(min(gaps)) if gaps else None,
                "min_capsule_gap_mm": float(min(caps)) if caps else None,
                "n_negative": int(sum(1 for g in gaps if g < 0)),
                "n_below_minus_tol": int(sum(1 for g in gaps if g < -TOL)),
                "n_substeps": len(saf),
                "n_not_ok": int(sum(1 for x in saf if not x["ok"])),
                "reasons": sorted({x["reason"] for x in saf if not x["ok"]}),
            },
            "health_last": health[-1] if health else None,
            "records": recs,
        }
        (d / "run_nav_partial.json").write_text(
            json.dumps(partial, ensure_ascii=False, indent=1), encoding="utf-8")
        (d / "MANUAL_STOP.json").write_text(json.dumps({
            "task_id": task["task_id"], "stop_mode": "SIGINT (user request)",
            "stop_time": __import__("time").strftime("%Y-%m-%d %H:%M:%S"),
            "last_step": last["step"], "last_arc_mm": last["arc_mm"],
            "max_arc_mm": float(max(arcs)),
            "is_safety_failure": False, "is_wall_budget": False, "is_arrival": False,
            "preserved": ["progress_at_stop.json/npz", "safety_trace_at_stop.csv",
                          "health_at_stop.jsonl", "run_meta.json", "task_used.json",
                          "logs/<run>.log"],
            "lost": ["checkpoint DOF/collision frames (in-memory, not finalized)"],
        }, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[archive] {name}: steps={len(recs)} substeps={len(saf)} "
              f"max_arc={max(arcs):.3f} jr_ok_settle={partial['jr_events']['n_ok_settle']} "
              f"retry={partial['jr_events']['n_retry']}")

        # 逐事件表（供报告引用）
        cyc = partial["jr_events"]["cycles"]
        print(f"   jr 周期首步: {[c['step'] for c in cyc][:12]}")


if __name__ == "__main__":
    main()
