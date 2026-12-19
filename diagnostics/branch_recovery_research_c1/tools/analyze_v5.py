"""V4 单次运行分析与严格认证（只读归档）。

输出（每个 run 目录）：analysis_v4.json
字段：
- 运行摘要（到达 / 停止原因 / 最终弧长与目标距离 / 控制步数）；
- 状态计数（V4 状态标签）；
- 恢复事件（捕获、退出认证、回撤层、超退保护、重新接近、相位搜索、细化）；
- 统一账本（累计/单分岔回撤、滚转、步数）；
- **严格持续恢复认证**（计划书 §10.5）：进入确认后 20 步窗口内
  拓扑、目标深度、材料进给、真实空间推进、安全证据；
  不足 20 步标记 INCOMPLETE，不得当作成功。
"""
from __future__ import annotations

import argparse
import json
import math
from collections import Counter
from pathlib import Path


def _json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _events(run: Path):
    p = run / "v4_events.jsonl"
    out = []
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def _finite(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def strict_sustained(recs, event, events, window=20, entry_states=None,
                     junction_target=None):
    """进入确认后的严格持续恢复认证（独立于原生 entry_eval）。

    修复（指令 §7.2）：
    - 从确认进入对应的真实物理观测（event.control_step）开始，统计后续完整
      window 个实际执行动作：共 window+1 条记录 / window 个动作间隔
      （旧实现 20 行只覆盖 19 个动作间隔）；
    - 逐事件使用其自身分岔映射的任务目标支（不得混用最后一次恢复的目标支）；
    - 任何记录缺失或深度缺失 → INCOMPLETE，不得静默跳过；
    - 最近目标支占比纳入最终判定（旧实现计算但未参与判定）。
    """
    start_step = int(event.get("control_step"))
    by = {int(r["step"]): r for r in recs if r.get("step") is not None}
    target = junction_target
    rec = {"entry_step": start_step, "junction": event.get("junction"),
           "target_branch": target, "window": window}
    if target is None:
        rec.update({"status": "INCOMPLETE",
                    "why": "junction target branch unknown (task mapping missing)"})
        return rec
    steps = [s for s in range(start_step, start_step + window + 1)]
    rec["n_records"] = len(steps)
    missing = [s for s in steps if s not in by]
    if missing:
        rec.update({"status": "INCOMPLETE",
                    "why": f"missing {len(missing)}/{window+1} records: "
                           f"{missing[:8]}{'...' if len(missing) > 8 else ''}"})
        return rec
    rows = [by[s] for s in steps]
    bad = [s for s, r in zip(steps, rows)
           if r.get("arc_mm") is None or not r.get("xtips_mm")
           or r.get("safety") is None or r.get("branch") is None]
    if bad:
        rec.update({"status": "INCOMPLETE",
                    "why": f"records missing key fields: {bad[:8]}"})
        return rec
    st = entry_states or {}
    safe = all(bool((r.get("safety") or {}).get("ok")) for r in rows)
    xtips = [(r.get("xtips_mm") or [None])[0] for r in rows]
    feed = (None if any(v is None for v in xtips)
            else float(xtips[-1]) - float(xtips[0]))
    arcs = [_finite(r.get("arc_mm")) for r in rows]
    advance = (None if any(v is None for v in arcs)
               else float(arcs[-1]) - float(arcs[0]))
    nearest = [(r.get("branch") or {}).get("nearest") for r in rows]
    nearest_ok = (None if any(n is None for n in nearest)
                  else sum(1 for n in nearest if n == target) / len(nearest))
    depths = []
    for s, r in zip(steps, rows):
        c = r.get("controller") or {}
        d = _finite((c.get("v4") or {}).get("depth"))
        if d is None:
            # 交回冻结导航后 V4 日志消失：改用入口监视器归档（真实观测）
            d = _finite((st.get((int(s), str(event.get("junction")))) or {})
                        .get("depth_target_mm"))
        depths.append(d)
    if any(d is None for d in depths):
        rec.update({"status": "INCOMPLETE",
                    "why": "depth missing in sustained window"})
        return rec
    dep_min = min(depths)
    dep_final = depths[-1]
    cap_in_window = [e for e in events
                     if e.get("event") == "v4_competitor_captured"
                     and start_step < int(e.get("control_step") or -1)
                     <= start_step + window]
    checks = {
        "safety_all_ok": bool(safe),
        "material_feed_mm": feed,
        "material_feed_ok": bool(feed is not None and feed >= 0.10),
        "spatial_advance_mm": advance,
        "spatial_advance_ok": bool(advance is not None and advance >= 0.10),
        "nearest_target_ratio": nearest_ok,
        "nearest_target_ok": bool(nearest_ok is not None
                                  and nearest_ok >= 0.8),
        "depth_min_mm": dep_min,
        "depth_min_ok": bool(dep_min >= 1.0),
        "depth_final_mm": dep_final,
        "depth_ok": bool(dep_final >= 1.0),
        "no_capture_in_window": len(cap_in_window) == 0,
    }
    ok = all(bool(checks[k]) for k in (
        "safety_all_ok", "material_feed_ok", "spatial_advance_ok",
        "nearest_target_ok", "depth_min_ok", "depth_ok",
        "no_capture_in_window"))
    rec.update({"status": "CERTIFIED" if ok else "FAILED", "checks": checks})
    return rec


def _junction_targets(run: Path) -> dict:
    """任务分岔 → 实际目标支映射（task_used.json 为权威快照）。"""
    out = {}
    task = _json(run / "task_used.json", None)
    if not isinstance(task, dict):
        task = _json(run / "task.json", None)
    for j in (task or {}).get("junctions") or []:
        name = j.get("name")
        tb = (j.get("outgoing_branch") or "").replace("brain_branch_", "b")
        if name and tb:
            out[str(name)] = str(tb)
    return out


def analyze(run: Path) -> dict:
    nav = _json(run / "run_nav.json", {}) or {}
    summ = nav.get("summary") or {}
    recs = nav.get("records") or []
    ev = _events(run)
    ver = _json(run / "v4_versions.json", {}) or {}
    man = _json(run / "v4_manifest.json", {}) or {}
    cons = _json(run / "consistency_v4.json", {}) or {}
    # 原生 entry_eval（冻结验收）与独立恢复评价并列保存，互不覆盖
    native_entry = _json(run / "entry_eval.json", None)
    if native_entry is None and isinstance(summ.get("entry_eval"), dict):
        native_entry = summ["entry_eval"]
    states = Counter()
    for r in recs:
        v4 = ((r.get("controller") or {}).get("v4") or {})
        if v4.get("state"):
            states[str(v4["state"])] += 1
        elif r.get("mode"):
            states[str(r["mode"]).split(":")[0]] += 1
    kinds = Counter(e.get("event") for e in ev)
    ledger = {}
    for e in ev:
        if isinstance(e.get("ledger"), dict):
            ledger = e["ledger"]
    recovered = [e for e in ev if e.get("event") == "v4_target_recovered"]
    est = {}
    ep = run / "entry_states.jsonl"
    if ep.is_file():
        for line in ep.read_text(encoding="utf-8").splitlines():
            try:
                e = json.loads(line)
                est[(int(e["step"]), str(e.get("junction")))] = e
            except Exception:
                pass
    jt = _junction_targets(run)
    strict = []
    for e in recovered:
        strict.append(strict_sustained(
            recs, e, ev, entry_states=est,
            junction_target=jt.get(str(e.get("junction")))))
    analysis = {
        "schema": "branch_recovery_analysis_v4",
        "run_dir": str(run),
        "intervention": man.get("intervention") or ver.get("intervention"),
        "task_id": summ.get("task_id"),
        "stop_reason": summ.get("stop_reason"),
        "arrived": bool(summ.get("arrived")),
        "final_arc_mm": summ.get("final_arc_mm"),
        "max_arc_mm": summ.get("max_arc_mm"),
        "final_goal_distance_mm": summ.get("final_goal_distance_mm"),
        "n_control_steps": summ.get("n_control_steps"),
        "policy_hash_v5": ver.get("policy_hash_v5"),
        "algorithm_config_hash": ver.get("algorithm_config_hash"),
        "physical_config_hash": ver.get("physical_config_hash"),
        "run_config_hash": ver.get("run_config_hash"),
        "junction_targets": jt,
        "state_counts": dict(states),
        "event_counts": {k: v for k, v in kinds.items() if k},
        "recovered_events": recovered,
        "strict_sustained": strict,
        "native_entry_eval": native_entry,
        "ledger": ledger,
        "capture_events": [e for e in ev
                           if e.get("event") == "v4_competitor_captured"],
        "exit_certified": [e for e in ev
                           if e.get("event") == "v4_exit_certified"],
        "release_events": [e for e in ev if e.get("event") in (
            "v4_release_begin", "v4_release_done", "v4_release_escalate",
            "v4_over_retract_guard", "v4_release_unverified")],
        "reapproach_events": [e for e in ev if e.get("event") in (
            "v4_reapproach_cycle", "v4_reapproach_region",
            "v4_reapproach_jam", "v4_reapproach_budget")],
        "search_events": [e for e in ev if e.get("event") in (
            "v4_search_begin", "v4_phase_search_exhausted",
            "v4_roll_denied", "v4_refinement_queued",
            "v4_refinement_queued2", "v4_refinement_rejected",
            "v4_roll_budget")],
        "consistency": {"pass": cons.get("pass"),
                        "reasons": cons.get("reasons"),
                        "counts": cons.get("counts")},
    }
    (run / "analysis_v4.json").write_text(
        json.dumps(analysis, ensure_ascii=False, indent=1, default=str),
        encoding="utf-8")
    return analysis


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    root = Path(args.root).resolve()
    runs = ([root] if (root / "run_nav.json").is_file()
            else sorted(p for p in root.iterdir()
                        if p.is_dir() and (p / "run_nav.json").is_file()))
    index = {}
    for run in runs:
        a = analyze(run)
        index[run.name] = {k: a[k] for k in (
            "intervention", "task_id", "stop_reason", "arrived",
            "final_arc_mm", "final_goal_distance_mm", "n_control_steps",
            "state_counts", "strict_sustained")}
    dest = Path(args.out) if args.out else root / "analysis_index_v4.json"
    dest.write_text(json.dumps(index, ensure_ascii=False, indent=1,
                              default=str), encoding="utf-8")
    print(json.dumps({k: {"stop": v["stop_reason"], "arrived": v["arrived"],
                          "strict": [s.get("status") for s in
                                     v["strict_sustained"]]}
                      for k, v in index.items()}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
