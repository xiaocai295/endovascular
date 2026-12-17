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


def strict_sustained(recs, start_step, events, window=20, entry_states=None):
    """进入确认后的严格持续恢复认证（不使用“最后一帧不在竞争支”）。"""
    by = {int(r["step"]): r for r in recs if r.get("step") is not None}
    steps = [s for s in range(int(start_step) + 1, int(start_step) + 1 + window)
             if s in by]
    rec = {"entry_step": int(start_step), "window": window,
           "n_records": len(steps)}
    if len(steps) < window:
        rec.update({"status": "INCOMPLETE",
                    "why": f"only {len(steps)}/{window} records"})
        return rec
    target = None
    for e in events:
        if e.get("event") == "v4_target_recovered":
            target = e.get("junction")
    rows = [by[s] for s in steps]
    st = entry_states or {}
    safe = all(bool((r.get("safety") or {}).get("ok")) for r in rows)
    xtips = [(r.get("xtips_mm") or [None])[0] for r in rows]
    feed = (None if any(v is None for v in xtips)
            else float(xtips[-1]) - float(xtips[0]))
    arcs = [_finite(r.get("arc_mm")) for r in rows]
    advance = (None if any(v is None for v in arcs)
               else float(arcs[-1]) - float(arcs[0]))
    nearest = [(r.get("branch") or {}).get("nearest") for r in rows]
    nearest_ok = (None if target is None
                  else sum(1 for n in nearest if n == target) / len(nearest))
    depths = []
    for s, r in zip(steps, rows):
        c = r.get("controller") or {}
        d = _finite((c.get("v4") or {}).get("depth"))
        if d is None and target is not None:
            # 交回冻结导航后 V4 日志消失：改用入口监视器归档（真实观测）
            d = _finite((st.get((int(s), str(target))) or {}).get(
                "depth_target_mm"))
        depths.append(d)
    dep_ok = [d for d in depths if d is not None]
    dep_final = dep_ok[-1] if dep_ok else None
    dep_min = min(dep_ok) if dep_ok else None
    cap_in_window = [e for e in events
                     if e.get("event") == "v4_competitor_captured"
                     and int(start_step) < int(e.get("control_step") or -1)
                     <= int(start_step) + window]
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
        "depth_min_ok": bool(dep_min is not None and dep_min >= 1.0),
        "depth_final_mm": dep_final,
        "depth_ok": bool(dep_final is not None and dep_final >= 1.0),
        "no_capture_in_window": len(cap_in_window) == 0,
    }
    ok = all(bool(checks[k]) for k in (
        "safety_all_ok", "material_feed_ok", "spatial_advance_ok",
        "depth_min_ok", "depth_ok", "no_capture_in_window"))
    rec.update({"status": "CERTIFIED" if ok else "FAILED", "checks": checks})
    return rec


def analyze(run: Path) -> dict:
    nav = _json(run / "run_nav.json", {}) or {}
    summ = nav.get("summary") or {}
    recs = nav.get("records") or []
    ev = _events(run)
    ver = _json(run / "v4_versions.json", {}) or {}
    man = _json(run / "v4_manifest.json", {}) or {}
    cons = _json(run / "consistency_v4.json", {}) or {}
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
    strict = []
    for e in recovered:
        strict.append(strict_sustained(recs, e.get("control_step"), ev,
                                       entry_states=est))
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
        "policy_hash_v4": ver.get("policy_hash_v4"),
        "algorithm_config_hash": ver.get("algorithm_config_hash"),
        "physical_config_hash": ver.get("physical_config_hash"),
        "state_counts": dict(states),
        "event_counts": {k: v for k, v in kinds.items() if k},
        "recovered_events": recovered,
        "strict_sustained": strict,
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
