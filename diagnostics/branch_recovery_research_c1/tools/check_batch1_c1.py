"""C1 第一批（c1a_b22_B / c1a_b137_s188）机器可读验收检查（只读）。

对照 run_expectations_c1_batch1.json 逐项核对真实运行产物：
- 前缀一致性（consistency_v4.json）；
- 接管深度变化（entry_states.jsonl）；
- 方向竞争决策 / 预对齐 / 进度决策事件（v4_events.jsonl）；
- 真实基端旋转 vs 请求滚转；
- 严格持续恢复（analysis_v4.json + 原生 entry_eval）；
- 与历史基线（b5_c1_b22_B / b1g 归档）的首次分歧与关键事件对比。

用法：python tools/check_batch1_c1.py --root results [--only c1a_b22_B,c1a_b137_s188]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
V5 = HERE.parent
RESULTS = V5 / "results"
HIST_B22 = Path(
    "/data1/wangtao/lerobot_training/endovascular/diagnostics/"
    "branch_recovery_research_v5/results/b5_c1_b22_B")


def _json(p, default=None):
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


def _entry_states(run: Path):
    p = run / "entry_states.jsonl"
    rows = []
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                rows.append(json.loads(line))
            except Exception:
                pass
    return rows


def check_b22(run: Path) -> dict:
    out = {"run": run.name}
    cons = _json(run / "consistency_v4.json", {}) or {}
    out["prefix_consistent"] = bool(cons.get("pass"))
    out["prefix_reasons"] = cons.get("reasons") or []
    # 接管深度 0.55545 -> 0.78719
    j3 = [(int(r["step"]), r.get("depth_target_mm")) for r in _entry_states(run)
          if r.get("junction") == "J3" and int(r.get("step", 0)) in (279, 280, 281)]
    out["handover_depths"] = j3
    ev = _events(run)
    dec = [e for e in ev if e.get("event") == "exit_direction_decision"]
    out["direction_decisions"] = dec
    pal = [e for e in ev if e.get("event") in ("v4_prealign_begin",
                                               "v4_prealign_done")]
    out["prealign_events"] = pal
    out["prealign_count"] = sum(1 for e in pal
                                if e.get("event") == "v4_prealign_begin")
    rec = [e for e in ev if e.get("event") == "v4_target_recovered"]
    out["recovered_events"] = rec
    caps = [e for e in ev if e.get("event") == "v4_competitor_captured"]
    out["capture_events"] = caps
    nav = _json(run / "run_nav.json", {}) or {}
    summ = nav.get("summary") or {}
    out["stop_reason"] = summ.get("stop_reason")
    out["arrived"] = bool(summ.get("arrived"))
    out["final_arc_mm"] = summ.get("final_arc_mm")
    out["final_branch"] = summ.get("final_branch")
    out["n_steps"] = len(nav.get("records") or [])
    out["roll_total_rad"] = summ.get("roll_total_rad")
    # 真实基端旋转 vs 请求（预对齐段动作前后 rotations_rad）
    recs = {int(r["step"]): r for r in nav.get("records") or []
            if r.get("step") is not None}
    if pal:
        b = pal[0]
        bs = int(b.get("control_step") or -1)
        rows = [recs[s] for s in range(bs - 1, bs + 6) if s in recs]
        out["prealign_rotation_trace"] = [
            {"step": int(r["step"]),
             "rot_w": (r.get("rotations_rad") or [None, None])[0],
             "action": r.get("action")}
            for r in rows]
    # 目标距离优势（记录 branch.distances_mm 中 b24 vs b41）
    late = [r for r in nav.get("records") or [] if r.get("step") is not None
            and int(r["step"]) >= 300][:8]
    out["late_advantage"] = [
        {"step": int(r["step"]),
         "b24": (r.get("branch") or {}).get("distances_mm", {}).get("b24"),
         "b41": (r.get("branch") or {}).get("distances_mm", {}).get("b41")}
        for r in late]
    analysis = _json(run / "analysis_v4.json", {}) or {}
    out["strict_sustained"] = analysis.get("strict_sustained") or []
    native = analysis.get("native_entry_eval") or {}
    out["native_entry_eval_summary"] = (native.get("summary")
                                        if isinstance(native, dict) else None)
    # 历史基线对比
    hist = _json(HIST_B22 / "run_nav.json", {}) or {}
    hist_recs = {int(r["step"]): r for r in hist.get("records") or []
                 if r.get("step") is not None}
    div = None
    for s in sorted(recs):
        hr = hist_recs.get(s)
        if hr is None:
            continue
        a, b = recs[s].get("action"), hr.get("action")
        if a != b:
            div = {"step": s, "c1": a, "v5_baseline": b}
            break
    out["first_divergence_vs_v5"] = div
    return out


def check_b137(run: Path) -> dict:
    out = {"run": run.name}
    cons = _json(run / "consistency_v4.json", {}) or {}
    out["prefix_consistent"] = bool(cons.get("pass"))
    out["prefix_reasons"] = cons.get("reasons") or []
    ev = _events(run)
    prog = [e for e in ev if e.get("event") == "progress_decision"]
    out["progress_decisions"] = prog
    out["n_unload_cycles"] = sum(1 for e in ev
                                 if e.get("event") == "v4_release_begin")
    out["shallow_stall_stop"] = [e for e in ev
                                 if e.get("event") == "v4_shallow_stall_stop"]
    out["recovered_events"] = [e for e in ev
                               if e.get("event") == "v4_target_recovered"]
    nav = _json(run / "run_nav.json", {}) or {}
    summ = nav.get("summary") or {}
    out["stop_reason"] = summ.get("stop_reason")
    out["arrived"] = bool(summ.get("arrived"))
    out["final_arc_mm"] = summ.get("final_arc_mm")
    out["n_steps"] = len(nav.get("records") or [])
    analysis = _json(run / "analysis_v4.json", {}) or {}
    out["strict_sustained"] = analysis.get("strict_sustained") or []
    native = analysis.get("native_entry_eval") or {}
    out["native_entry_eval_summary"] = (native.get("summary")
                                        if isinstance(native, dict) else None)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(RESULTS))
    ap.add_argument("--only", default="")
    ap.add_argument("--out", default=str(V5 / "summary/batch1_check.json"))
    args = ap.parse_args()
    root = Path(args.root)
    only = {x for x in args.only.split(",") if x}
    runs = sorted(p for p in root.iterdir() if p.is_dir()
                  and (p / "run_nav.json").is_file())
    if only:
        runs = [p for p in runs if p.name in only]
    out = {}
    for run in runs:
        if run.name.endswith("b22_B"):
            out[run.name] = check_b22(run)
        elif run.name.endswith("b137_s188"):
            out[run.name] = check_b137(run)
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1,
                                         default=str), encoding="utf-8")
    print(json.dumps({k: {"stop": v.get("stop_reason"),
                          "prealign": v.get("prealign_count"),
                          "recovered": len(v.get("recovered_events") or []),
                          "strict": [s.get("status") for s in
                                     v.get("strict_sustained") or []],
                          "first_div_vs_v5": v.get("first_divergence_vs_v5")}
                      for k, v in out.items()}, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
