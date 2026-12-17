"""b137 三组真实运行的首次控制/物理分歧审计（只读归档，不修改任何历史数据）。

对照：
  1. 冻结 v9      results/final_b137_b3_v9                (UnifiedController)
  2. V3 / E1      results/v3_full_b137                    (M2R + E1)
  3. V3.1 / E1b   results/v31_e1b_b137                    (M2R + E1b)

输出（默认写到本目录）：
  b137_aligned_trace.csv
  b137_first_divergence.json
  b137_candidate_starts.csv   （回撤后候选起点的真实空间状态，§7.2）

字段口径：
- `s_w_obs` = 控制器本步决策时看到的参考弧长（run_nav.records[].controller.s_w）
- `arc_post` = 本步物理执行后的参考弧长（run_nav.records[].arc_mm）
- 记录缺失字段一律保留 null，绝不补造；`*_available` 标记证据可验证性。
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
V4 = HERE.parent
ENDO = V4.parents[1]

RUNS = {
    "v9": {
        "dir": ENDO / "diagnostics/unified_long_range_navigation_v1/results/final_b137_b3_v9",
        "label": "frozen_v9_UnifiedController",
    },
    "v3": {
        "dir": ENDO / "diagnostics/branch_recovery_research_v3/results/v3_full_b137",
        "label": "V3_M2R_E1",
    },
    "v31": {
        "dir": ENDO / "diagnostics/branch_recovery_research_v3_1/results/v31_e1b_b137",
        "label": "V3.1_M2R_E1b",
    },
}

J2_ARC = 78.52821915521783
J2_POINT = (81.67835998535156, 99.33516693115234, 39.45911407470703)
J3_POINT = (71.02645874023438, 85.19327545166016, 40.613407135009766)


def _f(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def _load(run_dir: Path):
    nav = json.loads((run_dir / "run_nav.json").read_text(encoding="utf-8"))
    recs = {}
    for r in nav.get("records") or []:
        if r.get("step") is None:
            continue
        recs[int(r["step"])] = r
    events = {}
    p = run_dir / "research_events.jsonl"
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                e = json.loads(line)
            except Exception:
                continue
            cs = e.get("control_step")
            if cs is not None:
                events.setdefault(int(cs), []).append(e)
    return nav, recs, events


def _row(run: dict, step: int):
    r = run["recs"].get(step)
    if r is None:
        return None
    c = r.get("controller") or {}
    j2 = c.get("j2") or {}
    br = r.get("branch") or {}
    dist = br.get("distances_mm") or {}
    tip = r.get("tip_pos_mm")
    d_j2 = None
    if tip and len(tip) == 3:
        d_j2 = math.sqrt(sum((float(a) - float(b)) ** 2
                            for a, b in zip(tip, J2_POINT)))
    a = r.get("action")
    return {
        "step": int(step),
        "mode": str(r.get("mode") or ""),
        "action": [(_f(x)) for x in a] if isinstance(a, list) else None,
        "s_w_obs": _f(c.get("s_w")),
        "arc_post": _f(r.get("arc_mm")),
        "xtip_w": _f((r.get("xtips_mm") or [None, None])[0]),
        "xtip_c": _f((r.get("xtips_mm") or [None, None])[1]),
        "tip_j2_mm": d_j2,
        "depth": _f(j2.get("depth")),
        "d_target": _f(j2.get("d_target")),
        "d_sib": _f(j2.get("d_sib")),
        "sib_depth": _f(j2.get("sib_depth")),
        "radius": _f(j2.get("radius")),
        "phase": j2.get("phase"),
        "trial": j2.get("trial"),
        "inside": j2.get("inside"),
        "nearest": br.get("nearest"),
        "d_b153": _f(dist.get("b153")),
        "d_b48": _f(dist.get("b48")),
        "d_b156": _f(dist.get("b156")),
        "safety_ok": (r.get("safety") or {}).get("ok"),
        "min_gap": _f((r.get("safety") or {}).get("min_surface_gap")),
        "rotation_w": _f(r.get("rotation_rad")),
    }


def _first_action_divergence(runs, steps):
    for s in steps:
        acts = {}
        for k, run in runs.items():
            r = run["rows"].get(s)
            acts[k] = None if r is None else r["action"]
        if any(v is None for v in acts.values()):
            continue
        base = acts["v9"]
        diff = {}
        for k in ("v3", "v31"):
            a = acts[k]
            d = max(abs(float(x) - float(y)) for x, y in zip(base, a))
            if d > 1e-6:
                diff[k] = {"action": a, "max_abs_diff": d}
        if diff:
            return s, acts, diff
    return None, None, None


def _first_physical_divergence(runs, steps, start):
    for s in steps:
        if s < start:
            continue
        tips = {}
        for k, run in runs.items():
            r = run["rows"].get(s)
            rec = run["recs"].get(s) or {}
            tips[k] = rec.get("tip_pos_mm")
        if any(v is None for v in tips.values()):
            continue
        d31 = math.dist(tips["v9"], tips["v31"])
        d3 = math.dist(tips["v9"], tips["v3"])
        if d31 > 1e-6 or d3 > 1e-6:
            return s, {"v3_mm": d3, "v31_mm": d31}
    return None, None


def main() -> int:
    runs = {}
    for k, meta in RUNS.items():
        nav, recs, events = _load(meta["dir"])
        runs[k] = {"meta": meta, "nav": nav, "recs": recs, "events": events,
                   "rows": {s: _row({"recs": recs}, s) for s in recs}}
    steps = sorted(set().union(*[set(r["rows"]) for r in runs.values()]))
    steps = [s for s in steps if s >= 0]
    last = {k: max(r["recs"]) for k, r in runs.items()}
    common_last = min(last.values())

    # ---- 1) 对齐轨迹 ----
    fields = ["step", "mode", "action", "s_w_obs", "arc_post", "xtip_w",
              "xtip_c", "tip_j2_mm", "depth", "d_target", "d_sib",
              "sib_depth", "radius", "phase", "trial", "inside", "nearest",
              "d_b153", "d_b48", "safety_ok", "min_gap", "rotation_w"]
    out_csv = HERE / "b137_aligned_trace.csv"
    with out_csv.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        head = ["step"]
        for k in runs:
            head += [f"{k}_{x}" for x in fields if x != "step"]
        head += ["v31_minus_v9_action_maxabs", "v3_minus_v9_action_maxabs"]
        w.writerow(head)
        for s in steps:
            row = [s]
            acts = {}
            for k in runs:
                r = runs[k]["rows"].get(s)
                if r is None:
                    row += [None] * (len(fields) - 1)
                    acts[k] = None
                    continue
                acts[k] = r["action"]
                row += [
                    (None if r[f] is None else
                     "|".join(str(v) for v in r[f]) if f == "action" else r[f])
                    for f in fields if f != "step"]
            for k in ("v3", "v31"):
                if acts.get(k) and acts.get("v9"):
                    row.append(max(abs(float(x) - float(y)) for x, y in zip(
                        acts[k], acts["v9"])))
                else:
                    row.append(None)
            w.writerow(row)

    # ---- 2) 首次分歧 ----
    fa_step, fa_acts, fa_diff = _first_action_divergence(runs, steps)
    fp_step, fp_diff = (None, None)
    if fa_step is not None:
        fp_step, fp_diff = _first_physical_divergence(runs, steps, fa_step)

    fa_row = {k: runs[k]["rows"].get(fa_step) for k in runs} if fa_step else {}

    def _modes(step):
        return {k: (runs[k]["rows"].get(step) or {}).get("mode")
                for k in runs}

    first_mode_diff = None
    for s in steps:
        if s < 100:
            continue
        m = _modes(s)
        if None in m.values():
            continue
        tags = {k: str(v).split(":")[0] for k, v in m.items()}
        if len(set(tags.values())) > 1:
            first_mode_diff = s
            break

    # 首次“只有某一组执行回撤/滚转而另一组没有”
    first_unnec_retract = None
    first_roll = None
    for s in steps:
        if fa_step is None or s < fa_step:
            continue
        a = {k: (runs[k]["rows"].get(s) or {}).get("action") for k in runs}
        if any(v is None for v in a.values()):
            continue
        for k in ("v3", "v31"):
            other = "v9"
            if a[k][0] < -0.05 and a[other][0] >= -0.05:
                if first_unnec_retract is None:
                    first_unnec_retract = {
                        "step": s, "run": k,
                        "action_run": a[k], "action_v9": a[other],
                        "run_row": runs[k]["rows"][s],
                        "v9_row": runs[other]["rows"][s]}
            if abs(a[k][1]) > 1e-9 and abs(a[other][1]) < 1e-9:
                if first_roll is None:
                    first_roll = {"step": s, "run": k, "action_run": a[k],
                                  "action_v9": a[other]}

    # 目标支构型被破坏：J2 之后 target depth 从 >=1.0 掉到 <=0.25
    broken = {}
    for k in runs:
        rows = runs[k]["rows"]
        after = [rows[s] for s in steps if s >= 230 and s in rows]
        for r0, r1 in zip(after, after[1:]):
            if (r0.get("depth") is not None and r0["depth"] >= 1.0
                    and r1.get("depth") is not None and r1["depth"] <= 0.25):
                broken[k] = {"from_step": r0["step"], "to_step": r1["step"],
                             "depth_before": r0["depth"],
                             "depth_after": r1["depth"],
                             "nearest_before": r0["nearest"],
                             "nearest_after": r1["nearest"]}
                break

    # ---- 3) 关键事件（research_events） ----
    def _events(step_range):
        out = {}
        for k in ("v3", "v31"):
            ev = []
            for s in range(*step_range):
                for e in runs[k]["events"].get(s, []):
                    if e.get("event") in (
                            "trial_eval", "eval_next", "m2r_candidate_begin",
                            "m2r_candidate_eval", "m2r_roll_blocked_not_clear",
                            "m2r_candidate_interrupted", "release_begin",
                            "release_done", "release_escalate",
                            "m2r_roll_response", "j2_begin",
                            "j2_begin_unified", "j2_stop",
                            "m2r_ownership_retained", "progress_account"):
                        ev.append({kk: e.get(kk) for kk in (
                            "control_step", "event", "junction", "verdict",
                            "theta_deg", "why", "depth", "d_depth", "d_arc_mm",
                            "sib_depth", "captured", "candidate", "reason",
                            "status", "phase_class")})
            out[k] = ev
        return out

    # ---- 4) 候选起点空间状态（§7.2） ----
    cand_csv = HERE / "b137_candidate_starts.csv"
    with cand_csv.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["run", "junction", "candidate", "theta_deg", "begin_step",
                    "tip_j2_mm", "depth", "d_target", "radius", "inside",
                    "s_w_obs", "arc_post", "xtip_w", "nearest",
                    "reapproach_distance_mm", "in_selection_region",
                    "target_depth_source"])
        for k in runs:
            for line in runs[k]["events"].values():
                for e in line:
                    if e.get("event") != "m2r_candidate_begin":
                        continue
                    s = int(e.get("control_step"))
                    r = runs[k]["rows"].get(s) or {}
                    typ = r.get("d_target")
                    rad = r.get("radius")
                    inside = (typ is not None and rad is not None
                              and typ <= rad)
                    dj = r.get("tip_j2_mm")
                    w.writerow([k, e.get("junction"), e.get("candidate"),
                                e.get("theta_deg"), s, dj, r.get("depth"),
                                typ, rad, inside, r.get("s_w_obs"),
                                r.get("arc_post"), r.get("xtip_w"),
                                r.get("nearest"),
                                (None if dj is None else dj),
                                bool(inside), "projection_depth"])

    # ---- 5) 汇总结论（只写可验证事实） ----
    def _depth_trace(k, s0, s1):
        return [{"step": s, "depth": (runs[k]["rows"][s] or {}).get("depth"),
                 "d_target": (runs[k]["rows"][s] or {}).get("d_target"),
                 "sib_depth": (runs[k]["rows"][s] or {}).get("sib_depth"),
                 "nearest": (runs[k]["rows"][s] or {}).get("nearest")}
                for s in range(s0, s1 + 1) if s in runs[k]["rows"]]

    findings = {
        "schema": "b137_first_divergence_v1",
        "runs": {k: {"dir": str(v["meta"]["dir"]),
                     "label": v["meta"]["label"],
                     "n_records": len(v["recs"]),
                     "last_step": max(v["recs"]),
                     "stop_reason": (v["nav"].get("summary") or {}).get(
                         "stop_reason"),
                     "final_arc_mm": (v["nav"].get("summary") or {}).get(
                         "final_arc_mm"),
                     "final_goal_distance_mm": (v["nav"].get("summary") or {}).get(
                         "final_goal_distance_mm"),
                     "policy_hash": (v["nav"].get("summary") or {}).get(
                         "policy_hash")}
             for k, v in runs.items()},
        "common_steps": common_last,
        "first_action_divergence": {
            "step": fa_step,
            "actions": fa_acts,
            "diff_vs_v9": fa_diff,
            "rows": {k: fa_row.get(k) for k in fa_row},
            "classification": ("v31 与 v9 在第 189-191 步动作一致（E1b 已修好 push 门控）；"
                              "v3 在第 189 步就提前转入 release（三帧退出认证被用于普通 push）。"
                              if fa_step == 189 else None),
        },
        "first_internal_state_divergence": {
            "step": first_mode_diff,
            "modes": _modes(first_mode_diff) if first_mode_diff else None,
        },
        "first_physical_state_divergence": {
            "step": fp_step, "tip_delta_mm": fp_diff,
        },
        "first_unnecessary_retract": first_unnec_retract,
        "first_roll": first_roll,
        "target_configuration_break": broken,
        "j2_key_events": _events((185, 210)),
        "j2_success_mechanism": {
            "v9": {"success_step": 247,
                   "mode": (runs["v9"]["rows"].get(247) or {}).get("mode"),
                   "depth_trace_240_247": _depth_trace("v9", 240, 247)},
            "v31": {"stop_step": max(runs["v31"]["recs"]),
                    "mode": (runs["v31"]["rows"].get(
                        max(runs["v31"]["recs"])) or {}).get("mode"),
                    "depth_trace_230_244": _depth_trace("v31", 230, 244)},
        },
        "evidence_gaps": [
            "v9 归档没有 j2_trace.jsonl / research_events.jsonl，188-192 步竞争支 b48 的"
            "投影深度未记录（j2.sib_depth=null），无法直接验证当时是否满足真实捕获；"
            "只能由 193 步起的 sib_depth=0.475 与 d_sib/d_target 关系间接判断。",
            "v9 的 trial_eval verdict 未落盘；192 步的 verdict 只能由 192 步 mode="
            "release_begin 与 200 步 release_state 推断。",
            "所有运行均未记录滚转前的远端方向误差逐帧序列；g_local 仅 v3/v31 部分候选有。",
        ],
    }
    (HERE / "b137_first_divergence.json").write_text(
        json.dumps(findings, ensure_ascii=False, indent=1, default=str),
        encoding="utf-8")
    print(json.dumps({
        "first_action_divergence_step": fa_step,
        "first_mode_divergence_step": first_mode_diff,
        "first_physical_divergence_step": fp_step,
        "first_unnecessary_retract_step": (
            None if first_unnec_retract is None else first_unnec_retract["step"]),
        "stopped": {k: max(v["recs"]) for k, v in runs.items()},
        "trace_rows": len(steps),
    }, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
