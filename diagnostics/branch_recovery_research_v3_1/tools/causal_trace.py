"""V3 第二阶段：b22/b116 逐步因果复算（只读，不运行 SOFA）。

按**决策步**输出每一步的真实物理状态、四维动作、材料/弧长响应、
目标/竞争支几何、进入计数、状态迁移与事件，并给出负向弧长的来源分解。

用法：
  python tools/causal_trace.py --run-dir results/v3_b22_E0 \
      --start 365 --end 412 --out-csv summary/failure_causal_trace_b22.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

KEYS = [
    "decision_step", "observation_id_before", "observation_id_after",
    "aligned_record_step", "record_step", "phase", "mode", "trial",
    "reapproach_cum", "entry_ok_controller", "entry_ok_monitor",
    "monitor_state", "target_depth_mm", "d_target_mm", "d_sib_mm",
    "d_advantage_mm", "nearest_branch", "branch_margin_mm",
    "nearest_is_competitor", "v_w_cmd", "w_w_cmd", "v_c_cmd", "w_c_cmd",
    "wire_material_delta_mm", "cath_material_delta_mm",
    "wire_arc_delta_mm", "wire_tip_pos", "cath_tip_pos", "tip_tangent",
    "free_arc_mm", "free_chord_mm", "free_arc_minus_rest_mm",
    "expom_mm", "safety_ok", "min_gap_mm", "observation_complete",
    "phase_transition", "m2r_candidate", "m2r_theta_deg",
    "m2r_verdict", "events", "terminal_stop_reason",
]


def _load_json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _jsonl(p: Path):
    out = []
    try:
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    except Exception:
        pass
    return out


def _f(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def _fmt(x):
    if x is None:
        return ""
    if isinstance(x, (list, tuple)):
        return ";".join("%.6f" % float(v) for v in x)
    if isinstance(x, float):
        return "%.6f" % x
    return str(x)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--start", type=int, required=True)
    ap.add_argument("--end", type=int, required=True)
    ap.add_argument("--out-csv", required=True)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--enter-depth-mm", type=float, default=2.0)
    args = ap.parse_args()
    run = Path(args.run_dir).resolve()
    nav = _load_json(run / "run_nav.json", {}) or {}
    recs_list = [r for r in nav.get("records") or []
                 if r.get("step") is not None]
    recs = {int(r["step"]): r for r in recs_list}
    actions = {}
    apath = run / "actions.csv"
    if apath.is_file():
        for r in csv.DictReader(open(apath, encoding="utf-8")):
            try:
                actions[int(float(r["step"]))] = r
            except Exception:
                pass
    entry_rows = _jsonl(run / "entry_states.jsonl")
    entry_by_step = {}
    for r in entry_rows:
        try:
            entry_by_step[int(r.get("step"))] = r
        except Exception:
            pass
    events = _jsonl(run / "research_events.jsonl")
    ev_by_step = {}
    for e in events:
        try:
            ev_by_step.setdefault(int(e.get("control_step")), []).append(e)
        except Exception:
            pass
    # 事件累计（reapproach）
    reap_steps = []
    for e in events:
        if e.get("event") == "release_done" and e.get(
                "next_phase") == "approach2":
            reap_steps.append(int(e.get("control_step") or -1))
        if e.get("event") in ("m2r_accept", "m2r_candidate_accepted"):
            reap_steps.append(int(e.get("control_step") or -1))
    # 累计子步
    cum = {}
    n = 0
    for r in sorted(recs_list, key=lambda x: int(x["step"])):
        n += int(r.get("executed_substeps") or 0)
        cum[int(r["step"])] = n
    # 进入计数（控制器口径与监测器口径）
    def _entry_ctrl_run(step_limit):
        run_len = 0
        for s in sorted(entry_by_step):
            if s > step_limit:
                break
            o = entry_by_step[s]
            if jname is not None and o.get("junction") != jname:
                continue
            dep = _f(o.get("depth_target_mm"))
            ok = bool(dep is not None and dep >= args.enter_depth_mm
                      and bool(o.get("target_inside")))
            run_len = run_len + 1 if ok else 0
        return run_len

    def _entry_mon_run(step_limit, name):
        run_len = 0
        for s in sorted(entry_by_step):
            if s > step_limit:
                break
            o = entry_by_step[s]
            if o.get("junction") != name:
                continue
            run_len = run_len + 1 if o.get("state") == "entered_target" else 0
        return run_len

    jname = None
    for s in range(args.start, args.end + 1):
        o = entry_by_step.get(s)
        if o and o.get("junction"):
            jname = o.get("junction")
            break
    rows = []
    prev_phase = None
    summary = {"run_dir": str(run), "start": args.start, "end": args.end,
               "junction": jname, "steps": []}
    for s in range(args.start, args.end + 1):
        rec = recs.get(s)
        if rec is None:
            continue
        prev = recs.get(s - 1)
        act = actions.get(s) or {}
        o = entry_by_step.get(s)
        if o is None and prev is not None:
            for cand in entry_rows:
                if abs(float(cand.get("s_w") or 1e9)
                       - float(prev.get("arc_mm") or -1e9)) < 1e-6:
                    o = cand
                    break
        log = rec.get("controller") or {}
        j2 = log.get("j2") or {}
        branch = rec.get("branch") or {}
        near = branch.get("nearest")
        comps = (o or {}).get("competitors") or {}
        comp_names = set(str(k) for k in comps.keys())
        dT = _f((o or {}).get("d_target_mm"))
        dS_vals = [_f(v.get("d_mm")) for v in comps.values()]
        dS_vals = [x for x in dS_vals if x is not None]
        dS = min(dS_vals) if dS_vals else _f(j2.get("d_sib"))
        dep = _f((o or {}).get("depth_target_mm"))
        adv = (None if dT is None or dS is None else float(dS) - float(dT))
        phase = str(j2.get("phase") or "")
        if not phase:
            mode = str(rec.get("mode") or "")
            phase = mode.rsplit(":", 1)[-1] if ":" in mode else mode
        trans = ""
        if prev_phase is not None and phase != prev_phase:
            trans = "%s->%s" % (prev_phase, phase)
        prev_phase = phase
        evs = ev_by_step.get(s) or []
        ev_names = ";".join(sorted(set(str(e.get("event")) for e in evs)))
        m2r_e = next((e for e in evs if e.get("event") ==
                      "m2r_candidate_eval"), None)
        m2r_b = next((e for e in evs if e.get("event") ==
                      "m2r_candidate_begin"), None)
        mat = rec.get("material_delta_mm") or [None, None]
        arc = rec.get("arc_delta_mm") or [None, None]
        fs = rec.get("free_segment") or {}
        row = {
            "decision_step": s,
            "observation_id_before": cum.get(s - 1),
            "observation_id_after": cum.get(s),
            "aligned_record_step": s - 1,
            "record_step": s,
            "phase": phase,
            "mode": rec.get("mode"),
            "trial": j2.get("trial"),
            "reapproach_cum": sum(1 for x in reap_steps if x <= s),
            "entry_ok_controller": _entry_ctrl_run(s),
            "entry_ok_monitor": _entry_mon_run(s, jname or ""),
            "monitor_state": (o or {}).get("state"),
            "target_depth_mm": dep,
            "d_target_mm": dT,
            "d_sib_mm": dS,
            "d_advantage_mm": adv,
            "nearest_branch": near,
            "branch_margin_mm": _f(branch.get("margin_mm")),
            "nearest_is_competitor": (None if near is None
                                      else bool(str(near) in comp_names)),
            "v_w_cmd": _f(act.get("v_w_cmd")),
            "w_w_cmd": _f(act.get("w_w_cmd")),
            "v_c_cmd": _f(act.get("v_c_cmd")),
            "w_c_cmd": _f(act.get("w_c_cmd")),
            "wire_material_delta_mm": _f(mat[0]),
            "cath_material_delta_mm": _f(mat[1]),
            "wire_arc_delta_mm": _f(arc[0]),
            "wire_tip_pos": rec.get("tip_pos_mm"),
            "cath_tip_pos": rec.get("cath_tip_pos_mm"),
            "tip_tangent": rec.get("tip_tangent"),
            "free_arc_mm": _f(fs.get("free_arc_mm")),
            "free_chord_mm": _f(fs.get("free_chord_mm")),
            "free_arc_minus_rest_mm": _f(fs.get("free_arc_minus_rest_mm")),
            "expom_mm": _f(rec.get("exposure_material_mm")),
            "safety_ok": (rec.get("safety") or {}).get("ok"),
            "min_gap_mm": _f((rec.get("safety") or {}).get(
                "min_surface_gap")),
            "observation_complete": (o or {}).get("observation_complete"),
            "phase_transition": trans,
            "m2r_candidate": (m2r_b or {}).get("candidate"),
            "m2r_theta_deg": (m2r_b or {}).get("theta_deg"),
            "m2r_verdict": (m2r_e or {}).get("verdict"),
            "events": ev_names,
            "terminal_stop_reason": "",
        }
        rows.append(row)
    stop = ((nav.get("summary") or {}).get("stop_reason")
            or (recs_list[-1].get("stop_reason") if recs_list else None))
    if rows:
        for r in rows:
            r["terminal_stop_reason"] = stop
    dest = Path(args.out_csv)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with open(dest, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=KEYS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: _fmt(r.get(k)) for k in KEYS})
    # ---- 负向弧长来源分解 ----
    by_sign = {"retract": 0.0, "forward": 0.0, "zero": 0.0}
    n_sign = {"retract": 0, "forward": 0, "zero": 0}
    first_negative = None
    for r in rows:
        v = r.get("v_w_cmd")
        d = r.get("wire_arc_delta_mm")
        if v is None or d is None:
            continue
        key = "retract" if v < -0.05 else ("forward" if v > 0.05 else "zero")
        by_sign[key] += float(d)
        n_sign[key] += 1
        if first_negative is None and float(d) < 0.0:
            first_negative = {"decision_step": r["decision_step"],
                              "v_w_cmd": v, "w_w_cmd": r.get("w_w_cmd"),
                              "v_c_cmd": r.get("v_c_cmd"),
                              "arc_delta_mm": d,
                              "material_delta_mm": r.get(
                                  "wire_material_delta_mm"),
                              "phase": r.get("phase")}
    entry_eval = _load_json(run / "entry_eval.json", {}) or {}
    jrec = ((entry_eval.get("junctions") or {}).get(jname) or {})
    summary.update({
        "n_steps": len(rows),
        "arc_delta_sum_by_action": by_sign,
        "n_steps_by_action": n_sign,
        "first_negative_arc": first_negative,
        "max_target_depth_mm": max(
            [r["target_depth_mm"] for r in rows
             if r.get("target_depth_mm") is not None], default=None),
        "min_advantage_mm": min(
            [r["d_advantage_mm"] for r in rows
             if r.get("d_advantage_mm") is not None], default=None),
        "n_nearest_competitor": sum(
            1 for r in rows if r.get("nearest_is_competitor") is True),
        "entry_eval": {
            "entry_class": jrec.get("entry_class"),
            "certified_at_record_step": jrec.get("certified_at_record_step"),
            "reenter_record_step": (jrec.get("events") or {}).get(
                "reenter_record_step"),
            "exit_confirmed_record_step": (jrec.get("events") or {}).get(
                "exit_confirmed_record_step"),
            "sustained_progress": jrec.get("sustained_progress"),
        },
        "stop_reason": stop,
    })
    if args.out_json:
        p = Path(args.out_json)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(json.dumps(summary, ensure_ascii=False, indent=1),
                     encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
