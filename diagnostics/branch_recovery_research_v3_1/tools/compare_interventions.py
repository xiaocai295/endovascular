"""V3 干预对比（E0–E5）：每个运行的关键指标与机制判定。

只读归档；输出 JSON + CSV，供最终报告直接引用。
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path


def _j(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def _records(run: Path):
    d = _j(run / "run_nav.json", {}) or {}
    return [r for r in d.get("records") or [] if r.get("step") is not None]


def _pick_junction(run: Path, ev: dict):
    task = _j(run / "task_used.json", {}) or {}
    man = _j(run / "research_manifest.json", {}) or {}
    ho = _f((man.get("prefix") or {}).get("handover_step"))
    recs = _records(run)
    exp = [r for r in recs if ho is None or int(r["step"]) >= int(ho)]
    s0 = _f(exp[0].get("arc_mm")) if exp else None
    best = None
    for j in task.get("junctions") or []:
        n = str(j.get("name"))
        a = _f(j.get("arc_on_reference_mm"))
        if n not in (ev.get("junctions") or {}) or a is None:
            continue
        if s0 is not None and a > s0 + 3.5:
            continue
        d = abs(a - (s0 if s0 is not None else a))
        if best is None or d < best[0]:
            best = (d, n)
    return best[1] if best else None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="results")
    ap.add_argument("--out-json", default="summary/compare_interventions.json")
    ap.add_argument("--out-csv", default="summary/compare_interventions.csv")
    args = ap.parse_args()
    root = Path(args.root).resolve()
    rows = []
    for run in sorted(p for p in root.iterdir() if p.is_dir()):
        if not run.name.startswith("v3_"):
            continue
        man = _j(run / "research_manifest.json", {}) or {}
        ver = _j(run / "research_versions.json", {}) or {}
        cons = _j(run / "consistency.json", {}) or {}
        nav = _j(run / "run_nav.json", {}) or {}
        ev = _j(run / "entry_eval.json", {}) or {}
        recs = _records(run)
        ho = int((man.get("prefix") or {}).get("handover_step") or 0)
        exp = [r for r in recs if int(r["step"]) >= ho] if ho else recs
        jname = _pick_junction(run, ev)
        jr = (ev.get("junctions") or {}).get(jname) or {}
        e = jr.get("events") or {}
        sp = jr.get("sustained_progress") or {}
        entry_rec = e.get("reenter_record_step") or jr.get(
            "certified_at_record_step")
        post_arc = None
        post_feed = None
        post_pos = None
        if entry_rec is not None:
            win = [r for r in recs if int(r["step"]) > int(entry_rec)][:20]
            post_arc = sum(_f((r.get("arc_delta_mm") or [0])[0]) or 0.0
                           for r in win)
            post_feed = sum(_f((r.get("material_delta_mm") or [0])[0]) or 0.0
                            for r in win)
            post_pos = sum(
                1 for r in win
                if (_f((r.get("action") or [0])[0]) or 0.0) > 0.05
                and (_f((r.get("arc_delta_mm") or [0])[0]) or 0.0) > 0.0)
        arc0 = _f((exp[0].get("arc_mm") if exp else None))
        arc1 = _f((exp[-1].get("arc_mm") if exp else None))
        goal = _f((exp[-1].get("goal_distance_mm") if exp else None))
        gaps = [_f((r.get("safety") or {}).get("min_surface_gap"))
                for r in exp]
        gaps = [g for g in gaps if g is not None]
        below = sum(1 for r in recs
                    if int((r.get("safety") or {}).get("n_below_tol") or 0) > 0)
        rec_cum = {}
        for r in exp:
            c = (r.get("controller") or {}).get("rec_cum")
            if c:
                rec_cum = c
        row = {
            "run": run.name,
            "path": "b22" if "b22" in run.name else (
                "b116" if "b116" in run.name else "other"),
            "intervention": man.get("intervention") or ver.get("intervention"),
            "repeat": run.name.endswith("R"),
            "variant": man.get("variant"),
            "compat_v2": man.get("v3_compat_v2"),
            "junction": jname,
            "stop_reason": ((nav.get("summary") or {}).get("stop_reason")),
            "entry_class": jr.get("entry_class"),
            "certified_at_record_step": jr.get("certified_at_record_step"),
            "exit_confirmed_record_step": e.get("exit_confirmed_record_step"),
            "resume_record_step": e.get("resume_confirmed_record_step"),
            "reenter_record_step": e.get("reenter_record_step"),
            "sustained_recovery": sp.get("sustained_recovery"),
            "sustained_positive_steps": sp.get("positive_steps"),
            "sustained_arc_gain_mm": sp.get("arc_gain_mm"),
            "post20_arc_mm": post_arc,
            "post20_feed_mm": post_feed,
            "post20_positive_steps": post_pos,
            "experiment_arc_gain_mm": (None if arc0 is None or arc1 is None
                                       else float(arc1) - float(arc0)),
            "goal_distance_mm": goal,
            "min_gap_mm": min(gaps) if gaps else None,
            "n_records_below_tol": below,
            "wire_retract_mm": (rec_cum or {}).get("wire_retract_mm"),
            "cath_retract_mm": (rec_cum or {}).get("cath_retract_mm"),
            "wire_roll_rad": (rec_cum or {}).get("wire_roll_rad"),
            "junction_steps": (rec_cum or {}).get("junction_steps"),
            "support_steps": (rec_cum or {}).get("support_steps"),
            "consistency_pass": cons.get("pass"),
            "policy_hash": ver.get("research_policy_hash"),
        }
        rows.append(row)
    dest = Path(args.out_json)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps({"schema": "branch_recovery_interventions_v3",
                                "runs": rows}, ensure_ascii=False, indent=1),
                    encoding="utf-8")
    fields = list(rows[0].keys()) if rows else ["run"]
    with open(args.out_csv, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    print(json.dumps({"n": len(rows),
                      "runs": {r["run"]: {
                          "intervention": r["intervention"],
                          "stop": r["stop_reason"],
                          "sustained": r["sustained_recovery"],
                          "post20_arc": r["post20_arc_mm"]} for r in rows}},
                     ensure_ascii=False)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
