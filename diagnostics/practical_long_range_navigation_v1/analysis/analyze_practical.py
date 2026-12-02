"""Practical v1 结果汇总：从真实 run 目录生成对比表与安全检查。

只读 runs/*/run_nav.json、prac_trace.jsonl、timing.json、safety_trace.csv；
不修改任何记录。输出 practical_summary.json 与控制台表。
"""
from __future__ import annotations

import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PDIR = os.path.dirname(HERE)
RUNS_DIR = os.path.join(PDIR, "runs")


def load_run(name: str) -> dict:
    d = os.path.join(RUNS_DIR, name)
    out = {"name": name, "dir": d}
    p = os.path.join(d, "run_nav.json")
    pg = os.path.join(d, "progress.json")
    if not os.path.exists(p):
        if not os.path.exists(pg):
            out["error"] = "no run_nav.json / progress.json"
            return out
        rn = json.load(open(pg))
        out["partial"] = True
    else:
        rn = json.load(open(p))
    if isinstance(rn.get("summary"), dict):
        rn = dict(rn["summary"], records=rn.get("records", []))
    recs = [r for r in rn.get("records", []) if r.get("step", -1) >= 0]
    out["n_steps"] = len(recs)
    out["stop_reason"] = rn.get("stop_reason")
    out["arrived"] = rn.get("arrived")
    out["final_arc_mm"] = rn.get("final_arc_mm")
    out["final_goal_distance_mm"] = rn.get("final_goal_distance_mm")
    out["max_arc_mm"] = rn.get("max_arc_mm")
    out["min_gap_mm"] = rn.get("min_surface_gap_all_substeps_mm")
    out["n_below_tol"] = rn.get("n_substeps_below_minus_tol")
    out["n_neg_gap"] = rn.get("n_substeps_negative_gap")
    out["n_substeps"] = rn.get("n_substeps")
    out["n_refine"] = rn.get("n_refinement_substeps")
    out["n_refine_fail"] = rn.get("n_refinement_failed_substeps")
    out["tip"] = rn.get("tip")
    out["junctions"] = rn.get("junctions")
    out["events"] = [e for e in (rn.get("controller_events") or [])
                     if "prac" in str(e.get("event")) or "entry" in str(e.get("event"))]
    out["jr_events"] = rn.get("junction_retry_events")
    out["roll_total_rad"] = rn.get("roll_total_rad")
    out["roll_by_stage_rad"] = rn.get("roll_by_stage_rad")
    out["final_lateral_mm"] = recs[-1].get("lateral_mm") if recs else None
    out["records"] = recs
    t = os.path.join(d, "timing.json")
    if os.path.exists(t):
        out["timing"] = json.load(open(t))
    # 安全子步记录完整性（要求：索引单调、行数与子步数一致）
    sp = os.path.join(d, "safety_trace.csv")
    if os.path.exists(sp):
        idx = []
        nbad = 0
        gaps = []
        with open(sp) as f:
            rd = csv.DictReader(f)
            for row in rd:
                try:
                    i = int(row["substep"])
                except Exception:
                    nbad += 1
                    continue
                idx.append(i)
                try:
                    gaps.append(float(row["min_surface_gap"]))
                except Exception:
                    pass
        arr = np.asarray(idx, int)
        out["safety_trace"] = {
            "rows": int(len(idx)), "parse_errors": int(nbad),
            "monotonic": bool(np.all(np.diff(arr) > 0)) if len(arr) > 1 else None,
            "n_index_jumps": int(np.sum(np.diff(arr) <= 0)) if len(arr) > 1 else 0,
            "min_gap_csv": float(np.min(gaps)) if gaps else None,
        }
    tr = os.path.join(d, "prac_trace.jsonl")
    if os.path.exists(tr):
        out["prac_trace"] = [json.loads(x) for x in open(tr) if x.strip()]
    return out


def junction_table(r: dict):
    rows = []
    recs = r.get("records") or []
    for jc in (r.get("junctions") or []):
        if "arc" not in jc:
            rows.append({"junction": jc.get("name"), "raw": jc}); continue
        a = float(jc["arc"])
        i0 = next((i for i, x in enumerate(recs) if x["arc_mm"] >= a - 0.05), None)
        if i0 is None:
            rows.append({"junction": jc.get("name"), "crossed": False})
            continue
        # 越过该弧长后再看 3 mm 以内是否持续在目标支走廊
        seg = [x for x in recs[i0:i0 + 60]
               if x["arc_mm"] <= a + 3.0]
        lat = max((x["lateral_mm"] for x in seg), default=None)
        rows.append({"junction": jc.get("name"), "crossed": True,
                     "step": seg[0]["step"] if seg else None,
                     "lateral_max_3mm": lat,
                     "sustained": jc.get("sustained"),
                     "max_depth_target_mm": jc.get("max_depth_target_mm"),
                     "max_depth_sibling_mm": jc.get("max_depth_sibling_mm")})
    return rows


def main(names):
    out = {}
    for n in names:
        r = load_run(n)
        if r.get("error"):
            print(f"{n}: {r['error']}")
            continue
        r["junction_table"] = junction_table(r)
        r.pop("records", None)
        out[n] = r
    with open(os.path.join(PDIR, "analysis", "practical_summary.json"), "w") as f:
        json.dump(out, f, indent=1, ensure_ascii=False, default=float)
    hdr = (f"{'run':20s} {'stop':28s} {'arc':>7s} {'gd':>6s} {'lat':>5s} "
           f"{'gap':>8s} {'<tol':>4s} {'steps':>5s} {'tip':>3s}")
    print(hdr)
    for n, r in out.items():
        def _f2(x, d=float("nan")):
            try:
                return float(x)
            except Exception:
                return d
        print(f"{n:20s} {str(r.get('stop_reason'))[:28]:28s} "
              f"{_f2(r.get('final_arc_mm')):7.2f} "
              f"{_f2(r.get('final_goal_distance_mm')):6.2f} "
              f"{_f2(r.get('final_lateral_mm')):5.2f} "
              f"{_f2(r.get('min_gap_mm')):8.4f} "
              f"{int(r.get('n_below_tol') if r.get('n_below_tol') is not None else -1):4d} "
              f"{int(r.get('n_steps', 0)):5d} {str(r.get('tip')):>3s}")
    for n, r in out.items():
        print(f"\n--- {n} junctions ---")
        for j in r["junction_table"]:
            print("  ", j)
        if r.get("prac_trace"):
            print("  prac events:")
            for e in r["prac_trace"]:
                print("    ", {k: (round(v, 3) if isinstance(v, float) else v)
                               for k, v in e.items()})
        st = r.get("safety_trace") or {}
        if st:
            print("  safety csv:", st)


if __name__ == "__main__":
    names = sys.argv[1:] or ["p1_early_align", "p2_cath_coupled", "p3_straight_tip"]
    main(names)
