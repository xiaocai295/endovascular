#!/usr/bin/env python3
"""汇总表：把各 run 的 summary / J2 试验 / 分叉证据拼成一张表（写 analysis/summary_table_v3.md）。

只读 run 记录；不修改任何历史文件。
"""
from __future__ import annotations

import json
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_RUNS = _HERE.parent / "runs"


def load_json(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return None


def j2_trials(rd: Path):
    f = rd / "j2_events.jsonl"
    if not f.exists():
        return []
    evs = []
    for line in f.read_text(encoding="utf-8").splitlines():
        try:
            evs.append(json.loads(line))
        except Exception:
            pass
    return evs


def main():
    ev = load_json(_HERE / "entry_evidence_v3.json") or {"runs": []}
    evby = {r["run"]: r for r in ev.get("runs", []) if "run" in r}
    rows = []
    for rd in sorted(p for p in _RUNS.iterdir() if p.is_dir()
                     and not p.name.startswith("_")):
        rn = load_json(rd / "run_nav.json")
        if not rn:
            rows.append({"run": rd.name, "stop": "NO run_nav.json",
                         "note": "缺归档"})
            continue
        s = rn["summary"]
        evs = j2_trials(rd)
        starts = [e for e in evs if e.get("event") == "j2_begin"]
        done = [e for e in evs if e.get("event") == "j2_success"]
        trials = [e for e in evs if e.get("event") == "trial_eval"]
        rows.append({
            "run": rd.name,
            "stop": s.get("stop_reason"),
            "steps": s.get("n_env_steps"),
            "substeps": s.get("n_substeps"),
            "max_arc": s.get("max_safe_arc_mm"),
            "gd": s.get("final_goal_distance_mm"),
            "lat": (rn["records"][-1].get("lateral_mm")
                    if rn.get("records") else None),
            "gap": s.get("min_surface_gap_all_substeps_mm"),
            "below": s.get("n_substeps_below_minus_tol"),
            "j1": (evby.get(rd.name, {}).get("junctions", {})
                   .get("J1", {}).get("passed")),
            "j2": (evby.get(rd.name, {}).get("junctions", {})
                   .get("J2", {}).get("passed")),
            "j3": (evby.get(rd.name, {}).get("junctions", {})
                   .get("J3", {}).get("passed")),
            "j2_starts": len(starts),
            "j2_trials": len(trials),
            "j2_success": bool(done),
            "j2_maxdepth": (max((e.get("max_depth") or 0.0) for e in evs)
                            if evs else None),
            "roll_rad": s.get("roll_total_rad"),
            "arrived": s.get("arrived"),
        })
    lines = ["| run | stop | steps | substeps | max_safe_arc | goal_dist | lat | "
             "min_gap | < -0.02 | J1 | J2 | J3 | J2 trials | J2 maxdepth | arrived |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        if "note" in r:
            lines.append(f"| {r['run']} | {r['stop']} | - | - | - | - | - | - | - | "
                         f"- | - | - | - | - | - |")
            continue
        f = lambda v, n=3: "-" if v is None else (f"{v:.{n}f}"
                                                  if isinstance(v, float) else str(v))
        lines.append(
            f"| {r['run']} | {r['stop']} | {f(r['steps'])} | {f(r['substeps'])} | "
            f"{f(r['max_arc'])} | {f(r['gd'])} | {f(r['lat'], 2)} | {f(r['gap'], 4)} | "
            f"{f(r['below'])} | {f(r['j1'])} | {f(r['j2'])} | {f(r['j3'])} | "
            f"{f(r['j2_trials'])} | {f(r['j2_maxdepth'], 2)} | {f(r['arrived'])} |")
    txt = "\n".join(lines) + "\n"
    (_HERE / "summary_table_v3.md").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
