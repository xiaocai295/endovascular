"""M2-R 候选动作执行汇总（F02/F03/F08）。

输出每个候选的：实际滚转步数/指令角度、实际基端旋转量、实际推进步数/
材料进给、目标/竞争支响应、接受结论；以及每个运行的候选计划/开始/完成统计。
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path


def _load_json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="results")
    ap.add_argument("--out-csv", default="results/candidate_actions.csv")
    ap.add_argument("--out-summary", default="results/candidate_summary.json")
    args = ap.parse_args()
    root = Path(args.root).resolve()
    rows_out = []
    summaries = {}
    for run in sorted(p for p in root.iterdir() if p.is_dir()):
        evp = run / "research_events.jsonl"
        if not evp.is_file() or not run.name.startswith("v2_"):
            continue
        events = []
        for line in evp.read_text(encoding="utf-8").splitlines():
            try:
                events.append(json.loads(line))
            except Exception:
                pass
        acts = {}
        apath = run / "actions.csv"
        if apath.is_file():
            for r in csv.DictReader(open(apath, encoding="utf-8")):
                try:
                    acts[int(float(r["step"]))] = r
                except Exception:
                    pass
        recs = {}
        nav = _load_json(run / "run_nav.json", {}) or {}
        for r in nav.get("records") or []:
            if r.get("step") is not None:
                recs[int(r["step"])] = r
        planned = started = completed = noop = 0
        support_begin = support_end = 0
        cur = None
        for e in events:
            name = e.get("event")
            if name == "m2r_candidate_begin":
                planned += 1
                started += 1
                cur = e
            elif name == "m2r_candidate_noop_phase":
                planned += 1
                noop += 1
            elif name == "m2r_candidate_eval":
                if e.get("verdict") in ("enter", "approach"):
                    completed += 1
                if cur is not None:
                    b = int(cur.get("control_step") or -1)
                    q = int(e.get("control_step") or -1)
                    roll_steps = push_steps = 0
                    roll_cmd = push_feed = 0.0
                    actual_rot = 0.0
                    for s in range(max(1, b), q + 1):
                        a = acts.get(s) or {}
                        w = _f(a.get("w_w_cmd"))
                        v = _f(a.get("v_w_cmd"))
                        if w is not None and abs(w) > 1e-9:
                            roll_steps += 1
                            roll_cmd += w * 0.132
                        if v is not None and v > 0.0:
                            push_steps += 1
                            push_feed += _f(a.get("d_xtip_w")) or 0.0
                        rr = recs.get(s) or {}
                        rd = rr.get("rotation_delta_rad") or [None]
                        if rd and rd[0] is not None:
                            actual_rot += float(rd[0])
                    rows_out.append({
                        "run": run.name,
                        "variant": (e.get("research_variant") or ""),
                        "junction": e.get("junction"),
                        "candidate": e.get("candidate"),
                        "theta_deg": cur.get("theta_deg"),
                        "begin_step": b,
                        "eval_step": q,
                        "planned_steps": cur.get("steps"),
                        "actual_roll_steps": roll_steps,
                        "commanded_roll_rad": roll_cmd,
                        "actual_base_rotation_rad": actual_rot,
                        "actual_push_steps": push_steps,
                        "push_feed_mm": push_feed,
                        "d_depth_mm": e.get("d_depth"),
                        "d_arc_mm": e.get("d_s"),
                        "d_target_mm": e.get("d_d_target"),
                        "d_sib_mm": e.get("d_d_sib"),
                        "verdict": e.get("verdict"),
                        "safe": e.get("safe"),
                        "observation_complete": e.get("observation_complete"),
                        "competitor_captured": e.get("competitor_captured"),
                        "roll_rad": e.get("roll_rad"),
                        "post_roll_err": e.get("post_roll_err"),
                        "g_local": e.get("g_local"),
                    })
                cur = None
            elif name == "m2r_support_begin":
                support_begin += 1
            elif name == "m2r_support_end":
                support_end += 1
        summaries[run.name] = {
            "variant": (_load_json(run / "research_manifest.json", {}) or {}).get(
                "variant"),
            "planned": planned, "started": started,
            "completed": completed, "noop": noop,
            "support_begin": support_begin, "support_end": support_end,
            "stop_reason": ((_load_json(run / "run_nav.json", {}) or {}).get(
                "summary") or {}).get("stop_reason"),
        }
    dest = Path(args.out_csv)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with open(dest, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows_out[0].keys())
                           if rows_out else ["run"])
        w.writeheader()
        for r in rows_out:
            w.writerow(r)
    Path(args.out_summary).write_text(
        json.dumps(summaries, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({"runs": summaries, "n_rows": len(rows_out)},
                     ensure_ascii=False)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
