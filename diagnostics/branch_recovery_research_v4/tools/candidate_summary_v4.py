"""V4 候选相位搜索汇总（只读 v4_events.jsonl）。

区分（计划书 §7.3 / §12.4）：
- planned / begun / evaluated / accepted / rejected / transport_only / enter；
- interrupted（被回撤/预算打断）、denied（权限拒绝）、noop（相位重复）、
  not_executed（计划但未执行）；
- 每个候选的真实滚转量、真实基端旋转量、局部方向增益 g_local、
  推进窗口的 Δdepth / Δarc / Δd_target。
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path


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


def summarize(run: Path) -> dict:
    ev = _events(run)
    begins = {}
    order = []
    for e in ev:
        if e.get("event") == "v4_candidate_begin":
            key = (e.get("control_step"), e.get("theta_deg"))
            begins[key] = {"theta_deg": e.get("theta_deg"),
                           "kind": e.get("kind"),
                           "begin_step": e.get("control_step"),
                           "delta_rad": e.get("delta_rad"),
                           "steps": e.get("steps"),
                           "src": e.get("src"), "status": "begun",
                           "roll_rad": None, "signed_roll": None,
                           "g_local": None, "d_depth": None, "d_arc": None,
                           "d_target": None, "verdict": None,
                           "eval_step": None}
            order.append(key)
    roll_by_step = {}
    for e in ev:
        if e.get("event") == "v4_roll_response":
            roll_by_step[e.get("control_step")] = e
    for e in ev:
        if e.get("event") == "v4_probe_eval":
            cs = e.get("control_step")
            th = e.get("theta_deg")
            # 找最近一个同 theta 且未评估的 begin
            cand = None
            for key in reversed(order):
                b = begins[key]
                if (b["theta_deg"] == th and b["status"] == "begun"
                        and b["begin_step"] <= cs):
                    cand = b
                    break
            if cand is None:
                continue
            cand["verdict"] = e.get("verdict")
            cand["d_depth"] = e.get("d_depth")
            cand["d_arc"] = e.get("d_arc")
            cand["d_target"] = e.get("d_target")
            cand["eval_step"] = cs
            cand["status"] = "evaluated"
            rr = roll_by_step.get(cs)
            if rr:
                cand["roll_rad"] = rr.get("roll_rad")
                cand["signed_roll"] = rr.get("signed_roll_rad")
                cand["g_local"] = rr.get("g_local")
    denied = [e for e in ev if e.get("event") == "v4_roll_denied"]
    interrupted = [e for e in ev if e.get("event") == "v4_candidate_interrupted"]
    refine = [e for e in ev if e.get("event") in (
        "v4_refinement_queued", "v4_refinement_queued2",
        "v4_refinement_rejected")]
    for b in begins.values():
        if b["status"] == "begun":
            b["status"] = "interrupted_or_not_executed"
    cands = [begins[k] for k in order]
    counts = {
        "planned": len(cands),
        "begun": len(begins),
        "evaluated": sum(1 for c in cands if c["status"] == "evaluated"),
        "accepted": sum(1 for c in cands if c["verdict"] in (
            "approach", "transport_only", "enter")),
        "rejected": sum(1 for c in cands if c["verdict"] == "reject"),
        "transport_only": sum(1 for c in cands
                              if c["verdict"] == "transport_only"),
        "enter": sum(1 for c in cands if c["verdict"] == "enter"),
        "denied": len(denied),
        "interrupted": len(interrupted),
        "not_executed": sum(1 for c in cands
                            if c["status"] == "interrupted_or_not_executed"),
        "refinement_events": len(refine),
    }
    return {"run": str(run), "counts": counts, "candidates": cands,
            "denied": denied, "refinements": refine}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True, help="结果目录或单个 run 目录")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    root = Path(args.root).resolve()
    runs = ([root] if (root / "v4_events.jsonl").is_file()
            else sorted(p for p in root.iterdir()
                        if p.is_dir() and (p / "v4_events.jsonl").is_file()))
    out = {"schema": "branch_recovery_candidates_v4", "runs": {}}
    rows = []
    for run in runs:
        s = summarize(run)
        out["runs"][run.name] = s
        for c in s["candidates"]:
            rows.append([run.name, c["theta_deg"], c["kind"], c["begin_step"],
                         c["eval_step"], c["delta_rad"], c["roll_rad"],
                         c["signed_roll"], c["g_local"], c["d_depth"],
                         c["d_arc"], c["d_target"], c["verdict"],
                         c["status"], c["src"]])
    dest = Path(args.out) if args.out else root / "candidates_v4.json"
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1),
                    encoding="utf-8")
    csv_p = dest.with_suffix(".csv")
    with csv_p.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["run", "theta_deg", "kind", "begin_step", "eval_step",
                    "delta_rad", "roll_rad", "signed_roll", "g_local",
                    "d_depth", "d_arc", "d_target", "verdict", "status",
                    "src"])
        w.writerows(rows)
    print(json.dumps({n: s["counts"] for n, s in out["runs"].items()},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
