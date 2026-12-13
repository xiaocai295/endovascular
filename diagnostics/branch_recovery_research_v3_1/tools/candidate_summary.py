"""V3 候选动作执行汇总（D38：计划/开始/完成/接受/中断/裁剪/未执行分离）。

输出每个候选的真实滚转/推进/响应，以及每个运行的分项统计。输出字段：
- planned_candidates：该分岔候选列表的计划数量（manifest 的相位列表长度）；
- started：真实开始执行的候选；
- evaluated：完成评价的候选（无论接受/拒绝）；
- accepted：评价结论为 enter/approach 的候选；
- rejected / transport_only / enter；
- interrupted：执行中被回撤/安全/竞争支打断；
- clipped：因滚转预算被裁剪的候选；
- noop：目标相位已是当前相位，零动作；
- not_executed：计划内但从未开始、也非 noop 的候选。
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
    ap.add_argument("--out-csv", default="summary/candidate_actions.csv")
    ap.add_argument("--out-summary", default="summary/candidate_summary.json")
    args = ap.parse_args()
    root = Path(args.root).resolve()
    rows_out = []
    summaries = {}
    for run in sorted(p for p in root.iterdir() if p.is_dir()):
        evp = run / "research_events.jsonl"
        if not evp.is_file() or not run.name.startswith(("v3_", "v31_")):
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
        man = _load_json(run / "research_manifest.json", {}) or {}
        phases = ((man.get("m2_effective") or {}).get("m2r_phases_deg")
                  or (man.get("recovery_effective") or {}).get(
                      "m2r_phases_deg") or [])
        planned = len(phases) if phases else None
        cur = None
        cand_rows = []
        n_noop = 0
        n_interrupt = 0
        n_clipped = 0
        n_support_begin = 0
        n_support_end = 0
        n_support_verified = 0
        for e in events:
            name = e.get("event")
            if name == "m2r_candidate_begin":
                cur = e
                if e.get("clipped"):
                    n_clipped += 1
            elif name == "m2r_candidate_noop_phase":
                n_noop += 1
            elif name == "m2r_candidate_interrupted":
                n_interrupt += 1
                if cur is not None and int(cur.get("candidate", -1)) == int(
                        e.get("candidate", -2)):
                    cur = dict(cur)
                    cur["_interrupted"] = True
            elif name == "m2r_candidate_eval":
                if cur is None:
                    continue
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
                verdict = e.get("verdict")
                rows_out.append({
                    "run": run.name,
                    "intervention": man.get("intervention"),
                    "variant": (e.get("research_variant") or ""),
                    "junction": e.get("junction"),
                    "candidate": e.get("candidate"),
                    "theta_deg": cur.get("theta_deg"),
                    "begin_step": b,
                    "eval_step": q,
                    "planned_steps": cur.get("steps"),
                    "planned_delta_rad": e.get("planned_delta_rad"),
                    "planned_target_phase_rad":
                        e.get("planned_target_phase_rad"),
                    "phase_at_begin_rad": e.get("phase_at_begin_rad"),
                    "phase_at_eval_rad": e.get("phase_at_eval_rad"),
                    "phase_complete": e.get("phase_complete"),
                    "base_phase_cmd_rad": e.get("base_phase_cmd_rad"),
                    "base_phase_actual_rad": e.get("base_phase_actual_rad"),
                    "candidate_status": e.get("candidate_status"),
                    "actual_roll_steps": roll_steps,
                    "commanded_roll_rad": roll_cmd,
                    "candidate_actual_roll_rad": e.get(
                        "candidate_actual_roll_rad"),
                    "actual_base_rotation_rad": actual_rot,
                    "actual_push_steps": push_steps,
                    "push_feed_mm": push_feed,
                    "d_depth_mm": e.get("d_depth"),
                    "d_arc_mm": e.get("d_s"),
                    "d_target_mm": e.get("d_d_target"),
                    "d_sib_mm": e.get("d_d_sib"),
                    "verdict": verdict,
                    "accepted": bool(verdict in ("enter", "approach")),
                    "evaluated": True,
                    "interrupted": bool(cur.get("_interrupted")),
                    "clipped": bool(cur.get("clipped")),
                    "safe": e.get("safe"),
                    "observation_complete": e.get("observation_complete"),
                    "competitor_captured": e.get("competitor_captured"),
                    "entry_frames": e.get("entry_frames"),
                    "roll_rad": e.get("roll_rad"),
                    "post_roll_err": e.get("post_roll_err"),
                    "g_local": e.get("g_local"),
                })
                cur = None
            elif name == "m2r_support_begin":
                n_support_begin += 1
            elif name == "m2r_support_end":
                n_support_end += 1
                if e.get("verified"):
                    n_support_verified += 1
        started = sum(1 for r in rows_out if True)
        # 候选开始但未评价（被中断后直接进入下一个）也要计数
        begun_ids = set()
        eval_ids = set()
        for e in events:
            if e.get("event") == "m2r_candidate_begin":
                begun_ids.add((e.get("control_step"), e.get("candidate")))
            elif e.get("event") == "m2r_candidate_eval":
                eval_ids.add((e.get("control_step_none"), e.get("candidate")))
        # 以事件顺序统计“开始未评价”
        pending = None
        begun = 0
        evaluated = 0
        accepted = 0
        rejected = 0
        transport = 0
        entered = 0
        for e in events:
            n = e.get("event")
            if n == "m2r_candidate_begin":
                pending = e
                begun += 1
            elif n == "m2r_candidate_eval":
                evaluated += 1
                v = e.get("verdict")
                if v in ("enter", "approach"):
                    accepted += 1
                else:
                    rejected += 1
                    if v == "transport_only":
                        transport += 1
                if v == "enter":
                    entered += 1
                pending = None
        not_executed = (max(0, int(planned) - begun - n_noop)
                        if planned is not None else None)
        summaries[run.name] = {
            "intervention": man.get("intervention"),
            "variant": man.get("variant"),
            "planned_candidates": planned,
            "started": begun,
            "evaluated": evaluated,
            "accepted": accepted,
            "rejected": rejected,
            "transport_only": transport,
            "enter": entered,
            "interrupted": n_interrupt,
            "clipped": n_clipped,
            "noop": n_noop,
            "not_executed": not_executed,
            "started_without_eval": int(begun - evaluated),
            "support_begin": n_support_begin,
            "support_end": n_support_end,
            "support_verified": n_support_verified,
            "stop_reason": ((_load_json(run / "run_nav.json", {}) or {}).get(
                "summary") or {}).get("stop_reason"),
        }
    dest = Path(args.out_csv)
    dest.parent.mkdir(parents=True, exist_ok=True)
    fields = list(rows_out[0].keys()) if rows_out else ["run"]
    with open(dest, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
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
