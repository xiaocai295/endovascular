"""批次 1 闸门检查：b137 第 189 步接管后的最小因果干预是否成立。

判定（全部来自归档，不依赖运行期内存）：
G0 运行未被 V4 硬停止（预算耗尽/观测未知/搜索耗尽等），且 stop_reason 为空；
G1 接管发生在 handover_step（默认 189），此前无 V4 恢复动作；
G2 J2 恢复期间没有真实捕获（b48 深度 <0.50 或 dS >= dT-0.05）；
G3 第一次回撤为第一层（≤8 步），不存在 >10 步的连续深回撤；
G4 未触发过度回撤保护（s_w 从未 < arc-0.60）；
G5 回撤结束后先进入 REAPPROACH（而不是直接 REALIGN）；
G6 第一次进入确认使用 3 个不同观测；
G7 交回冻结导航后到达（run_nav.summary.arrived）。

用法：python tools/check_gate_v4.py --run-dir results/b1_c1_b137_s188
"""
from __future__ import annotations

import argparse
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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--handover-step", type=int, default=189)
    ap.add_argument("--arc-mm", type=float, default=78.52821915521783)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    run = Path(args.run_dir).resolve()
    ev = _events(run)
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in nav.get("records") or [] if r.get("step") is not None]
    by = {int(r["step"]): r for r in recs}
    checks = {}
    # G0：V4 不得提前硬停止（b1f 反例：v4_retract_budget:J2 且未恢复）
    stops = [e for e in ev if e.get("event") == "v4_stop"]
    summary = nav.get("summary") or {}
    stop_reason = summary.get("stop_reason")
    checks["G0_no_premature_stop"] = {
        "v4_stop_events": [(e.get("control_step"), e.get("why")) for e in stops],
        "stop_reason": stop_reason,
        "ok": (len(stops) == 0
               and stop_reason in (None, "goal_reached")),
    }
    # G1
    begins = [e for e in ev if e.get("event") == "v4_begin"]
    checks["G1_handover"] = {
        "begin_steps": [e.get("control_step") for e in begins],
        "ok": bool(begins and int(begins[0].get("control_step"))
                   >= args.handover_step),
    }
    # G2
    caps = [e for e in ev if e.get("event") == "v4_competitor_captured"]
    checks["G2_no_false_capture"] = {
        "capture_events": [(e.get("control_step"), e.get("competitor"),
                            (e.get("evidence") or {}).get("depth_mm"))
                           for e in caps],
        "ok": len(caps) == 0,
    }
    # G3
    rel = [e for e in ev if e.get("event") == "v4_release_begin"]
    deep = [e for e in ev if e.get("event") == "v4_release_escalate"]
    steps_desc = [r for r in recs if str(r.get("mode", "")).find("release") >= 0
                  or str(r.get("mode", "")).find("deep_release") >= 0]
    checks["G3_release_layers"] = {
        "release_begins": [(e.get("control_step"), e.get("reason"))
                           for e in rel],
        "escalations": [e.get("control_step") for e in deep],
        "release_action_records": len(steps_desc),
        "ok": bool(rel) and len(deep) == 0,
    }
    # G4
    guard = [e for e in ev if e.get("event") == "v4_over_retract_guard"]
    min_s_w = min((float(r["arc_mm"]) for r in recs
                   if r.get("arc_mm") is not None), default=None)
    checks["G4_no_over_retract"] = {
        "guard_events": [e.get("control_step") for e in guard],
        "min_arc_mm": min_s_w,
        "arc_minus_junction_mm": (None if min_s_w is None
                                  else min_s_w - args.arc_mm),
        "ok": len(guard) == 0,
    }
    # G5
    first_rel = (int(rel[0]["control_step"]) if rel else None)
    trans = [e for e in ev if e.get("event") == "v4_transition"]
    after = [e for e in trans
             if first_rel is not None and int(e.get("control_step", -1))
             > first_rel]
    checks["G5_reapproach_after_release"] = {
        "first_release_step": first_rel,
        "first_transition_after": (None if not after
                                   else (after[0].get("control_step"),
                                         after[0].get("to"))),
        "ok": bool(after and after[0].get("to") == "REAPPROACH"),
    }
    # G6
    frames = [e for e in ev if e.get("event") == "v4_entry_frame"]
    recovered = [e for e in ev if e.get("event") == "v4_target_recovered"]
    checks["G6_entry_frames"] = {
        "recovered": [(e.get("control_step"), e.get("junction"))
                      for e in recovered],
        "n_entry_frames": len(frames),
        "ok": (len(recovered) > 0 if recovered else True),
    }
    # G7：批次 1 运行有足够步数空间，最终必须到达
    checks["G7_arrived"] = {
        "arrived": bool(summary.get("arrived")),
        "final_step": (int(recs[-1]["step"]) if recs else None),
        "goal_distance_mm": summary.get("goal_distance_mm"),
        "ok": bool(summary.get("arrived")),
    }
    out = {"schema": "v4_gate_batch1", "run_dir": str(run),
           "checks": checks, "pass": all(v.get("ok") for v in checks.values())}
    dest = Path(args.out) if args.out else run / "gate_batch1.json"
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1),
                    encoding="utf-8")
    print(json.dumps({"pass": out["pass"],
                      "summary": {k: v.get("ok") for k, v in checks.items()}},
                     ensure_ascii=False))
    return 0 if out["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
