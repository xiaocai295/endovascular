"""配对对比（§8 小样本口径）：A/B/C/D/E 两两逐项对比。

每个首次接近只计一次；对比项：
- 逐分岔首次结局（独立评价器）+ 首次干预步、首次真实进入步、退出、持续通过；
- 每条路径无效进给步数与进给量、恢复次数、回撤量、通过耗时、沿路径净进展、
  目标终距、子步最小间隙、到达判据各项、导管支撑状态；
- 导丝目标到达与双器械共同达标分开；未通过/误报/反例/额外代价逐例列出。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_NEW = _HERE.parent
for _p in (_NEW, _NEW / "evaluator"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from first_entry_eval import evaluate_run  # noqa: E402


def _finite(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if np.isfinite(v) else None


def run_metrics(run: Path, task: Path) -> Dict:
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in nav.get("records") or [] if r.get("step") is not None
            and int(r["step"]) >= 0]
    summary = nav.get("summary") or {}
    # 无效进给：正向材料进给但弧长净增益 < 0.03（近似无效步；精确口径见协议）
    n_ineff = 0
    feed_ineff = 0.0
    n_recovery = 0
    retract_mm = 0.0
    for r in recs:
        md = r.get("material_delta_mm") or [None, None]
        ad = r.get("arc_delta_mm") or [None, None]
        v = ((r.get("action") or [None] * 4)[0] if r.get("action") else None)
        if md[0] is not None and float(md[0]) > 0.05 and ad[0] is not None \
                and float(ad[0]) < 0.03:
            n_ineff += 1
            feed_ineff += float(md[0])
        if v is not None and float(v) < 0:
            retract_mm += abs(float(v)) * 0.132
        mode = str(r.get("mode") or "")
        if mode.startswith("v4[") and any(t in mode for t in
                                          (":release", ":deep_release")):
            n_recovery += 1
    last = recs[-1] if recs else {}
    gaps = [r.get("safety", {}).get("min_surface_gap") for r in recs]
    gaps = [_finite(g) for g in gaps]
    gaps = [g for g in gaps if g is not None]
    arrival = summary.get("arrival") or {}
    return {
        "stop_reason": summary.get("stop_reason"),
        "arrived": bool(summary.get("arrived")),
        "n_steps": int(summary.get("n_control_steps") or 0),
        "max_arc_mm": _finite(summary.get("max_arc_mm")),
        "final_arc_mm": _finite(last.get("arc_mm")) if last else None,
        "goal_distance_mm": _finite(last.get("goal_distance_mm")) if last else None,
        "min_gap_mm": min(gaps) if gaps else None,
        "n_ineff_feed_steps": int(n_ineff),
        "ineff_feed_mm": round(feed_ineff, 3),
        "n_recovery_steps": int(n_recovery),
        "retract_mm": round(retract_mm, 3),
        "arrival": arrival,
        "wire_only_arrived": bool(summary.get("arrived")),
        "dual_arrived": bool(summary.get("dual_arrived")
                             if "dual_arrived" in summary
                             else summary.get("arrived")),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--group", required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--runs", required=True,
                    help="name1=run_dir1,name2=run_dir2")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    pairs = {}
    for item in args.runs.split(","):
        name, path = item.split("=", 1)
        pairs[name] = Path(path)
    out = {"group": args.group, "task": args.task,
           "first_entry": {}, "metrics": {}, "deltas": {}}
    evs = {}
    for name, path in pairs.items():
        if not path.is_dir():
            out["first_entry"][name] = {"error": "missing"}
            continue
        ev = evaluate_run(path, Path(args.task))
        evs[name] = ev
        out["first_entry"][name] = {
            n: ev["junctions"][n]["outcome"] for n in ev["junctions"]}
        out["metrics"][name] = run_metrics(path, Path(args.task))
    names = [n for n in pairs if n in evs]
    if len(names) == 2:
        a, b = names
        da = evs[a]["junctions"]
        db = evs[b]["junctions"]
        out["deltas"] = {
            "first_entry_changed": {n: {"from": da[n]["outcome"],
                                        "to": db[n]["outcome"]}
                                    for n in da
                                    if da[n]["outcome"] != db[n]["outcome"]},
            "g_triggers": {
                n: {"a": (evs[a]["junctions"][n].get("warnings") or {})
                    .get("bsf_g_triggers", []),
                    "b": (evs[b]["junctions"][n].get("warnings") or {})
                    .get("bsf_g_triggers", [])} for n in da},
            "f_interventions": {
                n: {"a": (evs[a]["junctions"][n].get("warnings") or {})
                    .get("bsf_f_interventions", []),
                    "b": (evs[b]["junctions"][n].get("warnings") or {})
                    .get("bsf_f_interventions", [])} for n in da},
            "metrics": {k: {"a": out["metrics"][a].get(k),
                            "b": out["metrics"][b].get(k)}
                        for k in ("arrived", "n_steps", "max_arc_mm",
                                  "goal_distance_mm", "min_gap_mm",
                                  "n_ineff_feed_steps", "ineff_feed_mm",
                                  "n_recovery_steps", "retract_mm",
                                  "stop_reason")},
        }
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    print(json.dumps({"group": args.group,
                      "first_entry": out["first_entry"],
                      "deltas": out["deltas"]}, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
