"""沿冻结 v9 的**历史观测**回放 V4 的决策（决策级，不改变物理）。

用途：在真实物理长跑之前检查 V4 状态机在 b137 J2 关键区间（188 步起）
会选择什么相位、是否会出现“支口内滚转/40 步深回撤/无捕获却回撤”等错误。
**本工具不证明改变动作后的真实物理演化**；物理结论只来自真实运行。

用法：
  python tools/replay_decisions_v4.py --run-dir <v9 运行> --junction J2 \
      --start 188 --end 250 --out summary/b137_j2_decision_replay.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
V4 = HERE.parent
ENDO = V4.parents[1]
UNIFIED = ENDO / "diagnostics/unified_long_range_navigation_v1"
for _p in (V4 / "controller", UNIFIED,
           ENDO / "diagnostics/long_range_dual_nav_v3",
           ENDO / "diagnostics/multi_path_long_range_validation_v1",
           ENDO / "diagnostics/practical_long_range_navigation_v1",
           ENDO / "diagnostics/practical_long_range_navigation_v3",
           ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402

from branch_entry import (EntryLimits, JunctionEntryMonitor,  # noqa: E402
                          build_junction_geoms)
from controller_v4 import LRConfig  # noqa: E402
from reference_path import (BranchSet, Polyline, _arc_lengths,  # noqa: E402
                            _curvature, _tangents)
from v4_controller import V4Controller  # noqa: E402


def make_ctrl(task):
    rp = task["reference_path"]
    arr = np.load(ENDO / rp["file"]).astype(float) * 1000.0
    s = _arc_lengths(arr)
    ref = Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))
    bs = BranchSet(list(task["branch_set"]))
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    mons = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"],
                "target": j["outgoing_branch"].replace("brain_branch_", "b"),
                "competitors": [c.replace("brain_branch_", "b")
                                for c in j.get("competitors") or []]}
        mons[j["name"]] = JunctionEntryMonitor(
            junc, build_junction_geoms(junc, lines, radii), EntryLimits())
    juncs = [(j["name"], j["arc_on_reference_mm"]) for j in task["junctions"]]
    ctrl = V4Controller(ref, juncs, rp["goal_mm"], entry_monitors=mons,
                        limits=EntryLimits(), roll_sign=1.0, cfg=LRConfig(),
                        step_dt=0.132, junction_checks=task["junction_checks"])
    for n in list(ctrl.j2_names):
        ctrl.prac_done[n] = 2
    return ctrl


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--task", default=str(
        UNIFIED / "tasks/task_branch_137.json"))
    ap.add_argument("--junction", default="J2")
    ap.add_argument("--start", type=int, default=188)
    ap.add_argument("--end", type=int, default=250)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    run = Path(args.run_dir)
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = {int(r["step"]): r for r in nav["records"]
            if r.get("step") is not None}
    es = {}
    for line in (run / "entry_states.jsonl").read_text(
            encoding="utf-8").splitlines():
        try:
            e = json.loads(line)
        except Exception:
            continue
        es[int(e.get("step"))] = e
    task = json.loads(Path(args.task).read_text(encoding="utf-8"))
    ctrl = make_ctrl(task)
    jname = args.junction
    rows = []
    for step in range(args.start, args.end + 1):
        r = recs.get(step)
        if r is None:
            continue
        e = es.get(step) or {}
        if e.get("junction") == jname:
            comps = e.get("competitors") or {}
            e = dict(e)
            e["observation_complete"] = bool(
                comps and all(v.get("depth_mm") is not None
                              and v.get("d_mm") is not None
                              for v in comps.values())
                and e.get("depth_target_mm") is not None
                and e.get("d_target_mm") is not None)
            ctrl._cur_entry = e
        st = {
            "s_w": float(r["arc_mm"]), "lateral_w": 0.0,
            "s_c": float(r.get("cath_arc_mm") or 0.0),
            "tip_w": np.asarray(r["tip_pos_mm"], float),
            "tip_c": np.asarray(r.get("cath_tip_pos_mm") or r["tip_pos_mm"],
                                float),
            "tan_w": np.asarray(r.get("tip_tangent") or [0, 0, 1], float),
            "tan_c": np.asarray(r.get("cath_tip_tangent") or [0, 0, 1], float),
            "xtip_w": float((r.get("xtips_mm") or [0, 0])[0]),
            "xtip_c": float((r.get("xtips_mm") or [0, 0])[1]),
            "safety_ok": bool((r.get("safety") or {}).get("ok", True)),
            "attribution": (r.get("branch") or {}).get("distances_mm") or {},
            "spatial": 3.0,
            "vessel_clearance_at": lambda s, l: 1.0,
            "axis": np.asarray(r.get("tip_tangent") or [0, 0, 1], float),
            "bend": np.asarray([1.0, 0.0, 0.0]),
            "pure_roll_budget": 0, "clearance": {}, "tip_angle_deg": 0.0,
            "probe_done": True, "control_step": int(step),
            "rot_w_actual": None,
        }
        ctrl._last_st = st
        ctrl._step_idx = int(step)
        ctrl._obs = ctrl._build_obs(st)
        if step == args.start:
            ctrl._v4_start(jname, st, "takeover")
        before = str(ctrl.j2.get("v4_phase")) if ctrl.j2 else "NORMAL"
        out = ctrl._v4_step(st) if ctrl.j2 is not None else {
            "action": None, "log": {}}
        after = str(ctrl.j2.get("v4_phase")) if ctrl.j2 else "DONE"
        a = out.get("action")
        rows.append({
            "step": step, "phase_before": before, "phase_after": after,
            "mode": (out.get("log") or {}).get("mode"),
            "v_w": None if a is None else float(a[0][0]),
            "w_w": None if a is None else float(a[0][1]),
            "v_c": None if a is None else float(a[1][0]),
            "depth": (ctrl._obs.target_depth if ctrl._obs else None),
            "d_target": (ctrl._obs.target_d if ctrl._obs else None),
            "sib_depth": (None if not ctrl._obs or not ctrl._obs.competitors
                          else max([v["depth_mm"] for v in
                                    ctrl._obs.competitors.values()
                                    if v["depth_mm"] is not None],
                                   default=None)),
            "s_w": st["s_w"], "xtip_w": st["xtip_w"],
            "selection": (ctrl._obs.in_selection_region()
                          if ctrl._obs else None),
            "stop": out.get("stop"),
        })
        if out.get("stop"):
            break
    dest = Path(args.out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(json.dumps({"n": len(rows), "out": str(dest),
                      "stop": rows[-1].get("stop") if rows else None},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
