"""控制器级回放：把 A/B 已记录的逐 step 状态喂给新旧两套控制器（不启动 SOFA）。

目的：
- 验证修正后的 `MPController` 在“导丝真实停留在 b155”的历史状态序列上
  **不会** 再把 `jr` 判为成功（旧 `controller_v4` 会），并且会在有限预算内停止；
- 验证旧控制器在同一序列上确实会产生 `jr_ok_settle` 并无限循环（复现缺陷）。

注意：回放只复用记录里的几何/进给状态，控制器输出的动作不改变轨迹，
因此这里检验的是**状态机与判据**，不是闭环行为。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
sys.path.insert(0, str(HERE))
_V3 = HERE.parent / "long_range_dual_nav_v3"
_CAND = HERE.parent / "brain_first_bifurcation_navigation/candidate_env"
for _p in (_V3, _CAND, ENDO):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import BranchSet, PathTracker, Polyline, _arc_lengths, _curvature, _tangents  # noqa
from controller_v4 import LongRangeController, LRConfig  # noqa
from controller_mp import MPController  # noqa
from branch_entry import EntryLimits, JunctionEntryMonitor, build_junction_geoms  # noqa


def load_task(p):
    return json.loads(Path(p).read_text())


def build_ref(task):
    rp = task["reference_path"]
    arr = np.load(ENDO / rp["file"]).astype(float)
    if str(rp.get("units")) == "m":
        arr = arr * 1000.0
    s = _arc_lengths(arr)
    return Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))


def make_st(r, ref):
    s_w = float(r["arc_mm"])
    i = int(np.clip(np.searchsorted(ref.s, s_w), 0, len(ref.points) - 1))
    tan = np.asarray(ref.tangents[i], float)
    return {
        "s_w": s_w, "lateral_w": float(r["lateral_mm"]),
        "s_c": float(r["cath_arc_mm"]),
        "tip_w": np.asarray(r["tip_pos_mm"], float), "tan_w": tan,
        "tip_c": np.asarray(r["cath_tip_pos_mm"], float),
        "tan_c": np.asarray(r.get("cath_tip_tangent") or tan, float),
        "xtip_w": float(r["material_mm"]), "xtip_c": float(r["cath_material_mm"]),
        "spatial": r.get("tip_spatial_distance_mm"),
        "axis": None, "bend": None,
        "safety_ok": bool((r.get("safety") or {}).get("ok", True)),
        "clearance": {"ok": True}, "vessel_clearance_at": lambda s, l: 999.0,
        "tip_angle_deg": r.get("tip_angle_vs_path_deg") or 0.0,
        "probe_done": True, "pure_roll_budget": 0,
        "attribution": (r.get("branch") or {}).get("distances_mm") or {},
    }


def replay(run_dir: Path, task_path: Path, use_mp: bool, max_steps=600):
    task = load_task(task_path)
    ref = build_ref(task)
    branches = BranchSet(list(task["branch_set"]))
    cfg = LRConfig()
    cfg.carina_roll_max_steps = int(task["controller"]["carina_roll"])
    cfg.carina_v = float(task["controller"]["carina_v"])
    cfg.v_creep_junction = float(task["controller"]["creep_v"])
    cfg.v_open = float(task["controller"]["v_open"])
    cfg.v_open_max_s = float(task["controller"]["v_open_max_s"])
    cfg.v_open_kappa = float(task["controller"]["v_open_kappa"])
    cfg.endgame_from_s = float(task["controller"]["endgame_from"])
    cfg.endgame_exposure_min_mm = float(task["controller"]["endgame_exposure_min"])
    cfg.endgame_cath_max_v = float(task["controller"]["endgame_cath_max_v"])
    cfg.ego_push_v = float(task["controller"]["ego_push_v"])
    cfg.ego_push_v_hi = float(task["controller"]["ego_push_v_hi"])
    cfg.ego_max_cycles = int(task["controller"]["ego_max_cycles"])
    junctions = [(j["name"], float(j["arc_on_reference_mm"])) for j in task["junctions"]]
    jchecks = [dict(jc) for jc in task["junction_checks"]]
    lim = EntryLimits()
    if use_mp:
        b_lines = {n: np.asarray(l.points, float) for n, l in branches.lines.items()}
        b_radii = {n: (None if l.radii is None else np.asarray(l.radii, float))
                   for n, l in branches.lines.items()}
        mons = {}
        for j in task["junctions"]:
            junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                    "point_mm": j["point_mm"],
                    "target": j["outgoing_branch"].replace("brain_branch_", "b"),
                    "competitors": [c.replace("brain_branch_", "b")
                                    for c in j.get("competitors") or []]}
            mons[j["name"]] = JunctionEntryMonitor(
                junc, build_junction_geoms(junc, b_lines, b_radii), lim)
        ctrl = MPController(ref, junctions, np.asarray(task["reference_path"]["goal_mm"]),
                            entry_monitors=mons, limits=lim, roll_sign=1.0, cfg=cfg,
                            step_dt=0.132, junction_checks=jchecks)
    else:
        ctrl = LongRangeController(ref, junctions,
                                   np.asarray(task["reference_path"]["goal_mm"]),
                                   roll_sign=1.0, cfg=cfg, step_dt=0.132,
                                   junction_checks=jchecks)
    recs = [r for r in json.loads((run_dir / "progress_at_stop.json").read_text())["records"]
            if int(r.get("step", -1)) >= 0]
    modes, stop, n = [], None, 0
    for r in recs[:max_steps]:
        st = make_st(r, ref)
        out = ctrl.step(st)
        modes.append((out.get("log") or {}).get("mode"))
        n += 1
        if out.get("action") is None:
            stop = out.get("stop")
            break
    from collections import Counter
    return {"n_steps": n, "stop": stop,
            "mode_counts": dict(Counter(modes)),
            "n_jr_ok_settle": sum(1 for m in modes if m and m.startswith("jr_ok_settle")),
            "n_jr_confirmed": sum(1 for m in modes if m and m.startswith("jr_confirmed")),
            "n_jr_retry": sum(1 for m in modes if m and m.startswith("jr_retry")),
            "n_jr_backout": sum(1 for m in modes if m and m.startswith("jr_backout")),
            "last_modes": modes[-6:]}


def main():
    out = {}
    for run, task in (("A_branch_137", "task_A_branch_137.json"),
                      ("B_branch_37", "task_B_branch_37.json")):
        d = HERE / "runs" / run
        if not (d / "progress_at_stop.json").exists():
            continue
        old = replay(d, HERE / "tasks" / task, use_mp=False)
        new = replay(d, HERE / "tasks" / task, use_mp=True)
        out[run] = {"old_controller_v4": old, "new_mp_controller": new}
        print(f"\n== {run}")
        print(f"  old: steps={old['n_steps']} stop={old['stop']} "
              f"jr_ok_settle={old['n_jr_ok_settle']} retry={old['n_jr_retry']}")
        print(f"  new: steps={new['n_steps']} stop={new['stop']} "
              f"jr_confirmed={new['n_jr_confirmed']} retry={new['n_jr_retry']} "
              f"backout={new['n_jr_backout']}")
    ok = all(v["new_mp_controller"]["stop"] is not None
             and v["new_mp_controller"]["n_jr_ok_settle"] == 0
             for v in out.values())
    out["ALL_PASS"] = bool(ok)
    (HERE / "controller_replay_regression.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"\nALL_PASS = {ok}")


if __name__ == "__main__":
    main()
