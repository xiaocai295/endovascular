#!/usr/bin/env python
"""D2/D3 运行器：C0/C1/C2/C3 控制器，冷启动，只输出基端动作。

与旧 run_case.py 相同的观测/记录口径；新增：
    - 每步分支归属（margin + 网格 signed + 前进方向）；
    - 控制器模式与门控/恢复状态；
    - 策略请求停止（长时间无进度 / 恢复耗尽）。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

os.environ.setdefault("DISPLAY", ":99")
import multiprocessing as mp

mp.set_start_method("spawn", force=True)

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, HERE)
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402
from controllers_v2 import StagedController  # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--case-id", required=True)
    p.add_argument("--seed", type=int, default=2)
    p.add_argument("--controller", choices=["C0", "C1", "C2", "C3"], required=True)
    p.add_argument("--stages", default="[]")
    p.add_argument("--hold-steps", type=int, default=6)
    p.add_argument("--v-w", type=float, default=15.0)
    p.add_argument("--v-c", type=float, default=12.0)
    p.add_argument("--phase-v-w", type=float, default=0.0)
    p.add_argument("--lookahead-mm", type=float, default=10.0)
    p.add_argument("--steps", type=int, default=120)
    p.add_argument("--stop-s-mm", type=float, default=115.0)
    p.add_argument("--guard-slow", type=float, default=3.0)
    p.add_argument("--guard-stall-steps", type=int, default=10)
    p.add_argument("--guard-stop-steps", type=int, default=24)
    p.add_argument("--max-overfeed-mm", type=float, default=25.0)
    p.add_argument("--rec-retract-v", type=float, default=-6.0)
    p.add_argument("--rec-retract-max", type=int, default=6)
    p.add_argument("--rec-roll-deg", type=float, default=90.0)
    p.add_argument("--rec-probe-v", type=float, default=4.0)
    p.add_argument("--rec-probe-steps", type=int, default=6)
    p.add_argument("--rec-max-attempts", type=int, default=2)
    p.add_argument("--markers", action="store_true")
    p.add_argument("--step-timeout", type=float, default=600.0)
    p.add_argument("--wall-min", type=float, default=60.0)
    p.add_argument("--out-dir", default=os.path.join(HERE, "trajectories"))
    a = p.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)

    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    bindex = EC.BranchIndex(EC.load_branches(), path)
    inter = L.make_runner("nonmp")
    t0 = time.time()
    L.reset_episode(inter, a.seed)
    vidx = L.VesselIndex(inter.vessel_tree)

    stages = json.loads(a.stages)
    ctrl = StagedController(
        stages, mode=a.controller, path=path, bindex=bindex,
        hold_steps=a.hold_steps, v_w=a.v_w, v_c=a.v_c,
        phase_v_w=a.phase_v_w, lookahead_mm=a.lookahead_mm,
        guard_slow=a.guard_slow, guard_stall_steps=a.guard_stall_steps,
        guard_stop_steps=a.guard_stop_steps, max_overfeed_mm=a.max_overfeed_mm,
        rec_retract_v=a.rec_retract_v, rec_retract_max=a.rec_retract_max,
        rec_roll_deg=a.rec_roll_deg, rec_probe_v=a.rec_probe_v,
        rec_probe_steps=a.rec_probe_steps, rec_max_attempts=a.rec_max_attempts,
    )

    state = L.read_state(inter, with_internals=True)
    tip, d_tip, bend, axis = L.tip_frame(state["dof"])
    prev_tip = tip.copy()
    s, i, dpath, _ = path.project(tip)
    records = []
    arrays = {"dof": [state["dof"]], "vel": [state["vel"]],
              "ins": [state["ins"]], "rot": [state["rot"]],
              "tip": [tip], "dir": [d_tip]}
    stopped_by = "max_steps"
    sim_error = False
    error_reason = None

    for step in range(a.steps):
        if time.time() - t0 > a.wall_min * 60.0:
            stopped_by = "wall_clock"
            break
        move_dir = (tip - prev_tip) if step > 0 else np.zeros(3)
        mn = float(np.linalg.norm(move_dir))
        move_dir = move_dir / mn if mn > 1e-9 else np.zeros(3)
        ctx = dict(step=step, tip=tip, dir=d_tip, axis=axis, ins=state["ins"],
                   rot=state["rot"], path=path, path_idx=i, path_s=s,
                   path_radii=np.asarray(inter.target.path_radii, dtype=float),
                   dof=state["dof"], move_dir=move_dir)
        act, tag = ctrl.act(ctx)
        act = np.asarray(act, dtype=float).reshape(2, 2)
        if a.markers:
            print(f"[MARK] case={a.case_id} step={step} s={s:.3f} "
                  f"ctrl={a.controller} tag={tag.get('policy_stage','')} "
                  f"guard={tag.get('guard','')}", flush=True)
        try:
            inter.step(act)
        except Exception as exc:  # noqa: BLE001
            sim_error = True
            error_reason = f"exception:{type(exc).__name__}:{exc}"
            stopped_by = "exception"
            break
        exec_act = np.asarray(getattr(inter, "last_action", act), dtype=float).reshape(2, 2)
        if bool(getattr(inter.simulation, "simulation_error", False)) or (
                inter.simulation.dof_positions is None):
            sim_error = True
            error_reason = getattr(inter.simulation, "_error_reason", "simulation_error")
            stopped_by = "sim_error"
            break

        state = L.read_state(inter, with_internals=True)
        if not np.all(np.isfinite(state["dof"])):
            sim_error = True
            error_reason = "nan_in_dof"
            stopped_by = "nan"
            break
        prev_tip = tip
        tip, d_tip, bend, axis = L.tip_frame(state["dof"])
        s, i, dpath, _ = path.project(tip)
        actual, bstate, ad, aalign, local_r = vidx.identify(tip, d_tip)
        cp, cl = L.contact_counts(inter.simulation)
        dbr = {nm: vidx.branch_distance(tip, nm)[0] for nm in
               ["brain_branch_49", "brain_branch_50", "brain_branch_51",
                "brain_branch_156", "brain_branch_48", "brain_branch_153"]}
        rec = {
            "step": step, "action_req": act.tolist(),
            "action_exec": exec_act.tolist(),
            "ins": state["ins"].tolist(), "rot": state["rot"].tolist(),
            "tip": tip.tolist(), "dir": d_tip.tolist(),
            "move_dir": move_dir.tolist(), "path_s": s, "path_dist": dpath,
            "actual": actual, "branch_state": bstate,
            "actual_d": float(ad), "actual_align": float(aalign),
            "local_r": float(local_r), "d_branches": dbr,
            "contacts_point": cp, "contacts_line": cl,
            "policy_tag": tag,
        }
        records.append(rec)
        arrays["dof"].append(state["dof"])
        arrays["vel"].append(state["vel"])
        arrays["ins"].append(state["ins"])
        arrays["rot"].append(state["rot"])
        arrays["tip"].append(tip)
        arrays["dir"].append(d_tip)
        if s >= a.stop_s_mm:
            stopped_by = "stop_s"
            break
        if ctrl.stop_requested:
            stopped_by = "policy_stop"
            break

    out_json = os.path.join(a.out_dir, f"{a.case_id}.json")
    meta = {
        "case_id": a.case_id, "seed": a.seed, "controller": a.controller,
        "args": vars(a), "steps_requested": a.steps, "steps_run": len(records),
        "stopped_by": stopped_by, "sim_error": sim_error,
        "error_reason": error_reason, "wall_s": time.time() - t0,
        "stop_reason": ctrl.stop_reason, "recovery_log": ctrl.recovery_log,
        "initial": {
            "rot0": np.asarray(arrays["rot"][0]).tolist(),
            "ins0": np.asarray(arrays["ins"][0]).tolist(),
            "tip": np.asarray(arrays["tip"][0]).tolist(),
        },
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(L.jsonable({**meta, "records": records}), f,
                  ensure_ascii=False, indent=1)
    np.savez_compressed(
        os.path.join(a.out_dir, f"{a.case_id}.npz"),
        dof=np.asarray(arrays["dof"]), vel=np.asarray(arrays["vel"]),
        ins=np.asarray(arrays["ins"]), rot=np.asarray(arrays["rot"]),
        tip=np.asarray(arrays["tip"]), dir=np.asarray(arrays["dir"]),
        path_s=np.asarray([r["path_s"] for r in records]),
        actions_executed=np.asarray([r["action_exec"] for r in records]),
        contacts_point=np.asarray([r["contacts_point"] for r in records]),
        actual=np.asarray([r["actual"] for r in records], dtype=object),
    )
    print(json.dumps({k: meta[k] for k in
                      ("case_id", "controller", "steps_run", "stopped_by",
                       "stop_reason", "sim_error", "wall_s")}, ensure_ascii=False))
    try:
        inter.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
