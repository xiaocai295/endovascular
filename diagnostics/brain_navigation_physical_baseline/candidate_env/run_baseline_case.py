"""脑血管简化双器械物理基线：T1–T4 脚本化短实验。

用法：
    python run_baseline_case.py --case T1 --outdir results --seed 0
    python run_baseline_case.py --case T2 --outdir results --seed 0
    python run_baseline_case.py --case T3 --outdir results --seed 0
    python run_baseline_case.py --case T4 --outdir results --seed 0   # T1 的冷启动重复

约束：
- 单 worker、单进程；数值库线程数固定为 1；
- 不使用虚拟尖端引导（v3.2 已删除该接口）；
- 任何安全锁存/异常立即结束本实验并保存失败快照。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

from scene import build_scene

DURATION = 1.0 / 7.5  # 133.3 ms / env step（历史生产设置）


def _quat_to_matrix(q) -> np.ndarray:
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat(np.asarray(q, dtype=float)).as_matrix()


def tip_state(sim):
    dofs = np.array(sim._instruments_combined.DOFs.position.value, dtype=float)[::-1]
    tip = dofs[0]
    R = _quat_to_matrix(tip[3:7])
    return {
        "pos": tip[0:3].tolist(),
        "quat_xyzw": tip[3:7].tolist(),
        "axis_x": R[:, 0].tolist(),
    }


def full_dofs(sim) -> np.ndarray:
    return np.array(sim._instruments_combined.DOFs.position.value, dtype=float)


def snapshot(sim):
    snap = sim._mapping_snapshots[-1]
    m = snap["mapping"]
    act = np.asarray(m["activated"], dtype=bool) if m.get("activated") is not None else None
    coll = np.asarray(snap["coll"], dtype=float)
    radii = np.asarray(snap["radii"], dtype=float)
    return {
        "coll": coll,
        "radii": radii,
        "act": act,
        "xpl": np.asarray(m["xPointList"], dtype=float) if m.get("xPointList") is not None else None,
        "ids": np.asarray(m["idInstrument"], dtype=int) if m.get("idInstrument") is not None else None,
        "xtips_ctrl": np.asarray(snap["xtips"], dtype=float),
        "mapping": m,
    }


def contact_counts(sim):
    def n(obj):
        return int(obj.getNumberOfContacts()) if obj is not None else -1
    return {
        "tri_sphere": n(sim._contact_listener),
        "tri_line": n(sim._line_contact_listener),
        "line_sphere": n(getattr(sim, "_vessel_line_sphere_listener", None)),
        "line_line": n(getattr(sim, "_vessel_line_line_listener", None)),
    }


def phases_for(case: str):
    """返回 [(tag, action(2 列), n_steps), ...]；action 行顺序与 devices 一致。"""
    if case in ("T1", "T4"):
        return [
            ("insert_fine", [[5.0, 0.0]], 8),
            ("insert", [[10.0, 0.0]], 6),
            ("hold_1", [[0.0, 0.0]], 2),
            ("retract", [[-5.0, 0.0]], 2),
            ("reinsert", [[5.0, 0.0]], 2),
            ("rotate", [[0.0, 3.14]], 2),
            ("advance_after_rotate", [[4.0, 0.0]], 3),
        ]
    if case == "T2":
        return [
            ("catheter_in", [[0.0, 0.0], [8.0, 0.0]], 4),
            ("wire_out", [[8.0, 0.0], [0.0, 0.0]], 8),
            ("hold_1", [[0.0, 0.0], [0.0, 0.0]], 2),
            ("wire_retract", [[-4.0, 0.0], [0.0, 0.0]], 2),
            ("catheter_advance", [[0.0, 0.0], [3.0, 0.0]], 2),
            ("hold_2", [[0.0, 0.0], [0.0, 0.0]], 1),
            ("both_retract", [[-5.0, 0.0], [-5.0, 0.0]], 2),
        ]
    if case == "T3":
        return [
            ("insert", [[8.0, 0.0]], 10),
            ("hold_1", [[0.0, 0.0]], 1),
            ("rotate_a", [[0.0, 3.14]], 3),
            ("hold_2", [[0.0, 0.0]], 1),
            ("advance_a", [[4.0, 0.0]], 3),
            ("hold_3", [[0.0, 0.0]], 1),
            ("rotate_b", [[0.0, 3.14]], 3),
            ("hold_4", [[0.0, 0.0]], 1),
            ("advance_b", [[4.0, 0.0]], 3),
            ("hold_5", [[0.0, 0.0]], 1),
        ]
    raise ValueError(case)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True, choices=["T1", "T2", "T3", "T4"])
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device-profile", default="simplified_research_v1")
    ap.add_argument("--physics-profile", default="simplified_sphere_line_v1")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--limit-env-steps", type=int, default=0,
                    help=">0 时只执行前 N 个环境步（冒烟测试用）")
    args = ap.parse_args()

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    wire_only = args.case in ("T1", "T3", "T4")

    t_build0 = time.time()
    built = build_scene(args.device_profile, args.physics_profile, wire_only,
                        seed=args.seed, tol_mm=args.tol)
    build_s = time.time() - t_build0
    sim = built.sim

    phases = phases_for(args.case)
    n_dev = 1 if wire_only else 2

    recs = []
    arrays = {k: [] for k in ("coll", "radii", "active", "xpl", "ids", "dofs", "xtips")}
    full_trace = []
    t_run0 = time.time()
    stopped_at = None
    error = None
    step_wall = []

    def record(tag, phase, k):
        snap = snapshot(sim)
        ts = tip_state(sim)
        info = sim._safety_trace[-1] if sim._safety_trace else {}
        # 完整 safety trace：把上次记录后的新条目全部收进来（每个 substep 一条）
        full_trace.extend(sim._safety_trace[len(full_trace):])
        rec = {
            "tag": tag,
            "phase": phase,
            "phase_step": k,
            "t_sim": (len(recs) - 1) * DURATION,
            "xtips": list(map(float, sim._inserted_lengths)),
            "rotations": list(map(float, sim._rotations)),
            "tip": ts,
            "tip_pos": ts["pos"],
            "n_coll": int(len(snap["coll"])),
            "n_active": int(snap["act"].sum()) if snap["act"] is not None else -1,
            "radii_active": sorted(set(np.round(snap["radii"][snap["act"]], 6).tolist()))
            if snap["act"] is not None else [],
            "min_surface_gap": info.get("min_surface_gap"),
            "n_outside_wall": info.get("n_outside_wall"),
            "inactive_min_gap": info.get("inactive_min_gap"),
            "worst_point": info.get("worst_point"),
            "worst_s": None,
            "contacts": contact_counts(sim),
            "mapping_consistency": sim._mapping_consistency,
            "n_substeps": int(round(DURATION / sim.dt_simulation)),
            "substep_trace_last": info.get("substep"),
            "safety_stopped": bool(sim._safety_stopped),
        }
        recs.append(rec)
        arrays["coll"].append(snap["coll"])
        arrays["radii"].append(snap["radii"])
        arrays["active"].append(snap["act"] if snap["act"] is not None else np.zeros(0, bool))
        arrays["xpl"].append(snap["xpl"] if snap["xpl"] is not None else np.zeros(0))
        arrays["ids"].append(snap["ids"] if snap["ids"] is not None else np.zeros(0, int))
        arrays["dofs"].append(full_dofs(sim))
        arrays["xtips"].append(np.asarray(sim._inserted_lengths, dtype=float))
        print(f"[{tag}] xtips={np.round(sim._inserted_lengths, 3).tolist()} "
              f"tip={np.round(ts['pos'], 3).tolist()} gap={rec['min_surface_gap']} "
              f"n_act={rec['n_active']} contacts={rec['contacts']} "
              f"wall={round(step_wall[-1], 2) if step_wall else '-'}s", flush=True)

    # 初始帧（reset 后、首个 animate 前）；此帧 xtip 尚未推进
    record("initial", "initial", 0)

    try:
        n_done = 0
        stop_all = False
        for tag, act_rows, n_steps in phases:
            if sim._safety_stopped or stop_all:
                break
            act = np.asarray(act_rows, dtype=float)
            assert act.shape == (n_dev, 2), (act.shape, n_dev)
            for k in range(n_steps):
                if sim._safety_stopped:
                    stopped_at = f"{tag}_{k}"
                    break
                if args.limit_env_steps and n_done >= args.limit_env_steps:
                    stop_all = True
                    break
                t0 = time.time()
                sim.step(act.copy(), DURATION)
                n_done += 1
                step_wall.append(time.time() - t0)
                record(f"{tag}_{k}", tag, k)
                if sim._safety_stopped:
                    stopped_at = f"{tag}_{k}"
                    break
            if sim._safety_stopped and stopped_at is None:
                stopped_at = tag
    except Exception as exc:  # NaN/Inf 等：已锁存，记录后结束
        error = f"{type(exc).__name__}: {exc}"

    run_s = time.time() - t_run0
    full_trace.extend(sim._safety_trace[len(full_trace):])
    gaps = [t.get("min_surface_gap") for t in full_trace
            if isinstance(t.get("min_surface_gap"), (int, float))]
    gaps = [g for g in gaps if np.isfinite(g)]
    inact = [t.get("inactive_min_gap") for t in full_trace
             if isinstance(t.get("inactive_min_gap"), (int, float))]
    inact = [g for g in inact if np.isfinite(g)]

    summary = {
        "case": args.case,
        "device_profile": args.device_profile,
        "physics_profile": args.physics_profile,
        "seed": args.seed,
        "n_devices": n_dev,
        "n_env_steps": len(recs) - 1,
        "n_substeps": len(full_trace),
        "dt_simulation_s": sim.dt_simulation,
        "n_collision_spheres": int(sim._num_collis_points),
        "safety_stopped": bool(sim._safety_stopped),
        "safety_info": sim._safety_info,
        "stopped_at": stopped_at,
        "error": error,
        "build_wall_s": round(build_s, 3),
        "run_wall_s": round(run_s, 3),
        "step_wall_s": {
            "n": len(step_wall),
            "mean": float(np.mean(step_wall)) if step_wall else None,
            "p95": float(np.percentile(step_wall, 95)) if step_wall else None,
            "max": float(np.max(step_wall)) if step_wall else None,
        },
        "min_surface_gap_all_substeps": float(min(gaps)) if gaps else None,
        "n_substeps_below_minus_tol": int(sum(g < -args.tol for g in gaps)),
        "min_inactive_gap": float(min(inact)) if inact else None,
        "controllability": controllability(recs),
        "initial_safety": sim._initial_safety_info,
        "meta": built.meta,
    }
    (outdir / f"{args.case}.json").write_text(
        json.dumps({"summary": summary, "records": recs,
                    "safety_trace": full_trace}, ensure_ascii=False, indent=1),
        encoding="utf-8")

    npz = {}
    for k, v in arrays.items():
        try:
            npz[k] = np.stack([np.asarray(x) for x in v], axis=0)
        except Exception:
            npz[k] = np.asarray(v, dtype=object)
    np.savez_compressed(outdir / f"{args.case}.npz", **npz)

    if sim._safety_failure is not None:
        f = sim._safety_failure
        np.savez_compressed(
            outdir / f"{args.case}_failure.npz",
            before_coll=(f["before"]["coll"] if f["before"] else np.zeros(0)),
            after_coll=f["after"]["coll"] if f["after"] else np.zeros(0),
            before_radii=(f["before"]["radii"] if f["before"] and f["before"]["radii"] is not None
                          else np.zeros(0)),
            after_radii=(f["after"]["radii"] if f["after"] and f["after"]["radii"] is not None
                         else np.zeros(0)),
            before_xtips=(f["before"]["xtips"] if f["before"] else np.zeros(0)),
            after_xtips=f["after"]["xtips"] if f["after"] else np.zeros(0),
        )
        (outdir / f"{args.case}_failure.json").write_text(
            json.dumps({"info": f["info"],
                        "before_substep": (f["before"]["substep"] if f["before"] else None),
                        "after_substep": (f["after"]["substep"] if f["after"] else None)},
                       ensure_ascii=False, indent=1), encoding="utf-8")

    # 逐子步间隙曲线
    with open(outdir / f"{args.case}_safety_trace.csv", "w", newline="",
              encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["substep", "ok", "min_surface_gap", "n_active", "n_outside_wall",
                    "inactive_min_gap", "reason"])
        for t in full_trace:
            w.writerow([t.get("substep"), t.get("ok"), t.get("min_surface_gap"),
                        t.get("n_active"), t.get("n_outside_wall"),
                        t.get("inactive_min_gap"), t.get("reason", "")])

    print(json.dumps({k: v for k, v in summary.items()
                      if k not in ("meta", "controllability")}, ensure_ascii=False))
    try:
        sim.close()
    except Exception:
        pass


def controllability(recs):
    """按 phase 统计尖端位移方向与切向响应的可辨识性。"""
    if len(recs) < 2:
        return {}
    by_phase = {}
    for r in recs[1:]:
        by_phase.setdefault(r["phase"], []).append(r)
    out = {}
    prev = recs[0]
    for phase, rs in by_phase.items():
        p0 = np.asarray(prev["tip_pos"], float)
        p1 = np.asarray(rs[-1]["tip_pos"], float)
        d = p1 - p0
        axis0 = np.asarray(prev["tip"]["axis_x"], float)
        # 只取垂直于起始尖端方向的横向分量
        lateral = d - float(np.dot(d, axis0)) * axis0
        out[phase] = {
            "n_steps": len(rs),
            "tip_start": p0.tolist(),
            "tip_end": p1.tolist(),
            "disp": d.tolist(),
            "disp_norm": float(np.linalg.norm(d)),
            "along_tip_axis": float(np.dot(d, axis0)),
            "lateral_norm": float(np.linalg.norm(lateral)),
            "xtips_end": rs[-1]["xtips"],
            "rotations_end": rs[-1]["rotations"],
            "min_surface_gap": min(
                [r["min_surface_gap"] for r in rs
                 if isinstance(r["min_surface_gap"], (int, float))
                 and np.isfinite(r["min_surface_gap"])] or [float("nan")]),
        }
        prev = rs[-1]
    return out


if __name__ == "__main__":
    main()
