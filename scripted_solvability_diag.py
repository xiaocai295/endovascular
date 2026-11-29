"""Scripted privileged-controller solvability diagnostic.

Purpose
-------
Answer one question with minimal simulation cost:
    Can a hand-written, fully-informed path-following controller navigate the
    reference path in the current SOFA physics, if it is allowed to stop the
    catheter before narrow segments?

This is NOT a training script and it does not touch replay/SAC.  It runs one
fixed reference path per process so it can be sharded safely.

Controller (privileged):
    - uses ground-truth tip position, tip direction, path tangent/curvature,
      path radius profile, and device insertion lengths
    - steers the wire's bend plane toward a look-ahead path tangent
    - pushes the wire when the bend error is small
    - holds/retracts the catheter when the upcoming path radius is smaller
      than the catheter radius; otherwise follows the wire with a dead-band
    - simple stuck recovery: retract briefly if arc progress stalls

Run (low priority, CPU only, one path per process):
    source activate.sh
    DISPLAY=:99 CUDA_VISIBLE_DEVICES= nice -n 19 python \
        scripted_solvability_diag.py --branch brain_branch_1 --max-steps 80 \
        --out /tmp/diag_branch_1.json
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from typing import Dict, List, Tuple

import numpy as np

import multiprocessing as mp

mp.set_start_method("spawn", force=True)

_ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_ROOT, "repositories/stEVE_training/training_scripts"))

from eve_bench.cerebrovascular import MechanicalThrombectomy
from eve_bench.pathfollowing import _device_path_features
from util.env import BenchEnv


def _unit(v: np.ndarray, fallback: np.ndarray | None = None) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        return fallback if fallback is not None else np.array([1.0, 0.0, 0.0], dtype=np.float32)
    return (v / n).astype(np.float32)


def _safe_trackings(intervention) -> List[np.ndarray]:
    try:
        trackings = intervention.fluoroscopy.device_trackings3d
    except Exception:
        return []
    out = []
    for tr in trackings or []:
        arr = np.asarray(tr, dtype=np.float32)
        if arr.ndim == 2 and arr.shape[0] >= 2:
            out.append(arr)
    return out


def _min_radius_ahead(target, index: int, lookahead_mm: float) -> Tuple[float, int]:
    """Minimum path radius in [s(index), s(index)+lookahead_mm]."""
    radii = np.asarray(target.path_radii, dtype=np.float32)
    s = np.asarray(target.path_s, dtype=np.float32)
    if len(radii) == 0:
        return 0.0, index
    j = int(np.searchsorted(s, float(s[index]) + lookahead_mm, side="left"))
    j = min(max(j, index + 1), len(radii) - 1)
    return float(np.min(radii[index : j + 1])), j


class ScriptedConfig:
    # device geometry (engineering hypothesis; sensitivity sweep over these)
    wire_tip_radius = 2.0      # mm
    wire_tip_angle_deg = 72.0  # deg
    catheter_shape = "jshaped"
    catheter_tip_length = 15.0  # mm; only used by the "straight" option
    catheter_tip_radius = 2.0   # mm; used by "jshaped"
    catheter_tip_angle_deg = 72.0
    wire_e_tip = 423600.0
    wire_e_straight = 83700.0
    cath_e_tip = 79400.0
    cath_e_straight = 79400.0
    friction = 0.1
    no_steer = False
    sparse_steer = False
    sparse_angle = 1.0
    sparse_align = 0.20
    # velocities (physical units used by the env)
    v_push = 15.0          # mm/s (conservative: deep jams are expensive)
    v_slow = 8.0           # mm/s, probe when bend error is large
    v_cath_max = 12.0      # mm/s
    v_retract = 10.0       # mm/s
    omega_max = 1.8        # rad/s
    k_rot = 1.2            # rad/s per rad of bend error
    push_angle = 0.90      # rad; push only when |bend error| below this
    dev_margin = 0.20      # mm; allow deviation up to local radius + margin
    lookahead_mm = 10.0
    cath_lookahead_mm = 15.0
    r_cath_hard = 0.45     # mm; catheter proximal radius 0.90/2
    cath_margin = 0.05     # mm
    delta_min = 3.0        # mm; catheter tip must stay >= this behind wire tip
    delta_max = 25.0       # mm
    delta_ref = 10.0       # mm
    kp_follow = 0.5        # 1/s
    stuck_steps = 8
    stuck_retract_steps = 2
    # 过度送丝硬保护（默认关闭）：ins_w 是材料插入量，path_s[i_w] 是尖端弧长。
    # 注意：ins 含 IRController 的记账漂移，不能当位置用；常规推进靠 stuck 恢复，
    # 这里只保留一个可选的极端过送安全阀（>阈值直接回撤）。
    max_slack_mm = 0.0
    # 速度级 tip 引导（控制辅助层，默认关闭）：把尖端横向拉回参考路径。
    # 不改变路径、器械直径和接触模型，只给已展开尖端一个有限幅侧向速度。
    guide_speed = 0.0       # mm/s，上限
    guide_gain = 2.0        # 1/s
    guide_lookahead_mm = 3.0
    # A 组诊断：只读附加观测（稳健分支识别、接触计数、LCP 参数、NPZ 轨迹）
    log_extra = False


def compute_action(intervention, target, cfg: ScriptedConfig, state: Dict) -> Tuple[np.ndarray, Dict]:
    tip_w, dir_w, tip_c, dir_c, features = _device_path_features(intervention)
    (i_w, align_w, dev_w, _, _), (i_c, align_c, dev_c, _, _) = features

    tangents = np.asarray(target.path_tangents, dtype=np.float32)
    path3d = np.asarray(target.path3d, dtype=np.float32)
    path_s = np.asarray(target.path_s, dtype=np.float32)

    # look-ahead tangent: follow the path direction, not the straight-line chord
    j = int(np.searchsorted(path_s, float(path_s[i_w]) + cfg.lookahead_mm, side="left"))
    j = min(max(j, i_w + 1), len(path_s) - 1)
    t_now = tangents[i_w]
    t_fut = tangents[j]
    lateral = path3d[i_w] - tip_w
    lateral_norm = float(np.linalg.norm(lateral))
    desired = 0.65 * t_fut + 0.35 * t_now + 0.10 * lateral / max(lateral_norm, 0.5)
    desired = _unit(desired, fallback=t_now)

    trackings = _safe_trackings(intervention)
    axis = t_now
    if trackings:
        tr = trackings[0]
        axis = _unit(tip_w - tr[-1], fallback=t_now)

    d_perp = dir_w - float(np.dot(dir_w, axis)) * axis
    d_perp_norm = float(np.linalg.norm(d_perp))
    if d_perp_norm < 1e-6:
        d_perp = np.asarray(target.path_normals[i_w], dtype=np.float32)
        d_perp_norm = float(np.linalg.norm(d_perp))
    d_perp = _unit(d_perp)

    des_perp = desired - float(np.dot(desired, axis)) * axis
    if float(np.linalg.norm(des_perp)) < 1e-6:
        des_perp = np.asarray(target.path_normals[i_w], dtype=np.float32)
    des_perp = _unit(des_perp)

    # If the tip is already well aligned, the perpendicular component is noise;
    # do not rotate on it (otherwise the controller spins on a ~pi ambiguity).
    if align_w > 0.82 or d_perp_norm < 0.25:
        angle = 0.0
        omega_w = 0.0
    else:
        cross = np.cross(d_perp, des_perp)
        angle = math.atan2(float(np.dot(cross, axis)), float(np.dot(d_perp, des_perp)))
        omega_w = float(np.clip(cfg.k_rot * angle, -cfg.omega_max, cfg.omega_max))

    # push when the bend error is small and the tip is not outside the vessel
    local_r = float(target.path_radii[i_w])
    inside = dev_w <= max(local_r, 0.3) + cfg.dev_margin
    if abs(angle) < cfg.push_angle and inside:
        v_w = cfg.v_push * (1.0 - 0.5 * abs(angle) / cfg.push_angle)
    else:
        v_w = cfg.v_slow

    # stuck recovery: if arc progress stalls, retract briefly and re-steer
    s_w = float(path_s[i_w])
    if s_w > state["s_last"] + 0.3:
        state["stuck"] = 0
        state["s_last"] = s_w
    else:
        state["stuck"] += 1
    recovering = state["stuck"] >= cfg.stuck_steps
    if recovering:
        v_w = -cfg.v_retract
        omega_w = cfg.omega_max if state.get("recover_dir", 1) >= 0 else -cfg.omega_max
        if state["stuck"] >= cfg.stuck_steps + cfg.stuck_retract_steps:
            state["stuck"] = 0
            state["recover_dir"] = -state.get("recover_dir", 1)

    # catheter: stop before narrow segments, otherwise follow with a dead-band
    r_min_c, _ = _min_radius_ahead(target, i_c, cfg.cath_lookahead_mm)
    l_w, l_c = [float(x) for x in intervention.device_lengths_inserted]
    delta = l_w - l_c

    # ---- 送丝-尖端进度差（过度送丝保护在动作出口统一施加） ----
    s_w_now = float(path_s[i_w])
    slack = l_w - s_w_now
    state["slack"] = slack

    narrow = r_min_c < cfg.r_cath_hard + cfg.cath_margin
    near_goal = float(path_s[i_w]) / max(float(path_s[-1]), 1e-9) > 0.85

    if narrow or near_goal:
        v_c = 0.0
        if delta < 0.0:
            v_c = -cfg.v_retract
    else:
        if delta < cfg.delta_min:
            v_c = -cfg.v_retract if delta < 0.0 else 0.0
        elif delta > cfg.delta_max:
            v_c = cfg.v_cath_max
        else:
            v_c = float(np.clip(v_w - cfg.kp_follow * (delta - cfg.delta_ref), -cfg.v_retract, cfg.v_cath_max))

    # Coaxial leader-follower: the catheter must never out-run the wire, otherwise
    # the simulator's anti-overtake logic zeros the wire action and the wire locks.
    if v_c > 0.0:
        v_c = min(v_c, max(0.0, v_w - 1.0))

    # rotate the catheter toward the same path tangent only when it is advancing
    omega_c = 0.0
    if v_c > 0.0 and trackings:
        tr_c = trackings[1] if len(trackings) > 1 else None
        axis_c = _unit(tip_c - tr_c[-1], fallback=t_now) if tr_c is not None else t_now
        dc = dir_c - float(np.dot(dir_c, axis_c)) * axis_c
        if float(np.linalg.norm(dc)) > 1e-6:
            dc = _unit(dc)
            dp = desired - float(np.dot(desired, axis_c)) * axis_c
            if float(np.linalg.norm(dp)) > 1e-6:
                dp = _unit(dp)
                a_c = math.atan2(float(np.dot(np.cross(dc, dp), axis_c)), float(np.dot(dc, dp)))
                omega_c = float(np.clip(cfg.k_rot * a_c, -cfg.omega_max, cfg.omega_max))

    # Push-biased sparse steering: always push; rotate only when the bend error
    # is large or alignment collapses. This is the baseline the SAC method must beat.
    if cfg.sparse_steer:
        v_w = cfg.v_push
        if abs(angle) > cfg.sparse_angle or align_w < cfg.sparse_align:
            omega_w = cfg.omega_max if angle >= 0 else -cfg.omega_max
        else:
            omega_w = 0.0
        omega_c = 0.0
        recovering = False

    # Pure-push control: no rotation, no stuck retract. Used to test whether the
    # vessel itself guides the wire (if yes, the steering law is the problem).
    if cfg.no_steer:
        omega_w = 0.0
        omega_c = 0.0
        v_w = cfg.v_push
        v_c = 0.0 if narrow else min(cfg.v_cath_max, max(0.0, v_w - 1.0))
        recovering = False

    # ---- 速度级 tip 引导：把尖端横向拉回参考路径 ----
    guide_mm_s = 0.0
    sim = intervention.simulation
    if hasattr(sim, "set_tip_guide"):
        try:
            if cfg.guide_speed > 0:
                pos_v = np.asarray(sim.dof_positions, dtype=float)
                pv = np.asarray(target._path_vessel_cs, dtype=float)
                jw = int(i_w)
                jd = int(
                    np.searchsorted(
                        path_s, float(path_s[jw]) + cfg.guide_lookahead_mm
                    )
                )
                jd = min(max(jd, jw + 1), len(pv) - 1)
                t_path = pv[jd] - pv[jw]
                t_path = t_path / (np.linalg.norm(t_path) + 1e-12)
                err = pv[jd] - pos_v[0]
                err_lat = err - float(np.dot(err, t_path)) * t_path
                v = cfg.guide_gain * err_lat
                nv = float(np.linalg.norm(v))
                if nv > cfg.guide_speed:
                    v = v * (cfg.guide_speed / nv)
                sim.set_tip_guide(v)
                guide_mm_s = float(np.linalg.norm(v))
            else:
                sim.set_tip_guide(np.zeros(3))
        except Exception:
            guide_mm_s = 0.0

    # ---- 极端过送安全阀（默认关闭，仅 max_slack_mm>0 时启用）----
    if cfg.max_slack_mm > 0 and slack > cfg.max_slack_mm:
        v_w = -cfg.v_retract
        omega_w = 0.0
        if v_c > 0.0:
            v_c = 0.0

    action = np.array([[v_w, omega_w], [v_c, omega_c]], dtype=np.float32)
    log = {
        "i_w": int(i_w),
        "i_c": int(i_c),
        "align_w": float(align_w),
        "align_c": float(align_c),
        "dev_w": float(dev_w),
        "dev_c": float(dev_c),
        "bend_err": float(angle),
        "local_r": local_r,
        "r_min_c": float(r_min_c),
        "delta": float(delta),
        "slack": float(state.get("slack", 0.0)),
        "guide_mm_s": float(guide_mm_s),
        "narrow": bool(narrow),
        "stuck": int(state["stuck"]),
        "recovering": bool(recovering),
        "v_w": float(v_w),
        "w_w": float(omega_w),
        "v_c": float(v_c),
        "w_c": float(omega_c),
    }
    return action, log


def _build_path_metadata(target, vtree, vnames, lookahead_mm: float = 1.0):
    """路径每个点的“期望支”和分叉簇。

    直接取最近中心线在分叉口会落到进入支；这里向前看 1mm，
    把分叉点的期望支改成“离开分叉后要进入的支”。
    """
    path_v = np.asarray(target._path_vessel_cs, dtype=np.float64)
    path_s = np.asarray(target.path_s, dtype=np.float64)
    _, ii = vtree.query(path_v)
    raw = np.asarray([vnames[k] for k in ii])
    expected = raw.copy()
    for i in range(len(path_v)):
        j = int(np.searchsorted(path_s, path_s[i] + lookahead_mm))
        j = min(max(j, i + 1), len(path_v) - 1)
        if raw[j] != raw[i]:
            expected[i] = raw[j]
    changes = np.flatnonzero(raw[1:] != raw[:-1])
    junctions = []
    for k in changes:
        if junctions and path_s[k] - junctions[-1]["s_end"] < 1.5:
            junctions[-1]["to"] = str(raw[k + 1])
            junctions[-1]["s_end"] = float(path_s[k])
        else:
            junctions.append(
                {
                    "s": float(path_s[k]),
                    "s_end": float(path_s[k]),
                    "from": str(raw[k]),
                    "to": str(raw[k + 1]),
                }
            )
    return raw, expected, junctions


def _identify_branch(
    tip_v,
    dir_v,
    prev,
    vtree,
    vrad,
    vnames,
    vowner,
    branch_coords,
    junction_radius: float = 1.0,
    margin: float = 0.12,
):
    """位置 + 方向 + 历史的稳健分支识别；分叉交汇区标 junction。"""
    dmin, imin = vtree.query(tip_v)
    local_r = float(vrad[imin])
    near = vtree.query_ball_point(tip_v, junction_radius)
    cand = {}
    for k in near:
        n, idx = vowner[k]
        c = branch_coords[n]
        p = c[idx]
        d = float(np.linalg.norm(tip_v - p))
        j0, j1 = max(idx - 1, 0), min(idx + 1, len(c) - 1)
        t = c[j1] - c[j0]
        nt = float(np.linalg.norm(t))
        align = float(np.dot(dir_v, t / nt)) if nt > 1e-9 else 0.0
        if n not in cand or d < cand[n][0]:
            cand[n] = (d, align, idx)
    if not cand:
        return str(vnames[imin]), "out", float(dmin), 0.0, local_r
    ranked = sorted(cand.items(), key=lambda kv: kv[1][0])
    best_n, (best_d, best_align, _) = ranked[0]
    ambiguous = len(ranked) >= 2 and (ranked[1][1][0] - best_d) < margin
    if ambiguous:
        if prev in cand:
            return prev, "junction", best_d, best_align, local_r
        return "junction", "junction", best_d, best_align, local_r
    if prev in cand and (best_d - cand[prev][0]) < margin:
        return prev, "junction", best_d, best_align, local_r
    if best_d < max(0.6 * local_r, 0.2) and best_align > 0.2:
        return best_n, "in", best_d, best_align, local_r
    return best_n, "wall", best_d, best_align, local_r


def run_one(branch: str, max_steps: int, out_path: str, cfg: ScriptedConfig, max_wall_s: float = 1800.0, path_file: str | None = None) -> Dict:
    path = path_file or os.path.join(
        "/data1/wangtao/lerobot_training/endovascular/data/ica_paths/brain_stitched",
        f"{branch}_smoothed.npy",
    )
    if not os.path.exists(path):
        raise FileNotFoundError(path)

    intervention = MechanicalThrombectomy(
        reference_path_manifest=None,
        reference_path_file=path,
        path_unit="mm",
        path_lookahead_mm=cfg.lookahead_mm,
        guidewire_tip_radius=cfg.wire_tip_radius,
        guidewire_tip_angle=math.radians(cfg.wire_tip_angle_deg),
        catheter_shape=cfg.catheter_shape,
        catheter_tip_length=cfg.catheter_tip_length,
        catheter_tip_radius=cfg.catheter_tip_radius,
        catheter_tip_angle=math.radians(cfg.catheter_tip_angle_deg),
        guidewire_young_modulus_tip=cfg.wire_e_tip,
        guidewire_young_modulus_straight=cfg.wire_e_straight,
        catheter_young_modulus_tip=cfg.cath_e_tip,
        catheter_young_modulus_straight=cfg.cath_e_straight,
        friction=cfg.friction,
    )
    env = BenchEnv(intervention=intervention, mode="eval", n_max_steps=max_steps)
    if cfg.guide_speed > 0 or cfg.log_extra:
        # 接触计数/LCP 参数需要真实 simulation 对象，不能用 MP 代理
        env.intervention.make_non_mp()
    # Diagnostic safety: do not wait 120 s for a jammed SOFA step.
    try:
        intervention.simulation.step_timeout = 60.0
    except Exception:
        pass
    obs, info = env.reset(seed=0)

    # 独立的血管中心线 KD-tree：用于判断尖端到底贴在哪条血管、离壁还剩多少
    from scipy.spatial import cKDTree

    vpts, vrad, vnames, vowner = [], [], [], []
    branch_coords = {}
    for name in intervention.vessel_tree.keys():
        br = intervention.vessel_tree[name]
        if hasattr(br, "radii"):
            c = np.asarray(br.coordinates, dtype=np.float64)
            vpts.append(c)
            vrad.append(np.asarray(br.radii, dtype=np.float64))
            vnames.extend([name] * len(c))
            vowner.extend([(name, j) for j in range(len(c))])
            branch_coords[name] = c
    vtree = cKDTree(np.vstack(vpts))
    vrad = np.concatenate(vrad)
    vnames = np.asarray(vnames)

    target = intervention.target
    path_raw_labels = path_expected_labels = None
    path_junctions = []
    if cfg.log_extra:
        path_raw_labels, path_expected_labels, path_junctions = _build_path_metadata(
            target, vtree, vnames
        )
        print(
            f"[{branch}] path junctions: "
            + ", ".join(
                f"{j['s']:.1f}:{j['from'].replace('brain_branch_','')}"
                f"->{j['to'].replace('brain_branch_','')}"
                for j in path_junctions
            ),
            flush=True,
        )
    state = {"s_last": -1.0, "stuck": 0, "recover_dir": 1}
    # initialise s_last from the first projection
    _, _, _, _, features = _device_path_features(intervention)
    state["s_last"] = float(target.path_s[features[0][0]])

    records = []
    success = False
    final_info = dict(info)
    rec_extra = {
        "tip_v": [],
        "dir_v": [],
        "expected": [],
        "actual": [],
        "state": [],
        "act_d": [],
        "act_align": [],
        "contacts_point": [],
        "contacts_line": [],
    }
    lcp_info = {}
    if cfg.log_extra:
        try:
            lcp = intervention.simulation.root.getObject("LCP")
            for nm in ("tolerance", "maxIt", "build_lcp", "mu"):
                d = lcp.getData(nm)
                lcp_info[nm] = None if d is None else d.value
            lcp_info["f_graph_available"] = lcp.getData("f_graph") is not None
        except Exception as exc:  # noqa: BLE001
            lcp_info = {"error": str(exc)}
        print(f"[{branch}] LCP: {lcp_info}", flush=True)
    t0 = time.time()
    try:
        for step in range(max_steps):
            if time.time() - t0 > max_wall_s:
                print(f"[{branch}] wall-clock limit reached after {step} steps", flush=True)
                break
            action, log = compute_action(intervention, target, cfg, state)
            obs, reward, terminal, truncation, info = env.step(action)
            final_info = dict(info)
            _, _, _, _, features = _device_path_features(intervention)
            i_w = int(features[0][0])
            arc = float(target.path_s[i_w]) / max(float(target.path_s[-1]), 1e-9)
            tip = np.asarray(intervention.fluoroscopy.device_trackings3d[0][0], dtype=np.float32)
            goal = np.asarray(target.path3d[-1], dtype=np.float32)
            dist = float(np.linalg.norm(tip - goal))
            l_w, l_c = [float(x) for x in intervention.device_lengths_inserted]
            from eve.util.coordtransform import tracking3d_to_vessel_cs

            tip_v = tracking3d_to_vessel_cs(
                tip[None, :],
                intervention.fluoroscopy.image_rot_zx,
                intervention.fluoroscopy.image_center,
            )[0]
            d_near, i_near = vtree.query(tip_v)
            rec = {
                "step": step,
                "arc": arc,
                "dist": dist,
                "reward": float(reward),
                "terminal": bool(terminal),
                "truncated": bool(truncation),
                "ins_w": l_w,
                "ins_c": l_c,
                "nearest_branch": str(vnames[i_near]),
                "nearest_r": float(vrad[i_near]),
                "nearest_d": float(d_near),
                "clearance": float(vrad[i_near] - d_near),
                **log,
            }
            if cfg.log_extra:
                sim = intervention.simulation
                pos_v = np.asarray(sim.dof_positions, dtype=np.float64)
                tip_sim = pos_v[0]
                dir_v = tip_sim - pos_v[1]
                dir_v /= max(float(np.linalg.norm(dir_v)), 1e-9)
                prev_actual = rec_extra["actual"][-1] if rec_extra["actual"] else None
                actual, state_b, act_d, act_align, local_r_act = _identify_branch(
                    tip_sim,
                    dir_v,
                    prev_actual,
                    vtree,
                    vrad,
                    vnames,
                    vowner,
                    branch_coords,
                )
                cps = sim._contact_listener.getContactPoints() or []
                lps = sim._line_contact_listener.getContactPoints() or []
                expected = (
                    str(path_expected_labels[i_w])
                    if path_expected_labels is not None
                    else None
                )
                rec.update(
                    {
                        "expected_branch": expected,
                        "actual_branch": actual,
                        "branch_state": state_b,
                        "actual_d": float(act_d),
                        "actual_align": float(act_align),
                        "local_r_act": float(local_r_act),
                        "contacts_point": len(cps),
                        "contacts_line": len(lps),
                    }
                )
                rec_extra["tip_v"].append(tip_sim.tolist())
                rec_extra["dir_v"].append(dir_v.tolist())
                rec_extra["expected"].append(expected)
                rec_extra["actual"].append(actual)
                rec_extra["state"].append(state_b)
                rec_extra["act_d"].append(float(act_d))
                rec_extra["act_align"].append(float(act_align))
                rec_extra["contacts_point"].append(len(cps))
                rec_extra["contacts_line"].append(len(lps))
            records.append(rec)
            jsonl_path = out_path + ".jsonl"
            with open(jsonl_path, "a", encoding="utf-8") as jf:
                jf.write(json.dumps(rec, ensure_ascii=False) + "\n")
            if step % 5 == 0 or terminal or truncation:
                extra = (
                    f" exp={str(rec.get('expected_branch','?')).replace('brain_branch_','')}"
                    f" act={str(rec.get('actual_branch','?')).replace('brain_branch_','')}"
                    f" st={rec.get('branch_state','?')}"
                    f" cp={rec.get('contacts_point','?')}"
                    if cfg.log_extra
                    else ""
                )
                print(
                    f"[{branch}] step={step:3d} arc={arc:.3f} dist={dist:6.2f} "
                    f"ins=({l_w:5.1f},{l_c:5.1f}) "
                    f"br={str(vnames[i_near]).replace('brain_branch_','')} "
                    f"clr={vrad[i_near]-d_near:+.2f}{extra} "
                    f"align={log['align_w']:+.2f} bend={log['bend_err']:+.2f} "
                    f"v=({log['v_w']:+.1f},{log['v_c']:+.1f}) "
                    f"stuck={log['stuck']}",
                    flush=True,
                )
            if terminal:
                success = True
                break
            if truncation:
                break
    finally:
        try:
            env.close()
        except Exception as exc:  # noqa: BLE001
            print(f"[{branch}] close warning: {exc}", flush=True)

    result = {
        "branch": branch,
        "wire_tip_radius": cfg.wire_tip_radius,
        "wire_tip_angle_deg": cfg.wire_tip_angle_deg,
        "catheter_shape": cfg.catheter_shape,
        "catheter_tip_length": cfg.catheter_tip_length,
        "catheter_tip_radius": cfg.catheter_tip_radius,
        "catheter_tip_angle_deg": cfg.catheter_tip_angle_deg,
        "wire_e_tip": cfg.wire_e_tip,
        "wire_e_straight": cfg.wire_e_straight,
        "cath_e_tip": cfg.cath_e_tip,
        "cath_e_straight": cfg.cath_e_straight,
        "friction": cfg.friction,
        "no_steer": cfg.no_steer,
        "sparse_steer": cfg.sparse_steer,
        "success": bool(success or final_info.get("success", False)),
        "steps": len(records),
        "wall_s": time.time() - t0,
        "max_steps": max_steps,
        "final_arc": records[-1]["arc"] if records else 0.0,
        "final_dist": records[-1]["dist"] if records else float("nan"),
        "path_dev_mean": final_info.get("path_dev_mean"),
        "path_arc_progress": final_info.get("path_arc_progress"),
        "lcp": lcp_info,
        "path_junctions": path_junctions,
        "records": records,
    }
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)
    if cfg.log_extra and rec_extra["tip_v"]:
        npz_path = out_path.replace(".json", "_diag.npz")
        np.savez(
            npz_path,
            tip_v=np.asarray(rec_extra["tip_v"]),
            dir_v=np.asarray(rec_extra["dir_v"]),
            expected=np.asarray(rec_extra["expected"], dtype=object),
            actual=np.asarray(rec_extra["actual"], dtype=object),
            state=np.asarray(rec_extra["state"], dtype=object),
            act_d=np.asarray(rec_extra["act_d"]),
            act_align=np.asarray(rec_extra["act_align"]),
            contacts_point=np.asarray(rec_extra["contacts_point"]),
            contacts_line=np.asarray(rec_extra["contacts_line"]),
            ins_w=np.asarray([r["ins_w"] for r in records]),
            ins_c=np.asarray([r["ins_c"] for r in records]),
            arc=np.asarray([r["arc"] for r in records]),
            dist=np.asarray([r["dist"] for r in records]),
        )
        print(f"[{branch}] diag npz -> {npz_path}", flush=True)
    print(
        f"[{branch}] DONE success={result['success']} steps={result['steps']} "
        f"arc={result['final_arc']:.3f} dist={result['final_dist']:.2f} "
        f"wall={result['wall_s']/60:.1f}min -> {out_path}",
        flush=True,
    )
    return {k: v for k, v in result.items() if k != "records"}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--branch", required=True)
    parser.add_argument("--max-steps", type=int, default=120)
    parser.add_argument("--max-wall-min", type=float, default=25.0)
    parser.add_argument("--out", default=None)
    parser.add_argument("--path-file", default=None,
                        help="覆盖参考路径文件（默认读 data/ica_paths/brain_stitched）")
    parser.add_argument("--lookahead-mm", type=float, default=10.0)
    parser.add_argument("--wire-tip-radius", type=float, default=2.0)
    parser.add_argument("--wire-tip-angle-deg", type=float, default=72.0)
    parser.add_argument("--catheter-shape", choices=["straight", "jshaped"], default="jshaped")
    parser.add_argument("--catheter-tip-length", type=float, default=15.0)
    parser.add_argument("--catheter-tip-radius", type=float, default=2.0)
    parser.add_argument("--catheter-tip-angle-deg", type=float, default=72.0)
    parser.add_argument("--wire-e-tip", type=float, default=423600.0)
    parser.add_argument("--wire-e-straight", type=float, default=83700.0)
    parser.add_argument("--cath-e-tip", type=float, default=79400.0)
    parser.add_argument("--cath-e-straight", type=float, default=79400.0)
    parser.add_argument("--friction", type=float, default=0.1)
    parser.add_argument("--max-slack-mm", type=float, default=0.0,
                        help="极端过送安全阀：ins-arc 超过它直接回撤（0=关闭，默认）")
    parser.add_argument("--guide-speed-mm-s", type=float, default=0.0,
                        help="tip 速度级引导上限（mm/s），0=关闭；需非 MP 模式")
    parser.add_argument("--guide-gain", type=float, default=2.0,
                        help="引导增益（1/s）：横向误差 × 增益，再按上限裁剪")
    parser.add_argument("--guide-lookahead-mm", type=float, default=3.0,
                        help="引导目标点沿路径的前视距离；分叉处太短会指向折角")
    parser.add_argument("--log-extra", action="store_true",
                        help="A 组诊断：稳健分支识别、接触计数、LCP 参数、NPZ 轨迹（只读）")
    parser.add_argument("--no-steer", action="store_true")
    parser.add_argument("--sparse-steer", action="store_true")
    args = parser.parse_args()

    cfg = ScriptedConfig()
    cfg.lookahead_mm = args.lookahead_mm
    cfg.wire_tip_radius = args.wire_tip_radius
    cfg.wire_tip_angle_deg = args.wire_tip_angle_deg
    cfg.catheter_shape = args.catheter_shape
    cfg.catheter_tip_length = args.catheter_tip_length
    cfg.catheter_tip_radius = args.catheter_tip_radius
    cfg.catheter_tip_angle_deg = args.catheter_tip_angle_deg
    cfg.wire_e_tip = args.wire_e_tip
    cfg.wire_e_straight = args.wire_e_straight
    cfg.cath_e_tip = args.cath_e_tip
    cfg.cath_e_straight = args.cath_e_straight
    cfg.friction = args.friction
    cfg.max_slack_mm = args.max_slack_mm
    cfg.guide_speed = args.guide_speed_mm_s
    cfg.guide_gain = args.guide_gain
    cfg.guide_lookahead_mm = args.guide_lookahead_mm
    cfg.log_extra = args.log_extra
    cfg.no_steer = args.no_steer
    cfg.sparse_steer = args.sparse_steer
    out = args.out or f"/tmp/diag_{args.branch}.json"
    run_one(args.branch, args.max_steps, out, cfg, max_wall_s=args.max_wall_min * 60.0,
            path_file=args.path_file)


if __name__ == "__main__":
    main()
