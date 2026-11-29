#!/usr/bin/env python
"""数值回放：逐步记录导丝 tip → 目标点距离、沿参考路径的弧长进度，
回答「器械到底是在逼近还是远离目标」。

用法:
    source activate.sh
    CUDA_VISIBLE_DEVICES=3 python verify_direction.py --seed 9 --checkpoint <everl>
"""
import os
import argparse
import numpy as np

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))

from eve_rl.util import get_env_from_checkpoint, flatten_obs
from eve_rl.algo import AlgoPlayOnly
from eve.intervention.vesseltree import at_tree_end, find_nearest_branch_to_point
from eve.util.coordtransform import tracking3d_to_vessel_cs

# #region debug-point A:init
import json
import time
import urllib.request

_DEBUG_URL = "http://127.0.0.1:7777/event"
_DEBUG_SESSION = "path-stall"
_DEBUG_RUN_ID = "post-fix"
try:
    with open(os.path.join(PROJECT_ROOT, ".dbg", "path-stall.env"), encoding="utf-8") as _f:
        _lines = _f.read().splitlines()
        _DEBUG_URL = next((line.split("=", 1)[1] for line in _lines if line.startswith("DEBUG_SERVER_URL=")), _DEBUG_URL)
        _DEBUG_SESSION = next((line.split("=", 1)[1] for line in _lines if line.startswith("DEBUG_SESSION_ID=")), _DEBUG_SESSION)
except OSError:
    pass


def _debug_log(hypothesis_id, location, msg, data):
    payload = {"sessionId": _DEBUG_SESSION, "runId": _DEBUG_RUN_ID, "hypothesisId": hypothesis_id, "location": location, "msg": "[DEBUG] " + msg, "data": data, "ts": int(time.time() * 1000)}
    try:
        urllib.request.urlopen(urllib.request.Request(_DEBUG_URL, data=json.dumps(payload).encode(), headers={"Content-Type": "application/json"}), timeout=0.5).read()
    except Exception:
        pass
# #endregion


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=9)
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--run-id", default="post-fix")
    args = ap.parse_args()
    global _DEBUG_RUN_ID
    _DEBUG_RUN_ID = args.run_id

    env = get_env_from_checkpoint(args.checkpoint, "eval")
    env.intervention.make_non_mp()
    algo = AlgoPlayOnly.from_checkpoint(args.checkpoint)
    algo.reset()
    obs, _ = env.reset(seed=args.seed)
    flat_obs, _ = flatten_obs(obs)
    intervention = env.intervention
    target = intervention.target
    print(f"target 类型: {type(target).__name__}, 分支: {getattr(target, 'active_branch', '?')}")

    # #region debug-point B:init-constraint-diagnostics
    lcp = intervention.simulation.root.getObject("LCP")
    lcp.computeConstraintForces = 1
    # #endregion

    tip_w = np.asarray(intervention.fluoroscopy.device_trackings3d[0][0], dtype=float)
    tip_c = np.asarray(intervention.fluoroscopy.device_trackings3d[1][0], dtype=float)
    lengths = np.asarray(intervention.device_lengths_inserted, dtype=float)
    projection = getattr(target, "_pathfollow_projection", None)
    i_w = int(projection["indices"][0]) if projection is not None else int(target.closest_index(tip_w))

    # #region debug-point A:episode-start
    _debug_log("A", "verify_direction.py:episode", "episode start", {"seed": args.seed, "branch": target.active_branch, "target": target.coordinates3d.tolist(), "path_length_mm": float(target.path_s[-1]), "wire_tip": tip_w.tolist(), "cath_tip": tip_c.tolist()})
    # #endregion

    print(f"{'step':>4} | {'tip→目标':>8} | {'路径弧长进度':>10} | {'term':>4}")
    step = 0
    while step < 200:
        action = algo.get_eval_action(flat_obs)
        env_action = action.reshape(env.action_space.shape)
        env_action = (env_action + 1) / 2 * (
            env.action_space.high - env.action_space.low
        ) + env.action_space.low
        prev_tip_w, prev_tip_c, prev_lengths, prev_i = tip_w, tip_c, lengths, i_w
        obs, reward_total, term, trunc, info = env.step(env_action)
        flat_obs, _ = flatten_obs(obs)
        step += 1

        tracks = intervention.fluoroscopy.device_trackings3d
        tip_w = np.asarray(tracks[0][0], dtype=float)
        tip_c = np.asarray(tracks[1][0], dtype=float)
        lengths = np.asarray(intervention.device_lengths_inserted, dtype=float)
        d_target = float(np.linalg.norm(tip_w - target.coordinates3d))
        projection = getattr(target, "_pathfollow_projection", None)
        if projection is not None:
            i_w, i_c = (int(index) for index in projection["indices"])
        else:
            i_w, i_c = int(target.closest_index(tip_w)), int(target.closest_index(tip_c))
        arc = float(target.path_s[i_w] / target.path_s[-1])
        dev_w = float(np.linalg.norm(tip_w - target.path3d[i_w]))
        dev_c = float(np.linalg.norm(tip_c - target.path3d[i_c]))
        radius_w = float(target.path_radii[i_w])
        radius_c = float(target.path_radii[i_c])
        s_mm = float(target.path_s[i_w])
        lo = int(np.searchsorted(target.path_s, max(0.0, s_mm - 5.0)))
        hi = int(np.searchsorted(target.path_s, min(float(target.path_s[-1]), s_mm + 5.0)))
        hi = min(len(target.path_s) - 1, max(lo + 1, hi))
        tangent_dot = float(np.clip(np.dot(target.path_tangents[lo], target.path_tangents[hi]), -1.0, 1.0))
        turn_10mm_deg = float(np.degrees(np.arccos(tangent_dot)))
        curv_max = float(np.max(target.path_curvature[lo : hi + 1]))
        radius_min = float(np.min(target.path_radii[lo : hi + 1]))
        dir_w = tip_w - np.asarray(tracks[0][1], dtype=float) if len(tracks[0]) > 1 else target.path_tangents[i_w].copy()
        dir_c = tip_c - np.asarray(tracks[1][1], dtype=float) if len(tracks[1]) > 1 else target.path_tangents[i_c].copy()
        align_w = float(np.dot(dir_w, target.path_tangents[i_w]) / max(np.linalg.norm(dir_w), 1e-9))
        align_c = float(np.dot(dir_c, target.path_tangents[i_c]) / max(np.linalg.norm(dir_c), 1e-9))
        tip_w_vessel = tracking3d_to_vessel_cs(tip_w, intervention.fluoroscopy.image_rot_zx, intervention.fluoroscopy.image_center)
        nearest_branch = find_nearest_branch_to_point(tip_w_vessel, intervention.vessel_tree)
        nearest_branch_distance = float(np.linalg.norm(nearest_branch.coordinates - tip_w_vessel, axis=1).min())
        is_at_tree_end = bool(at_tree_end(tip_w_vessel, intervention.vessel_tree))

        # #region debug-point A:projection-and-position
        _debug_log("A", "verify_direction.py:step", "navigation state", {"seed": args.seed, "branch": target.active_branch, "step": step, "arc": arc, "target_distance_mm": d_target, "closest_index": i_w, "cath_closest_index": i_c, "wire_path_s_mm": float(target.path_s[i_w]), "cath_path_s_mm": float(target.path_s[i_c]), "projection_index_jump": i_w - prev_i, "wire_tip": tip_w.tolist(), "cath_tip": tip_c.tolist(), "wire_deviation_mm": dev_w, "cath_deviation_mm": dev_c, "wire_excess_mm": max(0.0, dev_w - radius_w), "cath_excess_mm": max(0.0, dev_c - radius_c), "wire_alignment": align_w, "cath_alignment": align_c, "terminal": bool(term), "truncated": bool(trunc), "at_tree_end": is_at_tree_end, "nearest_branch": getattr(nearest_branch, "name", "?"), "nearest_branch_distance_mm": nearest_branch_distance})
        # #endregion

        # #region debug-point B:constraint-and-displacement
        constraint_forces = np.asarray(lcp.constraintForces.value, dtype=float).reshape(-1)
        _debug_log("B", "verify_direction.py:step", "constraint and displacement", {"seed": args.seed, "branch": target.active_branch, "step": step, "action_normalized": np.asarray(action).reshape(-1).tolist(), "action_environment": np.asarray(env_action).reshape(-1).tolist(), "last_action": np.asarray(intervention.last_action).reshape(-1).tolist(), "wire_tip_step_mm": float(np.linalg.norm(tip_w - prev_tip_w)), "cath_tip_step_mm": float(np.linalg.norm(tip_c - prev_tip_c)), "inserted_lengths_mm": lengths.tolist(), "inserted_delta_mm": (lengths - prev_lengths).tolist(), "lcp_constraint_count": int(constraint_forces.size), "lcp_force_l2": float(np.linalg.norm(constraint_forces)), "lcp_force_max_abs": float(np.max(np.abs(constraint_forces))) if constraint_forces.size else 0.0, "force_note": "LCP 全约束诊断量，非独立尖端接触力"})
        # #endregion

        # #region debug-point C:reward-components
        reward_parts = {type(reward).__name__: float(reward.reward) for reward in env.reward.rewards}
        _debug_log("C", "verify_direction.py:step", "reward components", {"seed": args.seed, "branch": target.active_branch, "step": step, "arc": arc, "reward_total": float(reward_total), "reward_parts": reward_parts})
        # #endregion

        # #region debug-point D:local-geometry
        _debug_log("D", "verify_direction.py:step", "local path geometry", {"seed": args.seed, "branch": target.active_branch, "step": step, "arc": arc, "closest_index": i_w, "path_s_mm": s_mm, "curvature_at_tip": float(target.path_curvature[i_w]), "curvature_max_10mm": curv_max, "radius_at_tip_mm": radius_w, "radius_min_10mm_mm": radius_min, "turn_10mm_deg": turn_10mm_deg, "geometry_note": "turn_10mm_deg 为参考路径前后 10mm 窗口切向转角，非解剖分支夹角"})
        # #endregion

        if step % 10 == 0 or step == 1 or term:
            print(f"{step:>4} | {d_target:>7.2f}mm | {arc:>10.1%} | {str(term):>4}")
        if term or trunc:
            break

    algo.close()
    env.close()
    print(f"\n结束: {step} 步, terminal={term}, 最终 tip→目标 {d_target:.2f}mm (阈值 5mm)")


if __name__ == "__main__":
    main()
