"""V4 四臂构建 + 正式几何评价。

对 3 个冻结查询：
  * coarse / fixed / cadfr 直接取论文正式归档的原始方法输出；
  * rule 由正式 RuleBasedPolicy（与 CA-DFR 同一 env / 同一窗口 / 同一 full-path LTTO）现场生成；
  * 复核 CA-DFR 归档 raw 经 10× Laplacian(α=0.5) 是否与其交付 `_smoothed.npy` 一致；
  * 对四臂统一施加同一导出平滑（P_s），得到物理执行使用的参考路径；
  * 用论文冻结严格评价器对 raw 与 P_s 两种口径分别评价。

输出：paths/<qid>/{coarse,fixed,rule,cadfr}.npy（P_s）+ *_raw.npy；
      results/formal_geometry_v4.csv/.json；results/rule_generation.json
"""
from __future__ import annotations

import csv
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
VN = Path("/data1/wangtao/lerobot_training/vascular_navigation")
CORE = VN / "src/vascular_navigation/core"
RULE_DIR = VN / "experiments/diagnostics/policy_ablation/rule_based"
for p in (str(CORE), str(VN), str(VN / "experiments"), str(RULE_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
PATHS = OUT / "paths"
RES = OUT / "results"
CASE = VN / "data/processed/brain"
BR = ENDO / "data/ica_paths/brain"
CADFR = ENDO / "data/ica_paths/brain_ca_dfr"
FIXED = ENDO / "diagnostics/cadfr_physical_validation_v1/paths"
NOOBS = BR / ".batch_config_noobs.json"
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
RUN_DIR = VN / "runs/formal/LOAO_test_brain_validation_carotid_seed11_formal_attempt03"

_ALLOWED_KW = {
    "presets", "window_len_mm", "lookahead_pts", "regen_coarse", "regen_obs",
    "seed", "verbose", "scene_sampling", "scene_probs", "max_resample",
    "new_path_prob", "min_episodes_per_path", "max_episodes_per_path",
    "episode_mode", "overlap_ratio", "min_window_pts", "save_final_path",
    "final_path_name", "runtime_root", "initial_start_xyz_m",
    "initial_goal_xyz_m", "jump_penalty_beta", "jump_penalty_scale_mm",
    "junction_snap_tol_mm", "local_segment_len",
}


def smooth_10x(P, iters=10, alpha=0.5):
    pts = np.asarray(P, float).copy()
    for _ in range(iters):
        avg = 0.5 * (pts[:-2] + pts[2:])
        pts[1:-1] = (1.0 - alpha) * pts[1:-1] + alpha * avg
    return pts


def main() -> int:
    import infer_path as IP
    import policy_environment as env_mod
    from policy_environment import VesselLttoTunerEnv
    from profile_map_optimizer import run_profile_conditioned_ltto
    from rule_policy import RuleBasedPolicy
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--skip-geom", action="store_true", help="只生成 rule 臂与平滑路径，不做几何评价")
    args = ap.parse_args()
    if not args.skip_geom:
        from executable_refinement import SceneResources, evaluate_frozen, resample_path_by_arclength
        sys.path.insert(0, str(ENDO / "diagnostics/brain_navigation_physical_baseline/candidate_env"))
        from vessel_safety import VesselSafety
        res = SceneResources.load(CASE)
        saf = VesselSafety(MESH)
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    cfg, env_kwargs_base = IP._load_infer_config(str(NOOBS))
    temp_env = {
        "RL_TUNER_PAIRS_MODE": "fixed", "RL_TUNER_FIXED_PAIR_IDX": None,
        "RL_TUNER_STRICT_FIXED_PATH": "0", "RL_TUNER_SEG_GATE_ENABLE": "0",
        "RL_TUNER_SCENE_BRANCH_TRANSITION_AS_JUNCTION": "1",
        "RL_TUNER_ACTION_JUNCTION_SCORE_MIN": "0.55",
        "RL_TUNER_ACTION_SEMANTIC_PEN_W": "0.10",
        "RL_TUNER_ACTION_JUNCTION_MISMATCH_PEN_W": "0.18",
        "RL_TUNER_ACTION_JUNCTION_HARD_GATE": "1",
        "RL_TUNER_ACTION_JUNCTION_HARD_GATE_MARGIN": "0.08",
        "COARSE_USE_OBS": "0",
    }
    for key in IP._RUNTIME_ENV_KEYS:
        val = str(cfg.get("runtime_env", {}).get(key, "")).strip()
        if val:
            temp_env[key] = val

    rule_log = {}
    rows = []
    for q in man["queries"]:
        qid, b = q["query_id"], q["branch"]
        qdir = PATHS / qid
        qdir.mkdir(parents=True, exist_ok=True)
        S = np.asarray(q["start_mm"], float) * 1e-3
        G = np.asarray(q["goal_mm"], float) * 1e-3
        # --- 归档原始路径 ---
        coarse_raw = np.load(BR / f"{b}_coarse.npy").astype(float)
        fixed_raw = np.load(FIXED / f"{b}_fixed_ltto.npy").astype(float)
        cadfr_raw = np.load(CADFR / f"{b}.npy").astype(float)
        cadfr_deliv = np.load(CADFR / f"{b}_smoothed.npy").astype(float)
        # 复核：归档 raw + 10× Laplacian 是否等于交付 smoothed
        chk = float(np.abs(smooth_10x(cadfr_raw) - cadfr_deliv).max() * 1000.0)
        # --- rule 臂现场生成（正式实现） ---
        runtime_root = qdir / "runtime"
        runtime_root.mkdir(parents=True, exist_ok=True)
        kw = IP._prepare_env_kwargs(cfg=cfg, env_kwargs_base=env_kwargs_base,
                                   final_path_name=str(qdir / "_env_final.npy"), env_verbose=0)
        kw["runtime_root"] = str(runtime_root)
        kw["initial_start_xyz_m"] = S
        kw["initial_goal_xyz_m"] = G
        kw = {k: v for k, v in kw.items() if k in _ALLOWED_KW}
        t0 = time.time()
        with IP._temp_envvars(temp_env):
            env = VesselLttoTunerEnv(case_root=str(CASE), seed=0, **kw)
            env.reset(seed=0, options={"start_xyz_m": S, "goal_xyz_m": G})
            env_coarse = np.asarray(env._path_coarse, float)
            from scipy.spatial import cKDTree as _KD
            _d = _KD(env_coarse * 1000.0).query(coarse_raw * 1000.0)[0]
            coarse_delta = float(_d.max())
            policy = RuleBasedPolicy()
            policy.reset()
            trace = []
            for step, win in enumerate(env._windows):
                obs = env._build_observation_for_window(np.asarray(env._path_work, float), win)
                dec = policy.decide(obs)
                trace.append({"step": int(step), "action": int(dec["action"]),
                              "win_i0": int(win["i0"]), "win_i1": int(win["i1"]),
                              "scene_type": float(dec["scene_type"]),
                              "rule_reason": str(dec["reason"])})
            rule_raw, rep, arrays = run_profile_conditioned_ltto(
                env=env, path_m=env_coarse, action_trace=trace,
                n_actions=int(env.action_space.n),
            )
            np.savez_compressed(qdir / "rule_profile_map.npz", **arrays)
        env.close()
        if coarse_delta > 0.2:
            raise RuntimeError(f"{qid}: 现场 coarse 与归档 coarse 不一致 {coarse_delta:.4f} mm")
        np.save(qdir / "rule_raw.npy", np.asarray(rule_raw, np.float32))
        rule_log[qid] = {
            "n_windows": len(trace), "elapsed_s": round(time.time() - t0, 2),
            "coarse_delta_vs_archive_mm": coarse_delta,
            "action_counts": {str(k): sum(1 for t in trace if t["action"] == k)
                              for k in sorted({t["action"] for t in trace})},
            "profile_summary": rep.get("map_summary"),
            "ltto_iters": rep.get("ltto_iters"), "ltto_step": rep.get("ltto_step"),
        }
        print(f"[{qid}] rule windows={len(trace)} actions={rule_log[qid]['action_counts']} "
              f"coarse_delta={coarse_delta:.6f}mm cadfr_raw+10xS vs delivered = {chk:.6f}mm", flush=True)

        arms = {"coarse": coarse_raw, "fixed": fixed_raw,
                "rule": np.asarray(rule_raw, float), "cadfr": cadfr_raw}
        for arm, P in arms.items():
            np.save(qdir / f"{arm}_raw.npy", P.astype(np.float32))
            np.save(qdir / f"{arm}.npy", smooth_10x(P).astype(np.float32))
        # --- 几何评价：raw 与 P_s ---
        if args.skip_geom:
            continue
        route = np.load(OUT / q["route_file"]).astype(float)
        for arm, P in arms.items():
            for proto, PP in (("raw", P), ("P_s", smooth_10x(P))):
                fr = evaluate_frozen(PP, res)
                Q = resample_path_by_arclength(PP, 0.1) * 1000.0
                sd = saf.query.signed_clearance(Q)
                # 相对共同路线最大横向偏差
                from scipy.spatial import cKDTree
                d = cKDTree(route).query(Q)[0]
                rows.append({
                    "query_id": qid, "branch": b, "arm": arm, "protocol": proto,
                    "length_mm": round(float(fr["path_length_mm"]), 3),
                    "kappa_max": round(float(fr["curvature_max_1_per_mm"]), 4),
                    "kappa_p99": round(float(fr["curvature_p99_1_per_mm"]), 4),
                    "kappa_p95": round(float(fr["curvature_p95_1_per_mm"]), 4),
                    "wall_min_esdf_mm": round(float(fr["wall_min_mm"]), 4),
                    "collision_min_mm": round(float(sd.min()), 4),
                    "endpoint_error_mm": round(float(fr["endpoint_error_mm"]), 4),
                    "max_dev_from_route_mm": round(float(d.max()), 4),
                    "formal_pass": bool(fr["success_strict_max"]),
                    "failure_flags": fr["failure_flags"],
                    "path_sha256": hashlib.sha256((qdir / f"{arm}{'_raw' if proto=='raw' else ''}.npy").read_bytes()).hexdigest()[:16],
                })
    if args.skip_geom:
        json.dump(rule_log, open(RES / "rule_generation.json", "w"), indent=1, ensure_ascii=False)
        print("\n[skip-geom] rule 臂与 P_s 路径已写出")
        return 0
    with open(RES / "formal_geometry_v4.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    json.dump(rows, open(RES / "formal_geometry_v4.json", "w"), indent=1, ensure_ascii=False)
    json.dump(rule_log, open(RES / "rule_generation.json", "w"), indent=1, ensure_ascii=False)

    print(f"\n{'query':9s} {'arm':6s} {'proto':5s} {'L':>7} {'kmax':>7} {'k99':>6} {'wall':>6} {'pass':>5}")
    for r in rows:
        print(f"{r['query_id']:9s} {r['arm']:6s} {r['protocol']:5s} {r['length_mm']:7.2f} "
              f"{r['kappa_max']:7.3f} {r['kappa_p99']:6.3f} {r['wall_min_esdf_mm']:6.3f} {str(r['formal_pass']):>5}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
