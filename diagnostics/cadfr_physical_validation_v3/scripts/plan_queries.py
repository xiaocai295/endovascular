"""V3 正式规划：同一冻结查询 (S,G) 上生成四臂参考路径。

  coarse    : 正式 coarse 规划输出（env.reset 生成的 path_coarse，与 infer_path 导出一致）
  fixed     : 同 coarse → 固定 action=0 profile → full-path LTTO（与 CA-DFR 同一 finalizer）
  rule      : 同 coarse → RuleBasedPolicy 逐窗口决策 profile → full-path LTTO
  cadfr     : 同 coarse → dry profile scan（PPO 策略）→ profile map → full-path LTTO

只调用 vascular_navigation 现有正式实现（infer_path / profile_map_optimizer /
rule_policy），不改动任何规划器源码、不做正式算法之外的平滑。四臂共用同一 env、
同一窗口划分、同一 LTTO 迭代配置，唯一差异是 profile 来源。

输出（paths/<qid>/）：
  coarse.npy / fixed.npy / rule.npy / cadfr.npy            （float32, 单位 m）
  <arm>_report.json                                         （finalizer 报告 + 计时）
  <arm>_profile_map.npz                                     （profile 数组）
  query_plan_meta.json                                      （S/G、窗口、coarse hash 等）
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

VN = Path("/data1/wangtao/lerobot_training/vascular_navigation")
CORE = VN / "src/vascular_navigation/core"
RULE_DIR = VN / "experiments/diagnostics/policy_ablation/rule_based"
for p in (str(CORE), str(VN), str(VN / "experiments"), str(RULE_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
PATHS = OUT / "paths"
RUN_DIR = VN / "runs/formal/LOAO_test_brain_validation_carotid_seed11_formal_attempt03"
NOOBS_CONFIG = Path("/data1/wangtao/lerobot_training/endovascular/data/ica_paths/brain/.batch_config_noobs.json")

ALLOWED_KW = {
    "presets", "window_len_mm", "lookahead_pts", "regen_coarse", "regen_obs",
    "seed", "verbose", "scene_sampling", "scene_probs", "max_resample",
    "new_path_prob", "min_episodes_per_path", "max_episodes_per_path",
    "episode_mode", "overlap_ratio", "min_window_pts", "save_final_path",
    "final_path_name", "runtime_root", "initial_start_xyz_m",
    "initial_goal_xyz_m", "jump_penalty_beta", "jump_penalty_scale_mm",
    "junction_snap_tol_mm", "local_segment_len",
}


def sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def len_mm(P):
    return float(np.sum(np.linalg.norm(np.diff(np.asarray(P, float), axis=0), axis=1)) * 1000.0)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--queries", default="", help="逗号分隔 query_id，默认全部")
    ap.add_argument("--arms", default="coarse,fixed,rule,cadfr")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    import infer_path as IP
    import policy_environment as env_mod
    from policy_environment import VesselLttoTunerEnv
    from profile_map_optimizer import build_fixed_action_trace, run_profile_conditioned_ltto
    from rule_policy import RuleBasedPolicy
    from stable_baselines3 import PPO

    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    keep = set(args.queries.split(",")) if args.queries else None
    queries = [q for q in man["queries"] if (keep is None or q["query_id"] in keep)]
    arms = [a.strip() for a in args.arms.split(",") if a.strip()]
    risk_idx = int(getattr(env_mod, "RISK_SCORE_IDX", -1))
    scene_idx = int(getattr(env_mod, "SCENE_TYPE_IDX", -1))

    cfg, env_kwargs_base = IP._load_infer_config(str(NOOBS_CONFIG))
    model = PPO.load(str(RUN_DIR / "best_model.zip"), device="cpu")

    temp_env = {
        "RL_TUNER_PAIRS_MODE": "fixed",
        "RL_TUNER_FIXED_PAIR_IDX": None,
        "RL_TUNER_STRICT_FIXED_PATH": "0",
        "RL_TUNER_SEG_GATE_ENABLE": "0",
        "RL_TUNER_SCENE_BRANCH_TRANSITION_AS_JUNCTION": "1",
        "RL_TUNER_ACTION_JUNCTION_SCORE_MIN": "0.55",
        "RL_TUNER_ACTION_SEMANTIC_PEN_W": "0.10",
        "RL_TUNER_ACTION_JUNCTION_MISMATCH_PEN_W": "0.18",
        "RL_TUNER_ACTION_JUNCTION_HARD_GATE": "1",
        "RL_TUNER_ACTION_JUNCTION_HARD_GATE_MARGIN": "0.08",
        "COARSE_USE_OBS": "0",
    }
    runtime_env = cfg.get("runtime_env", {}) if isinstance(cfg, dict) else {}
    for key in IP._RUNTIME_ENV_KEYS:
        val = str(runtime_env.get(key, "")).strip()
        if val != "":
            temp_env[key] = val

    results = []
    for q in queries:
        qid = q["query_id"]
        qdir = PATHS / qid
        qdir.mkdir(parents=True, exist_ok=True)
        S = np.asarray(q["start_mm"], float) * 1e-3
        G = np.asarray(q["goal_mm"], float) * 1e-3
        runtime_root = qdir / "runtime"
        runtime_root.mkdir(parents=True, exist_ok=True)
        env_kwargs = IP._prepare_env_kwargs(
            cfg=cfg, env_kwargs_base=env_kwargs_base,
            final_path_name=str(qdir / "_env_final.npy"), env_verbose=0,
        )
        env_kwargs["runtime_root"] = str(runtime_root)
        env_kwargs["initial_start_xyz_m"] = S
        env_kwargs["initial_goal_xyz_m"] = G
        env_kwargs = {k: v for k, v in env_kwargs.items() if k in ALLOWED_KW}

        t_build0 = time.time()
        rec = {"query_id": qid, "arms": {}, "start_mm": q["start_mm"], "goal_mm": q["goal_mm"]}
        with IP._temp_envvars(temp_env):
            env = VesselLttoTunerEnv(case_root=str(VN / "data/processed/brain"), seed=args.seed, **env_kwargs)
            t_reset0 = time.time()
            env.reset(seed=args.seed, options={"start_xyz_m": S, "goal_xyz_m": G})
            rec["build_s"] = round(time.time() - t_build0, 2)
            rec["reset_s"] = round(time.time() - t_reset0, 2)
            coarse = np.asarray(env._path_coarse, float)
            work = np.asarray(env._path_work, float)
            rec["coarse_equals_work"] = bool(np.array_equal(coarse, work))
            rec["n_points"] = int(len(coarse))
            rec["n_windows"] = int(len(env._windows))
            rec["coarse_length_mm"] = round(len_mm(coarse), 3)
            np.save(qdir / "coarse.npy", coarse.astype(np.float32))
            np.save(qdir / "windows.npy", np.asarray(
                [[w["i0"], w["i1"], w["win_len_mm"], w["s0_m"], w["s1_m"]] for w in env._windows], float))
            rec["coarse_sha256"] = sha(qdir / "coarse.npy")[:16]
            n_actions = int(env.action_space.n)
            print(f"[{qid}] coarse L={rec['coarse_length_mm']:.2f}mm n={len(coarse)} "
                  f"win={len(env._windows)} build={rec['build_s']}s reset={rec['reset_s']}s", flush=True)

            # ---- profile 来源 ----
            traces = {}
            if "cadfr" in arms:
                t0 = time.time()
                traces["cadfr"] = IP._dry_profile_scan(
                    env=env, model=model, risk_score_idx=risk_idx,
                    scene_type_idx=scene_idx, no_smoothing=False,
                )
                rec["arms"].setdefault("cadfr", {})["scan_s"] = round(time.time() - t0, 3)
                json.dump({"action_trace": traces["cadfr"]},
                          open(qdir / "cadfr_actions.json", "w"), indent=1, ensure_ascii=False)
            if "rule" in arms:
                t0 = time.time()
                policy = RuleBasedPolicy()
                policy.reset()
                path_ref = np.asarray(env._path_work, float)
                trace = []
                for step, win in enumerate(env._windows):
                    obs = env._build_observation_for_window(path_ref, win)
                    dec = policy.decide(obs)
                    trace.append({
                        "step": int(step), "action": int(dec["action"]),
                        "policy_argmax": int(dec["action"]),
                        "risk_score": float(dec["risk_score"]),
                        "win_i0": int(win["i0"]), "win_i1": int(win["i1"]),
                        "scene_type": float(dec["scene_type"]),
                        "rule_reason": str(dec["reason"]),
                        "profile_source": "rule_based",
                    })
                traces["rule"] = trace
                rec["arms"].setdefault("rule", {})["scan_s"] = round(time.time() - t0, 3)
                json.dump({"action_trace": trace}, open(qdir / "rule_actions.json", "w"),
                          indent=1, ensure_ascii=False)
            if "fixed" in arms:
                traces["fixed"] = build_fixed_action_trace(env._windows, action=0, n_actions=n_actions)

            for arm in ("fixed", "rule", "cadfr"):
                if arm not in traces:
                    continue
                t0 = time.time()
                try:
                    final, report, arrays = run_profile_conditioned_ltto(
                        env=env, path_m=coarse, action_trace=traces[arm], n_actions=n_actions,
                    )
                    rec["arms"].setdefault(arm, {}).update(
                        elapsed_s=round(time.time() - t0, 3),
                        status="ok",
                        length_mm=round(len_mm(final), 3),
                        n_points=int(len(final)),
                        endpoint_delta_mm=float(np.linalg.norm(final[-1] - coarse[-1]) * 1000.0),
                        profile_summary=report.get("map_summary"),
                        executable_refinement=report.get("executable_refinement"),
                        ltto_iters=int(report.get("ltto_iters", -1)),
                        ltto_step=float(report.get("ltto_step", -1)),
                    )
                    np.save(qdir / f"{arm}.npy", np.asarray(final, np.float32))
                    np.savez_compressed(qdir / f"{arm}_profile_map.npz", **arrays)
                    json.dump(report, open(qdir / f"{arm}_report.json", "w"), indent=1,
                              ensure_ascii=False, default=float)
                    rec["arms"][arm]["sha256"] = sha(qdir / f"{arm}.npy")[:16]
                    print(f"  [{qid}][{arm}] L={rec['arms'][arm]['length_mm']:.2f}mm "
                          f"{rec['arms'][arm]['elapsed_s']}s "
                          f"profile={rec['arms'][arm]['profile_summary']['action_counts']}", flush=True)
                except Exception as exc:  # noqa: BLE001
                    rec["arms"].setdefault(arm, {}).update(
                        status="fail", error=f"{type(exc).__name__}: {exc}",
                        elapsed_s=round(time.time() - t0, 3),
                    )
                    print(f"  [{qid}][{arm}] FAILED: {exc}", flush=True)
        env.close()
        rec["model_sha256"] = sha(RUN_DIR / "best_model.zip")
        rec["config_path"] = str(NOOBS_CONFIG)
        rec["config_sha256"] = sha(NOOBS_CONFIG)
        json.dump(rec, open(qdir / "query_plan_meta.json", "w"), indent=1, ensure_ascii=False)
        results.append(rec)

    summary = {"generated": time.strftime("%Y-%m-%dT%H:%M:%S"), "seed": args.seed,
               "model": str(RUN_DIR / "best_model.zip"),
               "config": str(NOOBS_CONFIG), "queries": results}
    json.dump(summary, open(OUT / "results/plan_summary.json", "w"), indent=1,
              ensure_ascii=False, default=float)
    print(f"\nplanned {len(results)} queries -> {PATHS}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
