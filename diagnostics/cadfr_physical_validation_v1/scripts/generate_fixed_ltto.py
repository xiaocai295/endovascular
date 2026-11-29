"""生成 Fixed-LTTO（规则式固定 profile）对照路径。

只读调用 vascular_navigation 现有实现，不修改规划器源码：
  - 输入：与 CA-DFR 同一份 coarse 路径（brain/<branch>_coarse.npy）
  - profile：固定 action=0（default preset，所有通道乘子=1.0）
  - 最终化：与 CA-DFR 默认推理同一条 full-path LTTO（run_profile_conditioned_ltto，
    window_ij=None，freeze_outside_window=False，ITERS=300，STEP=0.05）
  - 端点固定：由 LTTO 内部保证（run_profile_conditioned_ltto 会校验起点/终点未变）

输出：paths/<branch>_fixed_ltto.npy（单位 m，与 CA-DFR 输出一致）+ 同名 summary.json
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

VN = Path("/data1/wangtao/lerobot_training/vascular_navigation")
CORE = VN / "src/vascular_navigation/core"
for p in (str(CORE), str(VN)):
    if p not in sys.path:
        sys.path.insert(0, p)

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent


def build_env(case_root: str, env_kwargs: dict, runtime_root: str, seed: int):
    from policy_environment import VesselLttoTunerEnv  # noqa: E402

    kw = dict(env_kwargs)
    allowed = {
        "presets", "window_len_mm", "lookahead_pts", "regen_coarse", "regen_obs",
        "seed", "verbose", "scene_sampling", "scene_probs", "max_resample",
        "new_path_prob", "min_episodes_per_path", "max_episodes_per_path",
        "episode_mode", "overlap_ratio", "min_window_pts", "save_final_path",
        "final_path_name", "runtime_root", "initial_start_xyz_m",
        "initial_goal_xyz_m", "jump_penalty_beta", "jump_penalty_scale_mm",
        "junction_snap_tol_mm", "local_segment_len",
    }
    kw = {k: v for k, v in kw.items() if k in allowed}
    kw["regen_coarse"] = False
    kw["regen_obs"] = False
    kw["seed"] = int(seed)
    kw["case_root"] = case_root
    # 所有运行期写入（path_start_goal / runtime 缓存）只落在本实验目录，不写冻结场景目录
    kw["runtime_root"] = runtime_root
    kw["save_final_path"] = False
    return VesselLttoTunerEnv(**kw)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--branch", default="brain_branch_48")
    ap.add_argument(
        "--summary-json",
        default="",
        help="CA-DFR 推理 summary（提供 env_kwargs_used / case_root）；默认按 branch 解析",
    )
    ap.add_argument("--out-dir", default=str(OUT / "paths"))
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    runtime_root = out_dir / "runtime"
    runtime_root.mkdir(parents=True, exist_ok=True)
    summary_f = (
        Path(args.summary_json) if args.summary_json
        else ENDO / "data/ica_paths/brain" / f"{args.branch}_summary.json"
    )
    summary_src = json.load(open(summary_f, encoding="utf-8"))
    env_kwargs = summary_src["env_kwargs_used"]
    case_root = summary_src["case_root"]

    coarse_f = ENDO / "data/ica_paths/brain" / f"{args.branch}_coarse.npy"
    coarse_m = np.load(coarse_f).astype(np.float64)  # 单位 m
    print(f"[{time.strftime('%H:%M:%S')}] coarse {coarse_m.shape} {coarse_f}", flush=True)

    t0 = time.time()
    env = build_env(case_root, env_kwargs, str(runtime_root), seed=0)
    print(f"[{time.strftime('%H:%M:%S')}] env built {time.time() - t0:.1f}s", flush=True)

    from profile_map_optimizer import (  # noqa: E402
        build_fixed_action_trace,
        run_profile_conditioned_ltto,
    )

    n_actions = int(env.action_space.n)
    # 固定 profile 下所有窗口 action 相同，profile map 与窗口划分无关；
    # 置零 risk 以获得确定性的均匀窗口（避免沿用其它路径缓存的 risk 向量长度）。
    env._risk_point = np.zeros((coarse_m.shape[0],), dtype=float)
    windows = env._build_episode_windows(coarse_m)
    trace = build_fixed_action_trace(windows, action=0, n_actions=n_actions)
    print(f"windows={len(windows)} n_actions={n_actions}", flush=True)

    t1 = time.time()
    final_path, report, arrays = run_profile_conditioned_ltto(
        env=env, path_m=coarse_m, action_trace=trace, n_actions=n_actions,
    )
    elapsed = time.time() - t1
    print(f"[{time.strftime('%H:%M:%S')}] LTTO done {elapsed:.1f}s shape={final_path.shape}", flush=True)

    out_npy = out_dir / f"{args.branch}_fixed_ltto.npy"
    np.save(out_npy, np.asarray(final_path, dtype=np.float32))

    def _len_mm(P):
        return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)) * 1000.0)

    summary = {
        "branch": args.branch,
        "source_coarse": str(coarse_f),
        "coarse_sha256_note": "loaded read-only",
        "output": str(out_npy),
        "units": "m",
        "path_kind": "ltto_fixed_default_profile_full_path",
        "ca_dfr_optimized": False,
        "fixed_action": 0,
        "n_windows": int(len(windows)),
        "n_points": int(final_path.shape[0]),
        "length_mm": _len_mm(final_path),
        "coarse_length_mm": _len_mm(coarse_m),
        "ltto_iters": int(report.get("ltto_iters", -1)),
        "ltto_step": float(report.get("ltto_step", -1.0)),
        "endpoint_fixed": bool(np.allclose(final_path[[0, -1]], coarse_m[[0, -1]], atol=1e-12)),
        "profile_summary": report.get("map_summary"),
        "elapsed_s": elapsed,
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
    }
    (out_dir / f"{args.branch}_fixed_ltto_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
