"""生成 Rule-based 对照路径：与 CA-DFR 完全相同的 coarse 与窗口划分，
仅把 profile 选择器从模型换成 rule_policy.RuleBasedPolicy。

依据：
  - 窗口来自该分支 CA-DFR 推理实际保存的 action trace（win_i0/win_i1）
  - 观测由同一 env 的 _build_observation_for_window 生成（与 dry scan 同信息边界）
  - 最终化仍是同一条 full-path LTTO（run_profile_conditioned_ltto，300/0.05）
"""
from __future__ import annotations

import argparse
import json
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
sys.path.insert(0, str(ENDO / "diagnostics/cadfr_physical_validation_v1/scripts"))

from generate_fixed_ltto import build_env  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--branches", nargs="+", default=["brain_branch_75"])
    ap.add_argument("--out-dir", default=str(OUT / "paths"))
    args = ap.parse_args()

    from experiments.diagnostics.policy_ablation.rule_based.rule_policy import (  # noqa: E402
        RuleBasedPolicy,
    )
    from profile_map_optimizer import run_profile_conditioned_ltto  # noqa: E402

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    env = None
    for b in args.branches:
        summ_f = ENDO / "data/ica_paths/brain" / f"{b}_summary.json"
        summ = json.load(open(summ_f, encoding="utf-8"))
        if env is None:
            t0 = time.time()
            env = build_env(summ["case_root"], summ["env_kwargs_used"],
                            str(out_dir / "runtime"), seed=0)
            print(f"[BUILD] {time.time()-t0:.1f}s", flush=True)
        coarse = np.load(ENDO / "data/ica_paths/brain" / f"{b}_coarse.npy").astype(np.float64)
        trace_src = json.load(open(ENDO / "data/ica_paths/brain" / f"{b}_actions.json",
                                   encoding="utf-8"))["action_trace"]
        seg = np.linalg.norm(np.diff(coarse, axis=0), axis=1)
        s_m = np.concatenate([[0.0], np.cumsum(seg)])
        windows = []
        for r in trace_src:
            i0, i1 = int(r["win_i0"]), int(r["win_i1"])
            windows.append({
                "i0": i0, "i1": i1,
                "win_len_mm": float((s_m[i1] - s_m[i0]) * 1e3),
                "s0_m": float(s_m[i0]), "s1_m": float(s_m[i1]),
            })
        # 原 CA-DFR trace 的最后窗口可能差 1–2 个点未覆盖（当时 _path_work 采样略有差异）；
        # 仅把最后一个窗口延伸到路径末端，保证 profile map 全覆盖。
        n_pts = coarse.shape[0]
        if windows and windows[-1]["i1"] < n_pts - 1:
            i0 = windows[-1]["i0"]
            windows[-1]["i1"] = n_pts - 1
            windows[-1]["win_len_mm"] = float((s_m[n_pts - 1] - s_m[i0]) * 1e3)
            windows[-1]["s1_m"] = float(s_m[n_pts - 1])

        env._path_coarse = coarse
        env._traces_coarse = env._ensure_required_traces(None, coarse)
        n_actions = int(env.action_space.n)
        rule = RuleBasedPolicy(n_actions=n_actions)
        trace = []
        for k, win in enumerate(windows):
            obs = env._build_observation_for_window(coarse, win)
            dec = rule.decide(np.asarray(obs, dtype=float).reshape(-1))
            trace.append({
                "step": k, "action": int(dec["action"]),
                "win_i0": int(win["i0"]), "win_i1": int(win["i1"]),
                "policy_prob": None, "profile_source": "rule_policy",
                "rule_scores": dec.get("candidate_scores", {}),
            })
        print(f"{b}: windows={len(windows)} actions="
              f"{ {a: sum(1 for t in trace if t['action']==a) for a in range(n_actions)} }", flush=True)

        t1 = time.time()
        final_path, report, _ = run_profile_conditioned_ltto(
            env=env, path_m=coarse, action_trace=trace, n_actions=n_actions)
        el = time.time() - t1
        f = out_dir / f"{b}_rule_ltto.npy"
        np.save(f, np.asarray(final_path, dtype=np.float32))

        def _len_mm(P):
            return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)) * 1000.0)

        row = {
            "branch": b, "n_points": int(final_path.shape[0]),
            "coarse_len_mm": round(_len_mm(coarse), 4),
            "rule_len_mm": round(_len_mm(final_path), 4),
            "n_windows": len(windows),
            "endpoint_fixed": bool(np.allclose(final_path[[0, -1]], coarse[[0, -1]], atol=1e-12)),
            "action_counts": report.get("map_summary", {}).get("action_counts"),
            "non_default_window_fraction": report.get("map_summary", {}).get("non_default_window_fraction"),
            "elapsed_s": round(el, 3), "file": str(f.relative_to(OUT)),
        }
        rows.append(row)
        (out_dir / f"{b}_rule_ltto_summary.json").write_text(
            json.dumps({"summary": row, "action_trace": trace}, ensure_ascii=False, indent=1),
            encoding="utf-8")
        print(json.dumps(row, ensure_ascii=False), flush=True)

    (out_dir / "rule_ltto_summary.json").write_text(
        json.dumps({"generated": time.strftime("%Y-%m-%dT%H:%M:%S"), "rows": rows},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
