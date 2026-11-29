"""批量生成 26 条 CA-DFR 分支对应的 Fixed-LTTO 对照路径（同一 coarse、同一 full-path LTTO）。

env 只构建一次；每条分支：
  coarse = data/ica_paths/brain/<branch>_coarse.npy（单位 m）
  fixed  = full-path LTTO，profile 固定为 action=0（default，全部通道乘子=1）
输出：paths/<branch>_fixed_ltto.npy + 汇总 CSV
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
sys.path.insert(0, str(HERE))

from generate_fixed_ltto import build_env  # noqa: E402

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")


def main() -> int:
    out_dir = OUT / "paths"
    out_dir.mkdir(parents=True, exist_ok=True)
    man = json.load(open(ENDO / "data/ica_paths/brain_ca_dfr/manifest.json", encoding="utf-8"))
    branches = [e["branch"] for e in man["paths"] if e.get("status") == "ok"]

    first = branches[0]
    summary_src = json.load(open(ENDO / "data/ica_paths/brain" / f"{first}_summary.json",
                                 encoding="utf-8"))
    t0 = time.time()
    env = build_env(summary_src["case_root"], summary_src["env_kwargs_used"],
                    str(out_dir / "runtime"), seed=0)
    print(f"[{time.strftime('%H:%M:%S')}] env built {time.time()-t0:.1f}s", flush=True)

    from profile_map_optimizer import (  # noqa: E402
        build_fixed_action_trace,
        run_profile_conditioned_ltto,
    )

    n_actions = int(env.action_space.n)
    rows = []
    for b in branches:
        coarse_f = ENDO / "data/ica_paths/brain" / f"{b}_coarse.npy"
        coarse = np.load(coarse_f).astype(np.float64)
        env._risk_point = np.zeros((coarse.shape[0],), dtype=float)
        windows = env._build_episode_windows(coarse)
        trace = build_fixed_action_trace(windows, action=0, n_actions=n_actions)
        t1 = time.time()
        final_path, report, _ = run_profile_conditioned_ltto(
            env=env, path_m=coarse, action_trace=trace, n_actions=n_actions)
        el = time.time() - t1
        out_f = out_dir / f"{b}_fixed_ltto.npy"
        np.save(out_f, np.asarray(final_path, dtype=np.float32))

        def _len_mm(P):
            return float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)) * 1000.0)

        rows.append({
            "branch": b, "n_points": int(final_path.shape[0]),
            "coarse_len_mm": round(_len_mm(coarse), 4),
            "fixed_len_mm": round(_len_mm(final_path), 4),
            "endpoint_fixed": bool(np.allclose(final_path[[0, -1]], coarse[[0, -1]], atol=1e-12)),
            "n_windows": len(windows), "elapsed_s": round(el, 3),
            "file": str(out_f.relative_to(OUT)),
        })
        print(f"{b:18s} L {rows[-1]['coarse_len_mm']:7.2f} -> {rows[-1]['fixed_len_mm']:7.2f} "
              f"ep_fixed={rows[-1]['endpoint_fixed']} {el:.1f}s", flush=True)

    with open(out_dir / "fixed_ltto_batch_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    (out_dir / "fixed_ltto_batch_summary.json").write_text(
        json.dumps({"generated": time.strftime("%Y-%m-%dT%H:%M:%S"), "rows": rows},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
