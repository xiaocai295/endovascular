#!/usr/bin/env python
"""L2 奖励栈快速验证：标定后跑几个短 episode，检查各项奖励分布是否合理。

用法:
    source activate.sh
    DISPLAY=:99 python validate_l2_rewards.py [--episodes 2] [--steps 40]

策略：前向偏置脚本策略（导丝 20mm/s + 微旋转，导管 15mm/s 跟随），
仅为驱动器械前进以观察奖励分布，不代表训练后策略。
"""
import os
import sys
import argparse
import numpy as np

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(
    0, os.path.join(PROJECT_ROOT, "repositories/stEVE_training/training_scripts")
)

from util.env import BenchEnv
from eve_bench import MechanicalThrombectomy
from eve_bench import pathfollowing as pf

DEFAULT_PATH = os.path.join(
    PROJECT_ROOT, "data/ica_paths/brain_ca_dfr/brain_branch_1_smoothed.npy"
)


def pct_line(name, vec):
    vec = np.asarray(vec, dtype=np.float64)
    q = np.percentile(vec, [0, 25, 50, 75, 95, 100])
    return (
        f"{name:<10} n={len(vec):<4} min={q[0]:+.5f} p25={q[1]:+.5f} "
        f"p50={q[2]:+.5f} p75={q[3]:+.5f} p95={q[4]:+.5f} max={q[5]:+.5f}"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", type=int, default=2)
    ap.add_argument("--steps", type=int, default=40)
    ap.add_argument("--path", default=DEFAULT_PATH)
    ap.add_argument("--path-unit", default="m", choices=["m", "mm"])
    args = ap.parse_args()

    intervention = MechanicalThrombectomy(
        reference_path_file=args.path, path_unit=args.path_unit
    )
    env = BenchEnv(intervention, mode="eval", n_max_steps=args.steps)

    # 分项奖励探针（与 env 内部同类实例读同一状态，数值一致）
    probes = {
        "prog": pf.PathProgress(intervention),
        "dev": pf.PathDeviation(intervention),
        "sep": pf.DeviceSeparation(intervention),
        "bend": pf.BendEnergyShaping(intervention),
    }

    records = {k: [] for k in ["total", "L_wire", "L_cath"] + list(probes)}

    for ep in range(args.episodes):
        env.reset(seed=100 + ep)
        for p in probes.values():
            p.reset()
        for i in range(args.steps):
            _, r_total, term, trunc, _ = env.step(
                np.array([[20.0, 0.3], [15.0, 0.0]], dtype=np.float64)
            )
            for p in probes.values():
                p.step()
            lw, lc = intervention.device_lengths_inserted
            records["total"].append(r_total)
            records["L_wire"].append(lw)
            records["L_cath"].append(lc)
            for k, p in probes.items():
                records[k].append(p.reward)
            if term or trunc:
                break
        print(f"[ep{ep}] {i+1} steps, L_wire={lw:.0f}mm, total 末步={r_total:+.4f}")

    env.close()

    print("\n========== 分项奖励分布（每步） ==========")
    for k in ["prog", "dev", "sep", "bend", "total"]:
        print(pct_line(k, records[k]))

    bend = np.abs(records["bend"])
    total_abs = np.abs(records["total"])
    share = bend / np.maximum(total_abs, 1e-9)
    print(f"\nbend 占总奖励比例: p50={np.percentile(share,50):.1%} "
          f"p95={np.percentile(share,95):.1%}")
    print("参考锚点: 稳态 bend ≈ -0.0009/step（step 惩罚 -0.005 的 ~17%）")


if __name__ == "__main__":
    main()
