#!/usr/bin/env python
"""数值验证「器械飞出血管」：回放 checkpoint 的某个 seed，逐步记录
双器械 tip 到最近中心线点的距离，与该处血管半径对比。

若 dist(tip, centerline) >> radius + margin，则器械确实在血管外（实锤飞出）。
输出每个器械首次越界(>radius+2mm)的步数、位置，以及全程最大越界距离。

用法:
    source activate.sh
    DISPLAY=:99 python verify_flyout.py [--seed 39] [--checkpoint <everl>]
"""
import os
import json
import argparse
import numpy as np
import torch

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
BRANCHES_JSON = os.path.join(
    PROJECT_ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json"
)
DEFAULT_CKPT = os.path.join(
    PROJECT_ROOT,
    "results/mt_cerebral/2026-10-20_191643_mt_cerebral_v2/checkpoints/checkpoint500704.everl",
)

from eve.util.coordtransform import tracking3d_to_vessel_cs
from eve_rl.util import get_env_from_checkpoint, flatten_obs
from eve_rl.algo import AlgoPlayOnly


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=39)
    ap.add_argument("--checkpoint", default=DEFAULT_CKPT)
    ap.add_argument("--margin-mm", type=float, default=2.0)
    args = ap.parse_args()

    with open(BRANCHES_JSON, encoding="utf-8") as f:
        data = json.load(f)["branches"]
    cl_pts = np.vstack([np.array(b["coordinates"], dtype=np.float32) for b in data])
    cl_rad = np.concatenate([np.array(b["radii"], dtype=np.float32) for b in data])
    print(f"中心线点 {len(cl_pts)} 个；margin={args.margin_mm}mm")

    env = get_env_from_checkpoint(args.checkpoint, "eval")
    env.intervention.make_non_mp()
    algo = AlgoPlayOnly.from_checkpoint(args.checkpoint)
    algo.reset()
    obs, _ = env.reset(seed=args.seed)
    flat_obs, _ = flatten_obs(obs)
    intervention = env.intervention
    fluo = intervention.fluoroscopy

    records = []
    step = 0
    while step < 200:
        action = algo.get_eval_action(flat_obs)
        env_action = action.reshape(env.action_space.shape)
        env_action = (env_action + 1) / 2 * (
            env.action_space.high - env.action_space.low
        ) + env.action_space.low
        obs, _, term, trunc, info = env.step(env_action)
        flat_obs, _ = flatten_obs(obs)
        step += 1

        tips_vessel = []
        for tr in fluo.device_trackings3d[:2]:
            tip_track = np.asarray(tr[0], dtype=np.float32)
            tip_v = tracking3d_to_vessel_cs(
                tip_track, fluo.image_rot_zx, fluo.image_center
            )
            tips_vessel.append(tip_v)
        row = [step]
        for tip_v in tips_vessel:
            d2 = ((cl_pts - tip_v) ** 2).sum(axis=1)
            i = int(np.argmin(d2))
            row += [float(np.sqrt(d2[i])), float(cl_rad[i])]
        records.append(row)
        if term or trunc:
            break

    algo.close()
    env.close()

    print(f"\nseed={args.seed} 共 {step} 步")
    print(f"{'step':>4} | {'wire_dist':>9} {'wire_rad':>8} | {'cath_dist':>9} {'cath_rad':>8}")
    first_out = {1: None, 2: None}
    max_out = {1: 0.0, 2: 0.0}
    for r in records:
        s, wd, wr, cd, cr = r
        for dev, (d, rad) in {1: (wd, wr), 2: (cd, cr)}.items():
            excess = d - rad
            max_out[dev] = max(max_out[dev], excess)
            if first_out[dev] is None and excess > args.margin_mm:
                first_out[dev] = s
        if s % 10 == 0 or s == 1:
            print(f"{s:>4} | {wd:>8.2f}mm {wr:>7.2f}mm | {cd:>8.2f}mm {cr:>7.2f}mm")

    print("\n========== 结论 ==========")
    for dev, name in [(1, "导丝"), (2, "导管")]:
        if first_out[dev]:
            print(f"{name}: 第 {first_out[dev]} 步首次越界(>radius+{args.margin_mm}mm)，"
                  f"最大越界 {max_out[dev]:.1f}mm")
        else:
            print(f"{name}: 全程未越界(始终 radius+{args.margin_mm}mm 以内)，"
                  f"最大余量 {max_out[dev]:.1f}mm")


if __name__ == "__main__":
    main()
