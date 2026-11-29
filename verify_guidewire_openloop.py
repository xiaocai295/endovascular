#!/usr/bin/env python
"""开环单导丝推进验证：不加载 RL checkpoint 策略，用固定/脚本化动作推导丝，
沿参考路径观察 arc 进度，排除「软策略推硬导丝」的策略不适配干扰。

动作 = [导丝 trans(mm/s), 导丝 rot(rad/s), 导管 trans, 导管 rot]，导管保持不动。

用法:
    source activate.sh
    CUDA_VISIBLE_DEVICES=3 python -u verify_guidewire_openloop.py \
        --seed 6 --checkpoint <everl> --trans 40 --rot 1.0
"""
import argparse
import numpy as np

from eve_rl.util import get_env_from_checkpoint


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=6)
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--trans", type=float, default=40.0, help="导丝前进速度 mm/s")
    ap.add_argument("--rot", type=float, default=1.0, help="导丝旋转速度 rad/s")
    ap.add_argument("--steps", type=int, default=200)
    args = ap.parse_args()

    env = get_env_from_checkpoint(args.checkpoint, "eval")
    env.intervention.make_non_mp()
    obs, _ = env.reset(seed=args.seed)
    intervention = env.intervention
    target = intervention.target
    print(f"target 类型: {type(target).__name__}, 分支: {getattr(target, 'active_branch', '?')}")
    print(f"action_space low={env.action_space.low}, high={env.action_space.high}")

    tip_w = np.asarray(intervention.fluoroscopy.device_trackings3d[0][0], dtype=float)
    d_target = float(np.linalg.norm(tip_w - target.coordinates3d))

    print(f"{'step':>4} | {'tip→目标':>8} | {'路径弧长进度':>10} | {'term':>4}")
    step = 0
    term = False
    trunc = False
    while step < args.steps:
        env_action = np.array([args.trans, args.rot, 0.0, 0.0], dtype=float)
        obs, reward, term, trunc, info = env.step(env_action)
        step += 1

        tip_w = np.asarray(intervention.fluoroscopy.device_trackings3d[0][0], dtype=float)
        d_target = float(np.linalg.norm(tip_w - target.coordinates3d))
        i_w = int(target.closest_index(tip_w))
        arc = float(target.path_s[i_w] / target.path_s[-1])

        if step % 10 == 0 or step == 1 or term:
            print(f"{step:>4} | {d_target:>7.2f}mm | {arc:>10.1%} | {str(term):>4}")
        if term or trunc:
            break

    env.close()
    print(f"\n结束: {step} 步, terminal={term}, 最终 tip→目标 {d_target:.2f}mm")


if __name__ == "__main__":
    main()