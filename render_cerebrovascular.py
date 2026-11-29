"""渲染导丝在脑血管里走长程的 3D 视频（手动喂动作）。

策略：
    1. 串行推进：先只推导丝（tip 伸出导管），导管再跟进。
    2. 沿 branch_1 主干（ICA->MCA）推进到末端的 node 3 分叉处。
    3. 在分叉处减速 + 旋转，让导丝 J 形头转进 branch_156（较粗的分支），继续走。
    （分叉夹角 ~130 度，导丝需要明显旋转才能拐进去）

用法:
    source activate.sh
    DISPLAY=:99 python render_cerebrovascular.py
"""
import os
import sys
import argparse
import numpy as np
import cv2

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(
    0, os.path.join(PROJECT_ROOT, "repositories/stEVE_training/training_scripts")
)

from util.env import BenchEnv
from eve_bench import MechanicalThrombectomy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=str, default="cerebrovascular_long.mp4")
    parser.add_argument("--fps", type=int, default=12)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--fork-rot", type=float, default=0.6,
                        help="分叉处旋转速度 rad/s（正负决定转进哪个分支）")
    args = parser.parse_args()

    intervention = MechanicalThrombectomy()
    intervention.devices[0].color = (1.0, 0.45, 0.05)   # 导丝橙
    intervention.devices[1].color = (0.2, 0.5, 1.0)     # 导管蓝

    env = BenchEnv(intervention, mode="eval", visualisation=True, n_max_steps=200)
    env.reset(seed=args.seed)

    frames = []

    def grab():
        frame = env.render()
        if frame is not None:
            frames.append(np.asarray(frame))

    grab()

    def step(a):
        env.step(np.array(a, dtype=float))
        tip = intervention.simulation.dof_positions[0]
        ins = intervention.device_lengths_inserted
        print(f"    tip=({tip[0]:.1f},{tip[1]:.1f},{tip[2]:.1f}) ins={ins}", flush=True)
        grab()

    print("阶段1: 只推导丝（tip 伸出）")
    for _ in range(8):
        step([[35.0, 0.08], [0.0, 0.0]])

    print("阶段2: 沿 branch_1 主干推进到末端即停（避免堆团）")
    for _ in range(10):
        step([[35.0, 0.0], [32.0, 0.0]])

    env.close()

    if not frames:
        raise RuntimeError("No frames captured.")

    h, w = frames[0].shape[:2]
    writer = cv2.VideoWriter(
        args.output, cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (w, h)
    )
    for frame in frames:
        writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
    writer.release()

    print(f"done: {len(frames)} frames -> {args.output}")


if __name__ == "__main__":
    main()