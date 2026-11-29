#!/usr/bin/env python
"""开环双器械协同推进验证（带提前停止 + 连续弧长投影）。

与 verify_guidewire_openloop.py 的区别：
  1. 导丝 + 导管同时推进（回答「双器械能否协同导航」）；
  2. 弧长进度用 closest_index_continuous（局部弧长窗口投影），避免 tip 冲过路径末端后
     全局最近点跳变（此前全量推进 200 步会让 tip 逃逸到其它分支、arc 读数 44%↔100% 抖动）；
  3. 提前停止：wire tip 到目标 <5mm（成功）或 wire 连续 30 步弧长无进展且 tip→目标回退（过冲/卡住）。

动作 = [导丝 trans(mm/s), 导丝 rot(rad/s), 导管 trans(mm/s), 导管 rot(rad/s)]。

用法:
    source activate.sh
    CUDA_VISIBLE_DEVICES=1 python -u verify_dualdev_openloop.py \
        --checkpoint <everl> --branch 23
"""
import argparse
import random
import numpy as np

from eve_rl.util import get_env_from_checkpoint


def find_seed_for_branch(target, branch_name, max_seed=10000):
    n = len(target.entries)
    for s in range(max_seed):
        idx = random.Random(s).randrange(n)
        if target.entries[idx]["branch"] == branch_name:
            return s
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--checkpoint", required=True)
    ap.add_argument("--branch", type=int, required=True, help="目标分支编号（如 37/23/123）")
    ap.add_argument("--wire-trans", type=float, default=40.0)
    ap.add_argument("--wire-rot", type=float, default=1.0)
    ap.add_argument("--cath-trans", type=float, default=30.0)
    ap.add_argument("--cath-rot", type=float, default=0.5)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--stall-steps", type=int, default=30, help="弧长无进展+回退的连续步数判过冲")
    args = ap.parse_args()

    env = get_env_from_checkpoint(args.checkpoint, "eval")
    env.intervention.make_non_mp()
    target = env.intervention.target

    branch_name = f"brain_branch_{args.branch}"
    lengths = {e["branch"]: e["length_mm"] for e in target.entries if "length_mm" in e}
    if branch_name not in lengths:
        print(f"!! {branch_name} 不在当前 split 中，可用: {sorted(lengths)}")
        env.close()
        return
    seed = find_seed_for_branch(target, branch_name)
    if seed is None:
        print(f"!! 未找到能命中 {branch_name} 的 seed")
        env.close()
        return
    print(f"target split={getattr(target, 'split', '?')}, n={len(target.entries)}; "
          f"{branch_name} = {lengths[branch_name]:.1f}mm; seed={seed}")

    env.reset(seed=seed)
    intervention = env.intervention
    target = intervention.target

    def tip_of(dev_idx):
        return np.asarray(intervention.fluoroscopy.device_trackings3d[dev_idx][0], dtype=float)

    tip_w = tip_of(0)
    tip_c = tip_of(1)
    iw = int(target.closest_index_continuous(tip_w, None))
    ic = int(target.closest_index_continuous(tip_c, None))
    path_len = float(target.path_s[-1])

    def arc(i):
        return float(target.path_s[i] / path_len)

    min_d = float(np.linalg.norm(tip_w - target.coordinates3d))
    print(f"{'step':>4} | {'Wire arc':>8} | {'Cath arc':>8} | {'sep mm':>7} | "
          f"{'tip->tgt':>8} | {'minTP':>7} | term")
    print(f"{0:>4} | {arc(iw):>7.1%} | {arc(ic):>7.1%} | "
          f"{float(np.linalg.norm(tip_w - tip_c)):>7.1f} | {min_d:>7.1f}mm | {min_d:>7.1f}mm | False")

    done_steps_without_progress = 0
    prev_wire_arc = arc(iw)
    term = False
    trunc = False
    for step in range(1, args.steps + 1):
        action = np.array(
            [args.wire_trans, args.wire_rot, args.cath_trans, args.cath_rot],
            dtype=np.float32,
        )
        obs, reward, term, trunc, info = env.step(action)

        tip_w = tip_of(0)
        tip_c = tip_of(1)
        iw = int(target.closest_index_continuous(tip_w, iw))
        ic = int(target.closest_index_continuous(tip_c, ic))
        pw = arc(iw)
        pc = arc(ic)
        d = float(np.linalg.norm(tip_w - target.coordinates3d))
        sep = float(np.linalg.norm(tip_w - tip_c))
        min_d = min(min_d, d)

        if pw <= prev_wire_arc + 0.002:
            done_steps_without_progress += 1
        else:
            done_steps_without_progress = 0
        prev_wire_arc = pw

        if step % 10 == 0 or step == 1 or term or trunc:
            print(f"{step:>4} | {pw:>7.1%} | {pc:>7.1%} | {sep:>7.1f} | "
                  f"{d:>7.1f}mm | {min_d:>7.1f}mm | {term}")

        # 提前停止条件
        if d < 5.0 or term:                     # 到达目标
            print(f"  -> 到达目标 (tip->tgt={d:.2f}mm) @ step {step}")
            break
        if done_steps_without_progress >= args.stall_steps and d > min_d + 1.0:
            # 弧长停滞且 tip 距目标已从最小值回退 -> 过冲/卡住
            print(f"  -> 过冲/卡住：连续 {done_steps_without_progress} 步无进展且 tip->tgt "
                  f"从 {min_d:.1f}mm 回退 @ step {step}")
            break
        if trunc:
            break

    final_wire = prev_wire_arc
    print(f"\n—— {branch_name} ({lengths[branch_name]:.1f}mm) 结束：{step} 步 ——")
    print(f"Wire 最终 arc = {final_wire:.1%} | Cath 最终 arc = {arc(ic):.1%}")
    print(f"wire tip 到目标最接近 = {min_d:.2f}mm | 最终尖端间距 = {sep:.1f}mm | "
          f"terminal={term}")
    env.close()


if __name__ == "__main__":
    main()