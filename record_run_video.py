#!/usr/bin/env python
"""录制开环双器械推进的 3D 动画（mp4）：血管中心线 + 参考路径 + 导丝/导管折线随时间推进，
用于视觉定位「导丝/导管在哪一步卡住回退」。

用法:
    source activate.sh
    CUDA_VISIBLE_DEVICES=1 python -u record_run_video.py \
        --checkpoint <everl> --branch 23 --out /data1/wangtao/lerobot_training/endovascular/branch23_run.mp4
"""
import argparse
import random
import os
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from eve_rl.util import get_env_from_checkpoint
from eve.util.coordtransform import vessel_cs_to_tracking3d, tracking3d_to_vessel_cs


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
    ap.add_argument("--branch", type=int, required=True)
    ap.add_argument("--wire-trans", type=float, default=40.0)
    ap.add_argument("--wire-rot", type=float, default=3.0)
    ap.add_argument("--cath-trans", type=float, default=30.0)
    ap.add_argument("--cath-rot", type=float, default=1.5)
    ap.add_argument("--steps", type=int, default=90)
    ap.add_argument("--stall-steps", type=int, default=30, help="弧长连续无进展步数则判定卡住并提前停止")
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    env = get_env_from_checkpoint(args.checkpoint, "eval")
    env.intervention.make_non_mp()
    intervention = env.intervention
    target = intervention.target

    branch_name = f"brain_branch_{args.branch}"
    seed = find_seed_for_branch(target, branch_name)
    print(f"{branch_name} -> seed={seed}")

    env.reset(seed=seed)
    target = intervention.target

    # 血管中心线（vessel CS，需变换到 tracking 系才能与 path/器械对齐）
    vessel = getattr(intervention, "vessel_tree", None) or getattr(env, "vessel_tree", None)
    fluoro = intervention.fluoroscopy
    rot = list(fluoro.image_rot_zx) if fluoro.image_rot_zx is not None else [0, 0]
    ctr = list(fluoro.image_center) if fluoro.image_center is not None else [0, 0, 0]
    all_branch_lines = []
    cent_all = []
    if vessel is not None and getattr(vessel, "branches", None) is not None:
        for b in vessel.branches:
            coords = np.asarray(b.coordinates, dtype=float)
            cent_all.append(coords)
            all_branch_lines.append(vessel_cs_to_tracking3d(coords, rot, ctr, None))
    cent_all = np.concatenate(cent_all, axis=0) if cent_all else np.zeros((0, 3))

    path = np.asarray(target.path3d, dtype=float)
    goal = np.asarray(target.coordinates3d, dtype=float)
    path_len = float(target.path_s[-1])

    # 边界只取「参考路径」局部（毫米），不再用整棵血管树(157 分支)，否则内容会缩成一粒尘埃。
    MARGIN = 8.0  # mm
    lo = path.min(axis=0) - MARGIN
    hi = path.max(axis=0) + MARGIN

    def in_box(pts):
        return np.all(pts >= lo, axis=1) & np.all(pts <= hi, axis=1)

    # 只保留与参考路径邻域相交的分支，画局部解剖（含狭窄处）
    branch_lines = []
    for bl in all_branch_lines:
        if np.any(in_box(bl)):
            branch_lines.append(bl)

    def tip(dev_idx):
        tr = np.asarray(intervention.fluoroscopy.device_trackings3d[dev_idx], dtype=float)
        return tr[0] if tr.ndim == 2 and len(tr) > 0 else None

    tip_w = tip(0)
    prev_i = int(target.closest_index_continuous(tip_w, None))

    # 记录每帧需要的快照（先跑一次收集，再渲染，避免重复 stepping）
    frames = []

    def snapshot(step):
        tw = tip(0)
        wpoly = np.asarray(intervention.fluoroscopy.device_trackings3d[0], dtype=float)
        cpoly = np.asarray(intervention.fluoroscopy.device_trackings3d[1], dtype=float)
        d = float(np.linalg.norm(tw - goal))
        return dict(step=step, tw=tw, wpoly=wpoly, cpoly=cpoly, d=d)

    first = snapshot(0)
    frames.append(first)
    min_d = first["d"]
    prev_wire_arc = float(target.path_s[prev_i] / path_len)
    stall = 0
    for step in range(1, args.steps + 1):
        action = np.array(
            [args.wire_trans, args.wire_rot, args.cath_trans, args.cath_rot],
            dtype=np.float32,
        )
        obs, reward, term, trunc, info = env.step(action)
        f = snapshot(step)
        frames.append(f)

        # wire 弧长进度（局部窗口连续投影，避免逃逸后全局最近点跳变）
        prev_i = int(target.closest_index_continuous(f["tw"], prev_i))
        pw = float(target.path_s[prev_i] / path_len)
        if pw <= prev_wire_arc + 0.002:
            stall += 1
        else:
            stall = 0
        prev_wire_arc = pw
        min_d = min(min_d, f["d"])

        # 穿壁检测：tip 变换回 vessel CS 后到最近中心线的距离（正常应 <1mm）
        if len(cent_all):
            tw_vcs = np.asarray(tracking3d_to_vessel_cs(f["tw"].reshape(1, 3), rot, ctr)[0], dtype=float)
            d_center = float(np.linalg.norm(cent_all - tw_vcs, axis=1).min())
            if d_center > 2.5:
                print(f"  -> 穿壁面 @ step {step} (tip 离中心线 {d_center:.1f}mm, tip->tgt={f['d']:.1f}mm)")
                break

        if f["d"] < 5.0 or term:
            break
        # 卡住/过冲：连续无进展且 tip->tgt 已从最小值回退，提前停止（避免恒速硬推刺穿壁面）
        if stall >= args.stall_steps and f["d"] > min_d + 1.0:
            print(f"  -> 卡住回退 @ step {step} (无进展 {stall} 步, min tip->tgt={min_d:.1f}mm)")
            break
        if trunc:
            break

    # 渲染
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")
    ax.set_xlim3d(lo[0], hi[0])
    ax.set_ylim3d(lo[1], hi[1])
    ax.set_zlim3d(lo[2], hi[2])
    ax.view_init(elev=22, azim=-60)

    rgb_frames = []
    for f in frames:
        ax.cla()
        ax.set_xlim3d(lo[0], hi[0])
        ax.set_ylim3d(lo[1], hi[1])
        ax.set_zlim3d(lo[2], hi[2])
        ax.view_init(elev=22, azim=-60)
        for bl in branch_lines:
            ax.plot3D(bl[:, 0], bl[:, 1], bl[:, 2], color="0.80", linewidth=0.4, alpha=0.6)
        ax.plot3D(path[:, 0], path[:, 1], path[:, 2], color="tab:blue", linewidth=1.2, label="reference path")
        ax.scatter(*goal, color="gold", s=120, marker="X", label="target", zorder=8)
        for pts, color, lw, name in [
            (f["wpoly"], "tab:green", 2.6, "guidewire"),
            (f["cpoly"], "tab:red", 2.6, "catheter"),
        ]:
            if pts is not None and pts.ndim == 2 and len(pts) > 1:
                ax.plot3D(pts[:, 0], pts[:, 1], pts[:, 2], color=color, linewidth=lw, label=name, zorder=6)
            elif pts is not None and pts.ndim == 2 and len(pts) == 1:
                ax.scatter(*pts[0], color=color, s=70, zorder=7)
        if f["tw"] is not None:
            ax.scatter(*f["tw"], color="lime", s=80, zorder=9)
        ax.set_title(f"branch {args.branch}  step {f['step']}  tip->tgt = {f['d']:.1f} mm")
        ax.set_axis_off()
        ax.legend(loc="upper left", fontsize=8)
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
        rgb_frames.append(buf)
        print(f"frame {f['step']}/{len(frames)-1}  d={f['d']:.1f}mm", flush=True)

    # 用 matplotlib 保存 PNG 序列，再用系统 ffmpeg 合成 mp4（imageio 无 ffmpeg 插件）
    tmpdir = tempfile.mkdtemp(prefix="rv_frames_")
    for i, buf in enumerate(rgb_frames):
        plt.imsave(os.path.join(tmpdir, f"frame_{i:04d}.png"), buf)
    out_abs = os.path.abspath(args.out)
    cmd = [
        "/usr/bin/ffmpeg", "-y", "-framerate", str(args.fps),
        "-i", os.path.join(tmpdir, "frame_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", out_abs,
    ]
    subprocess.run(cmd, check=True)
    print(f"\nSAVED -> {out_abs}  ({len(rgb_frames)} frames @ {args.fps}fps)")
    env.close()


if __name__ == "__main__":
    main()