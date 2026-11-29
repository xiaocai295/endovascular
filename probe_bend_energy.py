#!/usr/bin/env python
"""探针：实测脑血管导丝/导管在「正常导航」vs「高曲率(成团)」两种状态下的弯曲能量 E=Σψ²。

E 定义（与论文一致）：
    E = Σ ψ_i²,  ψ_i = arccos(第 i 段方向向量 · 第 i+1 段方向向量)
    节点 = BeamAdapter beam 节点（spacing ~1.67mm，beams_per_mm=0.6），只算已插入段。

用法:
    source activate.sh
    DISPLAY=:99 python probe_bend_energy.py --mode normal [--steps 80]
    DISPLAY=:99 python probe_bend_energy.py --mode coil   [--steps 80]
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
from eve_bench.pathfollowing import bend_energy, _active_arc_lengths, _energy_up_to


def active_arc_lengths(P, min_seg=1e-6):
    return _active_arc_lengths(P, min_seg)


def energy_up_to(P, arc, length_mm):
    return _energy_up_to(P, arc, length_mm)


def pct(name, vec):
    vec = np.asarray(vec, dtype=np.float64)
    q = np.percentile(vec, [0, 25, 50, 75, 95, 99, 100])
    return (
        f"{name:<8} n={len(vec):<4} min={q[0]:.4f} p25={q[1]:.4f} p50={q[2]:.4f} "
        f"p75={q[3]:.4f} p95={q[4]:.4f} p99={q[5]:.4f} max={q[6]:.4f}"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["normal", "coil"], default="normal")
    ap.add_argument("--steps", type=int, default=80)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument(
        "--max-insert",
        type=float,
        default=150.0,
        help="导丝插入上限 mm：正常导航只推到主干 ~150mm，不越界（超出即停采）",
    )
    args = ap.parse_args()

    intervention = MechanicalThrombectomy()
    env = BenchEnv(intervention, mode="eval", visualisation=True, n_max_steps=300)
    env.reset(seed=args.seed)

    # 每步记录：双器械 E 与 E/L（E 是外延量，必须按插入长度归一化才有可比性）
    rows = []

    def collect(tag):
        dof = np.asarray(intervention.simulation.dof_positions, dtype=np.float64)
        arc = active_arc_lengths(dof)
        l_wire, l_cath = intervention.device_lengths_inserted
        e_wire = energy_up_to(dof, arc, l_wire)
        e_cath = energy_up_to(dof, arc, l_cath)
        rows.append((tag, l_wire, l_cath, e_wire, e_cath))
        if (len(rows) - 1) % 10 == 0:
            print(
                f"    [{tag}] step={len(rows)-1:<3} L=({l_wire:.0f},{l_cath:.0f})mm "
                f"E=({e_wire:.4f},{e_cath:.4f}) "
                f"E/L=({e_wire/max(l_wire,1):.5f},{e_cath/max(l_cath,1):.5f})",
                flush=True,
            )

    # 初始：先让导丝 tip 伸出导管（串行推进）
    for _ in range(8):
        env.step(np.array([[30.0, 0.0], [0.0, 0.0]], dtype=np.float64))
        collect("init")

    if args.mode == "normal":
        # 正常：沿主干顺滑推进（小幅旋转保持贴近中心线），推到 max_insert 即停
        for i in range(args.steps):
            if intervention.device_lengths_inserted[0] >= args.max_insert:
                break
            env.step(np.array([[30.0, 0.02], [28.0, 0.0]], dtype=np.float64))
            collect("normal")
    else:
        # 高曲率/成团：硬推 + 大角度转向，逼导丝在分叉/弯道处高曲率弯折或堆叠
        for i in range(args.steps):
            env.step(np.array([[30.0, 2.0], [28.0, 2.0]], dtype=np.float64))
            collect("coil")

    env.close()

    e_w = np.array([r[3] for r in rows])
    e_c = np.array([r[4] for r in rows])
    l_w = np.array([r[1] for r in rows])
    l_c = np.array([r[2] for r in rows])
    el_w = e_w / np.maximum(l_w, 1.0)
    el_c = e_c / np.maximum(l_c, 1.0)

    print("\n========== E 分布 (rad²) ==========")
    print(pct("E_wire", e_w))
    print(pct("E_cath", e_c))
    print("\n========== E/L 分布 (rad²/mm，标定 λ 用这个) ==========")
    print(pct("E/L_wire", el_w))
    print(pct("E/L_cath", el_c))
    print("\n========== 稳态（后 1/3 段）E/L ==========")
    tail = max(len(rows) // 3, 1)
    print(pct("E/L_wire", el_w[-tail:]))
    print(pct("E/L_cath", el_c[-tail:]))


if __name__ == "__main__":
    main()