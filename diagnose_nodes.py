#!/usr/bin/env python
"""诊断：dump 真实节点结构，定位 bend_energy 算错(E~2400 rad²)的根因。

用法:
    source activate.sh
    DISPLAY=:99 python diagnose_nodes.py [--steps 6]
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=6)
    args = ap.parse_args()

    intervention = MechanicalThrombectomy()
    env = BenchEnv(intervention, mode="eval", visualisation=True, n_max_steps=300)
    env.reset(seed=1)

    for _ in range(args.steps):
        env.step(np.array([[30.0, 0.0], [28.0, 0.0]], dtype=np.float64))

    sim = intervention.simulation
    fluo = intervention.fluoroscopy

    dof = np.asarray(sim.dof_positions, dtype=np.float64)
    print("\n=== dof_positions 形状:", dof.shape, " ===")
    print("inserted_lengths:", np.round(sim.inserted_lengths, 2))

    # 连续节点间距（看是否有零长/塌缩节点）
    seg = np.linalg.norm(np.diff(dof, axis=0), axis=1)
    print("\n=== dof_positions 相邻节点间距 ===")
    print("  总段数", seg.size, "| min", np.min(seg), "| p50", np.median(seg),
          "| max", np.max(seg), "| <1e-6 的段", int(np.sum(seg < 1e-6)))

    # 前/中/后各 3 个节点坐标（看是否单调/塌缩）
    print("\n=== dof_positions 前 3 节点 ===")
    for i in range(min(3, dof.shape[0])):
        print(f"  [{i}] {np.round(dof[i], 2)}")
    mid = dof.shape[0] // 2
    print("\n=== 中间 3 节点 (idx %d) ===" % mid)
    for i in range(mid, mid + 3):
        print(f"  [{i}] {np.round(dof[i], 2)}")
    print("\n=== 末 3 节点 ===")
    for i in range(max(0, dof.shape[0] - 3), dof.shape[0]):
        print(f"  [{i}] {np.round(dof[i], 2)}")

    # device_trackings3d
    tr = fluo.device_trackings3d
    print("\n=== device_trackings3d ===")
    for k, t in enumerate(tr):
        t = np.asarray(t, dtype=np.float64)
        ts = np.linalg.norm(np.diff(t, axis=0), axis=1) if len(t) > 1 else np.array([])
        print(f"  dev[{k}] 形状 {t.shape} | 相邻间距 min={np.min(ts) if ts.size else 0:.3f} "
              f"p50={np.median(ts) if ts.size else 0:.3f} max={np.max(ts) if ts.size else 0:.3f} "
              f"零长段={int(np.sum(ts < 1e-6)) if ts.size else 0}")
        if len(t) > 0:
            print(f"    首节点 {np.round(t[0], 2)}")
            print(f"    末节点 {np.round(t[-1], 2)}")

    # 直接对 dof 插入段算 ψ 分布
    def psi_stats(P, label):
        P = np.asarray(P, dtype=np.float64)
        v = np.diff(P, axis=0)
        n = np.linalg.norm(v, axis=1)
        valid = n > 1e-6
        if valid.sum() < 2:
            print(f"  {label}: 有效段 <2, 跳过")
            return
        u = np.zeros_like(v)
        u[valid] = v[valid] / n[valid, None]
        dot = np.clip(np.einsum("ij,ij->i", u[:-1], u[1:]), -1, 1)
        psi = np.degrees(np.arccos(dot))
        print(f"  {label}: 角度数={psi.size} | ψ(deg) min={psi.min():.1f} "
              f"p50={np.median(psi):.1f} max={psi.max():.1f} | E=Σψ²={np.sum(np.radians(psi)**2):.2f}")

    print("\n=== ψ 统计（直接算 dof 全量 vs 各 device_trackings3d） ===")
    psi_stats(dof, "dof全量")
    for k, t in enumerate(tr):
        psi_stats(np.asarray(t, dtype=np.float64), f"device_trackings3d[{k}]")

    env.close()


if __name__ == "__main__":
    main()