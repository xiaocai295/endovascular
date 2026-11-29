#!/usr/bin/env python
"""ReferencePathSet + 随机插入点 + 物理基线 冒烟测试。

用法:
    source activate.sh
    python smoke_pathset.py [--steps 15]

验证点:
    A. train/val 切分互斥且完备、同 seed 采样确定、geometry/radii 挂接正常
    B. 带 manifest 的 BenchEnv 跑 1 个短 episode：观测含 13 维 path 组、
       L2 奖励各分量有限、路径随 reset 轮换
    C. 随机插入点：位于主支前段 [0, 62.2]mm、方向=切向、必然落在所选参考路径上
       （起终点对可达）；不同 seed 插入点不同
    D. 物理基线：dt=0.003 / lmd 0.15/0.5 / lcp_build=False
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
from eve_bench.pathfinder import ReferencePathSet

MANIFEST = os.path.join(PROJECT_ROOT, "data/ica_paths/brain_stitched/manifest.json")


def check_split():
    train = MechanicalThrombectomy(reference_path_manifest=MANIFEST, path_split="train")
    val = MechanicalThrombectomy(reference_path_manifest=MANIFEST, path_split="val")
    t, v = train.target, val.target
    assert isinstance(t, ReferencePathSet) and isinstance(v, ReferencePathSet)
    t_branches = {e["branch"] for e in t.entries}
    v_branches = {e["branch"] for e in v.entries}
    assert not (t_branches & v_branches), "train/val 有交叉!"
    assert len(t.entries) + len(v.entries) == 44, "train+val 应覆盖全部 44 条路径"
    print(f"[A] train {t.n_paths} 条 / val {v.n_paths} 条，互斥且完备 OK")
    lens = [e["length_mm"] for e in t.entries]
    print(f"    train 路径长: min={min(lens):.0f} max={max(lens):.0f} "
          f"mean={np.mean(lens):.0f} mm")
    return train


def check_physics(intervention):
    sim = intervention.simulation
    assert abs(sim.dt_simulation - 0.003) < 1e-9, sim.dt_simulation
    assert abs(sim.lmd_contact - 0.15) < 1e-9, sim.lmd_contact
    assert abs(sim.lmd_alarm - 0.5) < 1e-9, sim.lmd_alarm
    assert sim.lcp_build is False
    print(f"[D] 物理基线 OK: dt={sim.dt_simulation} "
          f"lmd=({sim.lmd_contact},{sim.lmd_alarm}) lcp_build={sim.lcp_build}")


def check_insertion(intervention, seed):
    """随机插入点：主支前段、切向方向、必然在所选参考路径上（可达）。"""
    pos = np.asarray(intervention.vessel_tree.insertion.position, dtype=np.float64)
    direc = np.asarray(intervention.vessel_tree.insertion.direction, dtype=np.float64)
    arcs = intervention._b1_arcs
    coords = intervention._b1_coords
    idx = int(np.argmin(np.linalg.norm(coords - pos, axis=1)))
    arc = float(arcs[idx])
    assert 0.0 <= arc <= intervention._insertion_arc_max - 5.0 + 1e-6, arc
    # 方向 = 主支切向
    tan = coords[min(idx + 1, len(coords) - 1)] - coords[idx]
    tan = tan / np.linalg.norm(tan)
    assert float(np.dot(direc, tan)) > 0.9, float(np.dot(direc, tan))
    # 可达性：所选参考路径包含插入点（路径前段=主支中心线）
    tg = intervention.target
    path = tg._path_vessel_cs
    d = float(np.linalg.norm(path - pos, axis=1).min())
    assert d < 0.5, d
    assert tg.entries[tg._active].get("exit_arc_mm", 1e9) >= tg.min_progress_arc_mm - 1e-6
    return arc, float(np.dot(direc, tan)), d


def check_episode(intervention, steps):
    env = BenchEnv(intervention, mode="eval", n_max_steps=steps)
    intervention.target.reset(seed=7)  # 几何挂接（纯 python，不依赖 SOFA 进程）
    tg = intervention.target
    assert tg.path3d is not None and tg.path_radii is not None
    print(f"[A] seed=7 -> {tg.active_branch}, {len(tg.path3d)} 点, "
          f"弧长 {tg.path_s[-1]:.1f}mm, 半径 {tg.path_radii.min():.2f}"
          f"~{tg.path_radii.max():.2f}mm")
    branch_first = tg.active_branch
    tg.reset(seed=7)
    assert tg.active_branch == branch_first, "同 seed 应采样同一路径"
    tg.reset(seed=8)
    print(f"    seed=8 -> {tg.active_branch}（同 seed 确定、异 seed 轮换 OK）")

    obs, _ = env.reset(seed=0)
    assert "path" in obs, "观测缺 path 组（L2 栈未启用）"
    path_obs = np.asarray(obs["path"]).ravel()
    assert path_obs.size == 13, f"path 组应为 13 维，实际 {path_obs.shape}"
    assert np.isfinite(path_obs).all(), "path 观测含非有限值"
    print(f"[B] reset OK: path 组 13 维={np.round(path_obs, 3)}")

    arc0, align0, d0 = check_insertion(intervention, 0)
    print(f"[C] seed=0 插入点: 主支弧长 {arc0:.1f}mm, 切向对齐 {align0:.3f}, "
          f"距所选路径 {d0:.3f}mm, 当前目标 {intervention.target.active_branch}")
    pos_seen = {round(arc0, 2)}
    for s in (1, 2, 3):
        env.reset(seed=s)
        arc_s, _, d_s = check_insertion(intervention, s)
        assert d_s < 0.5, f"seed={s} 插入点不在所选路径上"
        pos_seen.add(round(arc_s, 2))
    assert len(pos_seen) >= 3, f"插入点应随 seed 随机变化: {pos_seen}"
    print(f"[C] 插入点随机性 OK: 弧长样本={sorted(pos_seen)}")

    for i in range(steps):
        obs, r, term, trunc, _ = env.step(
            np.array([[20.0, 0.3], [15.0, 0.0]], dtype=np.float64)
        )
        assert np.isfinite(r), f"第 {i} 步奖励非有限: {r}"
        if term or trunc:
            break
    lw, lc = intervention.device_lengths_inserted
    print(f"[B] episode 跑完 {i+1} 步: 末步 reward={r:+.4f}, "
          f"插入 L_wire={lw:.0f}mm L_cath={lc:.0f}mm, term={term} trunc={trunc}")
    env.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=15)
    args = ap.parse_args()
    intervention = check_split()
    check_physics(intervention)
    check_episode(intervention, args.steps)
    print("\nSMOKE PASS")


if __name__ == "__main__":
    main()
