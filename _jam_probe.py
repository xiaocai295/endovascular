"""maxIt=1000 长程深插穿壁验证（对标 record_sofa_video 的判定标准）。

- 200 步中速前推 + 微旋转，制造全程深插贴壁接触态
- 判定（与 record 工具一致，vtkImplicitPolyDataDistance，正=壁内）：
    * 中心线出壁: 任意碰撞点壁距 <= 0
    * 半径包络出壁: 导丝尖端 壁距 - 0.102mm <= 0
    * 校正爆炸: 导丝尖端单步位移 > 10mm（历史爆炸 55.8mm）
用法: python _jam_probe.py --max-it 1000 --steps 200 --deep
"""
import argparse
import sys
import time

import numpy as np

sys.path.insert(0, "repositories/stEVE_training/training_scripts")
from util.env import BenchEnv
from eve_bench import MechanicalThrombectomy

ap = argparse.ArgumentParser()
ap.add_argument("--max-it", type=int, default=1000)
ap.add_argument("--steps", type=int, default=200)
ap.add_argument("--collis-density", type=float, default=2.0)
ap.add_argument("--both-side", action="store_true")
args = ap.parse_args()

inter = MechanicalThrombectomy(
    reference_path_manifest="data/ica_paths/brain_stitched/manifest.json",
    path_split="train",
    lcp_max_iterations=args.max_it,
    guidewire_collis_edges_tip=args.collis_density,
    guidewire_collis_edges_straight=args.collis_density,
    catheter_collis_edges_tip=args.collis_density,
    catheter_collis_edges_straight=args.collis_density,
    vessel_collision_both_side=args.both_side,
)
env = BenchEnv(inter, mode="train", n_max_steps=args.steps + 10)
inter.make_non_mp()  # 直读 SOFA 场景（与 record_sofa_video 一致）

import pyvista as pv
from vtkmodules.vtkFiltersCore import vtkImplicitPolyDataDistance

mesh = pv.read(inter.vessel_tree.mesh)
imp = vtkImplicitPolyDataDistance()
imp.SetInput(mesh)

GUIDE_R = 0.203 / 2.0  # 导丝尖端半径（Mirage 0.008" 远端）


def cloud_min_dist(sim):
    """全部碰撞点云的最小壁距（正=壁内）。"""
    pos = np.asarray(sim.root.InstrumentCombined.CollisionModel.CollisionDOFs.position.value)[:, :3]
    d = np.array([imp.EvaluateFunction(p[0], p[1], p[2]) for p in pos])
    return float(d.min())


t0 = time.time()
env.reset(seed=0)
print(f"RESET {time.time()-t0:.1f}s", flush=True)
prev_tip = None
fails = []
min_tip_wall = 1e9
min_tip_env = 1e9
min_cloud = 1e9
max_jump = 0.0
for i in range(args.steps):
    t0 = time.time()
    obs, r, term, trunc, _ = env.step(
        np.array([[20.0, 0.15], [15.0, 0.1]], dtype=np.float64)
    )
    dt = time.time() - t0
    sim = inter.simulation
    tip = np.asarray(sim.dof_positions[0], dtype=float)
    tip_d = float(imp.EvaluateFunction(tip[0], tip[1], tip[2]))
    tip_env = tip_d - GUIDE_R
    cloud = cloud_min_dist(sim)
    jump = 0.0 if prev_tip is None else float(np.linalg.norm(tip - prev_tip))
    prev_tip = tip.copy()
    min_tip_wall = min(min_tip_wall, tip_d)
    min_tip_env = min(min_tip_env, tip_env)
    min_cloud = min(min_cloud, cloud)
    max_jump = max(max_jump, jump)
    if cloud <= 0.0 and f"cloud_exit@{i}" not in fails:
        fails.append(f"cloud_exit@{i}")
    if tip_env <= 0.0 and f"tip_env_exit@{i}" not in fails:
        fails.append(f"tip_env_exit@{i}")
    if jump > 10.0 and f"tip_jump@{i}" not in fails:
        fails.append(f"tip_jump@{i}")
    contacts = (
        len(sim._contact_listener.getContactPoints())
        if getattr(sim, "_contact_listener", None) is not None
        else -1
    )
    line_contacts = (
        len(sim._line_contact_listener.getContactPoints())
        if getattr(sim, "_line_contact_listener", None) is not None
        else -1
    )
    print(
        f"STEP {i} {dt:.1f}s tip={tip_d:+.3f} env={tip_env:+.3f} "
        f"cloud={cloud:+.3f} jump={jump:.2f}mm r={r:+.4f} "
        f"c={contacts} lc={line_contacts}",
        flush=True,
    )
    if term or trunc:
        print(f"STOP step {i}: term={term} trunc={trunc}", flush=True)
        break

print(
    f"RESULT maxIt={args.max_it} steps={i + 1} "
    f"min_tip_wall={min_tip_wall:+.3f} min_tip_env={min_tip_env:+.3f} "
    f"min_cloud={min_cloud:+.3f} max_jump={max_jump:.2f}mm "
    f"fails={fails}",
    flush=True,
)
env.close()
