#!/usr/bin/env python
"""查询 branch 23/37/123 的远端血管半径 + 整条参考路径沿程的最小血管半径。

用 branches.json(血管中心线+半径) 对参考路径每个点做最近点投影，得到
「路径沿线的最小血管半径」以及「目标点处血管半径」。
"""
import json
import numpy as np

DATA = "/data1/wangtao/lerobot_training/endovascular/repositories/stEVE_bench/data/cerebrovascular/branches.json"
PATHS = "/data1/wangtao/lerobot_training/endovascular/data/ica_paths/brain"

branches = json.load(open(DATA))["branches"]
all_coords = []
all_radii = []
all_name = []
for b in branches:
    c = np.asarray(b["coordinates"], dtype=float)
    r = np.asarray(b["radii"], dtype=float)
    all_coords.append(c)
    all_radii.append(r)
    all_name.append(b["name"])

# 目标点（来自 manifest goal_mm）
goals = {
    23: [24.2509, 91.0229, 50.7458],
    123: [138.6221, 57.7109, 73.6478],
    37: [110.1958, 117.6725, 36.7270],
}


def nearest_radius(pt):
    """在所有血管中心线里找离 pt 最近的点，返回(距离, 半径, 所属分支)。"""
    best_d, best_r, best_n = 1e9, None, None
    for c, r, n in zip(all_coords, all_radii, all_name):
        d = np.linalg.norm(c - pt, axis=1)
        i = int(d.argmin())
        if d[i] < best_d:
            best_d, best_r, best_n = float(d[i]), float(r[i]), n
    return best_d, best_r, best_n


for bid in (37, 23, 123):
    path = np.load(f"{PATHS}/brain_branch_{bid}_smoothed.npy")
    # path 可能是 (N,3) 或带额外列；坐标单位是 **米**，branches.json 是 **毫米**，乘 1000 对齐
    pts = path[:, :3] if path.ndim == 2 else path
    pts = pts * 1000.0
    goal = np.array(goals[bid])

    # 目标点半径
    gd, gr, gn = nearest_radius(goal)

    # 沿路径做稀疏采样（每 1mm 一个点）求最小血管半径
    arc = np.linalg.norm(np.diff(pts, axis=0), axis=1).cumsum()
    arc = np.concatenate([[0.0], arc])
    total = float(arc[-1])
    min_r, min_r_frac, min_r_dist = 1e9, 0.0, 0.0
    for frac in np.arange(0, 1.001, 0.005):
        s = frac * total
        i = int(np.searchsorted(arc, s))
        i = min(i, len(pts) - 1)
        _, r, _ = nearest_radius(pts[i])
        if r < min_r:
            min_r, min_r_frac, min_r_dist = r, frac, (s)
    print(f"\n===== branch {bid} (total {total:.1f} mm) =====")
    print(f"目标点: goal 处血管最近点距离={gd:.2f}mm, 半径={gr:.3f}mm (分支 {gn})")
    print(f"整条参考路径沿线最小血管半径 = {min_r:.3f}mm @ 弧长 {min_r_frac*100:.0f}% ({min_r_dist:.1f}mm)")
    # 远端 20% 的半径概况
    distal = [r for frac in np.arange(0.8, 1.001, 0.01)
              for r in [nearest_radius(pts[min(int(np.searchsorted(arc, frac*total)), len(pts)-1)])[1]]]
    print(f"远端 20%~100% 血管半径: min={min(distal):.3f} mm, max={max(distal):.3f} mm")