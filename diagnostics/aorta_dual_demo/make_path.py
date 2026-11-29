"""生成腹主动脉双器械 demo 的插入点与参考路径（mm）。

路径：主干 branch_7（node6 -> node8，主动脉分叉）
      -> 目标支 branch_8（node8 -> node9）
      -> branch_29（node9 -> node30，终点）。
插入点 = branch_7 起点（node6），方向 = branch_7 前 6 个点的切向。
"""
import json
import os

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/vascular_navigation"
SCENE = os.path.join(ROOT, "data/processed/abdominal_aorta")
OUT = "/data1/wangtao/lerobot_training/endovascular/diagnostics/aorta_dual_demo"
os.makedirs(OUT, exist_ok=True)

g = json.load(open(os.path.join(SCENE, "centerline_graph.json")))
P = np.asarray(g["points"], float) * 1000.0  # mm
BB = {b["branch_id"]: b for b in g["branches"]}

ids = []
for bid in (7, 8, 29):
    idx = list(BB[bid]["point_indices"])
    # 保证从 u_node 走向 v_node
    b = BB[bid]
    if b["u_node"] > b["v_node"]:
        pass
    ids.extend(idx if not ids else idx[1:])

path = P[ids]
# 去重（相邻重复点）
keep = [0]
for i in range(1, len(path)):
    if np.linalg.norm(path[i] - path[keep[-1]]) > 1e-6:
        keep.append(i)
path = path[keep]

np.save(os.path.join(OUT, "aorta_path.npy"), path.astype(np.float64))
ins = path[0]
d = path[min(6, len(path) - 1)] - path[0]
d = d / np.linalg.norm(d)
np.save(os.path.join(OUT, "aorta_insertion.npy"), np.array([ins, d]))

seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
print("path points:", len(path))
print("path length: %.2f mm" % seg.sum())
print("insertion:", np.round(ins, 2), "direction:", np.round(d, 4))
print("start:", np.round(path[0], 2), "goal:", np.round(path[-1], 2))
print("branch point node8 (aorta bifurcation):", np.round(P[BB[7]["v_pid"]], 2))
print("goal distance from model end:", np.round(path[-1], 2))
