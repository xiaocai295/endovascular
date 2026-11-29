#!/usr/bin/env python
"""把脑血管原始数据转成 eve(stEVE) 需要的格式。

输入（源，只读）:
    - STL:  /data1/wangtao/lerobot_training/vascular_navigation/data/raw/brain/brain_vascular.stl
            （181 万顶点，mm 单位，脑血管表面三角网格）
    - 中心线: /data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain/centerline_graph.json
            （5983 点 / 157 分支 / 每点半径，米单位）

输出（eve 侧）:
    - data/cerebrovascular/cerebral_collision.obj  （简化后的碰撞网格）
    - data/cerebrovascular/cerebral_visual.obj     （简化后的可视化网格）
    - data/cerebrovascular/branches.json           （eve Branch 列表，mm 单位）
    - 控制台打印分支统计（供选 insertion / target 分支）

单位换算:
    - STL 已是 mm，直接读。
    - 中心线 graph 单位米，坐标与半径 x1000 转 mm。
    - 两者坐标范围已对齐（同一世界坐标系），不旋转不缩放。

用法:
    .venv/bin/python convert_brain_scene.py [--decimate 0.95]
"""
import os
import json
import argparse
import numpy as np
import pyvista as pv

SRC_STL = "/data1/wangtao/lerobot_training/vascular_navigation/data/raw/brain/brain_vascular.stl"
SRC_GRAPH = "/data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain/centerline_graph.json"
OUT_DIR = "/data1/wangtao/lerobot_training/endovascular/repositories/stEVE_bench/data/cerebrovascular"

MM = 1000.0  # 米 -> 毫米


def convert_mesh(reduction: float) -> None:
    print(f"[mesh] reading {SRC_STL} ...")
    m = pv.read(SRC_STL)
    m = m.clean()  # 去重复点/退化面
    print(f"[mesh] 原始: {m.n_points} 顶点 / {m.n_cells} 面")

    collision = m.decimate(target_reduction=reduction)
    # visual 只用于渲染展示，可以更粗；collision 需要细，避免细血管（0.23mm）漏碰撞。
    visual = m.decimate(target_reduction=max(reduction, 0.99))

    os.makedirs(OUT_DIR, exist_ok=True)
    coll_path = os.path.join(OUT_DIR, "cerebral_collision.obj")
    visu_path = os.path.join(OUT_DIR, "cerebral_visual.obj")
    pv.save_meshio(coll_path, collision)
    pv.save_meshio(visu_path, visual)
    print(f"[mesh] collision -> {coll_path}  ({collision.n_points} 顶点)")
    print(f"[mesh] visual   -> {visu_path}  ({visual.n_points} 顶点)")


def convert_centerlines() -> None:
    print(f"[centerline] reading {SRC_GRAPH} ...")
    d = json.load(open(SRC_GRAPH, encoding="utf-8"))
    pts = np.asarray(d["points"], dtype=np.float32) * MM
    radii = np.asarray(d["point_radius_m"], dtype=np.float32) * MM

    branches = []
    for b in d["branches"]:
        idx = np.asarray(b["point_indices"], dtype=int)
        coords = pts[idx]
        r = radii[idx]
        if len(coords) < 2:
            continue
        branches.append(
            {
                "name": f"brain_branch_{b['branch_id']}",
                "coordinates": coords.tolist(),
                "radii": [float(x) for x in r],
                "length_mm": float(np.sum(np.linalg.norm(coords[1:] - coords[:-1], axis=1))),
                "radius_min_mm": float(r.min()),
                "radius_max_mm": float(r.max()),
                "radius_mean_mm": float(r.mean()),
                "n_points": len(coords),
                "node_degree_uv": b.get("node_degree_uv"),
                "branch_type": b.get("branch_type"),
            }
        )

    out_path = os.path.join(OUT_DIR, "branches.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump({"units": "mm", "num_branches": len(branches), "branches": branches},
                  f, indent=2)
    print(f"[centerline] 写出 {len(branches)} 个分支 -> {out_path}")

    # 打印分支统计，按平均半径降序，方便挑主干分支
    branches_sorted = sorted(branches, key=lambda x: -x["radius_mean_mm"])
    print("\n[centerline] 分支统计（按平均半径降序，前 20 条）:")
    print(f"{'name':<22}{'type':<8}{'len_mm':>8}{'r_mean':>8}{'r_min':>8}{'r_max':>8}{'deg':>6}")
    for b in branches_sorted[:20]:
        tg = b["node_degree_uv"]
        deg = tg.get("du", 0) + tg.get("dv", 0) if isinstance(tg, dict) else "?"
        print(f"{b['name']:<22}{b['branch_type']:<8}{b['length_mm']:>8.1f}"
              f"{b['radius_mean_mm']:>8.2f}{b['radius_min_mm']:>8.2f}{b['radius_max_mm']:>8.2f}{deg:>6}")

    # 打印整体坐标范围，便于选 insertion
    allc = pts
    print(f"\n[centerline] 整体坐标范围(mm): "
          f"x[{allc[:,0].min():.1f},{allc[:,0].max():.1f}] "
          f"y[{allc[:,1].min():.1f},{allc[:,1].max():.1f}] "
          f"z[{allc[:,2].min():.1f},{allc[:,2].max():.1f}]")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--decimate", type=float, default=0.95,
                    help="碰撞网格减面比例 0~1（0.95=保留5%%的面）")
    args = ap.parse_args()

    convert_mesh(args.decimate)
    convert_centerlines()
    print("\n[done] 转换完成。产物位于:", OUT_DIR)


if __name__ == "__main__":
    main()