"""运行前的参考路径与拓扑核实（离线，无 SOFA）。

输出 results/reference_path_validation.json，记录：
- 参考路径 SHA / 起终点 / 长度 / 曲率（原始 CA-DFR 工具口径）；
- 与 brain_branch_1 路径的逐点偏差（按弧长分段）；
- 最近分支序列（按原始 branches.json 真实几何，不按名字猜）；
- 目标分支 155 / 对照分支 156 的附着点、方向、半径、与入射方向夹角；
- 参考路径到 181848 面碰撞网格的有符号壁距（0–75 mm 每 0.1 mm）。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_CAND = _HERE.parent / "candidate_env"
sys.path.insert(0, str(_CAND))

from reference_path import BranchSet, build_evidence, load_path, load_manifest_entry  # noqa: E402
from vessel_safety_v2 import SurfaceQuery, read_obj  # noqa: E402
from eve_bench.brain_assets import scene_paths  # noqa: E402


def main():
    out = _HERE.parent / "results"
    out.mkdir(parents=True, exist_ok=True)
    ev = build_evidence()

    # 壁距
    scene = scene_paths(verify=True)
    V, F = read_obj(scene["collision_mesh"])
    q = SurfaceQuery(V, F, "collision")
    ref = load_path("brain_branch_131")
    m = ref.s <= 75.0
    P = ref.points[m]
    sd = q.signed_clearance_simple(P)
    i_min = int(np.argmin(sd))
    wall = {
        "mesh_faces": int(len(F)),
        "n_points_checked": int(m.sum()),
        "s_max_mm": float(ref.s[m][-1]),
        "min_signed_clearance_mm": float(sd[i_min]),
        "min_at_arc_mm": float(ref.s[m][i_min]),
        "p1_mm": float(np.percentile(sd, 1)),
        "p5_mm": float(np.percentile(sd, 5)),
        "median_mm": float(np.median(sd)),
        "max_mm": float(sd.max()),
        "samples": [
            {"arc_mm": float(ref.s[m][i]), "clearance_mm": float(sd[i])}
            for i in range(0, int(m.sum()), 100)
        ],
    }

    # 目标分支在参考路径上的实际进入段（分叉后 0–6 mm）
    branches = BranchSet(["brain_branch_155", "brain_branch_156"])
    s_j = ev["junction_arc_on_reference_mm"]
    post = (ref.s > s_j) & (ref.s <= s_j + 6.0)
    rows = []
    for s_val, p in zip(ref.s[post], ref.points[post]):
        i155, d155 = branches.nearest("brain_branch_155", p)
        i156, d156 = branches.nearest("brain_branch_156", p)
        rows.append({
            "arc_on_reference_mm": float(s_val),
            "arc_on_155_mm": float(branches.branch("brain_branch_155").s[i155]),
            "lateral_to_155_mm": float(d155),
            "lateral_to_156_mm": float(d156),
            "nearest": "155" if d155 < d156 else "156",
        })

    manifest_entry = load_manifest_entry("brain_branch_131")
    result = {
        "reference_path": ev["reference"],
        "manifest_entry": {
            k: manifest_entry[k] for k in (
                "branch", "out", "n_points", "length_mm", "goal_mm",
                "kappa_p95_1_per_mm", "kappa_max_1_per_mm",
                "wall_min_esdf_mm", "wall_min_collision_mm", "sha256",
                "physical_feasible", "provenance") if k in manifest_entry},
        "branch_1_path": ev["branch_1_path"],
        "junction": {
            "J_mm": ev["junction_J_mm"],
            "arc_on_reference_mm": s_j,
            "incoming_tangent_branch_1_end": ev["incoming_tangent_branch_1_end"],
            "reference_tangent_at_junction": ev["reference_tangent_at_junction"],
        },
        "prefix_deviation_vs_branch_1_path_mm": ev["prefix_deviation_vs_branch_1_path_mm"],
        "nearest_branch_sequence_0_75mm": ev["nearest_branch_sequence_0_75mm"],
        "target_branch_155": ev["target_branch_155"],
        "other_branch_156": ev["other_branch_156"],
        "angle_between_target_and_other_deg": ev["angle_between_target_and_other_deg"],
        "post_junction_reference_attribution_0_5mm": ev["post_junction_reference_attribution_0_5mm"],
        "post_junction_reference_points_0_6mm": rows,
        "wall_clearance_0_75mm": wall,
        "notes": [
            "参考路径为 CA-DFR 优化 + 10x Laplacian 平滑后的 smoothed 文件（manifest out 字段）。",
            "16 条历史优化路径的完整最大曲率仍 >1.5/mm，本条 branch_131 kappa_max≈1.05/mm 满足约束。",
            "参考路径与 branch_1 路径在 0–60 mm 最大偏差 0.067 mm，接近分叉处最大 0.206 mm（开始转向 155）。",
        ],
    }
    (out / "reference_path_validation.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({
        "reference_length_mm": result["reference_path"]["length_mm"],
        "kappa_max": result["reference_path"]["kappa_max_1_per_mm"],
        "junction_arc_mm": s_j,
        "prefix_max_dev_mm": result["prefix_deviation_vs_branch_1_path_mm"]["max"],
        "prefix_max_dev_0_60mm": result["prefix_deviation_vs_branch_1_path_mm"]["max_0_to_60mm"],
        "nearest_branch_sequence": result["nearest_branch_sequence_0_75mm"],
        "wall_min_0_75mm": wall["min_signed_clearance_mm"],
    }, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
