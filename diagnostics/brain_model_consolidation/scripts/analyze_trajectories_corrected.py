"""修正版历史轨迹审计。

修正上一轮 03_trajectory_gap.py 的四个问题：
1) 不再用 (s_r>0)&(s_c>0) 过滤节点，单独统计内外分类不一致与已出壁节点；
2) 同时给出中心线节点壁距与基于冻结半径配置的"实体表面间隙"；
3) 帧数覆盖全部 6 条轨迹（1204 帧）；
4) 接触三角形尺度也覆盖全部轨迹。

半径归属依据 branch37_scripted_feasibility/config_frozen.json：
  wire:  radius_extremity=0.1015 (tip 2.513mm/4 beams), radius=0.1525 (179 beams)
  cath:  radius_extremity=0.25   (tip 2.513mm/4 beams), radius=0.45   (179 beams)
  combined beam 节点顺序: dof[0]=wire tip, dof[183]=wire proximal/cath tip, dof[366]=cath proximal
"""
from __future__ import annotations

import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "brain_geometry_baseline/scripts"))
import gbcommon as gb

OUT = Path(__file__).resolve().parents[1] / "results"
OUT.mkdir(parents=True, exist_ok=True)
CACHE = Path("/tmp/gb_cache")

TRAJ = [
    ("pc_a_3mm", "diagnostics/branch37_postentry_pulse_completion/trajectories/pc_a_3mm.npz"),
    ("pc_b_3mm", "diagnostics/branch37_postentry_pulse_completion/trajectories/pc_b_3mm.npz"),
    ("val_train_a_3mm", "diagnostics/branch37_postentry_final_validation/validated_trajectories/val_train_a_3mm.npz"),
    ("val_train_b_3mm", "diagnostics/branch37_postentry_final_validation/validated_trajectories/val_train_b_3mm.npz"),
    ("e1_a_41mm", "diagnostics/branch37_postentry_final_validation/e1_trajectories/e1_a_41mm.npz"),
    ("e2_pulse_a_01_late", "diagnostics/branch37_postentry_final_validation/e2_trajectories/e2_pulse_a_01_late.npz"),
]

TIP_LEN = 2.51327412287185
STRAIGHT_LEN = 297.48672587712815
N_TIP = 4
N_STRAIGHT = 179
WIRE_NODES = 184  # 0..183
CATH_START = 183


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


def material_arc(n_nodes_per_device: int) -> np.ndarray:
    """从远端尖端起的材料弧长 (mm)，节点 0 = 尖端。"""
    s = [0.0]
    for j in range(n_nodes_per_device - 1):
        s.append(s[-1] + (TIP_LEN / N_TIP if j < N_TIP else STRAIGHT_LEN / N_STRAIGHT))
    return np.asarray(s)


def radii_for(n_nodes: int, r_tip: float, r_straight: float) -> tuple[np.ndarray, np.ndarray]:
    """返回 (node_radius, beam_max_radius)；node 半径在 tip/straight 边界取较大值。"""
    node_r = np.full(n_nodes, r_straight)
    node_r[: N_TIP + 1] = r_tip          # 0..4
    beam_r = np.full(n_nodes - 1, r_straight)
    beam_r[:N_TIP] = r_tip               # beam 0..3
    # 节点半径取相邻 beam 的较大者（保守）
    node_conservative = np.array(
        [max(beam_r[max(0, i - 1)], beam_r[min(len(beam_r) - 1, i)]) for i in range(n_nodes)]
    )
    return node_r, node_conservative


def face_max_dihedral(V, F):
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30)
    lo = np.concatenate([F[:, 0], F[:, 1], F[:, 2]])
    hi = np.concatenate([F[:, 1], F[:, 2], F[:, 0]])
    key = np.minimum(lo, hi).astype(np.int64) * len(V) + np.maximum(lo, hi)
    owner = np.tile(np.arange(len(F)), 3)
    order = np.argsort(key, kind="stable")
    ks, os_ = key[order], owner[order]
    same = ks[1:] == ks[:-1]
    a, b = os_[:-1][same], os_[1:][same]
    ang = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", n[a], n[b]), -1, 1)))
    mx = np.zeros(len(F))
    np.maximum.at(mx, a, ang)
    np.maximum.at(mx, b, ang)
    return mx


def main():
    raw = np.load(CACHE / "raw_welded.npz")
    coll = np.load(CACHE / "collision_obj.npz")
    q_raw = gb.SurfaceQuery(raw["V"], raw["F"], "raw")
    q_col = gb.SurfaceQuery(coll["V"], coll["F"], "coll")

    Vc, Fc = coll["V"].astype(np.float64), coll["F"]
    tri = Vc[Fc]
    edges = np.stack([np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1),
                      np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1),
                      np.linalg.norm(tri[:, 0] - tri[:, 2], axis=1)], 1)
    max_edge = edges.max(1)
    dih = face_max_dihedral(Vc, Fc)
    log("queries + face metrics ready")

    s_wire = material_arc(WIRE_NODES)              # 0..183
    s_cath = material_arc(WIRE_NODES)              # 0..183 for cath local index
    wire_node_r, wire_node_r_cons = radii_for(WIRE_NODES, 0.1015, 0.1525)
    cath_node_r, cath_node_r_cons = radii_for(WIRE_NODES, 0.25, 0.45)

    summary = {}
    frames_rows = []
    contact_edge, contact_dih = [], []
    total_frames = 0

    for name, rel in TRAJ:
        d = np.load(gb.ROOT / "endovascular" / rel, allow_pickle=True)
        dof = d["dof"]
        T = len(dof)
        total_frames += T
        counts = dict(both_in=0, both_out=0, raw_in_coll_out=0, raw_out_coll_in=0,
                      raw_wall_exit=0, coll_wall_exit=0, n_nodes=0)
        solid = []
        mismatch_frames = 0
        for t in range(T):
            P = dof[t]
            s_r = q_raw.signed_distance(P)
            s_c = q_col.signed_distance(P)
            counts["n_nodes"] += len(P)
            counts["both_in"] += int(((s_r > 0) & (s_c > 0)).sum())
            counts["both_out"] += int(((s_r <= 0) & (s_c <= 0)).sum())
            counts["raw_in_coll_out"] += int(((s_r > 0) & (s_c <= 0)).sum())
            counts["raw_out_coll_in"] += int(((s_r <= 0) & (s_c > 0)).sum())
            counts["raw_wall_exit"] += int((s_r < -0.02).sum())
            counts["coll_wall_exit"] += int((s_c < -0.02).sum())
            if ((s_r > 0) != (s_c > 0)).any():
                mismatch_frames += 1

            ins_w, ins_c = float(d["ins"][t][0]), float(d["ins"][t][1])
            # 实体间隙：只统计已插入的活动节点（材料弧长 <= 插入量）
            wire_active = s_wire <= ins_w + 1e-9
            cath_active = (s_cath <= ins_c + 1e-9)
            gap_w = s_r[:WIRE_NODES][wire_active] - wire_node_r[wire_active]
            gap_c_r = s_r[CATH_START:][cath_active] - cath_node_r[cath_active]
            gap_c_c = s_c[CATH_START:][cath_active] - cath_node_r[cath_active]
            gap_all_raw = np.concatenate([gap_w, gap_c_r])
            gap_all_coll = np.concatenate([s_c[:WIRE_NODES][wire_active] - wire_node_r[wire_active],
                                           gap_c_c])
            if len(gap_all_raw):
                solid.append((t, float(gap_all_raw.min()), float(gap_all_coll.min())))
            # 接触三角形（距碰撞网格最近的节点）
            _, dist, cid = q_col.closest(P)
            k = int(np.argmin(dist))
            contact_edge.append(float(max_edge[cid[k]]))
            contact_dih.append(float(dih[cid[k]]))

        a = np.asarray(solid) if solid else np.zeros((0, 3))
        summary[name] = {
            "frames": int(T),
            "nodes_per_frame": int(dof.shape[1]),
            "classification_counts": counts,
            "frames_with_any_mismatch": int(mismatch_frames),
            "solid_gap_centerline_minus_radius": {
                "n_frames": int(len(a)),
                "min_gap_raw_mm": float(a[:, 1].min()) if len(a) else None,
                "min_gap_coll_mm": float(a[:, 2].min()) if len(a) else None,
                "frame_min_gap_raw_median_mm": float(np.median(a[:, 1])) if len(a) else None,
                "frame_min_gap_coll_median_mm": float(np.median(a[:, 2])) if len(a) else None,
                "max_frame_delta_mm": float(np.abs(a[:, 2] - a[:, 1]).max()) if len(a) else None,
            },
        }
        log(f"{name}: T={T} mismatch_frames={mismatch_frames} "
            f"solid_raw_min={a[:,1].min() if len(a) else float('nan'):.4f} "
            f"solid_coll_min={a[:,2].min() if len(a) else float('nan'):.4f}")

    ce = np.asarray(contact_edge)
    cd = np.asarray(contact_dih)
    summary["ALL"] = {
        "n_trajectories": len(TRAJ),
        "n_frames_total": int(total_frames),
        "contact_tri_max_edge_mm": {
            "p50": float(np.percentile(ce, 50)), "p95": float(np.percentile(ce, 95)),
            "p99": float(np.percentile(ce, 99)), "max": float(ce.max()),
        },
        "contact_tri_max_adjacent_dihedral_deg": {
            "p50": float(np.percentile(cd, 50)), "p95": float(np.percentile(cd, 95)),
            "max": float(cd.max()),
        },
        "frac_contact_edge_gt_wire_diameter_0p203": float((ce > 0.203).mean()),
        "frac_contact_edge_gt_catheter_diameter_0p50": float((ce > 0.50).mean()),
    }

    with open(OUT / "trajectory_gap_corrected.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    log("done")


if __name__ == "__main__":
    main()
