"""06: 历史 branch_37 轨迹接触点的碰撞三角形尺度（B 类离散效应量化）。

对每帧取距管壁最近的器械节点，记录其最近碰撞三角形的边长/面积/相邻面夹角。
输出: results/contact_triangle_scale.json
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gbcommon as gb

OUT = gb.OUT_DIR / "results"
CACHE = Path("/tmp/gb_cache")
TRAJ = [
    ("pc_a_3mm", "diagnostics/branch37_postentry_pulse_completion/trajectories/pc_a_3mm.npz"),
    ("pc_b_3mm", "diagnostics/branch37_postentry_pulse_completion/trajectories/pc_b_3mm.npz"),
    ("val_train_a_3mm", "diagnostics/branch37_postentry_final_validation/validated_trajectories/val_train_a_3mm.npz"),
    ("e1_a_41mm", "diagnostics/branch37_postentry_final_validation/e1_trajectories/e1_a_41mm.npz"),
]


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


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
    coll = np.load(CACHE / "collision_obj.npz")
    Vc, Fc = coll["V"].astype(np.float64), coll["F"]
    q = gb.SurfaceQuery(Vc, Fc, "coll")
    tri = Vc[Fc]
    edges = np.stack([np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1),
                      np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1),
                      np.linalg.norm(tri[:, 0] - tri[:, 2], axis=1)], 1)
    max_edge = edges.max(1)
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    dih = face_max_dihedral(Vc, Fc)
    log("face metrics ready")

    out = {}
    all_edge, all_dih, all_area = [], [], []
    for name, rel in TRAJ:
        d = np.load(gb.ROOT / "endovascular" / rel, allow_pickle=True)
        dof = d["dof"]
        per = []
        for t in range(len(dof)):
            P = dof[t]
            Q, dist, cid = q.closest(P)
            k = int(np.argmin(dist))
            c = int(cid[k])
            per.append((float(dist[k]), float(max_edge[c]), float(area[c]), float(dih[c])))
        a = np.array(per)
        out[name] = {
            "n_frames": int(len(a)),
            "min_gap_mm": float(a[:, 0].min()),
            "closest_tri_max_edge_mm": {
                "p50": float(np.percentile(a[:, 1], 50)),
                "p95": float(np.percentile(a[:, 1], 95)),
                "max": float(a[:, 1].max()),
            },
            "closest_tri_max_adjacent_dihedral_deg": {
                "p50": float(np.percentile(a[:, 3], 50)),
                "p95": float(np.percentile(a[:, 3], 95)),
                "max": float(a[:, 3].max()),
            },
        }
        all_edge.append(a[:, 1]); all_dih.append(a[:, 3]); all_area.append(a[:, 2])
        log(f"{name}: tri_edge p50 {np.percentile(a[:,1],50):.3f} p95 {np.percentile(a[:,1],95):.3f} "
            f"dihedral p95 {np.percentile(a[:,3],95):.1f}")

    e = np.concatenate(all_edge); dh = np.concatenate(all_dih); ar = np.concatenate(all_area)
    out["ALL"] = {
        "n_frames": int(len(e)),
        "closest_tri_max_edge_mm": {"p50": float(np.percentile(e, 50)), "p95": float(np.percentile(e, 95)),
                                     "p99": float(np.percentile(e, 99)), "max": float(e.max())},
        "closest_tri_max_adjacent_dihedral_deg": {"p50": float(np.percentile(dh, 50)),
                                                   "p95": float(np.percentile(dh, 95)),
                                                   "max": float(dh.max())},
        "frac_contact_edge_gt_wire_diameter_0p203": float((e > 0.203).mean()),
        "frac_contact_edge_gt_catheter_diameter_0p50": float((e > 0.50).mean()),
        "frac_contact_dihedral_gt_20deg": float((dh > 20).mean()),
        "reference": {
            "wire_tip_diameter_mm": 0.203,
            "wire_proximal_diameter_mm": 0.305,
            "catheter_tip_diameter_mm": 0.50,
            "catheter_proximal_diameter_mm": 0.90,
            "instrument_collis_point_spacing_mm": 0.5,
            "lmd_contact_distance_mm": 0.15,
        },
    }
    with open(OUT / "contact_triangle_scale.json", "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2, ensure_ascii=False)
    log("done")


if __name__ == "__main__":
    main()
