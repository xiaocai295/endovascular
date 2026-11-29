"""03: 已有 branch_37 轨迹在两套网格下的器械-管壁间隙差异（离线只读）。

不是重新仿真：轨迹由历史 SOFA 运行（当前 collision 网格）产生，
这里把同一组器械节点位置分别投影到原始 STL 与当前碰撞 OBJ 上，比较几何间隙。
"""
from __future__ import annotations

import csv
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
    ("val_train_b_3mm", "diagnostics/branch37_postentry_final_validation/validated_trajectories/val_train_b_3mm.npz"),
    ("e1_a_41mm", "diagnostics/branch37_postentry_final_validation/e1_trajectories/e1_a_41mm.npz"),
    ("e2_pulse_a_01_late", "diagnostics/branch37_postentry_final_validation/e2_trajectories/e2_pulse_a_01_late.npz"),
]


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def main():
    raw = np.load(CACHE / "raw_welded.npz")
    coll = np.load(CACHE / "collision_obj.npz")
    q_raw = gb.SurfaceQuery(raw["V"], raw["F"], "raw")
    q_col = gb.SurfaceQuery(coll["V"], coll["F"], "coll")
    log("queries ready")

    rows = []
    summary = {}
    for name, rel in TRAJ:
        p = gb.ROOT / "endovascular" / rel
        if not p.exists():
            log(f"SKIP {name}: not found")
            continue
        d = np.load(p, allow_pickle=True)
        dof = d["dof"]  # (T, N, 3) mm
        T, N, _ = dof.shape
        per_frame = []
        diffs = []
        for t in range(T):
            P = dof[t]
            s_r = q_raw.signed_distance(P)
            s_c = q_col.signed_distance(P)
            # 只统计真正在管腔内的节点（两套网格均判为腔内）
            m = (s_r > 0) & (s_c > 0)
            if not m.any():
                continue
            gap_r = s_r[m].min()
            gap_c = s_c[m].min()
            per_frame.append((t, int(m.sum()), float(gap_r), float(gap_c)))
            diffs.append(s_c[m] - s_r[m])
        if not per_frame:
            log(f"{name}: no inside nodes")
            continue
        arr = np.array(per_frame, dtype=float)
        dd = np.concatenate(diffs)
        summary[name] = {
            "n_frames": int(T),
            "n_nodes": int(N),
            "frames_with_inside_nodes": int(len(arr)),
            "min_gap_raw_mm": float(arr[:, 2].min()),
            "min_gap_coll_mm": float(arr[:, 3].min()),
            "median_frame_min_gap_raw_mm": float(np.median(arr[:, 2])),
            "median_frame_min_gap_coll_mm": float(np.median(arr[:, 3])),
            "max_frame_gap_delta_mm": float(np.abs(arr[:, 3] - arr[:, 2]).max()),
            "node_gap_delta_p50_mm": float(np.median(dd)),
            "node_gap_delta_p95_abs_mm": float(np.percentile(np.abs(dd), 95)),
            "node_gap_delta_max_abs_mm": float(np.abs(dd).max()),
        }
        for t, n_in, gr, gc in per_frame:
            rows.append({
                "trajectory": name, "frame": int(t), "n_inside_nodes": n_in,
                "min_gap_raw_mm": gr, "min_gap_coll_mm": gc,
                "delta_mm": gc - gr,
                "tip_x": float(d["tip"][t, 0]), "tip_y": float(d["tip"][t, 1]),
                "tip_z": float(d["tip"][t, 2]),
                "path_s": float(d["path_s"][t]),
            })
        log(f"{name}: frames={len(arr)} min_gap raw={arr[:,2].min():.4f} coll={arr[:,3].min():.4f} "
            f"delta p95|.|={np.percentile(np.abs(dd),95):.4f} max|.|={np.abs(dd).max():.4f}")

    with open(OUT / "trajectory_gap_comparison.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    with open(OUT / "trajectory_gap_summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    log("done")


if __name__ == "__main__":
    main()
