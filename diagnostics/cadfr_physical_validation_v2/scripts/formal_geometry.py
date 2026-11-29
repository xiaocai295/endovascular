"""按论文正式几何评价协议重算 26 条路径（Coarse / Fixed-LTTO / CA-DFR）。

协议（与 kappa_p95 统计严格区分）：
  1. 端点保持的 0.100 mm 弧长重采样（n = round(L/0.1)+1；最后一段 ≤0.1 mm）；不做任何额外平滑
  2. kappa_max / kappa99 / kappa_p95：三点外接圆（ltto_costs.estimate_R_kappa，逐字复制）
  3. 最小壁面净空：SOFA 实际碰撞网格 cerebral_collision.obj 的有符号最近距离
  4. 最小虚拟障碍净空：obstacles.yaml 球面距离（仅规划侧，无物理对应）
  5. 正式可行性 = kappa_max≤1.5 AND wall≥0.2 AND obs≥0.2 AND 端点误差≤1mm AND 无重复点

CA-DFR 同时评估 raw LTTO（brain_branch_X.npy）与交付给仿真的 smoothed（manifest.out）。

输出：results/formal_geometry_26.csv / .json
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial import cKDTree

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
VN = Path("/data1/wangtao/lerobot_training/vascular_navigation")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
sys.path.insert(0, str(ENDO / "diagnostics/brain_navigation_physical_baseline/candidate_env"))
from vessel_safety import VesselSafety  # noqa: E402

MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
COARSE_DIR = ENDO / "data/ica_paths/brain"
CADFR_DIR = ENDO / "data/ica_paths/brain_ca_dfr"
FIXED_DIR = Path("/data1/wangtao/lerobot_training/endovascular/diagnostics/cadfr_physical_validation_v1/paths")
STEP_MM = 0.1


def arclen(P):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])


def resample_0p1(P):
    """端点保持的 0.1 mm 弧长重采样。返回 (Q, s)。"""
    P = np.asarray(P, float)
    s = arclen(P)
    L = float(s[-1])
    n = int(round(L / STEP_MM)) + 1
    ss = np.linspace(0.0, L, n)
    Q = np.stack([np.interp(ss, s, P[:, i]) for i in range(3)], axis=1)
    Q[0] = P[0]
    Q[-1] = P[-1]
    return Q, ss


def kappa_three_point(P_mm):
    pts = np.asarray(P_mm / 1000.0, dtype=np.float64)
    N = int(pts.shape[0])
    R = np.full((N,), np.inf, dtype=np.float64)
    if N < 3:
        return np.zeros(N)
    p0, p1, p2 = pts[:-2], pts[1:-1], pts[2:]
    v01, v12, v02 = p1 - p0, p2 - p1, p2 - p0
    a = np.linalg.norm(v01, axis=1)
    b = np.linalg.norm(v12, axis=1)
    c = np.linalg.norm(v02, axis=1)
    cr = np.linalg.norm(np.cross(v01, v02), axis=1)
    eps = 1e-9
    valid = (a > eps) & (b > eps) & (c > eps) & (cr > 1e-12)
    Ri = np.full((N - 2,), 1e6)
    Ri[valid] = (a * b * c)[valid] / np.maximum(2.0 * cr[valid], 1e-24)
    R[1:-1] = Ri
    R[0], R[-1] = R[1], R[-2]
    return 1.0 / np.maximum(R, 1e-12) / 1e3


def main() -> int:
    man = json.load(open(CADFR_DIR / "manifest.json", encoding="utf-8"))
    entries = [e for e in man["paths"] if e.get("status") == "ok"]
    saf = VesselSafety(MESH)
    print(f"collision mesh faces = {saf.n_faces}", flush=True)

    obs_yaml = yaml.safe_load(open(VN / "data/processed/brain/obstacles.yaml", encoding="utf-8"))
    obs_c = np.array([o["center_m"] for o in obs_yaml["obstacles"]], float) * 1000.0
    obs_r = np.array([o.get("radius_mm", 0.0) for o in obs_yaml["obstacles"]], float)
    obs_tree = cKDTree(obs_c)

    rows = []
    for e in entries:
        b = e["branch"]
        variants = {
            "coarse": COARSE_DIR / f"{b}_coarse.npy",
            "fixed": FIXED_DIR / f"{b}_fixed_ltto.npy",
            "cadfr_raw": ENDO / e["raw_ltto"],
            "cadfr_delivered": ENDO / e["out"],
        }
        for arm, f in variants.items():
            if not Path(f).exists():
                print(f"[MISSING] {arm} {f}", flush=True)
                continue
            P0 = np.load(f).astype(np.float64) * 1000.0
            Q, s = resample_0p1(P0)
            seg = np.linalg.norm(np.diff(Q, axis=0), axis=1)
            k = kappa_three_point(Q)
            sd = saf.query.signed_clearance(Q)
            d_obs, i_obs = obs_tree.query(Q)
            obs_clear = float(np.min(d_obs - obs_r[i_obs]))
            goal = np.asarray(e["goal_mm"], float)
            start = np.asarray([57.28, 86.30, 5.91], float)  # brain_assets manifest 插入点
            kappa_ok = bool(k.max() <= 1.5)
            wall_ok = bool(sd.min() >= 0.2)
            obs_ok = bool(obs_clear >= 0.2)
            end_ok = bool(np.linalg.norm(Q[-1] - goal) <= 1.0 and np.linalg.norm(Q[0] - start) <= 1.0)
            dup_ok = bool((seg < 1e-9).sum() == 0)
            rows.append({
                "branch": b, "variant": arm, "n_points_raw": int(len(P0)),
                "n_points_0p1mm": int(len(Q)),
                "length_mm": round(float(s[-1]), 4),
                "kappa_max_1_per_mm": round(float(k.max()), 6),
                "kappa_p99_1_per_mm": round(float(np.percentile(k, 99)), 6),
                "kappa_p95_1_per_mm": round(float(np.percentile(k, 95)), 6),
                "wall_min_mm": round(float(sd.min()), 4),
                "wall_mean_mm": round(float(sd.mean()), 4),
                "obs_min_mm": round(obs_clear, 4),
                "endpoint_ok": end_ok,
                "no_duplicate_points": dup_ok,
                "kappa_ok": kappa_ok, "wall_ok": wall_ok, "obs_ok": obs_ok,
                "formal_feasible": bool(kappa_ok and wall_ok and obs_ok and end_ok and dup_ok),
            })
            print(f"{b:18s} {arm:16s} L={s[-1]:7.2f} kmax={k.max():6.3f} "
                  f"k99={np.percentile(k, 99):6.3f} wall={sd.min():+.3f} obs={obs_clear:+.3f} "
                  f"-> {'PASS' if rows[-1]['formal_feasible'] else 'FAIL'}", flush=True)

    with open(OUT / "results/formal_geometry_26.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    summary = {}
    for arm in ("coarse", "fixed", "cadfr_raw", "cadfr_delivered"):
        sub = [r for r in rows if r["variant"] == arm]
        if not sub:
            continue
        summary[arm] = {
            "n": len(sub),
            "formal_feasible": int(sum(r["formal_feasible"] for r in sub)),
            "kappa_ok": int(sum(r["kappa_ok"] for r in sub)),
            "wall_ok": int(sum(r["wall_ok"] for r in sub)),
            "obs_ok": int(sum(r["obs_ok"] for r in sub)),
            "kappa_max_median": round(float(np.median([r["kappa_max_1_per_mm"] for r in sub])), 4),
            "kappa_max_worst": round(float(max(r["kappa_max_1_per_mm"] for r in sub)), 4),
            "kappa_p99_median": round(float(np.median([r["kappa_p99_1_per_mm"] for r in sub])), 4),
            "wall_min_median": round(float(np.median([r["wall_min_mm"] for r in sub])), 4),
            "wall_min_worst": round(float(min(r["wall_min_mm"] for r in sub)), 4),
            "obs_min_worst": round(float(min(r["obs_min_mm"] for r in sub)), 4),
        }
    meta = {
        "generated": __import__("time").strftime("%Y-%m-%dT%H:%M:%S"),
        "protocol": "endpoint-preserving 0.100 mm resample, no extra smoothing, "
                    "three-point circumradius kappa, signed clearance to collision mesh",
        "kappa_limit_1_per_mm": 1.5, "wall_min_mm": 0.2, "obs_min_mm": 0.2,
        "insertion_mm": [57.28, 86.30, 5.91],
        "collision_mesh": str(MESH), "collision_faces": int(saf.n_faces),
        "n_obstacles": int(len(obs_c)),
        "ca_dfr_manifest": str(CADFR_DIR / "manifest.json"),
        "summary": summary, "rows": rows,
    }
    (OUT / "results/formal_geometry_26.json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
