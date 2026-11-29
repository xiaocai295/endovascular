"""三臂路径几何指标表（Coarse / Fixed-LTTO / CA-DFR），26 条分支 × 3 臂。

指标口径：
  * 长度：折线弧长（mm）
  * kappa_max / p95 / p99：三点外接圆曲率（与 CA-DFR 原 physical_validation 同一工具：
    vascular_navigation/core/ltto_costs.estimate_R_kappa；单位 1/mm）
  * wall_min / wall_mean：到 SOFA 实际使用的脑血管碰撞网格（cerebral_collision.obj）的
    有符号最近距离（mm，腔内为正）——与物理侧同一网格
  * obs_min：到 69 个规划虚拟障碍物球面的最小距离（mm）；SOFA 场景中不存在对应几何
  * route：最近中心线分支序列（零长度标签会重复出现）
  * dev_*：与 coarse 的逐点最近距离（mm）
输出：results/geometry_three_arms.csv / .json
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
FIXED_DIR = OUT / "paths"


def arclen(P):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])


def kappa_three_point(P_mm):
    """逐字复制 ltto_costs.estimate_R_kappa 的三点外接圆；输入 mm，返回 1/mm。"""
    pts = np.asarray(P_mm / 1000.0, dtype=np.float64)  # 原工具以 m 为输入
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


def dense(P, step=0.05):
    s = arclen(P)
    ss = np.arange(0.0, s[-1], step)
    return np.stack([np.interp(ss, s, P[:, i]) for i in range(3)], axis=1), ss


def main() -> int:
    man = json.load(open(CADFR_DIR / "manifest.json", encoding="utf-8"))
    entries = [e for e in man["paths"] if e.get("status") == "ok"]
    branches = [e["branch"] for e in entries]
    # CA-DFR 臂严格使用 manifest 的 out 字段（= 端侧实际加载的 _smoothed.npy），
    # 不使用 raw LTTO（brain_branch_X.npy）——后者是平滑前结果。
    cadfr_out = {e["branch"]: e["out"] for e in entries}

    saf = VesselSafety(MESH)
    print(f"collision faces = {saf.n_faces}", flush=True)

    obs_yaml = yaml.safe_load(open(VN / "data/processed/brain/obstacles.yaml", encoding="utf-8"))
    obs_c = np.array([o["center_m"] for o in obs_yaml["obstacles"]], float) * 1000.0
    obs_r = np.array([o.get("radius_mm", 0.0) for o in obs_yaml["obstacles"]], float)
    obs_tree = cKDTree(obs_c)

    bj = json.load(open(ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json",
                        encoding="utf-8"))
    pts, names = [], []
    for b in bj["branches"]:
        C = np.asarray(b["coordinates"], float)
        pts.append(C)
        names += [b["name"].replace("brain_branch_", "")] * len(C)
    tree = cKDTree(np.vstack(pts))
    names = np.asarray(names)

    def route(P):
        _, idx = tree.query(P)
        seq = [names[idx[0]]]
        for n in names[idx[1:]]:
            if n != seq[-1]:
                seq.append(n)
        return "->".join(seq)

    rows = []
    for b in branches:
        arms = {
            "coarse": COARSE_DIR / f"{b}_coarse.npy",
            "fixed": FIXED_DIR / f"{b}_fixed_ltto.npy",
            "cadfr": ENDO / cadfr_out[b],
        }
        paths = {}
        for arm, f in arms.items():
            if not Path(f).exists():
                raise FileNotFoundError(f"{arm} 缺失: {f}")
            P = np.load(f).astype(np.float64) * 1000.0  # m -> mm
            paths[arm] = P
        dcoarse, _ = dense(paths["coarse"])
        tcoarse = cKDTree(dcoarse)
        for arm, P in paths.items():
            s = arclen(P)
            k = kappa_three_point(P)
            sd = saf.query.signed_clearance(P)
            d_obs, i_obs = obs_tree.query(P)
            obs_clear = float(np.min(d_obs - obs_r[i_obs]))
            dev, _ = tcoarse.query(P)
            rows.append({
                "branch": b, "arm": arm, "n_points": int(len(P)),
                "length_mm": round(float(s[-1]), 4),
                "kappa_max_1_per_mm": round(float(k.max()), 6),
                "kappa_p99_1_per_mm": round(float(np.percentile(k, 99)), 6),
                "kappa_p95_1_per_mm": round(float(np.percentile(k, 95)), 6),
                "kappa_mean_1_per_mm": round(float(k.mean()), 6),
                "wall_min_mm": round(float(sd.min()), 4),
                "wall_mean_mm": round(float(sd.mean()), 4),
                "obs_min_mm": round(obs_clear, 4),
                "dev_from_coarse_mean_mm": round(float(dev.mean()), 4),
                "dev_from_coarse_max_mm": round(float(dev.max()), 4),
                "route": route(P),
                "start_mm": [round(float(v), 4) for v in P[0]],
                "goal_mm": [round(float(v), 4) for v in P[-1]],
                "kappa_ok_1p5": bool(k.max() <= 1.5),
                "wall_ok_0p2": bool(sd.min() >= 0.2),
            })
            print(f"{b:18s} {arm:6s} L={s[-1]:7.2f} kmax={k.max():6.3f} "
                  f"p99={np.percentile(k, 99):6.3f} wall={sd.min():+.3f} obs={obs_clear:+.3f} "
                  f"dev={dev.max():.3f}", flush=True)

    with open(OUT / "results/geometry_three_arms.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    (OUT / "results/geometry_three_arms.json").write_text(
        json.dumps({"generated": __import__("time").strftime("%Y-%m-%dT%H:%M:%S"),
                    "mesh": str(MESH), "mesh_faces": int(saf.n_faces),
                    "obstacles": int(len(obs_c)), "rows": rows},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
