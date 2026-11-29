"""冻结 V3 的 8 个同起点短查询（10–30 mm），并输出 query_manifest.csv。

规则（在正式规划与物理运行前固定）：
  * 唯一起点 S：ICA 终末段 branch 1 上、沿分支距 node 3（ICA 终末三分叉）8.0 mm；
  * 8 个目标点仅由中心线几何 + 分支序列 + 弧长确定，与任何规划/物理结果无关；
  * 覆盖：1–3 次分岔、5 mm 窗口曲率 0.33–0.96 /mm、血管半径 0.65–0.80 mm；
  * 冻结后写入 query_manifest.csv（含 hash），后续所有方法共用 S/G 与同一解剖参考路线。

输出：
  paths/centerline_route_<qid>.npy   （mm，0.1 mm 重采样，共同解剖参考路线）
  query_manifest.csv / .json
"""
from __future__ import annotations

import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

CASE = Path("/data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
PATHS = OUT / "paths"

S_BRANCH = 1
S_NODE = 3
S_OFFSET_MM = 8.0
STEP_MM = 0.1

# (query_id, branch_seq, target_len_mm, geometry_class)
SELECTION = [
    ("Q1_b155_12", [155], 12.0, "normal_curve_wide"),
    ("Q2_b156_18", [156], 18.0, "wide_low_curvature"),
    ("Q3_96_22", [155, 96], 22.0, "low_curvature_two_junction"),
    ("Q4_154_18", [155, 154], 18.0, "high_curvature"),
    ("Q5_48_26", [156, 48], 26.0, "junction_to_narrow_65um"),
    ("Q6_153_26", [156, 153], 26.0, "narrow_65um"),
    ("Q7_24_26", [155, 96, 24], 26.0, "three_junction_low_curvature"),
    ("Q8_131_26", [155, 154, 131], 26.0, "three_junction_high_curvature"),
]


def load():
    g = json.load(open(CASE / "centerline_graph.json", encoding="utf-8"))
    P = np.asarray(g["points"], float) * 1000.0
    rad = np.asarray(g["point_radius_m"], float) * 1000.0
    esdf = np.asarray(g["point_esdf_signed_mm"], float)
    br = {}
    for b in g["branches"]:
        br[int(b["branch_id"])] = {
            "pid": np.asarray(b["point_indices"], int),
            "u": int(b["u_node"]), "v": int(b["v_node"]),
            "len": float(b["length_mm"]),
        }
    nodes = {int(t["node_id"]): t for t in g["topo_nodes"]}
    inc = {}
    for bid, b in br.items():
        inc.setdefault(b["u"], []).append(bid)
        inc.setdefault(b["v"], []).append(bid)
    return g, P, rad, esdf, br, nodes, inc


def poly(P, br, bid, from_node):
    pids = br[bid]["pid"] if br[bid]["u"] == from_node else br[bid]["pid"][::-1]
    pts = P[pids]
    # 端点对齐 from_node 的实际位置：图上首点即该节点
    return pts


def other(br, bid, node):
    return br[bid]["v"] if br[bid]["u"] == node else br[bid]["u"]


def kappa_win(P_mm, win_mm=5.0, step_mm=0.25):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_mm, axis=0), axis=1))])
    L = float(s[-1])
    if L < win_mm + step_mm:
        return np.zeros(1)
    n = max(3, int(round(L / step_mm)) + 1)
    q = np.linspace(0, L, n)
    Q = np.stack([np.interp(q, s, P_mm[:, i]) for i in range(3)], axis=1)
    T = np.diff(Q, axis=0)
    T /= np.maximum(np.linalg.norm(T, axis=1, keepdims=True), 1e-12)
    ang = np.arccos(np.clip(np.sum(T[:-1] * T[1:], axis=1), -1, 1))
    cum = np.concatenate([[0.0], np.cumsum(ang)])
    mid = 0.5 * (q[1:-1] + q[2:])
    vals = []
    for c in np.arange(win_mm * 0.5, L - win_mm * 0.5, 1.0):
        i0 = int(np.searchsorted(mid, c - win_mm * 0.5, "left"))
        i1 = int(np.searchsorted(mid, c + win_mm * 0.5, "right"))
        if i1 > i0:
            vals.append((cum[i1] - cum[i0]) / win_mm)
    return np.asarray(vals) if vals else np.zeros(1)


def resample(P_mm, step_mm=STEP_MM):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_mm, axis=0), axis=1))])
    L = float(s[-1])
    n = max(2, int(round(L / step_mm)) + 1)
    q = np.linspace(0, L, n)
    Q = np.stack([np.interp(q, s, P_mm[:, i]) for i in range(3)], axis=1)
    Q[0], Q[-1] = P_mm[0], P_mm[-1]
    return Q, q


def main() -> int:
    g, P, rad, esdf, br, nodes, inc = load()
    tree = cKDTree(P)

    pS = poly(P, br, S_BRANCH, S_NODE)  # node3 -> node2 方向
    sS = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pS, axis=0), axis=1))])
    S = np.array([np.interp(S_OFFSET_MM, sS, pS[:, i]) for i in range(3)])
    _, si = tree.query(S)
    r_S = float(rad[si])
    assert r_S >= 0.8, f"S 半径过小: {r_S}"

    PATHS.mkdir(parents=True, exist_ok=True)
    rows = []
    for qid, seq, target, gclass in SELECTION:
        # 从 S 到 node3 的近端段（pS 由 node3 指向 S，需反向）
        prefix = pS[sS <= S_OFFSET_MM + 1e-9][::-1]
        cur = S_NODE
        full = prefix.copy()
        ok = True
        for bid in seq:
            if bid not in inc.get(cur, []):
                ok = False
                break
            p = poly(P, br, bid, cur)
            full = np.vstack([full, p[1:]])
            cur = other(br, bid, cur)
        if not ok:
            raise RuntimeError(f"{qid}: 分支序列与拓扑不连通: {seq}")
        s_full = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(full, axis=0), axis=1))])
        if s_full[-1] + 1e-6 < target:
            raise RuntimeError(f"{qid}: 分支序列长度 {s_full[-1]:.2f} < 目标 {target}")
        G = np.array([np.interp(target, s_full, full[:, i]) for i in range(3)])
        route = full[s_full <= target + 1e-9]
        route = np.vstack([route, G[None, :]])
        _, gi = tree.query(G)
        _, ri = tree.query(route)
        Q, q = resample(route)
        kw = kappa_win(route)
        np.save(PATHS / f"centerline_route_{qid}.npy", Q.astype(np.float32))
        rows.append({
            "query_id": qid,
            "start_mm": [round(float(v), 4) for v in S],
            "goal_mm": [round(float(v), 4) for v in G],
            "branch_sequence": "->".join(str(b) for b in seq),
            "n_main_bifurcation": int(len(seq)),
            "centerline_length_mm": round(float(q[-1]), 3),
            "start_radius_mm": round(r_S, 3),
            "route_radius_min_mm": round(float(rad[ri].min()), 3),
            "route_radius_mean_mm": round(float(rad[ri].mean()), 3),
            "goal_radius_mm": round(float(rad[gi]), 3),
            "route_esdf_min_mm": round(float(esdf[ri].min()), 3),
            "geom_class": gclass,
            "kappa5_max_1_per_mm": round(float(kw.max()), 4),
            "kappa5_mean_1_per_mm": round(float(kw.mean()), 4),
            "initial_xtip_mm": 0.1,
            "arrival_criterion": "tip_goal_dist<=2.0mm AND projected_route_progress>=0.90",
            "exec_budget": "max 30 env steps (0.1333 s each) AND wall clock <= 25 min",
            "route_file": f"paths/centerline_route_{qid}.npy",
            "route_sha256": hashlib.sha256((PATHS / f"centerline_route_{qid}.npy").read_bytes()).hexdigest()[:16],
        })

    man = {
        "generated": __import__("time").strftime("%Y-%m-%dT%H:%M:%S"),
        "selection_rule": "fixed start on ICA terminal branch 1 at 8.0 mm from node 3; "
                          "goals defined by (branch_seq, arclength) on the centerline graph only",
        "centerline_graph": str(CASE / "centerline_graph.json"),
        "centerline_graph_sha256": hashlib.sha256((CASE / "centerline_graph.json").read_bytes()).hexdigest(),
        "resample_step_mm": STEP_MM,
        "n_queries": len(rows),
        "queries": rows,
    }
    with open(OUT / "query_manifest.json", "w", encoding="utf-8") as f:
        json.dump(man, f, ensure_ascii=False, indent=1)
    with open(OUT / "query_manifest.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print(f"S = {np.round(S, 3).tolist()}  r_S={r_S:.3f} mm")
    for r in rows:
        print(f"{r['query_id']:12s} G={r['goal_mm']} L={r['centerline_length_mm']:6.2f} "
              f"seq={r['branch_sequence']:14s} nj={r['n_main_bifurcation']} "
              f"rmin={r['route_radius_min_mm']:.2f} rmean={r['route_radius_mean_mm']:.2f} "
              f"k5max={r['kappa5_max_1_per_mm']:.3f} k5mean={r['kappa5_mean_1_per_mm']:.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
