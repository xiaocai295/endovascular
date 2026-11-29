"""V3 查询筛选前置扫描（branch-level 拓扑）：枚举候选起点与 10–30 mm 短路线。

只读取中心线图（branches / topo_nodes / junctions / point_radius_m），不读取任何
CA-DFR 路径或物理执行结果，保证目标点选择与规划/执行表现无关。

输出：
  results/graph_scan_junctions.csv  按分叉点汇总其各下游分支的几何
  results/graph_scan_routes.csv     逐（起点,目标）候选路线几何
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

CASE = Path("/data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "results"

STEP_MM = 0.1


def load():
    g = json.load(open(CASE / "centerline_graph.json", encoding="utf-8"))
    P = np.asarray(g["points"], float) * 1000.0  # mm
    rad = np.asarray(g["point_radius_m"], float) * 1000.0
    esdf = np.asarray(g["point_esdf_signed_mm"], float)
    branches = {}
    for b in g["branches"]:
        branches[int(b["branch_id"])] = {
            "pid": np.asarray(b["point_indices"], int),
            "u": int(b["u_node"]), "v": int(b["v_node"]),
            "len": float(b["length_mm"]),
            "r_mean": float(b["radius_stats"]["mean_m"]) * 1000.0,
            "r_min": float(b["radius_stats"]["min_m"]) * 1000.0,
            "k_max": float(b["curvature_stats"]["max_1_per_m"]) / 1000.0,
        }
    nodes = {int(t["node_id"]): t for t in g["topo_nodes"]}
    incident = {}
    for bid, b in branches.items():
        incident.setdefault(b["u"], []).append(bid)
        incident.setdefault(b["v"], []).append(bid)
    return g, P, rad, esdf, branches, nodes, incident


def branch_polyline(branches, P, bid, start_from_u=True):
    pids = branches[bid]["pid"]
    pts = P[pids]
    if not start_from_u:
        pts = pts[::-1]
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    return pts, s, pids if start_from_u else pids[::-1]


def interpolate(pts, s, dist_mm):
    d = min(max(dist_mm, 0.0), s[-1])
    return np.array([np.interp(d, s, pts[:, i]) for i in range(3)])


def resample(P_mm, step=STEP_MM):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_mm, axis=0), axis=1))])
    L = float(s[-1])
    n = max(3, int(round(L / step)) + 1)
    q = np.linspace(0.0, L, n)
    Q = np.stack([np.interp(q, s, P_mm[:, i]) for i in range(3)], axis=1)
    return Q, q


def kappa_angle(P_mm):
    xyz = np.asarray(P_mm, float) / 1000.0
    if xyz.shape[0] < 3:
        return np.zeros(max(1, xyz.shape[0]))
    e0 = xyz[1:-1] - xyz[:-2]
    e1 = xyz[2:] - xyz[1:-1]
    n0 = np.linalg.norm(e0, axis=1)
    n1 = np.linalg.norm(e1, axis=1)
    u0 = e0 / np.maximum(n0, 1e-12)[:, None]
    u1 = e1 / np.maximum(n1, 1e-12)[:, None]
    ang = np.arccos(np.clip(np.sum(u0 * u1, axis=1), -1.0, 1.0))
    ds = 0.5 * (n0 + n1)
    k = np.zeros(xyz.shape[0])
    k[1:-1] = ang / np.maximum(ds, 1e-12) / 1e3
    k[0], k[-1] = k[1], k[-2]
    return k


def radius_along(pts, rad, P):
    """沿 polyline 取最近中心线点的半径（中心线点距≈0.1mm，足够）。"""
    from scipy.spatial import cKDTree
    tree = cKDTree(P)
    _, idx = tree.query(pts)
    return rad[idx]


def main() -> int:
    g, P, rad, esdf, branches, nodes, incident = load()
    uid2node = {int(n["rep_pid"]): nid for nid, n in nodes.items()}
    rows, routes = [], []

    # 候选起点：分叉点 + 其每个 incident 分支上距分叉 3 mm 的点
    for j in g["junctions"]:
        jnode = int(j["topo_node_id"])
        if len(incident.get(jnode, [])) < 3:
            continue
        for b0 in incident[jnode]:
            b = branches[b0]
            from_u = (b["u"] == jnode)
            pts, s, _ = branch_polyline(branches, P, b0, start_from_u=from_u)
            if s[-1] < 3.0:
                continue
            S = interpolate(pts, s, 3.0)
            s_ridx = int(np.argmin(np.linalg.norm(P - S, axis=1)))
            if rad[s_ridx] < 0.9:
                continue
            # 从 S 往分叉方向（即剩余 b0 段）+ 分叉后其它分支延伸
            downstream = [b1 for b1 in incident[jnode] if b1 != b0]
            for b1 in downstream:
                b1d = branches[b1]
                from_u1 = (b1d["u"] == jnode)
                p1, s1, _ = branch_polyline(branches, P, b1, start_from_u=from_u1)
                # S -> 分叉剩余长度
                seg0 = s[-1] - 3.0
                total_avail = seg0 + s1[-1]
                if total_avail < 10.0:
                    continue
                for target in (12.0, 18.0, 24.0, 30.0):
                    if total_avail < target:
                        continue
                    take = target - seg0
                    p1i = interpolate(p1, s1, take)
                    path = np.vstack([S[None, :], pts[-1][None, :], p1[s1 <= take][None, :] if False else p1[:max(2, np.searchsorted(s1, take))], p1i[None, :]])
                    # 去重相邻重复点
                    keep = np.concatenate([[True], np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-6])
                    path = path[keep]
                    Q, q = resample(path)
                    k = kappa_angle(Q)
                    rr = radius_along(Q, rad, P)
                    routes.append({
                        "j_node": jnode, "start_branch": b0, "first_branch": b1,
                        "target_len_mm": target,
                        "len_mm": round(float(q[-1]), 3),
                        "kappa_max": round(float(k.max()), 4),
                        "kappa_p95": round(float(np.percentile(k, 95)), 4),
                        "r_min_mm": round(float(rr.min()), 3),
                        "r_mean_mm": round(float(rr.mean()), 3),
                        "start_xyz_mm": [round(float(v), 3) for v in S],
                        "goal_xyz_mm": [round(float(v), 3) for v in p1i],
                        "b1_r_mean": round(b1d["r_mean"], 3),
                        "b1_r_min": round(b1d["r_min"], 3),
                    })
        rows.append({
            "j_node": jnode, "j_pid": int(nodes[jnode]["rep_pid"]),
            "j_xyz_mm": [round(float(v), 3) for v in (np.asarray(nodes[jnode]["center_xyz_m"], float) * 1000.0)],
            "j_radius_mm": round(float(rad[int(nodes[jnode]["rep_pid"])]), 3),
            "incident_branches": incident[jnode],
            "branch_r_mean": [round(branches[b]["r_mean"], 3) for b in incident[jnode]],
            "branch_len_mm": [round(branches[b]["len"], 1) for b in incident[jnode]],
        })

    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / "graph_scan_junctions.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    with open(OUT / "graph_scan_routes.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(routes[0].keys()))
        w.writeheader()
        w.writerows(routes)
    print(f"junctions: {len(rows)}  routes: {len(routes)}")

    # 概览：每个起点（j_node, start_branch）可覆盖多少个不同首分支
    by_start = {}
    for rt in routes:
        by_start.setdefault((rt["j_node"], rt["start_branch"]), []).append(rt)
    cand = []
    for key, rs in by_start.items():
        fb = sorted({x["first_branch"] for x in rs})
        if len(fb) < 2:
            continue
        cand.append((len(fb), key, fb, rs))
    cand.sort(key=lambda x: -x[0])
    for nfb, key, fb, rs in cand[:25]:
        rmin = min(x["r_min_mm"] for x in rs)
        kmax = max(x["kappa_max"] for x in rs)
        kmin = min(x["kappa_max"] for x in rs)
        print(f"start J{key[0]} b{key[1]}: n_first={nfb} r_min={rmin:.2f} kappa=[{kmin:.2f},{kmax:.2f}] "
              f"S={rs[0]['start_xyz_mm']} fb={fb}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
