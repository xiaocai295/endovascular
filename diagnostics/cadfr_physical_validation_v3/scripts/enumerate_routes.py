"""枚举固定起点 S 的全部 10–30 mm 分支级路线（用于冻结 8 个目标点）。

仅使用中心线图几何，不读取任何规划/物理结果。
输出 results/route_enum_<SNAME>.csv
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

CASE = Path("/data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "results"

# 固定起点定义：位于 branch 1 上、距 node 3 沿分支 4 mm 处（近端 ICA 主干，r≈1.5 mm）
S_START_BRANCH = 1
S_START_NODE = 3
S_OFFSET_MM = 4.0


def load():
    g = json.load(open(CASE / "centerline_graph.json", encoding="utf-8"))
    P = np.asarray(g["points"], float) * 1000.0
    rad = np.asarray(g["point_radius_m"], float) * 1000.0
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
    return g, P, rad, br, nodes, inc


def branch_pts(P, br, bid, from_node):
    """返回从 from_node 端出发的分支 polyline（mm）。"""
    b = br[bid]
    pids = b["pid"] if b["u"] == from_node else b["pid"][::-1]
    pts = P[pids]
    # 保证首点接近 from_node
    if np.linalg.norm(pts[0] - np.asarray(P[br[bid]["pid"][0]])) > np.linalg.norm(pts[0] - np.asarray(P[br[bid]["pid"][-1]])):
        pass
    return pts


def other_node(br, bid, node):
    b = br[bid]
    return b["v"] if b["u"] == node else b["u"]


def _resample(P_mm, step_mm):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P_mm, axis=0), axis=1))])
    L = float(s[-1])
    if L < 2 * step_mm:
        return P_mm.copy(), s
    n = max(3, int(round(L / step_mm)) + 1)
    q = np.linspace(0, L, n)
    Q = np.stack([np.interp(q, s, P_mm[:, i]) for i in range(3)], axis=1)
    return Q, q


def kappa(P_mm, step_mm):
    """点级曲率 (1/mm)：输入已是 mm，angle/ds 直接为 1/mm。"""
    Q, _ = _resample(P_mm, step_mm)
    if Q.shape[0] < 3:
        return np.zeros(1)
    e0 = Q[1:-1] - Q[:-2]
    e1 = Q[2:] - Q[1:-1]
    n0 = np.linalg.norm(e0, axis=1)
    n1 = np.linalg.norm(e1, axis=1)
    u0 = e0 / np.maximum(n0, 1e-12)[:, None]
    u1 = e1 / np.maximum(n1, 1e-12)[:, None]
    ang = np.arccos(np.clip(np.sum(u0 * u1, axis=1), -1, 1))
    ds = 0.5 * (n0 + n1)
    return ang / np.maximum(ds, 1e-12)


def kappa_window(P_mm, win_mm=5.0, step_mm=0.25):
    """宏观曲率：滑动窗口内的转角 / 窗口弧长（用于路线分类）。"""
    Q, q = _resample(P_mm, step_mm)
    if Q.shape[0] < 4 or q[-1] < win_mm + step_mm:
        return np.zeros(1)
    T = np.diff(Q, axis=0)
    T /= np.maximum(np.linalg.norm(T, axis=1, keepdims=True), 1e-12)
    ang = np.arccos(np.clip(np.sum(T[:-1] * T[1:], axis=1), -1, 1))  # 每段转角
    cum = np.concatenate([[0.0], np.cumsum(ang)])
    seg_mid = 0.5 * (q[1:-1] + q[2:])
    out = []
    for c in np.arange(win_mm * 0.5, q[-1] - win_mm * 0.5, 1.0):
        i0 = np.searchsorted(seg_mid, c - win_mm * 0.5, side="left")
        i1 = np.searchsorted(seg_mid, c + win_mm * 0.5, side="right")
        if i1 <= i0:
            continue
        out.append((cum[i1] - cum[i0]) / win_mm)
    return np.asarray(out) if out else np.zeros(1)


def main() -> int:
    g, P, rad, br, nodes, inc = load()
    tree = cKDTree(P)
    bS = br[S_START_BRANCH]
    pts_S = branch_pts(P, br, S_START_BRANCH, S_START_NODE)
    s_S = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts_S, axis=0), axis=1))])
    assert s_S[-1] + 1e-6 >= S_OFFSET_MM, f"branch too short: {s_S[-1]}"
    S = np.array([np.interp(S_OFFSET_MM, s_S, pts_S[:, i]) for i in range(3)])
    _, s_idx = tree.query(S)
    r_S = float(rad[s_idx])
    print(f"S = {np.round(S, 3).tolist()}  r_S = {r_S:.3f} mm  branch={S_START_BRANCH} node={S_START_NODE}")

    rows = []

    def walk(prefix_pts, cur_node, prev_branch, depth, junction_count, branch_seq):
        """prefix_pts: 已累积到 cur_node 的 polyline；返回 None。"""
        s_prefix = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(prefix_pts, axis=0), axis=1))])
        for nb in sorted(inc.get(cur_node, [])):
            if nb == prev_branch:
                continue
            p = branch_pts(P, br, nb, cur_node)
            s_p = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
            full = np.vstack([prefix_pts, p[1:]])
            s_full = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(full, axis=0), axis=1))])
            L = float(s_full[-1])
            seq = branch_seq + [int(nb)]
            nxt = other_node(br, nb, cur_node)
            nj = junction_count + (1 if len(inc.get(cur_node, [])) >= 3 else 0)

            # 在该路线上取 10–30 mm 的端点
            for target in (10.0, 14.0, 18.0, 22.0, 26.0, 30.0):
                if not (10.0 <= target <= L):
                    continue
                G = np.array([np.interp(target, s_full, full[:, i]) for i in range(3)])
                sub = full[s_full <= target + 1e-9]
                if len(sub) < 3:
                    continue
                _, gi = tree.query(G)
                k5 = kappa(sub, 0.5)
                k1 = kappa(sub, 0.1)
                kw = kappa_window(sub, 5.0)
                # 路线半径统计
                idxs = np.unique(tree.query(sub)[1])
                rows.append({
                    "target_len_mm": target,
                    "len_mm": round(L, 3),
                    "branch_seq": seq,
                    "n_junction_cross": nj,
                    "depth": depth,
                    "kappa_max_0p5": round(float(k5.max()), 4),
                    "kappa_p95_0p5": round(float(np.percentile(k5, 95)), 4),
                    "kappa_max_0p1": round(float(k1.max()), 4),
                    "kappa_win5_max": round(float(kw.max()), 5),
                    "kappa_win5_mean": round(float(kw.mean()), 5),
                    "r_min_mm": round(float(rad[idxs].min()), 3),
                    "r_mean_mm": round(float(rad[idxs].mean()), 3),
                    "r_goal_mm": round(float(rad[gi]), 3),
                    "goal_xyz_mm": [round(float(v), 3) for v in G],
                    "end_branch": int(nb),
                })
            if L < 30.0 and len(inc.get(nxt, [])) > 1:
                walk(full, nxt, nb, depth + 1, nj, seq)

    walk(pts_S[s_S <= S_OFFSET_MM + 1e-9], S_START_NODE, S_START_BRANCH, 0, 0, [])

    OUT.mkdir(parents=True, exist_ok=True)
    rows.sort(key=lambda r: (tuple(r["branch_seq"]), r["target_len_mm"]))
    with open(OUT / "route_enum_S1.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"routes: {len(rows)}")
    print(f"{'seq':28s} {'L':>6} {'nj':>2} {'kw5max':>7} {'kw5mean':>7} {'rmin':>5} {'rmean':>6} {'rgoal':>6}")
    for r in rows:
        if r["target_len_mm"] < 10:
            continue
        print(f"{str(r['branch_seq']):28s} {r['target_len_mm']:6.1f} {r['n_junction_cross']:2d} "
              f"{r['kappa_win5_max']:7.4f} {r['kappa_win5_mean']:7.4f} {r['r_min_mm']:5.2f} "
              f"{r['r_mean_mm']:6.2f} {r['r_goal_mm']:6.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
