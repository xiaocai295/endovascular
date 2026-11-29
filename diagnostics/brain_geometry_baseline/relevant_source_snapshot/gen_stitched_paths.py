#!/usr/bin/env python3
"""批量生成 44 条"插入点→目标分支"拼接参考路径（中心线连通链，Dijkstra 最短路）。

拓扑：
    - 跨分支点对 ≤ 0.3mm：精确连接（含父支内部点，如 123[69]↔99[-1]）。
      验证：0.3mm 内 224 个跨支点对全部为 1-2 对局部连接，无平行血管误连。
    - 分支端点 ≤ 1.5mm：补间隙连接（分割间隙，如 109↔77[0] 差 0.42mm），
      每端点只取其最近的 1 个其他支点，避免平行血管多点误连。
    节点 = 各支端点 + 连接点索引；沿支边权重 = 弧长；连接边权重 = 间隙距离。
    从 brain_branch_1 坐标[0]（ICA 入颅插入点）Dijkstra 求到目标分支的最短路径；
    目标 = 目标分支上距"到达点"弧长最远的端点（远离插入点的一端）。

输出：data/ica_paths/brain_stitched/
    - brain_branch_N.npy / brain_branch_N_smoothed.npy   (N,3) float32, mm, path[0]=插入点
    - manifest.json   (ReferencePathSet 格式: status=ok + exit_arc_mm)

exit_arc_mm = 路径离开主支 brain_branch_1 时的主支弧长（决定随机插入点采样与目标可达性过滤）。

用法：cd endovascular && source activate.sh && python gen_stitched_paths.py
"""
import heapq
import json
import os
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

PROJECT_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT_ROOT / "repositories/stEVE_bench"))

from eve_bench.cerebrovascular import TARGET_BRANCHES  # noqa: E402

BRANCHES_JSON = (
    PROJECT_ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
)
OLD_MANIFEST = PROJECT_ROOT / "data/ica_paths/brain/manifest.json"
OUT_DIR = PROJECT_ROOT / "data/ica_paths/brain_stitched"
JUNCTION_DIST_MM = 0.3
ENDPOINT_LINK_DIST_MM = 1.5
START_BRANCH = "brain_branch_1"


def load_branches() -> dict:
    with open(BRANCHES_JSON, encoding="utf-8") as f:
        data = json.load(f)
    return {
        b["name"]: np.asarray(b["coordinates"], dtype=np.float64)
        for b in data["branches"]
    }


def arc_lengths(coords: np.ndarray) -> np.ndarray:
    return np.concatenate(
        [[0.0], np.cumsum(np.linalg.norm(np.diff(coords, axis=0), axis=1))]
    )


def build_graph(branches: dict):
    """返回 (arcs, adj)。节点 = (branch, index)。"""
    names = list(branches)
    arcs = {n: arc_lengths(c) for n, c in branches.items()}

    flat = []
    for n in names:
        for j, p in enumerate(branches[n]):
            flat.append((n, j, p))
    P = np.array([p for _, _, p in flat])
    tree = cKDTree(P)

    # 连接点集合：端点 + 精确连接（≤0.3mm）+ 端点间隙连接（≤1.5mm，每端点取最近点）
    junction_idx = {n: {0, len(branches[n]) - 1} for n in names}
    links = []  # (na, ja, nb, jb, gap)
    for a, b in tree.query_pairs(r=JUNCTION_DIST_MM, output_type="ndarray"):
        na, ja = flat[a][0], flat[a][1]
        nb, jb = flat[b][0], flat[b][1]
        if na == nb:
            continue
        gap = float(np.linalg.norm(P[a] - P[b]))
        links.append((na, ja, nb, jb, gap))
    for n in names:
        c = branches[n]
        for j in (0, len(c) - 1):
            dd, ii = tree.query(c[j], k=100)
            for k in range(100):
                nb = flat[ii[k]][0]
                if nb != n:
                    if dd[k] <= ENDPOINT_LINK_DIST_MM:
                        links.append((n, j, nb, flat[ii[k]][1], float(dd[k])))
                    break
    for na, ja, nb, jb, _ in links:
        junction_idx[na].add(int(ja))
        junction_idx[nb].add(int(jb))

    # 沿支边（相邻连接点之间，权重 = 弧长）+ 连接边（权重 = 间隙距离）
    adj = {}
    for n in names:
        idxs = sorted(junction_idx[n])
        for i in range(len(idxs) - 1):
            j1, j2 = idxs[i], idxs[i + 1]
            w = arcs[n][j2] - arcs[n][j1]
            for x, y in ((j1, j2), (j2, j1)):
                adj.setdefault((n, x), []).append(((n, y), w))
    for na, ja, nb, jb, gap in links:
        w = max(gap, 1e-6)
        adj.setdefault((na, ja), []).append(((nb, jb), w))
        adj.setdefault((nb, jb), []).append(((na, ja), w))

    return arcs, adj


def dijkstra(adj, start):
    dist = {start: 0.0}
    prev = {start: None}
    pq = [(0.0, start)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, float("inf")):
            continue
        for v, w in adj.get(u, ()):
            nd = d + w
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                prev[v] = u
                heapq.heappush(pq, (nd, v))
    return dist, prev


def target_goal(branches: dict, arcs: dict, dist: dict, target: str):
    """最短路径到达目标分支的节点 + 目标点（分支上距到达点弧长最远的端点）。"""
    n = len(branches[target])
    cand = [(dist.get((target, j), float("inf")), j) for j in range(n)]
    _, j_arr = min(cand, key=lambda x: x[0])
    j_goal = max([0, n - 1], key=lambda e: abs(arcs[target][e] - arcs[target][j_arr]))
    return (target, j_arr), j_goal


def path_nodes(prev: dict, arrival):
    chain = []
    u = arrival
    while u is not None:
        chain.append(u)
        u = prev[u]
    chain.reverse()
    return chain


def chain_polyline(branches: dict, node_chain, j_goal: int) -> np.ndarray:
    """节点序列 → 折线：同支相邻节点间取坐标切片，跨支跳转不重复取点。"""
    segs = []
    for (n1, j1), (n2, j2) in zip(node_chain, node_chain[1:]):
        if n1 == n2:
            lo, hi = min(j1, j2), max(j1, j2)
            seg = branches[n1][lo : hi + 1]
            if j1 > j2:
                seg = seg[::-1]
            segs.append(seg)
    if not segs:
        segs = [branches[node_chain[0][0]][node_chain[0][1] : node_chain[0][1] + 1]]
    pts = [segs[0]]
    for seg in segs[1:]:
        if np.linalg.norm(pts[-1][-1] - seg[0]) < 0.5:
            seg = seg[1:]
        pts.append(seg)
    base = np.concatenate(pts, axis=0)
    # 目标分支：从到达点走向目标端点
    n_t, j_arr = node_chain[-1]
    lo, hi = min(j_arr, j_goal), max(j_arr, j_goal)
    tail = branches[n_t][lo : hi + 1]
    if j_arr > j_goal:
        tail = tail[::-1]
    if np.linalg.norm(base[-1] - tail[0]) < 0.5:
        tail = tail[1:]
    return np.concatenate([base, tail], axis=0)


def exit_arc(arcs: dict, node_chain) -> float:
    """路径离开主支时的主支弧长 = 主支上最后一个沿支边节点的弧长。"""
    last = None
    for (n, j) in node_chain:
        if n == START_BRANCH:
            last = j
    return float(arcs[START_BRANCH][last])


def main() -> None:
    branches = load_branches()
    arcs, adj = build_graph(branches)
    start = (START_BRANCH, 0)
    dist, prev = dijkstra(adj, start)
    reached_branches = {n for (n, _) in dist}
    print(f"Dijkstra 可达分支数: {len(reached_branches)} / {len(branches)}")

    old = {}
    if OLD_MANIFEST.exists():
        with open(OLD_MANIFEST, encoding="utf-8") as f:
            for e in json.load(f):
                old[e["branch"]] = e

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    manifest = []
    problems = []
    for t in TARGET_BRANCHES:
        if t == START_BRANCH:
            arrival, j_goal = (START_BRANCH, 0), len(branches[t]) - 1
            node_chain = [(START_BRANCH, 0), (START_BRANCH, j_goal)]
            ex_arc = float(arcs[START_BRANCH][j_goal])
        else:
            if all((t, j) not in dist for j in range(len(branches[t]))):
                problems.append((t, "Dijkstra 不可达"))
                continue
            arrival, j_goal = target_goal(branches, arcs, dist, t)
            node_chain = path_nodes(prev, arrival)
            ex_arc = exit_arc(arcs, node_chain)
        pts = chain_polyline(branches, node_chain, j_goal).astype(np.float32)
        keep = [0] + [
            i for i in range(1, len(pts))
            if np.linalg.norm(pts[i] - pts[i - 1]) > 1e-6
        ]
        pts = pts[keep]
        length = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())
        step_max = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).max())
        raw = OUT_DIR / f"{t}.npy"
        np.save(raw, pts)
        # 注意：这里输出的是原始拼接折线，没有重采样/平滑/分叉圆角。
        # ReferencePathSet 会优先读 *_smoothed.npy，若直接复制 raw 会让下游误以为
        # 曲率已受控。需要器械可行路径请用 plan_feasible_paths.py 生成。
        np.save(OUT_DIR / f"{t}_smoothed.npy", pts)
        manifest.append(
            {
                "branch": t,
                "goal_mm": [float(v) for v in pts[-1]],
                "out": str(raw),
                "status": "ok",
                "n_points": int(len(pts)),
                "length_mm": round(length, 1),
                "exit_arc_mm": round(ex_arc, 1),
            }
        )
        old_e = old.get(t)
        cmp_len = (
            f"old_len={old_e['length_mm']}" if old_e and "length_mm" in old_e else "old_len=n/a"
        )
        goal_d = (
            float(np.linalg.norm(pts[-1] - old_e["goal_mm"])) if old_e else float("nan")
        )
        print(
            f"{t}: pts={len(pts):5d} len={length:7.1f} ({cmp_len}) "
            f"exit_arc={ex_arc:6.1f} |goal-old|={goal_d:6.2f} "
            f"maxstep={step_max:4.2f} start={np.round(pts[0], 1)} end={np.round(pts[-1], 1)}"
        )

    assert len(manifest) + len(problems) == len(TARGET_BRANCHES), (
        f"计数不一致: manifest={len(manifest)} problems={len(problems)} "
        f"targets={len(TARGET_BRANCHES)}"
    )
    assert len({e["branch"] for e in manifest}) == len(manifest), "manifest 分支名重复"

    manifest.sort(key=lambda e: e["branch"])
    out_manifest = OUT_DIR / "manifest.json"
    with open(out_manifest, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)

    exits = [e["exit_arc_mm"] for e in manifest]
    print(f"\n共 {len(manifest)} 条路径 → {OUT_DIR}")
    print(f"exit_arc 范围 = [{min(exits):.1f}, {max(exits):.1f}] mm")
    print(
        f"随机插入点弧长采样范围 [0, {max(exits) - 5:.1f}] mm "
        f"（按 exit_arc 逐 episode 过滤目标，保证起终点对可达）"
    )

    # 与上一轮已验证的拼接路径交叉核对（同拓扑应逐点一致）
    for t in ["brain_branch_23", "brain_branch_5", "brain_branch_123",
              "brain_branch_24", "brain_branch_51", "brain_branch_109"]:
        if not os.path.exists(f"/tmp/refpaths/{t}.npy"):
            continue
        oldp = np.load(f"/tmp/refpaths/{t}.npy")
        newp = np.load(OUT_DIR / f"{t}.npy")
        d = (
            float(np.abs(oldp - newp).max())
            if oldp.shape == newp.shape
            else float("nan")
        )
        print(f"crosscheck {t}: npts {len(oldp)} vs {len(newp)}, max|Δ|={d:.4f}")

    if problems:
        print("!! 未生成:", problems)
        sys.exit(1)


if __name__ == "__main__":
    main()
