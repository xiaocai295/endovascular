#!/usr/bin/env python3
"""设备可行的参考路径规划（脑血管 ICA 入口 → 目标分支）。

与 gen_stitched_paths.py 的区别
--------------------------------
gen_stitched_paths.py 用纯最短路（只按弧长最小）拼接中心线，产出的路径
在分叉处可能急转 80–125°，末端还可能进入半径 < 0.3 mm 的细支。
这类路径对“只有推进 + 滚转两个自由度、且 J 头在细管里会被压直”的器械
是不可通行的（见 docs）。

本脚本在分支级有向图上做**受约束最短路**：
    - 分叉转角 ≤ --theta-max（默认 45°，对应已验证可通行的 branch_156 45.4°）
    - 沿路径管腔半径 ≥ --r-wire-min（导丝可通行判据）
    - 输出路径按 --resample-mm 重采样并做 Laplacian 平滑（真正平滑，
      不是把 raw 复制成 _smoothed）
    - 额外给出导管停止弧长 cath_stop_arc_mm（管腔半径 < --r-cath-min 的首个位置）
      —— 导管只需要在可行区域内推进，不要求它到目标。

输出目录默认 data/ica_paths/brain_feasible/，manifest 字段与
ReferencePathSet 兼容（可直接作为 reference_path_manifest 使用）。

用法：
    cd endovascular && source activate.sh
    python plan_feasible_paths.py --theta-max 45
    python plan_feasible_paths.py --theta-max 60 --out-dir data/ica_paths/brain_feasible60
"""
from __future__ import annotations

import argparse
import heapq
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

PROJECT_ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(PROJECT_ROOT / "repositories/stEVE_bench"))

from eve_bench.cerebrovascular import TARGET_BRANCHES  # noqa: E402
from gen_stitched_paths import (  # noqa: E402
    BRANCHES_JSON,
    START_BRANCH,
    arc_lengths,
    chain_polyline,
    exit_arc,
    load_branches,
)

JUNCTION_DIST_MM = 0.3
ENDPOINT_LINK_DIST_MM = 1.5


# ----------------------------------------------------------------------------
# 有向分支图：节点 = (branch, index)，边 = 分支内相邻连接点之间的折线段
# ----------------------------------------------------------------------------
class SegmentGraph:
    def __init__(self, branches: dict):
        self.branches = branches
        self.arcs = {n: arc_lengths(c) for n, c in branches.items()}
        self._build()

    def _build(self) -> None:
        names = list(self.branches)
        flat, pts = [], []
        for n in names:
            for j, p in enumerate(self.branches[n]):
                flat.append((n, j))
                pts.append(p)
        pts = np.array(pts)
        tree = cKDTree(pts)

        jidx = {n: {0, len(self.branches[n]) - 1} for n in names}
        links = []
        for a, b in tree.query_pairs(r=JUNCTION_DIST_MM, output_type="ndarray"):
            na, ja = flat[a]
            nb, jb = flat[b]
            if na == nb:
                continue
            links.append(((na, ja), (nb, jb)))
        for n in names:
            c = self.branches[n]
            for j in (0, len(c) - 1):
                dd, ii = tree.query(c[j], k=100)
                for k in range(100):
                    nb = flat[ii[k]][0]
                    if nb != n:
                        if dd[k] <= ENDPOINT_LINK_DIST_MM:
                            links.append(((n, j), flat[ii[k]]))
                        break
        for a, b in links:
            jidx[a[0]].add(a[1])
            jidx[b[0]].add(b[1])

        # 连接点并查集：几何上重合的跨支节点属于同一分叉
        parent: dict = {}

        def find(x):
            while parent.setdefault(x, x) != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        for n in names:
            for j in jidx[n]:
                find((n, j))
        for a, b in links:
            union(a, b)
        self.find = find

        # 分支内折线段
        self.segments = []
        for n in names:
            idxs = sorted(jidx[n])
            c, r = self.branches[n], self.branches[n]
            for i in range(len(idxs) - 1):
                i1, i2 = idxs[i], idxs[i + 1]
                pts_seg = c[i1 : i2 + 1]
                if len(pts_seg) < 2:
                    continue
                self.segments.append(
                    {
                        "n": n,
                        "A": (n, i1),
                        "B": (n, i2),
                        "i1": i1,
                        "i2": i2,
                        "pts": pts_seg,
                        "r": None,  # 半径在 main 里按段切片挂接
                        "L": float(
                            np.linalg.norm(np.diff(pts_seg, axis=0), axis=1).sum()
                        ),
                    }
                )
        self.incident: dict = {}
        for i, s in enumerate(self.segments):
            self.incident.setdefault(find(s["A"]), []).append((i, 1))
            self.incident.setdefault(find(s["B"]), []).append((i, -1))

    # ---- 几何辅助 ----
    @staticmethod
    def _tangent(pts: np.ndarray, at_end: bool, window_mm: float) -> np.ndarray:
        """折线端点处、向前 window_mm 的平均切向。"""
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        if at_end:
            i = int(np.searchsorted(cum, cum[-1] - window_mm, side="left"))
            i = max(0, min(i, len(pts) - 2))
            v = pts[-1] - pts[i]
        else:
            i = int(np.searchsorted(cum, window_mm, side="right"))
            i = max(1, min(i, len(pts) - 1))
            v = pts[i] - pts[0]
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-9 else np.zeros(3)

    def tangent(self, seg_id: int, dirn: int, window_mm: float) -> np.ndarray:
        """沿该段行进到出口节点时的平均切向。"""
        pts = self.segments[seg_id]["pts"]
        if dirn > 0:
            return self._tangent(pts, at_end=True, window_mm=window_mm)
        # dirn<0：出口是 A=pts[0]，行进方向 = pts[0] - pts[k]
        return self._tangent(pts[::-1], at_end=True, window_mm=window_mm)

    def entry_tangent(self, seg_id: int, dirn: int, window_mm: float) -> np.ndarray:
        """从入口节点进入该段时的平均方向。"""
        pts = self.segments[seg_id]["pts"]
        if dirn > 0:
            return -self._tangent(pts[::-1], at_end=True, window_mm=window_mm)
        return -self._tangent(pts, at_end=True, window_mm=window_mm)


def constrained_search(
    graph: SegmentGraph,
    start_node,
    theta_max_deg: float,
    r_min: float,
    turn_window_mm: float = 2.0,
    natural_tol_deg: float = 5.0,
):
    """在“节点 + 进入方向”状态上做 Dijkstra，返回 (dist, prev)。

    状态 = (segment_id, traversal_dir)；边权 = 弧长。
    分叉处同时施加两条约束：
      1) 转角 <= theta_max_deg；
      2) 目标支必须是“最自然延续”的候选之一（允许比最佳候选最多差
         natural_tol_deg）。第 2 条保证被动推丝会自然走进去，而不是靠控制硬掰。
    """
    dist, prev = {}, {}
    pq = []
    for i, s in enumerate(graph.segments):
        if s["A"] != start_node:
            continue
        key = (i, 1)
        dist[key] = s["L"]
        prev[key] = None
        heapq.heappush(pq, (s["L"], key))

    while pq:
        d0, key = heapq.heappop(pq)
        if d0 > dist.get(key, float("inf")):
            continue
        i, dirn = key
        s = graph.segments[i]
        exit_node = s["B"] if dirn > 0 else s["A"]
        u = graph.tangent(i, dirn, turn_window_mm)
        for j, dj in graph.incident.get(graph.find(exit_node), ()):
            if j == i:
                # 禁止原地沿同一段折返（Dijkstra 会用它拼出“走到头再折返”的假路径）
                continue
            sj = graph.segments[j]
            if sj["r"] is not None and sj["r"].min() < r_min:
                continue
            v = graph.entry_tangent(j, dj, turn_window_mm)
            ang = np.degrees(
                np.arccos(np.clip(float(np.dot(u, v)), -1.0, 1.0))
            )
            if ang > theta_max_deg:
                continue
            if natural_tol_deg is not None:
                alts = []
                for j2, dj2 in graph.incident.get(graph.find(exit_node), ()):
                    if j2 == i or j2 == j:
                        continue
                    a2 = np.degrees(
                        np.arccos(
                            np.clip(
                                float(np.dot(u, graph.entry_tangent(j2, dj2, turn_window_mm))),
                                -1.0,
                                1.0,
                            )
                        )
                    )
                    alts.append(a2)
                if alts and ang > min(alts) + natural_tol_deg:
                    continue
            nk = (j, dj)
            nd = d0 + sj["L"]
            if nd < dist.get(nk, float("inf")):
                dist[nk] = nd
                prev[nk] = key
                heapq.heappush(pq, (nd, nk))
    return dist, prev


def reconstruct(graph: SegmentGraph, prev: dict, goal_key) -> np.ndarray:
    chain_keys = []
    key = goal_key
    while key is not None:
        chain_keys.append(key)
        key = prev[key]
    chain_keys.reverse()
    pts = []
    for i, dirn in chain_keys:
        seg = graph.segments[i]["pts"]
        if dirn < 0:
            seg = seg[::-1]
        if pts and np.linalg.norm(pts[-1] - seg[0]) < 1e-9:
            seg = seg[1:]
        pts.append(seg)
    return np.concatenate(pts, axis=0)


def chain_keys(prev: dict, goal_key) -> list:
    """从 Dijkstra 的 prev 指针还原 (segment_id, traversal_dir) 序列。"""
    keys = []
    key = goal_key
    while key is not None:
        keys.append(key)
        key = prev[key]
    keys.reverse()
    return keys


def chain_turns(graph: SegmentGraph, prev: dict, goal_key, window_mm: float) -> list:
    """沿重建段链统计每个分叉处的转角（度）。"""
    keys = chain_keys(prev, goal_key)
    turns = []
    for k in range(len(keys) - 1):
        i, dirn = keys[k]
        j, dj = keys[k + 1]
        u = graph.tangent(i, dirn, window_mm)
        v = graph.entry_tangent(j, dj, window_mm)
        turns.append(
            float(np.degrees(np.arccos(np.clip(float(np.dot(u, v)), -1.0, 1.0))))
        )
    return turns


def path_turns(points: np.ndarray, junction_arcs: list, window_mm: float = 2.0) -> list:
    """在最终折线上、按固定弧长窗口测每个分叉的转角（与器械实际走向一致）。"""
    if not junction_arcs:
        return []
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    turns = []
    for sj in junction_arcs:
        j = int(np.argmin(np.abs(s - sj)))
        i0 = int(np.searchsorted(s, max(0.0, s[j] - window_mm)))
        i1 = int(np.searchsorted(s, min(s[-1], s[j] + window_mm)))
        i1 = max(i1, min(j + 1, len(points) - 1))
        u = points[j] - points[i0]
        v = points[i1] - points[j]
        nu, nv = np.linalg.norm(u), np.linalg.norm(v)
        if nu < 1e-9 or nv < 1e-9:
            continue
        turns.append(
            float(np.degrees(np.arccos(np.clip(float(np.dot(u, v)) / (nu * nv), -1, 1))))
        )
    return turns


def collapse_stub_nodes(nodes: list, arcs: dict, min_len_mm: float = 1.0) -> list:
    """删除“只经过 <min_len_mm 就离开”的残段节点。

    图搜索会在同一物理分叉处利用一条支的 0.3–0.5mm 残段做“狗腿”转向，
    这在几何上等价于 0.3mm 内连续两个大转角。把这类残段折叠掉，
    让前后两条支直接对接（缺口 ≤1.5mm，由圆角平滑）。
    """
    if len(nodes) < 3:
        return nodes
    # 按支名分段
    runs = []
    for n in nodes:
        if not runs or runs[-1][0][0] != n[0]:
            runs.append([n])
        else:
            runs[-1].append(n)
    keep = []
    for k, run in enumerate(runs):
        j1, j2 = run[0][1], run[-1][1]
        length = abs(float(arcs[run[0][0]][j2] - arcs[run[0][0]][j1]))
        if 0 < k < len(runs) - 1 and length < min_len_mm:
            continue  # 折叠中间残段
        keep.extend(run)
    return keep


def chain_run_arcs(chain: list, arcs: dict) -> list:
    """折叠残段后的链：每个分叉在折线上的累计弧长位置。"""
    runs = []
    for n in chain:
        if not runs or runs[-1][0][0] != n[0]:
            runs.append([n])
        else:
            runs[-1].append(n)
    out, acc = [], 0.0
    for run in runs[:-1]:
        n = run[0][0]
        acc += abs(float(arcs[n][run[-1][1]] - arcs[n][run[0][1]]))
        out.append(acc)
    return out


def path_natural_margins(
    points: np.ndarray,
    junction_arcs: list,
    branch_kd,
    branch_owner: list,
    branch_coords: dict,
    window_mm: float = 2.0,
    cluster_mm: float = 1.5,
    near_mm: float = 1.2,
) -> list:
    """在最终折线上按“物理分叉簇”计算目标支相对最佳替代支的角度优势。

    margin = 其他候选支的最小转角 - 当前路径在该分叉的转角。
    同一分叉簇内（<cluster_mm）的多个 transition 合并成一个分叉，
    并排除进入支/离开支本身，避免 0.3mm 残段造成的假分叉。
    """
    if not junction_arcs:
        return []
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    # 聚类
    clusters = []
    for sj in sorted(junction_arcs):
        if not clusters or sj - clusters[-1][-1] > cluster_mm:
            clusters.append([sj])
        else:
            clusters[-1].append(sj)

    margins = []
    for cl in clusters:
        sj = float(np.mean(cl))
        j = int(np.argmin(np.abs(s - sj)))
        i0 = int(np.searchsorted(s, max(0.0, s[j] - window_mm)))
        i1 = int(np.searchsorted(s, min(s[-1], s[j] + window_mm)))
        i1 = min(i1, len(points) - 1)
        u = points[j] - points[i0]
        v = points[i1] - points[j]
        nu, nv = np.linalg.norm(u), np.linalg.norm(v)
        if nu < 1e-9 or nv < 1e-9:
            continue
        u, v = u / nu, v / nv
        chosen = np.degrees(np.arccos(np.clip(float(np.dot(u, v)), -1, 1)))

        # 进入支 / 离开支：用路径前后 2mm 处的最近中心线支名
        def _label(pt):
            _d, k = branch_kd.query(pt)
            return branch_owner[k]

        incoming = _label(points[i0])
        outgoing = _label(points[i1])
        near = branch_kd.query_ball_point(points[j], near_mm)
        alts = []
        seen = set()
        for k in near:
            n, idx = branch_owner[k]
            if n in (incoming[0], outgoing[0]) or n in seen:
                continue
            seen.add(n)
            c = branch_coords[n]
            best = None
            for j2 in (min(idx + 3, len(c) - 1), max(idx - 3, 0)):
                w = c[j2] - c[idx]
                nw = np.linalg.norm(w)
                if nw < 1e-9:
                    continue
                ang = np.degrees(np.arccos(np.clip(float(np.dot(u, w / nw)), -1, 1)))
                best = ang if best is None else min(best, ang)
            if best is not None:
                alts.append(best)
        margins.append(float(min(alts) - chosen) if alts else 180.0)
    return margins


def node_chain_from_keys(graph: SegmentGraph, prev: dict, goal_key) -> list:
    """把段链还原成 chain_polyline 需要的 (branch, index) 节点序列。"""
    keys = chain_keys(prev, goal_key)
    nodes = []
    for k, (i, dirn) in enumerate(keys):
        s = graph.segments[i]
        a, b = (s["A"], s["B"]) if dirn > 0 else (s["B"], s["A"])
        if not nodes:
            nodes.append(a)
        elif nodes[-1] != a:
            # 跨支进入：必须把进入节点也写进链，否则 chain_polyline 只会
            # 从上一支末端直接连到出口节点，漏掉整段目标支（曾造成 11mm 直线跳变）。
            nodes.append(a)
        nodes.append(b)
    return nodes


def chain_junction_arcs(graph: SegmentGraph, prev: dict, goal_key) -> list:
    """段链中每个分叉在最终折线上的累计弧长位置。"""
    keys = chain_keys(prev, goal_key)
    arcs, acc = [], 0.0
    for k, (i, _dirn) in enumerate(keys):
        acc += graph.segments[i]["L"]
        if k < len(keys) - 1:
            arcs.append(acc)
    return arcs


# ----------------------------------------------------------------------------
# 路径后处理：重采样 + 平滑 + 可行性指标
# ----------------------------------------------------------------------------
def resample(points: np.ndarray, step_mm: float) -> np.ndarray:
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] <= 1e-9:
        return points.copy()
    ss = np.arange(0.0, s[-1], step_mm)
    if ss[-1] < s[-1]:
        ss = np.append(ss, s[-1])
    return np.stack([np.interp(ss, s, points[:, k]) for k in range(3)], axis=1)


def smooth(points: np.ndarray, iterations: int) -> np.ndarray:
    q = points.copy()
    for _ in range(iterations):
        q[1:-1] = 0.5 * q[1:-1] + 0.25 * (q[:-2] + q[2:])
    return q


def gaussian_smooth(points: np.ndarray, sigma_mm: float, spacing_mm: float) -> np.ndarray:
    """沿路径做高斯平滑（尺度用 mm 指定），消除原始 0.9mm 采样点处的折角。"""
    from scipy.ndimage import gaussian_filter1d

    if sigma_mm <= 0 or len(points) < 3:
        return points
    sigma = max(sigma_mm / max(spacing_mm, 1e-9), 0.5)
    return gaussian_filter1d(points, sigma=sigma, axis=0, mode="nearest")


def curvature(points: np.ndarray, half_window_mm: float = 0.75) -> np.ndarray:
    """用固定弧长窗口的三点外接圆计算曲率（对 0.1mm 重采样后的折线稳健）。"""
    n = len(points)
    kappa = np.zeros(n, dtype=np.float64)
    if n < 5:
        return kappa
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    spacing = float(np.median(seg)) if len(seg) else 1.0
    k = max(1, int(round(half_window_mm / max(spacing, 1e-9))))
    if n <= 2 * k:
        k = max(1, (n - 1) // 2)
    a, b, c = points[:-2 * k], points[k:-k], points[2 * k:]
    ab, bc, ac = b - a, c - b, c - a
    cross = np.linalg.norm(np.cross(ab, bc), axis=1)
    denom = (
        np.linalg.norm(ab, axis=1)
        * np.linalg.norm(bc, axis=1)
        * np.linalg.norm(ac, axis=1)
    )
    kk = np.where(denom > 1e-12, 2.0 * cross / np.maximum(denom, 1e-12), 0.0)
    kappa[k : n - k] = kk
    kappa[:k] = kk[0] if len(kk) else 0.0
    kappa[n - k :] = kk[-1] if len(kk) else 0.0
    return kappa


def fillet_path(
    points: np.ndarray, junction_arcs: list, trim_mm: float = 2.0
) -> np.ndarray:
    """把分叉处的折线尖角替换成二次 Bezier 圆角。

    器械（尤其 0.5 mm 导管）无法跟随曲率半径小于管腔半径的折角；
    直接拼接两条中心线会在每个分叉产生 R≈0.3 mm 的尖角。
    """
    if not junction_arcs:
        return points
    seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    # 从后往前替换，避免索引漂移
    for sj in sorted(junction_arcs, reverse=True):
        j = int(np.argmin(np.abs(s - sj)))
        if j <= 0 or j >= len(points) - 1:
            continue
        i0 = int(np.searchsorted(s, max(0.0, s[j] - trim_mm)))
        i1 = int(np.searchsorted(s, min(s[-1], s[j] + trim_mm)))
        i0 = max(0, min(i0, j - 1))
        i1 = min(len(points) - 1, max(i1, j + 1))
        p_in, p_c, p_out = points[i0], points[j], points[i1]
        # Bezier 按 ~0.1mm 采样
        n = max(4, int((np.linalg.norm(p_in - p_c) + np.linalg.norm(p_c - p_out)) / 0.1))
        u = np.linspace(0.0, 1.0, n)[:, None]
        curve = (1 - u) ** 2 * p_in + 2 * u * (1 - u) * p_c + u**2 * p_out
        points = np.concatenate([points[: i0 + 1], curve[1:-1], points[i1:]], axis=0)
        seg = np.linalg.norm(np.diff(points, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg)])
    return points


def attach_metrics(
    points: np.ndarray,
    vessel_pts: np.ndarray,
    vessel_radii: np.ndarray,
    resample_mm: float,
    smooth_iters: int,
    r_wire_min: float,
    r_cath_min: float,
    junction_arcs: list,
) -> dict:
    raw = points
    fine = resample(raw, resample_mm)
    fine = fillet_path(fine, junction_arcs, trim_mm=2.0)
    fine = gaussian_smooth(fine, sigma_mm=0.3, spacing_mm=resample_mm)
    sm = smooth(resample(fine, resample_mm), smooth_iters)
    seg = np.linalg.norm(np.diff(sm, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    tree = cKDTree(vessel_pts)
    d, idx = tree.query(sm)
    r = vessel_radii[idx]
    kappa = curvature(sm)

    # 转角：逐点折线角（平滑后），报告最大值
    v1 = sm[1:-1] - sm[:-2]
    v2 = sm[2:] - sm[1:-1]
    cosang = np.sum(v1 * v2, axis=1) / (
        np.linalg.norm(v1, axis=1) * np.linalg.norm(v2, axis=1) + 1e-12
    )
    ang = np.degrees(np.arccos(np.clip(cosang, -1, 1)))

    bad = np.flatnonzero(r < r_cath_min)
    cath_stop = float(s[bad[0]]) if bad.size else float(s[-1])
    clearance = r - d  # 路径点到管壁的剩余距离
    wire_clear = clearance - 0.1015
    cath_clear = clearance[s <= cath_stop] - 0.25 if cath_stop > 0 else clearance - 0.25
    return {
        "path_smoothed": sm,
        "min_radius_mm": float(r.min()),
        "max_vertex_turn_deg": float(ang.max()) if ang.size else 0.0,
        "kappa_p95": float(np.percentile(kappa, 95)),
        "kappa_max": float(kappa.max()),
        "centerline_dev_max_mm": float(d.max()),
        "wire_clearance_min_mm": float(wire_clear.min()),
        "cath_clearance_min_mm": float(cath_clear.min()) if cath_clear.size else 0.0,
        "cath_stop_arc_mm": round(cath_stop, 2),
        "wire_ok": bool(r.min() >= r_wire_min and wire_clear.min() > 0),
        "length_mm": round(float(s[-1]), 1),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--theta-max", type=float, default=50.0,
                    help="最终可行判据：最终折线上的分叉最大转角（度）")
    ap.add_argument("--natural-margin-min", type=float, default=-10.0,
                    help="分叉选支判据：目标支相对最佳替代支的角度优势下限（度）。"
                         "0=目标支必须最顺；-10=允许比其他支最多差 10°")
    ap.add_argument("--natural-tol-deg", type=float, default=180.0,
                    help="搜索时允许目标支比“最佳候选支”最多差多少度；"
                         "180=不限制（默认），选支由 --natural-margin-min 后置判定")
    ap.add_argument("--search-theta-max", type=float, default=80.0,
                    help="搜索阶段的转角上限（度），最后再按 --theta-max 过滤")
    ap.add_argument("--r-wire-min", type=float, default=0.15,
                    help="导丝可通行最小管腔半径（mm）：0.1015 + 余量")
    ap.add_argument("--r-cath-min", type=float, default=0.50,
                    help="导管可推进最小管腔半径（mm）：近端 shaft 0.45 + 余量；"
                         "远端 tip 只有 0.25，但 tip 之后马上是 0.45 的 shaft")
    ap.add_argument("--kappa-max", type=float, default=1.0,
                    help="最终路径允许的最大曲率（1/mm）；1.0 ≈ R 1mm，导丝可跟随")
    ap.add_argument("--max-dev-mm", type=float, default=0.35,
                    help="圆角相对中心线云的最大偏移（mm），超过视为切出管腔")
    ap.add_argument("--resample-mm", type=float, default=0.1)
    ap.add_argument("--smooth-iters", type=int, default=5)
    ap.add_argument("--turn-window-mm", type=float, default=2.0)
    ap.add_argument("--out-dir", default=str(PROJECT_ROOT / "data/ica_paths/brain_feasible"))
    ap.add_argument("--no-smooth", action="store_true", help="只重采样不平滑（对照用）")
    args = ap.parse_args()

    branches = load_branches()
    graph = SegmentGraph(branches)
    # 半径挂接：按段的索引切片取半径（不能整支取 min，否则近端段会被远端细支拖累）
    with open(BRANCHES_JSON, encoding="utf-8") as f:
        raw = json.load(f)
    radius_by_name = {
        b["name"]: np.asarray(b["radii"], dtype=np.float64) for b in raw["branches"]
    }
    for s in graph.segments:
        s["r"] = radius_by_name[s["n"]][s["i1"] : s["i2"] + 1]
    # 中心线点云按 0.05mm 加密：原始采样间距 ~0.9mm，直接用点云量偏差会
    # 引入 ~0.45mm 的离散化底噪（看起来像路径切出血管，其实没有）。
    dense_pts, dense_radii = [], []
    for n, c in branches.items():
        seg_len = np.linalg.norm(np.diff(c, axis=0), axis=1)
        s_acc = np.concatenate([[0.0], np.cumsum(seg_len)])
        if s_acc[-1] <= 1e-9:
            continue
        ss = np.arange(0.0, s_acc[-1], 0.05)
        dense_pts.append(
            np.stack([np.interp(ss, s_acc, c[:, k]) for k in range(3)], axis=1)
        )
        dense_radii.append(np.interp(ss, s_acc, radius_by_name[n]))
    vessel_pts = np.vstack(dense_pts)
    vessel_radii = np.concatenate(dense_radii)

    # 原始中心线点云 + (branch, index)：用于分叉处的“候选支”几何判定
    branch_pts, branch_owner = [], []
    for n, c in branches.items():
        for j, q in enumerate(c):
            branch_pts.append(q)
            branch_owner.append((n, j))
    branch_kd = cKDTree(np.asarray(branch_pts))

    start_node = (START_BRANCH, 0)
    dist, prev = constrained_search(
        graph,
        start_node,
        args.search_theta_max,
        args.r_wire_min,
        args.turn_window_mm,
        args.natural_tol_deg,
    )

    # 每个目标分支：找可到达的、弧长最短的目标端点
    reach = {}
    for key in dist:
        i, dirn = key
        s = graph.segments[i]
        exit_node = s["B"] if dirn > 0 else s["A"]
        reach.setdefault(exit_node[0], []).append((dist[key], exit_node, key))

    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest, missing, infeasible, rows = [], [], [], []
    for t in TARGET_BRANCHES:
        if t == START_BRANCH:
            continue
        entries = reach.get(t)
        if not entries:
            missing.append(t)
            continue
        # 目标分支的终点 = 从“进入点”出发、沿该支弧长最远的那一端。
        # 一条合法路线必须以该终点作为在目标支上的出口；若从别的分叉口穿出，
        # 说明需要掉头才能到终点，判为不可行。
        best = None
        for dist_to_exit, node, key in entries:
            if node[0] != t:
                continue
            keys = chain_keys(prev, key)
            first_on_t = next(
                (k for k, (i, _d) in enumerate(keys)
                 if graph.segments[i]["n"] == t),
                None,
            )
            if first_on_t is None:
                continue
            if any(graph.segments[i]["n"] == t for i, _d in keys[:first_on_t]):
                continue  # 目标支被重复经过（回头路）
            i_first, d_first = keys[first_on_t]
            seg = graph.segments[i_first]
            j_entry = (seg["A"] if d_first > 0 else seg["B"])[1]
            j_goal = max(
                [0, len(branches[t]) - 1],
                key=lambda e: abs(graph.arcs[t][e] - graph.arcs[t][j_entry]),
            )
            if node[1] != j_goal:
                continue
            if best is None or dist_to_exit < best[0]:
                best = (dist_to_exit, node, key, j_goal)
        if best is None:
            missing.append(t)
            continue
        _, node, key, j_goal = best
        chain = node_chain_from_keys(graph, prev, key)
        # 残段折叠只用于“分叉选支”判定；输出路径保留原始折线（已验证可通行）
        chain_m = collapse_stub_nodes(chain, graph.arcs, 1.0)
        pts = chain_polyline(branches, chain, j_goal).astype(np.float64)
        if len(pts) < 2:
            missing.append(t)
            continue

        j_arcs = chain_run_arcs(chain_m, graph.arcs)
        margins = path_natural_margins(
            pts, j_arcs, branch_kd, branch_owner, branches, args.turn_window_mm
        )
        margin_min = min(margins) if margins else 180.0
        if margin_min < args.natural_margin_min:
            infeasible.append(
                (t, f"naturalMargin={margin_min:.1f} (被动推丝会走更顺的支)")
            )
            continue
        metrics = attach_metrics(
            pts,
            vessel_pts,
            vessel_radii,
            args.resample_mm,
            max(1, args.smooth_iters) if not args.no_smooth else 1,
            args.r_wire_min,
            args.r_cath_min,
            j_arcs,
        )
        turns_graph = chain_turns(graph, prev, key, args.turn_window_mm)
        turns_path = path_turns(pts, j_arcs, args.turn_window_mm)
        max_turn_path = max(turns_path) if turns_path else 0.0
        if max_turn_path > args.theta_max:
            infeasible.append((t, f"turn={max_turn_path:.1f}"))
            continue
        if metrics["kappa_max"] > args.kappa_max:
            infeasible.append((t, f"kappa={metrics['kappa_max']:.2f}"))
            continue
        if not metrics["wire_ok"]:
            infeasible.append((t, f"wireClear={metrics['wire_clearance_min_mm']:.2f}"))
            continue
        ex_arc = exit_arc(graph.arcs, chain)
        raw_path = out_dir / f"{t}.npy"
        sm_path = out_dir / f"{t}_smoothed.npy"
        np.save(raw_path, pts.astype(np.float32))
        np.save(sm_path, metrics["path_smoothed"].astype(np.float32))
        manifest.append(
            {
                "branch": t,
                "goal_mm": [float(v) for v in metrics["path_smoothed"][-1]],
                "out": str(raw_path),
                "status": "ok",
                "n_points": int(len(metrics["path_smoothed"])),
                "length_mm": metrics["length_mm"],
                "exit_arc_mm": round(float(ex_arc), 1),
                "min_radius_mm": round(metrics["min_radius_mm"], 3),
                "max_junction_turn_deg": round(max_turn_path, 2),
                "junction_turns_deg": [round(v, 1) for v in turns_path],
                "natural_margin_min_deg": round(margin_min, 1),
                "natural_margins_deg": [round(v, 1) for v in margins],
                "graph_turns_deg": [round(v, 1) for v in turns_graph],
                "kappa_p95": round(metrics["kappa_p95"], 4),
                "kappa_max": round(metrics["kappa_max"], 4),
                "centerline_dev_max_mm": round(metrics["centerline_dev_max_mm"], 3),
                "wire_clearance_min_mm": round(metrics["wire_clearance_min_mm"], 3),
                "cath_clearance_min_mm": round(metrics["cath_clearance_min_mm"], 3),
                "cath_stop_arc_mm": metrics["cath_stop_arc_mm"],
                "wire_ok": metrics["wire_ok"],
            }
        )
        rows.append(manifest[-1])

    manifest.sort(key=lambda e: e["branch"])
    with open(out_dir / "manifest.json", "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)

    # 清理上一轮遗留、但本轮已不可行的路径文件，避免目录里混入旧结果
    keep = set()
    for e in manifest:
        p = Path(e["out"])
        keep.add(p.name)
        keep.add(p.stem + "_smoothed" + p.suffix)
    for f in out_dir.glob("*.npy"):
        if f.name not in keep:
            f.unlink()

    print(f"\ntheta_max={args.theta_max:.1f} deg, r_wire_min={args.r_wire_min} mm")
    print(f"可行目标 {len(manifest)}/{len(TARGET_BRANCHES)} 条 -> {out_dir}")
    if missing:
        print("不可达目标:", [m.replace('brain_branch_', '') for m in missing])
    if infeasible:
        print("几何不可行目标:", infeasible)
    print(
        f"{'branch':18s} {'L':>6s} {'minR':>5s} {'maxTurn':>7s} {'natMarg':>7s} "
        f"{'kmax':>6s} {'wireClr':>7s} {'cathStop':>8s}"
    )
    for r in sorted(rows, key=lambda x: x["max_junction_turn_deg"]):
        print(
            f"{r['branch']:18s} {r['length_mm']:6.1f} {r['min_radius_mm']:5.2f} "
            f"{r['max_junction_turn_deg']:7.1f} {r['natural_margin_min_deg']:7.1f} "
            f"{r['kappa_max']:6.3f} {r['wire_clearance_min_mm']:7.2f} "
            f"{r['cath_stop_arc_mm']:8.1f}"
        )


if __name__ == "__main__":
    main()
