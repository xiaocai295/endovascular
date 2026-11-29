#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import sys
import time
import signal
import argparse
from scipy import ndimage as ndi
import traceback
import heapq
import faulthandler
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Tuple, Optional, Dict, Set, List

import numpy as np
import yaml
import trimesh
from scipy.interpolate import RegularGridInterpolator
from scipy.spatial import cKDTree
import vtk
from vtk.util.numpy_support import vtk_to_numpy
import math
import matplotlib
matplotlib.use("Agg")  # 无显示环境也能渲染
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

# faulthandler：运行中可用 `kill -USR1 <PID>` 打印全线程栈
try:
    faulthandler.register(signal.SIGUSR1)
except Exception:
    pass

# 轻量计时打印
_T0 = [None]
def _tick(msg: str):
    now = time.perf_counter()
    if _T0[0] is None:
        print(f"[T0] {msg}")
    else:
        print(f"[T+{now - _T0[0]:.1f}s] {msg}")
    _T0[0] = now

# ESDF（唯一真值）：inside > 0, wall = 0, outside < 0

# ========== 配置 ==========
# 是否走固定路径（不经命令行）。后续 main() 会读取这个开关。
USE_FIXED_PATHS = True

# ==== 固定路径配置（当 USE_FIXED_PATHS=True 时生效） ====
PROJECT_ROOT = Path(__file__).resolve().parents[3]
INPUT_DIR  = str(PROJECT_ROOT / "data/processed/brain")
# 建议默认与 INPUT_DIR 保持一致，方便后续管线（预览图、json等都在同一夹）
OUTPUT_DIR = INPUT_DIR

# 行为开关
KEEP_ALL_BRANCHES        = False  # 启用“合并+去毛刺+树化”的后处理
WRITE_DEBUG_MESHES       = False
WRITE_CENTERLINE_FEATURES= True
WRITE_CENTERLINE_INDEX   = True   # ✅ 统一只保留这个名字
WRITE_STATS               = False  # 统计报告不是规划输入，默认不写入场景
CENTERLINE_SAVE_METERS   = True
SPIN_PREVIEW             = False  # 改 True 可导出旋转预览图

TOPO_DEBUG_MODE = True             # 先保留拓扑调试模式
ENABLE_BRANCH_SUBSEG = False       # 目前不按曲率/半径拆小段，先把拓扑理顺
# -------- Point-graph repair for planners (CHOMP/LTTO/coarse) --------
# 仅在同一 topo_node 内补“虚拟点边”：rep_pid <-> pid，用于修复 point-graph 断裂
ENABLE_VIRTUAL_POINT_EDGES = True

# 虚拟边最大长度（mm）：默认用 endpoint_merge_tol_mm + 0.05mm（更稳）
VIRTUAL_EDGE_MAX_LEN_MM = None

# 虚拟边端点最小 ESDF（mm）：默认 0.0，只允许在腔内/壁上；若你 ESDF 有噪声可改成 -0.05
VIRTUAL_EDGE_MIN_ESDF_MM = 0.0

# 虚拟边权重系数（仅写入 meta，供 planner 可选使用；本脚本不改变几何/拓扑）
VIRTUAL_EDGE_WEIGHT_ALPHA = 1.0
# 端点聚类半径：略微保守一点，避免把相邻但本应独立的分叉全部糊成一个点
# 14 vox ≈ 0.34 mm → 18 vox ≈ 0.45 mm（按你当前 voxel）
# 这里先用 18，基本可以把“断一两格”的分叉聚合，又不会跨越太远。
ENDPOINT_MERGE_VOXELS = 18

# 图层面“极短叶子分支”的长度阈值（mm）。
# 长度 < 该值、且度数为 1 的分支，在 JSON 中标记为 tiny_leaf，
# 不直接删除，后续在可视化或路径筛选时可以选择性忽略。
BRANCH_TINY_LEAF_LEN_MM = 0.35

# 图结构层的拓扑修复（⚠️默认关闭：保证“真实拓扑=中心线天然结果”，不人为补连）
TOPO_ENABLE_BRIDGING       = False

TOPO_BRIDGE_MAX_DIST_VOX   = 20
TOPO_BRIDGE_MAX_ANGLE_DEG  = 60.0
TOPO_BRIDGE_MIN_ESDF_MM    = 0.0
TOPO_BRIDGE_MAX_BRIDGES    = 48  # 仅当 TOPO_ENABLE_BRIDGING=True 才会生效

# 拓扑/近邻设置：用 18 更容易保留细分支
OUTSIDE_CONNECTIVITY = 26

# 可视化半径（为解决“管子太粗”问题；后段保存VTP时会新增字段 RadiusVis_mm）
RADIUS_VIS_SCALE = 0.35      # 半径缩放（0.35x）
RADIUS_VIS_PCTL  = 95.0      # 截断到95分位，抑制极端大半径

# ===== 拓扑校验（不额外落地过程报告） =====
AUDIT_ENABLE = True

def _union_find(n):
    parent = list(range(n))
    rank = [0]*n
    def find(x):
        while parent[x]!=x:
            parent[x]=parent[parent[x]]
            x=parent[x]
        return x
    def union(a,b):
        ra, rb = find(a), find(b)
        if ra==rb:
            return
        if rank[ra]<rank[rb]:
            parent[ra]=rb
        elif rank[ra]>rank[rb]:
            parent[rb]=ra
        else:
            parent[rb]=ra
            rank[ra]+=1
    return find, union

def _audit_centerline_graph(graph: dict, outdir: str):
    """Validate graph topology and return a compact in-memory summary."""
    pts = np.asarray(graph.get("points", []), dtype=float)
    branches = graph.get("branches", []) or []
    branches_raw = graph.get("branches_raw", []) or []
    topo_nodes = graph.get("topo_nodes", []) or []
    junctions = graph.get("junctions", []) or []

    failures = []
    warnings = []

    N = int(pts.shape[0]) if pts.ndim == 2 else 0

    # 1) topo_nodes 合法性
    for tn in topo_nodes:
        nid = int(tn.get("node_id", -1))
        pids = tn.get("point_indices", []) or []
        for pid in pids:
            if int(pid) < 0 or int(pid) >= N:
                failures.append({"type":"node_bad_point_index", "node_id": nid, "pid": int(pid), "N": N})

        inc = tn.get("incident_branches", tn.get("incident_branches_raw", [])) or []
        deg = int(tn.get("degree", tn.get("degree_raw", -1)))
        if deg >= 0 and len(set(map(int, inc))) != deg:
            warnings.append({"type":"node_degree_mismatch", "node_id": nid, "degree": deg, "incident_count": len(set(map(int, inc)))})

    # 2) branches 端点合法性
    for b in branches:
        bid = int(b.get("branch_id", -1))
        ids = b.get("point_indices", []) or []
        if len(ids) < 2:
            failures.append({"type":"branch_too_short", "branch_id": bid, "n_points": len(ids)})
            continue
        u = int(ids[0]); v = int(ids[-1])
        if not (0 <= u < N and 0 <= v < N):
            failures.append({"type":"branch_bad_endpoint_index", "branch_id": bid, "u": u, "v": v, "N": N})

    # 3) 图结构指标（基于 topo_nodes / edges）
    edges = graph.get("edges", None)
    n_nodes = len(topo_nodes)
    comps = None; cycle_count = None; is_connected = None; is_tree = None
    if edges and n_nodes > 0:
        find, union = _union_find(n_nodes)
        m_edges = 0
        for e in edges:
            if len(e) < 3:
                continue
            u, v = int(e[0]), int(e[1])
            if u < 0 or v < 0 or u >= n_nodes or v >= n_nodes:
                failures.append({"type":"edge_bad_node_index", "edge": [u, v, e[2]], "n_nodes": n_nodes})
                continue
            if u == v:
                warnings.append({"type":"self_loop_edge", "edge": [u, v, e[2]]})
                continue
            union(u, v)
            m_edges += 1
        comps = len({find(i) for i in range(n_nodes)})
        cycle_count = int(max(0, m_edges - n_nodes + comps))
        is_connected = (comps == 1)
        is_tree = bool(is_connected and (cycle_count == 0))

    # 4) raw->major 过滤解释
    raw_types = {}
    for b in branches_raw:
        t = str(b.get("branch_type", "unknown"))
        raw_types[t] = raw_types.get(t, 0) + 1

    major_types = {}
    for b in branches:
        t = str(b.get("branch_type", "unknown"))
        major_types[t] = major_types.get(t, 0) + 1

    major_raw_ids = set(int(b.get("branch_id_raw", -1)) for b in branches)
    dropped = []
    for b in branches_raw:
        bid = int(b.get("branch_id", -1))  # raw 的 branch_id 仍是 old_id
        if bid not in major_raw_ids:
            dropped.append({
                "branch_id": bid,
                "type": str(b.get("type","unknown")),
                "length_m": float(b.get("length_m", 0.0)),
                "u_node": int(b.get("u_node",-1)),
                "v_node": int(b.get("v_node",-1)),
            })

    audit = {
        "summary": {
            "n_points": int(N),
            "n_topo_nodes": int(len(topo_nodes)),
            "n_junctions": int(len(junctions)),
            "n_branches_major": int(len(branches)),
            "n_branches_raw": int(len(branches_raw)),
            "n_failures": int(len(failures)),
            "n_warnings": int(len(warnings)),
            "is_connected": is_connected,
            "n_components": comps,
            "cycle_count": cycle_count,
            "is_tree": is_tree,
        },
        "branch_type_counts_raw": raw_types,
        "branch_type_counts_major": major_types,
        "failures": failures[:2000],
        "warnings": warnings[:2000],
    }

    if failures:
        preview = "; ".join(str(item) for item in failures[:5])
        raise RuntimeError(
            f"[AUDIT] fatal: {len(failures)} topology failures; first failures: {preview}"
        )
    return audit

@dataclass
class GridSpec:
    origin: np.ndarray   # (3,) meters
    voxel:  float
    shape:  Tuple[int,int,int]  # (Z,Y,X)
    @property
    def spacing_zyx(self): return (self.voxel, self.voxel, self.voxel)

# ========== 小工具 ==========
def _ensure_dir(p: str):
    os.makedirs(p, exist_ok=True)
# ------------------------------------------------------------
# 几个几何/分段辅助函数（给 _export_centerline_graph_rich 用）
# ------------------------------------------------------------

def _branch_curvature_stats(coords: np.ndarray):
    """
    对一条分支的坐标列 coords (K,3) 估计曲率统计：
      - k_mean: 平均曲率
      - k_max : 最大曲率
      - kappa : 每个点的曲率（首尾点记为 0）
    公式：κ ≈ |(p_{i+1}-p_i) × (p_i-p_{i-1})| / |p_{i+1}-p_{i-1}|^3
    """
    K = coords.shape[0]
    if K < 3:
        # 太短，认为曲率近似为 0
        return 0.0, 0.0, np.zeros(K, dtype=np.float64)

    v1 = coords[1:-1] - coords[:-2]
    v2 = coords[2:]   - coords[1:-1]
    num = np.linalg.norm(np.cross(v1, v2), axis=1)
    den = np.linalg.norm(coords[2:] - coords[:-2], axis=1) ** 3 + 1e-9
    k_mid = num / den

    kappa = np.zeros(K, dtype=np.float64)
    kappa[1:-1] = k_mid

    k_mean = float(k_mid.mean())
    k_max  = float(k_mid.max())
    return k_mean, k_max, kappa

def _segment_branch_by_variation(
    coords: np.ndarray,
    r_branch: np.ndarray,
    kappa_arr: np.ndarray,
    r_rel_thresh: float = 0.35,
    k_rel_thresh: float = 0.50,
    min_seg_points: int = 4,
    min_seg_len_m: float = 0.0008,
    hetero_force_thresh: float = 0.60,
    min_total_len_force_m: float = 0.0020,
    max_forced_segments: int = 4,
):
    """
    为后续“局部管道轨迹优化”预留的子段划分函数。

    当前阶段（TOPO_DEBUG_MODE=True 或 ENABLE_BRANCH_SUBSEG=False）：
    - 不做任何子段划分
    - 整条 branch 视为一个 segment：[0, n-1]

    以后如果你要按曲率/半径切段，可以在 TOPO_DEBUG_MODE=False 且
    ENABLE_BRANCH_SUBSEG=True 的分支里补全细化逻辑。
    """
    n = coords.shape[0]
    if n <= 1:
        return [(0, max(0, n - 1))]

    # 拓扑调试阶段：强制只返回一整个段
    if TOPO_DEBUG_MODE or (not ENABLE_BRANCH_SUBSEG):
        return [(0, n - 1)]

    # ====== 将来真要做子段划分时，把具体逻辑写在这里 ======
    # 目前先保持“整段”，避免对拓扑造成任何影响
    return [(0, n - 1)]

def _bridge_components_with_virtual_junctions(
    pts_m: np.ndarray,
    lines: List[List[int]],
    branch_adj: Dict[int, Set[int]],
    point_degree: np.ndarray,
    point_tags: List[str],
    esdf_mm: Optional[np.ndarray],
    origin_mm,
    voxel_mm: float,
    max_dist_vox: int = TOPO_BRIDGE_MAX_DIST_VOX,
    max_angle_deg: float = TOPO_BRIDGE_MAX_ANGLE_DEG,
    min_esdf_mm: float = TOPO_BRIDGE_MIN_ESDF_MM,
    max_bridges: int = TOPO_BRIDGE_MAX_BRIDGES,
):
    """
    在图结构层做“保守的断裂修复”：
      - 不新建几何分支 polyline
      - 仅在 JSON 中添加 branch 之间的“虚拟连接”
      - 条件：
          1) 两端属于不同连通分量
          2) 端点空间距离 < max_dist_vox * voxel
          3) 两端切向基本共线（夹角 < max_angle_deg）
          4) 端点连线在 ESDF 中始终在腔内 (esdf_mm >= min_esdf_mm)
    返回：
      - 更新后的 branch_adj
      - virtual_junctions: list[dict]，记下所有虚拟连接的信息（写入 JSON）
      - 更新后的 point_degree / point_tags（将被视为 junction 的端点改标签）
    """
    if esdf_mm is None:
        return branch_adj, [], point_degree, point_tags

    num_branches = len(lines)
    if num_branches == 0:
        return branch_adj, [], point_degree, point_tags

    # ---------- 1) 计算 branch 图的连通分量 ----------
    comp_id = [-1] * num_branches
    comps: list[list[int]] = []
    for b in range(num_branches):
        if comp_id[b] != -1:
            continue
        cid = len(comps)
        stack = [b]
        comp_id[b] = cid
        comp = []
        while stack:
            u = stack.pop()
            comp.append(u)
            for v in branch_adj.get(u, ()):
                if comp_id[v] == -1:
                    comp_id[v] = cid
                    stack.append(v)
        comps.append(comp)

    num_comps = len(comps)
    if num_comps <= 1:
        # 已经是单连通分量，无需修复
        print("[graph_rich][bridge] branch graph already single component; no virtual bridges needed.")
        return branch_adj, [], point_degree, point_tags
    else:
        print(f"[graph_rich][bridge] branch components before virtual bridges: {num_comps}")

    voxel_m = float(voxel_mm) * 1e-3
    max_dist_m = max_dist_vox * voxel_m
    max_angle = math.radians(max_angle_deg)

    # ---------- 2) 构造候选端点（只考虑 branch_adj 度<=1 的分支端点） ----------
    cand = []  # 每项: dict(bid, pid, xyz, tan, comp)
    for bid, ids in enumerate(lines):
        ids = list(ids)
        if not ids:
            continue
        # 只在“叶子 / 孤立”分支上做桥接，避免破坏内部主干结构
        if len(branch_adj.get(bid, ())) >= 2:
            continue
        ids_np = np.asarray(ids, dtype=np.int64)
        coords = pts_m[ids_np]  # (K,3)
        K = coords.shape[0]
        if K < 2:
            continue

        for end_idx in (0, K - 1):
            pid = int(ids_np[end_idx])
            xyz = coords[end_idx]
            # 端点切向（面向 branch 内部）
            if end_idx == 0:
                if K >= 3:
                    tan = coords[1] - coords[0]
                else:
                    tan = coords[-1] - coords[0]
            else:
                if K >= 3:
                    tan = coords[-1] - coords[-2]
                else:
                    tan = coords[-1] - coords[0]
            norm = float(np.linalg.norm(tan))
            if norm < 1e-9:
                continue
            tan = tan / norm

            cand.append({
                "bid": bid,
                "pid": pid,
                "xyz": xyz,
                "tan": tan,
                "comp": comp_id[bid],
            })

    if len(cand) < 2:
        return branch_adj, [], point_degree, point_tags

    # ---------- 3) 构造候选端点对（不同连通分量 + 距离/角度限制） ----------
    pairs = []
    for i in range(len(cand)):
        ci = cand[i]
        for j in range(i + 1, len(cand)):
            cj = cand[j]
            if ci["comp"] == cj["comp"]:
                continue  # 不同连通分量之间才需要桥接

            d = float(np.linalg.norm(ci["xyz"] - cj["xyz"]))
            if d > max_dist_m:
                continue

            # 切向夹角：希望两端“对着”或近似共线
            # 这里用 tan_i 与 -tan_j 的夹角
            cos_angle = float(np.clip(np.dot(ci["tan"], -cj["tan"]), -1.0, 1.0))
            ang = math.acos(cos_angle)
            if ang > max_angle:
                continue

            pairs.append((d, i, j))

    if not pairs:
        return branch_adj, [], point_degree, point_tags

    pairs.sort(key=lambda x: x[0])  # 按距离从小到大

    # ---------- 4) ESDF 检查 + 按“最近优先”添加虚拟连接 ----------
    Z, Y, X = esdf_mm.shape
    ox, oy, oz = map(float, origin_mm)   # mm
    vs = float(voxel_mm)                # mm

    def _esdf_line_ok(p1_m: np.ndarray, p2_m: np.ndarray) -> bool:
        """在 p1-p2 间均匀采样若干点，检查 ESDF 是否一直在腔内"""
        num_samples = 8
        for t in np.linspace(0.0, 1.0, num_samples):
            xyz_m = p1_m * (1.0 - t) + p2_m * t
            x_mm, y_mm, z_mm = (xyz_m * 1000.0).tolist()
            ix = int((x_mm - ox) / vs)
            iy = int((y_mm - oy) / vs)
            iz = int((z_mm - oz) / vs)
            ix = max(0, min(X - 1, ix))
            iy = max(0, min(Y - 1, iy))
            iz = max(0, min(Z - 1, iz))
            d_mm = float(esdf_mm[iz, iy, ix])
            if d_mm < min_esdf_mm:
                return False
        return True

    virtual_junctions = []
    bridges_added = 0

    for d, i, j in pairs:
        if bridges_added >= max_bridges:
            break

        ci = cand[i]
        cj = cand[j]
        bi, bj = ci["bid"], cj["bid"]

        # 如果这两个分支已经通过某种方式连通，不再重复
        if bj in branch_adj.get(bi, ()) or bi in branch_adj.get(bj, ()):
            continue

        # 再次确认当前连通分量仍然不同
        if comp_id[bi] == comp_id[bj]:
            continue

        # ESDF 检查：端点连线必须在腔内
        if not _esdf_line_ok(ci["xyz"], cj["xyz"]):
            continue

        # 通过所有检查，接受这条虚拟连接（仅图结构，不改几何，不改分支数）
        branch_adj.setdefault(bi, set()).add(bj)
        branch_adj.setdefault(bj, set()).add(bi)

        pid_i = int(ci["pid"])
        pid_j = int(cj["pid"])

        # 记录虚拟连接（写入 JSON，便于审计/可视化标红）
        virtual_junctions.append({
            "vj_id": len(virtual_junctions),
            "branch_u": int(bi),
            "branch_v": int(bj),
            "pid_u": int(pid_i),
            "pid_v": int(pid_j),
            "dist_mm": float(d * 1e3),  # d 是米
        })

        # 更新连通分量标签（只合并，不新增分支）
        old_c = comp_id[bj]
        new_c = comp_id[bi]
        for b in range(len(comp_id)):
            if comp_id[b] == old_c:
                comp_id[b] = new_c

        # 更新点级标签：这两个端点视为 junction
        point_degree[pid_i] = max(int(point_degree[pid_i]), 2)
        point_degree[pid_j] = max(int(point_degree[pid_j]), 2)
        point_tags[pid_i] = "junction"
        point_tags[pid_j] = "junction"
        bridges_added += 1

    if virtual_junctions:
        final_comps = len(set(comp_id))
        print(
            f"[graph_rich][bridge] added {bridges_added} virtual connections; "
            f"components: {num_comps} -> {final_comps}"
        )
    else:
        print(
            f"[graph_rich][bridge] no valid endpoint pairs for virtual bridges "
            f"(still {num_comps} components)"
        )

    return branch_adj, virtual_junctions, point_degree, point_tags
def _build_virtual_point_edges_for_toponodes(
    topo_nodes: List[Dict],
    pts_m: np.ndarray,
    esdf_signed_mm: np.ndarray,
    merge_tol_mm: float,
) -> List[Dict]:
    """
    构造“虚拟点边”（用于 point-graph 连通性，而非 topo 语义）：
      - 仅在同一 topo_node 内补边
      - star 结构：rep_pid <-> pid（避免 clique 多连）
      - 严格长度上限：L_mm <= (merge_tol_mm + 0.05) 或 VIRTUAL_EDGE_MAX_LEN_MM
      - ESDF 过滤：端点 esdf_signed_mm >= VIRTUAL_EDGE_MIN_ESDF_MM
      - 去重：无向边去重
    返回：list[dict]，每条包含 (u_pid, v_pid, dist_mm, topo_node_id)
    """
    if not ENABLE_VIRTUAL_POINT_EDGES:
        return []

    pts_m = np.asarray(pts_m, dtype=np.float64).reshape(-1, 3)
    N = int(pts_m.shape[0])
    esdf_signed_mm = np.asarray(esdf_signed_mm, dtype=np.float64).reshape(-1)

    # 允许的最大边长
    max_len_mm = float(merge_tol_mm + 0.05) if (VIRTUAL_EDGE_MAX_LEN_MM is None) else float(VIRTUAL_EDGE_MAX_LEN_MM)
    max_len_mm = max(0.0, max_len_mm)

    min_esdf_mm = float(VIRTUAL_EDGE_MIN_ESDF_MM)

    out = []
    seen = set()  # (min(u,v), max(u,v))

    for tn in topo_nodes:
        pids = tn.get("point_indices", []) or []
        if len(pids) < 2:
            continue

        rep = int(tn.get("rep_pid", -1))
        if rep < 0 or rep >= N:
            continue

        # rep 必须满足 ESDF
        if not np.isfinite(esdf_signed_mm[rep]) or (float(esdf_signed_mm[rep]) < min_esdf_mm):
            continue

        topo_node_id = int(tn.get("node_id", -1))

        for pid in pids:
            pid = int(pid)
            if pid == rep:
                continue
            if pid < 0 or pid >= N:
                continue
            if not np.isfinite(esdf_signed_mm[pid]) or (float(esdf_signed_mm[pid]) < min_esdf_mm):
                continue

            L_mm = float(np.linalg.norm(pts_m[pid] - pts_m[rep]) * 1e3)
            if not np.isfinite(L_mm):
                continue
            if L_mm > max_len_mm:
                continue

            a, b = (rep, pid) if rep < pid else (pid, rep)
            if (a, b) in seen:
                continue
            seen.add((a, b))

            out.append({
                "u_pid": int(rep),
                "v_pid": int(pid),
                "dist_mm": float(L_mm),
                "topo_node_id": topo_node_id,
            })

    return out

def _export_centerline_graph_rich(poly, outdir, esdf_mm, origin_mm, voxel_mm):
    """
    从 vtk centerline 构建“富拓扑图”：
      - points           : (N,3) 以 m 为单位的中心线点
      - point_radius_m   : 每点 ESDF 半径（m）
      - point_esdf_signed_mm : 每点 ESDF 有符号距离（mm）
      - topo_nodes       : 端点聚类得到的“拓扑节点”（用于真实分叉数量/连接关系）
      - branches_raw     : 未过滤的分支（审计用）
      - branches         : 过滤后的 major 分支（用于真实拓扑表达）
      - junctions        : degree>=3 的 topo_nodes（更符合“分叉”定义）
      - branch_adj       : major 分支的邻接（共享 topo_node 即相邻）
      - virtual_junctions: 可选的 ESDF 保守桥接（默认关闭）
    输出 JSON 兼容 viz_gve_topology.py。
    """
    os.makedirs(outdir, exist_ok=True)

    # ---------- 基本检查 ----------
    if poly is None or poly.GetPoints() is None or poly.GetPoints().GetNumberOfPoints() == 0:
        print("[graph_rich] empty centerline; skip graph export.")
        return {}

    # ---------- 点表：mm -> m ----------
    pts_mm = vtk_to_numpy(poly.GetPoints().GetData()).astype(np.float64)  # (N,3) mm
    pts_m  = pts_mm * 1e-3
    N = pts_m.shape[0]

    # ✅新增：raw 点用于长度/曲率等统计；snapped 点仅用于“无缝可视化”
    pts_m_snapped  = pts_m.copy()
    pts_mm_snapped = pts_mm.copy()

    # ---------- 从点邻接重新构造“拓扑分支” ----------
    # 1) 用所有 VTK Lines 构建点级无向邻接表
    adj = [set() for _ in range(N)]

    poly.GetLines().InitTraversal()
    idl = vtk.vtkIdList()
    while poly.GetLines().GetNextCell(idl):
        m = idl.GetNumberOfIds()
        if m < 2:
            continue
        prev = int(idl.GetId(0))
        for i in range(1, m):
            cur = int(idl.GetId(i))
            if cur == prev:
                continue
            adj[prev].add(cur)
            adj[cur].add(prev)
            prev = cur

    # 2) 每个点的度数
    deg_pt = np.array([len(nb) for nb in adj], dtype=np.int32)

    # 3) 以“度!=2 的点”为端点，提取最大简单路径作为 branch
    lines: List[List[int]] = []
    visited_edges = set()

    def _mark_edge(u: int, v: int):
        if u > v:
            u, v = v, u
        visited_edges.add((u, v))

    # 3.1 先处理包含端点 / 分叉点的分支
    for s in range(N):
        if deg_pt[s] == 0 or deg_pt[s] == 2:
            continue  # 只从 叶子/分叉 点出发
        for v in adj[s]:
            e = (min(s, v), max(s, v))
            if e in visited_edges:
                continue
            branch = [s, v]
            _mark_edge(s, v)
            prev, cur = s, v
            while deg_pt[cur] == 2:
                nxt_candidates = [x for x in adj[cur] if x != prev]
                if not nxt_candidates:
                    break
                nxt = int(nxt_candidates[0])
                e2 = (min(cur, nxt), max(cur, nxt))
                if e2 in visited_edges:
                    break
                branch.append(nxt)
                _mark_edge(cur, nxt)
                prev, cur = cur, nxt
            if len(branch) >= 2:
                lines.append(branch)

    # 3.2 保险：处理可能存在的“环”（所有点度=2 的组件）
    for s in range(N):
        if deg_pt[s] != 2:
            continue
        for v in adj[s]:
            e = (min(s, v), max(s, v))
            if e in visited_edges:
                continue
            branch = [s, v]
            _mark_edge(s, v)
            prev, cur = s, v
            while True:
                nxt_candidates = [x for x in adj[cur] if x != prev]
                if not nxt_candidates:
                    break
                nxt = int(nxt_candidates[0])
                e2 = (min(cur, nxt), max(cur, nxt))
                if e2 in visited_edges:
                    break
                branch.append(nxt)
                _mark_edge(cur, nxt)
                prev, cur = cur, nxt
                if cur == s:
                    break
            if len(branch) >= 2:
                lines.append(branch)

    if not lines:
        print("[graph_rich] no branches extracted from centerline; skip.")
        return {}

    num_branches_raw = len(lines)

    # ---------- ESDF 半径 / 有符号距离（mm -> m） ----------
    radius_m = np.zeros(N, dtype=np.float64)
    esdf_signed_mm = np.zeros(N, dtype=np.float64)
    merge_tol_mm = None

    if esdf_mm is not None:
        Z, Y, X = esdf_mm.shape
        ox, oy, oz = map(float, origin_mm)   # mm
        vs = float(voxel_mm)                 # mm

        # --- ESDF trilinear sampler (index space, ZYX) ---
        z_axis = np.arange(Z, dtype=np.float64)
        y_axis = np.arange(Y, dtype=np.float64)
        x_axis = np.arange(X, dtype=np.float64)

        esdf_interp = RegularGridInterpolator(
            (z_axis, y_axis, x_axis),
            esdf_mm.astype(np.float64),
            bounds_error=False,
            fill_value=-1e3,   # 腔外很大负值（仅用于发现越界）
        )

        def _esdf_at_xyz_mm(xyz_mm: np.ndarray) -> float:
            # xyz_mm: (3,) [x,y,z] in mm
            x_mm, y_mm, z_mm = float(xyz_mm[0]), float(xyz_mm[1]), float(xyz_mm[2])
            # continuous index (0 means voxel corner), shift -0.5 to voxel center convention
            ix_f = (x_mm - ox) / vs - 0.5
            iy_f = (y_mm - oy) / vs - 0.5
            iz_f = (z_mm - oz) / vs - 0.5
            d = esdf_interp([[iz_f, iy_f, ix_f]])[0]
            return float(d)

        for pid in range(N):
            d_mm = _esdf_at_xyz_mm(pts_mm[pid])
            esdf_signed_mm[pid] = d_mm
            radius_m[pid] = max(d_mm, 0.0) * 1e-3

    def _dedup_consecutive(ids: List[int]) -> List[int]:
        """去掉连续重复点，避免 canonicalize 后出现 [rep, rep] 这种退化。"""
        if not ids:
            return ids
        out = [int(ids[0])]
        for p in ids[1:]:
            p = int(p)
            if p != out[-1]:
                out.append(p)
        return out

    # ---------- 点级标签（仅用于诊断；真实拓扑以 topo_nodes 为准） ----------
    point_degree = deg_pt.astype(np.int32).copy()
    point_tags: List[str] = ["inner"] * N

    # ---------- 收集所有分支端点 ----------
    endpoints = []  # (bid, pid, xyz_m)
    for bid, ids in enumerate(lines):
        if not ids:
            continue
        pid0 = int(ids[0])
        pid1 = int(ids[-1])
        endpoints.append((bid, pid0, pts_m[pid0]))
        if pid1 != pid0:
            endpoints.append((bid, pid1, pts_m[pid1]))

    # ---------- 端点聚类 -> topo_nodes ----------
    topo_nodes: List[Dict] = []
    pid_to_node: Dict[int, int] = {}

    if endpoints:
        voxel_m = float(voxel_mm) * 1e-3

        # ✅建议：ENDPOINT_MERGE_VOXELS 先用 4~6；并且再加一个“绝对上限”
        MERGE_TOL_MM_MAX = float(os.environ.get("TOPO_MERGE_TOL_MM_MAX", "0.45"))
        merge_tol_m = float(ENDPOINT_MERGE_VOXELS) * voxel_m
        merge_tol_m = min(merge_tol_m, MERGE_TOL_MM_MAX * 1e-3)
        merge_tol_mm = float(merge_tol_m * 1e3)

        if TOPO_DEBUG_MODE:
            print(f"[JUNC] TOPO_DEBUG_MODE=True, endpoint merge_tol = {merge_tol_mm:.3f} mm ({ENDPOINT_MERGE_VOXELS} voxels)")

        ep_xyz = np.asarray([e[2] for e in endpoints], dtype=np.float64)  # (M,3)
        tree = cKDTree(ep_xyz)
        pairs = list(tree.query_pairs(r=merge_tol_m))

        M = len(endpoints)
        parent = list(range(M))
        rank = [0] * M

        def _find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def _union(a: int, b: int):
            ra, rb = _find(a), _find(b)
            if ra == rb:
                return
            if rank[ra] < rank[rb]:
                parent[ra] = rb
            elif rank[ra] > rank[rb]:
                parent[rb] = ra
            else:
                parent[rb] = ra
                rank[ra] += 1

        for a, b in pairs:
            _union(int(a), int(b))

        clusters: Dict[int, List[int]] = {}
        for i in range(M):
            r = _find(i)
            clusters.setdefault(r, []).append(i)

        # 生成 topo node
        for idxs in clusters.values():
            incident_branches = sorted({int(endpoints[k][0]) for k in idxs})
            point_indices = sorted({int(endpoints[k][1]) for k in idxs})
            deg = int(len(incident_branches))
            center_xyz = np.mean(ep_xyz[np.asarray(idxs, dtype=int)], axis=0)

            # ✅选一个“代表端点 rep_pid”：离 center 最近的那个旧端点（不造新点、不改拓扑）
            if point_indices:
                pids_np = np.asarray(point_indices, dtype=np.int64)
                # ✅优先用 ESDF 最大的点当代表点（更“腔内”）
                if esdf_mm is not None:
                    rep_pid = int(pids_np[int(np.argmax(esdf_signed_mm[pids_np]))])
                else:
                    P = pts_m[pids_np]
                    rep_pid = int(pids_np[int(np.argmin(np.linalg.norm(P - center_xyz[None, :], axis=1)))])
            else:
                rep_pid = -1

            node_id = len(topo_nodes)
            topo_nodes.append({
                "node_id": int(node_id),
                "center_xyz_m": [float(x) for x in center_xyz],
                "point_indices": [int(p) for p in point_indices],
                "rep_pid": int(rep_pid),  # ✅新增
                "incident_branches_raw": [int(b) for b in incident_branches],
                "degree_raw": int(deg),
            })

            for pid in point_indices:
                pid = int(pid)
                pid_to_node[pid] = int(node_id)
                point_degree[pid] = max(int(point_degree[pid]), deg)
                # ✅更细标签：deg==2 多半是“断裂修复/两段接头”，不要当真分叉
                point_tags[pid] = ("leaf" if deg <= 1 else ("junction" if deg >= 3 else "bridge"))

    # 没被聚类覆盖的端点 -> 单点 topo node（保证每个端点都有 node）
    for (bid, pid, xyz) in endpoints:
        if int(pid) in pid_to_node:
            continue
        node_id = len(topo_nodes)
        topo_nodes.append({
            "node_id": int(node_id),
            "center_xyz_m": [float(x) for x in xyz],
            "point_indices": [int(pid)],
            "rep_pid": int(pid),  # ✅补上，单点就用自己做代表点
            "incident_branches_raw": [int(bid)],
            "degree_raw": 1,
        })
        pid_to_node[int(pid)] = int(node_id)
        point_degree[int(pid)] = max(int(point_degree[int(pid)]), 1)
        point_tags[int(pid)] = "leaf"

    # ---------- ✅关键：同一 topo_node 的端点几何吸附（仅用于可视化 points_snapped_m） ----------
    # 注意：这里绝不改动 lines/branches 的 point_indices（规划必须保持原中心线连续性）
    for tn in topo_nodes:
        pids = [int(x) for x in (tn.get("point_indices", []) or [])]
        if not pids:
            continue

        c_m = np.asarray(tn["center_xyz_m"], dtype=np.float64).reshape(3)
        pids_np = np.asarray(pids, dtype=np.int64)

        # rep_pid：优先取 ESDF 最大的端点（更腔内）；否则取离中心最近
        if esdf_mm is not None:
            rep = int(pids_np[int(np.argmax(esdf_signed_mm[pids_np]))])
        else:
            P = pts_m[pids_np]
            rep = int(pids_np[int(np.argmin(np.linalg.norm(P - c_m[None, :], axis=1)))])
        tn["rep_pid"] = int(rep)

        # 仅吸附 snapped 点（用于无缝可视化），原 pts_m / lines 不动
        rep_xyz_m = pts_m_snapped[rep].copy()
        for pid in pids:
            pts_m_snapped[int(pid)]  = rep_xyz_m
            pts_mm_snapped[int(pid)] = rep_xyz_m * 1e3
    # ---------- ✅ planner 连通性修复：同一 topo_node 内补“虚拟点边” ----------
    # 目的：让 CHOMP/LTTO/coarse 这类按 point-graph（由 branches_raw.point_indices 建边）做路由的模块不再断图
    virtual_point_edges = _build_virtual_point_edges_for_toponodes(
        topo_nodes=topo_nodes,                 # 注意：用 raw topo_nodes（未 major 过滤前）
        pts_m=pts_m,
        esdf_signed_mm=esdf_signed_mm,
        merge_tol_mm=float(merge_tol_mm if merge_tol_mm is not None else (ENDPOINT_MERGE_VOXELS * voxel_mm)),
    )
    if virtual_point_edges:
        max_len_mm_show = float(
            (merge_tol_mm + 0.05) if (merge_tol_mm is not None and VIRTUAL_EDGE_MAX_LEN_MM is None)
            else (VIRTUAL_EDGE_MAX_LEN_MM if VIRTUAL_EDGE_MAX_LEN_MM is not None else (ENDPOINT_MERGE_VOXELS * voxel_mm + 0.05))
        )
        print(f"[graph_rich][vpe] virtual_point_edges={len(virtual_point_edges)} "
            f"(min_esdf_mm={VIRTUAL_EDGE_MIN_ESDF_MM}, max_len_mm={max_len_mm_show})")

    # ---------- 以 topo_nodes 建立 branch 的 (u_node, v_node) ----------
    branch_u = [-1] * num_branches_raw
    branch_v = [-1] * num_branches_raw
    branch_u_pid = [-1] * num_branches_raw
    branch_v_pid = [-1] * num_branches_raw

    for bid, ids in enumerate(lines):
        if not ids:
            continue
        u_pid = int(ids[0])
        v_pid = int(ids[-1])
        branch_u_pid[bid] = u_pid
        branch_v_pid[bid] = v_pid
        branch_u[bid] = int(pid_to_node.get(u_pid, -1))
        branch_v[bid] = int(pid_to_node.get(v_pid, -1))

    # ---------- 基于 topo_nodes 的 branch 邻接 ----------
    node_incident: List[Set[int]] = [set() for _ in range(len(topo_nodes))]
    for bid in range(num_branches_raw):
        u = branch_u[bid]
        v = branch_v[bid]
        if u >= 0:
            node_incident[u].add(bid)
        if v >= 0:
            node_incident[v].add(bid)

    branch_adj_raw: Dict[int, Set[int]] = {b: set() for b in range(num_branches_raw)}
    for nid, inc in enumerate(node_incident):
        inc_list = list(inc)
        for i in range(len(inc_list)):
            for j in range(i + 1, len(inc_list)):
                a = inc_list[i]; b = inc_list[j]
                branch_adj_raw[a].add(b)
                branch_adj_raw[b].add(a)

    # ---------- 可选：ESDF 保守桥接（默认关闭） ----------
    virtual_junctions: List[Dict] = []
    if TOPO_ENABLE_BRIDGING and (esdf_mm is not None) and (TOPO_BRIDGE_MAX_BRIDGES > 0):
        # 注意：桥接只改 branch_adj，不改几何线段/分支数量
        branch_adj_raw, virtual_junctions, point_degree, point_tags = _bridge_components_with_virtual_junctions(
            pts_m=pts_m,
            lines=lines,
            branch_adj=branch_adj_raw,
            point_degree=point_degree,
            point_tags=point_tags,
            esdf_mm=esdf_mm,
            origin_mm=origin_mm,
            voxel_mm=voxel_mm,
        )

    # ---------- 构建 branches_raw（审计用） ----------
    branches_raw: List[Dict] = []
    branch_len_m = np.zeros(num_branches_raw, dtype=np.float64)

    # junction_artifact 判别阈值：默认与 merge_tol 绑定（更稳）
    # 经验：分叉处被“切碎”的伪段往往很短，而且两端属于同一 topo node
    if merge_tol_mm is None:
        merge_tol_mm = float(ENDPOINT_MERGE_VOXELS) * float(voxel_mm)
    JUNC_ARTIFACT_MAX_LEN_MM = max(2.0 * merge_tol_mm, 0.60)  # 至少 0.6mm，避免过严

    # 先算 node degree（以 raw incident 为准）
    node_degree_raw = np.array([len(s) for s in node_incident], dtype=np.int32)

    for bid, ids in enumerate(lines):
        ids = list(ids) if ids is not None else []
        if len(ids) < 2:
            branches_raw.append({
                "branch_id": int(bid),
                "point_indices": [],
                "u_node": -1,
                "v_node": -1,
                "u_pid": int(branch_u_pid[bid]),
                "v_pid": int(branch_v_pid[bid]),
                "length_m": 0.0,
                "length_mm": 0.0,
                "radius_stats": {"mean_m": 0.0, "min_m": 0.0, "max_m": 0.0},
                "curvature_stats": {"mean_1_per_m": 0.0, "max_1_per_m": 0.0},
                "node_degree_uv": {"du": 0, "dv": 0},
                "branch_type": "degenerate",   # ✅关键：标记退化
                "heterogeneity": {
                    "score": 0.0,
                    "is_heterogeneous": False,
                    "rel_range_r": 0.0,
                    "rel_range_k": 0.0,
                },
                "segments": [],
            })
            continue

        ids_np = np.asarray(ids, dtype=np.int64)
        coords = pts_m[ids_np]  # (K,3) m
        K = coords.shape[0]

        if K >= 2:
            seg = np.linalg.norm(np.diff(coords, axis=0), axis=1)
            L = float(seg.sum())
        else:
            L = 0.0
        branch_len_m[bid] = L
        L_mm = L * 1000.0

        r_branch = radius_m[ids_np]
        r_mean = float(r_branch.mean()) if r_branch.size else 0.0
        r_min  = float(r_branch.min()) if r_branch.size else 0.0
        r_max  = float(r_branch.max()) if r_branch.size else 0.0

        k_mean, k_max, kappa_arr = _branch_curvature_stats(coords)

        u_node = int(branch_u[bid])
        v_node = int(branch_v[bid])

        du = int(node_degree_raw[u_node]) if u_node >= 0 else 0
        dv = int(node_degree_raw[v_node]) if v_node >= 0 else 0

        # 分支类型（raw）
        btype = "trunk"
        if u_node == v_node and u_node >= 0:
            btype = "junction_artifact" if (L_mm <= JUNC_ARTIFACT_MAX_LEN_MM) else "self_loop"
        else:
            # leaf/isolated/tiny_leaf
            if du == 1 and dv == 1:
                btype = "isolated_short" if (L_mm < max(2.0 * BRANCH_TINY_LEAF_LEN_MM, 0.8)) else "isolated"
            elif du == 1 or dv == 1:
                btype = "tiny_leaf" if (L_mm < BRANCH_TINY_LEAF_LEN_MM) else "leaf"
            else:
                btype = "trunk"

        # 异质性指标
        eps = 1e-9
        rel_range_r = (r_max - r_min) / (r_mean + eps) if r_mean > 0 else 0.0
        rel_range_k = (float(kappa_arr.max() - kappa_arr.min()) / (k_mean + eps)) if (k_mean > 0 and kappa_arr.size) else 0.0
        hetero_score = float(max(rel_range_r, rel_range_k))
        is_heterogeneous = bool(hetero_score > 0.60)

        subsegments = _segment_branch_by_variation(
            coords,
            r_branch=r_branch,
            kappa_arr=kappa_arr,
            r_rel_thresh=0.35,
            k_rel_thresh=0.50,
            min_seg_points=4,
            min_seg_len_m=0.0008,
            hetero_force_thresh=0.60,
            min_total_len_force_m=0.0020,
            max_forced_segments=4,
        )

        branches_raw.append({
            "branch_id": int(bid),
            "point_indices": [int(i) for i in ids],
            "u_node": int(u_node),
            "v_node": int(v_node),
            "u_pid": int(branch_u_pid[bid]),
            "v_pid": int(branch_v_pid[bid]),
            "length_m": float(L),
            "length_mm": float(L_mm),
            "radius_stats": {"mean_m": r_mean, "min_m": r_min, "max_m": r_max},
            "curvature_stats": {"mean_1_per_m": float(k_mean), "max_1_per_m": float(k_max)},
            "node_degree_uv": {"du": int(du), "dv": int(dv)},
            "branch_type": str(btype),
            "heterogeneity": {
                "score": hetero_score,
                "is_heterogeneous": is_heterogeneous,
                "rel_range_r": float(rel_range_r),
                "rel_range_k": float(rel_range_k),
            },
            "segments": [{"start_index": int(s), "end_index": int(e)} for (s, e) in subsegments],
        })
    # ---------- ✅把虚拟点边注入 branches_raw（仅供 planner 建 point-graph；不改变拓扑语义） ----------
    # 注意：这些“分支”只包含 2 个点 [rep_pid, pid]，branch_type 标为 virtual_point_edge，
    # KEEP_ALL_BRANCHES=False 时会被 major 过滤掉，从而不影响 junction/branches 语义。
    next_raw_id = int(len(branches_raw))
    if virtual_point_edges:
        for e in virtual_point_edges:
            u_pid = int(e["u_pid"])
            v_pid = int(e["v_pid"])
            L_mm  = float(e["dist_mm"])
            topo_node_id = int(e.get("topo_node_id", -1))

            branches_raw.append({
                "branch_id": int(next_raw_id),
                "point_indices": [u_pid, v_pid],
                "u_node": int(topo_node_id),
                "v_node": int(topo_node_id),
                "u_pid": int(u_pid),
                "v_pid": int(v_pid),
                "length_m": float(L_mm * 1e-3),
                "length_mm": float(L_mm),
                "radius_stats": {"mean_m": 0.0, "min_m": 0.0, "max_m": 0.0},
                "curvature_stats": {"mean_1_per_m": 0.0, "max_1_per_m": 0.0},
                "node_degree_uv": {"du": 0, "dv": 0},
                "branch_type": "virtual_point_edge",
                "heterogeneity": {
                    "score": 0.0,
                    "is_heterogeneous": False,
                    "rel_range_r": 0.0,
                    "rel_range_k": 0.0,
                },
                "segments": [{"start_index": 0, "end_index": 1}],
                "meta_vpe": {
                    "alpha": float(VIRTUAL_EDGE_WEIGHT_ALPHA),
                    "max_len_mm": float((merge_tol_mm + 0.05) if (VIRTUAL_EDGE_MAX_LEN_MM is None) else VIRTUAL_EDGE_MAX_LEN_MM),
                    "min_esdf_mm": float(VIRTUAL_EDGE_MIN_ESDF_MM),
                },
            })
            next_raw_id += 1
    # ✅更新 raw 分支计数（因为我们注入了虚拟点边）
    num_branches_raw_total = int(len(branches_raw))

    # ---------- 过滤 major branches（让拓扑更接近真实结构） ----------
    keep_mask = np.ones(num_branches_raw_total, dtype=bool)
    if not KEEP_ALL_BRANCHES:
        for i, b in enumerate(branches_raw):
            t = b.get("branch_type", "")
            if t in ("junction_artifact", "tiny_leaf", "isolated_short", "degenerate", "virtual_point_edge"):
                keep_mask[i] = False

    kept_old_ids = [i for i in range(num_branches_raw_total) if keep_mask[i]]
    old_to_new = {old: new for new, old in enumerate(kept_old_ids)}
    num_branches = len(kept_old_ids)

    # 重新构建 branches（major）
    branches: List[Dict] = []
    for new_id, old_id in enumerate(kept_old_ids):
        b = dict(branches_raw[old_id])
        b["branch_id_raw"] = int(old_id)   # ✅保留原始 raw id，审计/对照用
        b["branch_id"] = int(new_id)       # ✅major 重编号仍保留
        branches.append(b)

    # 重新构建 topo_nodes（major incident）
    topo_nodes_major: List[Dict] = []
    node_incident_major: List[List[int]] = []
    for tn in topo_nodes:
        inc_raw = tn.get("incident_branches_raw", [])
        inc_major = [old_to_new[int(b)] for b in inc_raw if int(b) in old_to_new]
        tn2 = dict(tn)
        tn2["incident_branches"] = [int(x) for x in sorted(set(inc_major))]
        tn2["degree"] = int(len(tn2["incident_branches"]))
        topo_nodes_major.append(tn2)
        node_incident_major.append(set(tn2["incident_branches"]))

    # junctions（更符合“分叉”：degree>=3）
    junctions: List[Dict] = []
    for tn in topo_nodes_major:
        deg_major = int(tn.get("degree", 0))        # major incident 的度
        deg_raw   = int(tn.get("degree_raw", 0))    # raw incident 的度（聚类原始）

        if deg_major >= 3:
            rep_pid = int(tn.get("rep_pid", (tn["point_indices"][0] if tn.get("point_indices") else -1)))
            junctions.append({
                "junction_id": int(len(junctions)),
                "point_index": int(rep_pid),

                # ✅两个度都保留
                "degree": int(deg_major),
                "degree_major": int(deg_major),
                "degree_raw": int(deg_raw),

                "branches": [int(b) for b in (tn.get("incident_branches", []) or [])],              # major
                "incident_branches": [int(b) for b in (tn.get("incident_branches", []) or [])],     # major
                "incident_branches_raw": [int(b) for b in (tn.get("incident_branches_raw", []) or [])],

                "topo_node_id": int(tn["node_id"]),
            })


    # 重新构建 branch_adj（major）
    branch_adj = {b: set() for b in range(num_branches)}
    for nid, inc in enumerate(node_incident_major):
        inc_list = list(inc)
        for i in range(len(inc_list)):
            for j in range(i + 1, len(inc_list)):
                a = inc_list[i]; b = inc_list[j]
                branch_adj[a].add(b)
                branch_adj[b].add(a)

    # edges（保留 branch_id + length）
    edges = [
        [int(b["u_node"]), int(b["v_node"]), int(b["branch_id"]), float(b["length_m"])]
        for b in branches
    ]

    # ---------- 打包 JSON ----------
    graph = {
        "units": {"space": "m"},
        "num_points": int(N),
        "num_branches": int(num_branches),
        "num_branches_raw": int(num_branches_raw_total),

        "points": pts_m.tolist(),
        "points_snapped_m": pts_m_snapped.tolist(),  # ✅可视化无缝用

        "point_radius_m": radius_m.astype(float).tolist(),
        "point_esdf_signed_mm": esdf_signed_mm.astype(float).tolist(),
        "point_degree": [int(d) for d in point_degree],
        "point_tags": point_tags,

        # 拓扑节点（真实分叉/连接关系建议看它）
        "topo_nodes": topo_nodes_major,

        # 分支：major + raw（审计）
        "branches": branches,
        "branches_raw": branches_raw,

        # junctions：degree>=3
        "junctions": junctions,

        "branch_adj": [[int(v) for v in sorted(branch_adj.get(bid, []))] for bid in range(num_branches)],
        "virtual_junctions": virtual_junctions,
        "edges": edges,

        "meta": {
            "origin_xyz_m": [float(origin_mm[0]) * 1e-3, float(origin_mm[1]) * 1e-3, float(origin_mm[2]) * 1e-3],
            "voxel_m": float(voxel_mm * 1e-3),
            "points_snapped_note": "for visualization only: endpoint points of each topo_node snapped to topo center (topology unchanged)",
            "axis_order": "ZYX for arrays",
            "esdf_semantics": "inside>0, wall=0, outside<0",

            "endpoint_merge_tol_mm": float(merge_tol_mm),
            "junction_artifact_max_len_mm": float(JUNC_ARTIFACT_MAX_LEN_MM),
            "kept_branch_policy": ("KEEP_ALL_BRANCHES" if KEEP_ALL_BRANCHES else "drop junction_artifact/tiny_leaf/isolated_short"),

            # planner point-graph repair (virtual point edges within topo_node)
            "enable_virtual_point_edges": bool(ENABLE_VIRTUAL_POINT_EDGES),
            "virtual_point_edges_added": int(len(virtual_point_edges) if "virtual_point_edges" in locals() and virtual_point_edges else 0),
            "virtual_edge_min_esdf_mm": float(VIRTUAL_EDGE_MIN_ESDF_MM),
            "virtual_edge_max_len_mm": float((merge_tol_mm + 0.05) if (VIRTUAL_EDGE_MAX_LEN_MM is None) else VIRTUAL_EDGE_MAX_LEN_MM),
            "virtual_edge_weight_alpha": float(VIRTUAL_EDGE_WEIGHT_ALPHA),
        },
    }

    # 本地 summary（给打印和 main 用）
    summary_local = {
        "num_points": int(N),
        "num_branches_raw": int(num_branches_raw_total),
        "num_branches_major": int(num_branches),
        "num_junctions_major": int(len(junctions)),
    }

    # ---------- 拓扑校验（不改拓扑） ----------
    audit_summary = {}
    if AUDIT_ENABLE:
        audit = _audit_centerline_graph(graph, outdir)
        audit_summary = audit.get('summary', {}) or {}
        graph['meta']['audit_summary'] = audit_summary

    out_path = os.path.join(outdir, "centerline_graph.json")
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(graph, f, indent=2)

    print(f" - centerline_graph.json (rich) saved: {os.path.abspath(out_path)}")
    print(f"[graph_rich] branches: raw={num_branches_raw_total} -> major={num_branches}, junctions={len(junctions)}")

    # ✅ 在“处理完成后的 JSON”基础上打印一个可对齐的 summary 行
    meta = graph.get("meta", {})
    kept_policy = meta.get("kept_branch_policy", "")
    endpoint_merge_tol_mm = meta.get("endpoint_merge_tol_mm", None)

    # 这里打印的是“最终供规划使用的 JSON 统计”
    print(
        "[GRAPH_JSON] summary_for_planner: "
        f"points={summary_local['num_points']}, "
        f"branches_major={summary_local['num_branches_major']}, "
        f"branches_raw={summary_local['num_branches_raw']}, "
        f"junctions={summary_local['num_junctions_major']}, "
        f"endpoint_merge_tol_mm={endpoint_merge_tol_mm:.3f} "
        f"policy={kept_policy}"
    )

    if audit_summary:
        print(
            "[GRAPH_JSON] audit_summary: "
            f"components={audit_summary.get('n_components')}, "
            f"is_connected={audit_summary.get('is_connected')}, "
            f"cycle_count={audit_summary.get('cycle_count')}"
        )

    # 返回 summary_local，给 main() 写 stats.yaml 或其他脚本对齐使用
    return summary_local

def main():
    global WRITE_STATS
    """
    从预处理目录加载：
      - meta.yaml / esdf.npy
      - centerline.vtp（由 vessel_centerline_extractor.py 生成）

    然后：
      - 基于 ESDF + centerline 构建富语义图结构（branches / junctions / radius 等）
      - 导出 centerline_graph.json；统计报告需要显式开启
    """

    # ==== 0) 参数处理：允许无参数时使用脚本顶部默认配置 ====
    if len(sys.argv) == 1:
        class _Args: pass
        args = _Args()
        args.in_dir  = INPUT_DIR
        args.out_dir = OUTPUT_DIR or INPUT_DIR
        args.write_stats = WRITE_STATS
    else:
        parser = argparse.ArgumentParser(
            "Vascular centerline graph builder (from precomputed centerline & ESDF)"
        )
        parser.add_argument(
            "--in", dest="in_dir", type=str, required=True,
            help="预处理目录（包含 meta.yaml / esdf.npy / centerline.vtp 等）",
        )
        parser.add_argument(
            "--out", dest="out_dir", type=str, default=None,
            help="输出目录，默认与 --in 相同",
        )
        parser.add_argument(
            "--write-stats", dest="write_stats", action="store_true", default=WRITE_STATS,
            help="额外写入 centerline_stats.yaml；默认关闭",
        )
        args = parser.parse_args()

    WRITE_STATS = bool(args.write_stats)

    # ==== 1) 规范路径 ====
    in_dir  = os.path.abspath(args.in_dir)
    out_dir = os.path.abspath(args.out_dir or args.in_dir)
    _ensure_dir(out_dir)

    _tick("start")
    print(f"[IO] in_dir  = {in_dir}")
    print(f"[IO] out_dir = {out_dir}")

    # ==== 2) 加载 meta / ESDF ====
    meta_path = os.path.join(in_dir, "meta.yaml")
    if not os.path.isfile(meta_path):
        raise FileNotFoundError(f"meta.yaml not found in {in_dir}")

    with open(meta_path, "r") as f:
        meta = yaml.safe_load(f)

    origin_xyz = np.asarray(meta["origin_xyz"], dtype=np.float64)   # m
    voxel      = float(meta["voxel"])                               # m
    shape_zyx  = tuple(int(x) for x in meta["shape_zyx"])

    esdf_path = os.path.join(in_dir, "esdf.npy")
    if not os.path.isfile(esdf_path):
        raise FileNotFoundError(f"esdf.npy not found in {in_dir}")

    esdf_m  = np.load(esdf_path).astype(np.float32)  # m
    _tick("loaded precomputed ESDF")

    # （可选）如果你想保留一致性检查再打开；否则完全不需要加载这三个
    # for fn in ("occupancy.npy", "inside.npy", "outside.npy"):
    #     p = os.path.join(in_dir, fn)
    #     if not os.path.isfile(p):
    #         print(f"[WARN] {fn} missing (not required for graph): {p}")

    # 衍生：mm 单位（供 rich graph 使用）
    esdf_mm   = (esdf_m * 1000.0).astype(np.float32)
    origin_mm = tuple((origin_xyz * 1000.0).tolist())
    voxel_mm  = float(voxel) * 1000.0

    print(f"[META] voxel = {voxel_mm:.4f} mm, shape(ZYX)={shape_zyx}, origin(mm)={origin_mm}")

    # ==== 3) 加载中心线 vtp ====
    cl_path = os.path.join(in_dir, "centerline.vtp")
    if not os.path.isfile(cl_path):
        raise FileNotFoundError(
            f"centerline.vtp not found in {in_dir}，"
            f"请先运行 vessel_centerline_extractor.py 生成中心线。"
        )

    reader = vtk.vtkXMLPolyDataReader()
    reader.SetFileName(cl_path)
    reader.Update()
    poly = reader.GetOutput()

    if (poly is None) or (poly.GetPoints() is None) or (poly.GetPoints().GetNumberOfPoints() == 0):
        raise RuntimeError(
            "加载到的 centerline.vtp 为空，请检查上一阶段中心线提取是否成功。"
        )

    n_pts  = int(poly.GetPoints().GetNumberOfPoints())
    n_line = int(poly.GetLines().GetNumberOfCells())

    print(f"[CENTERLINE] loaded precomputed centerline: {n_pts} pts, {n_line} vtk-lines")
    _tick("centerline loaded (from extractor)")

    # ==== 4) 导出 rich graph ====
    try:
        summary = _export_centerline_graph_rich(
            poly,
            out_dir,
            esdf_mm=esdf_mm,
            origin_mm=origin_mm,
            voxel_mm=voxel_mm,
        ) or {}

        # 统计报告仅在显式开启时写入项目 runs/<experiment_id>/。
        stats_yaml = {
            "num_points":        int(summary.get("num_points", n_pts)),
            "num_lines_vtk":     n_line,

            # 来自你新函数的摘要（major/raw）
            "num_branches":      int(summary.get("num_branches_major", n_line)),
            "num_branches_raw":  int(summary.get("num_branches_raw", n_line)),
            "num_junctions":     int(summary.get("num_junctions_major", 0)),

            # 关键拓扑参数（强烈建议记录）
            "keep_all_branches": bool(KEEP_ALL_BRANCHES),
            "endpoint_merge_voxels": int(ENDPOINT_MERGE_VOXELS),
            "branch_tiny_leaf_len_mm": float(BRANCH_TINY_LEAF_LEN_MM),
            "topo_enable_bridging": bool(TOPO_ENABLE_BRIDGING),
        }
        if WRITE_STATS:
            with open(os.path.join(out_dir, "centerline_stats.yaml"), "w", encoding="utf-8") as f:
                yaml.safe_dump(stats_yaml, f, sort_keys=False, allow_unicode=True)
            print(" - centerline_stats.yaml saved")

    except Exception as e:
        print("[graph_rich][FATAL] export failed:", e)
        traceback.print_exc()
        raise

    _tick("centerline graph exported")
    _tick("all done")
    print("\n✅ Centerline graph built (no extra visualization).")

if __name__ == "__main__":
    try:
        _tick("init")
        main()
    except KeyboardInterrupt:
        print("\n[Ctrl-C] aborted.")
    except Exception as e:
        print("[FATAL]", e)
        traceback.print_exc()
        sys.exit(1)
