"""branch_37 脚本可达性诊断的共享工具（G0-G2）。

只读观测 + 基端动作接口；不修改物理参数、不注入远端状态、不调用 set_tip_guide。

坐标系约定：
    - 仿真 `simulation.dof_positions` 与血管中心线、参考路径 `_path_vessel_cs`
      都在 vessel 坐标系（mm）。
    - 本模块所有几何计算都直接用 vessel CS，避免 fluoroscopy 的 tracking 旋转混淆。
"""
from __future__ import annotations

import json
import math
import os
import sys
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
_TRAIN = os.path.join(ROOT, "repositories", "stEVE_training", "training_scripts")
if _TRAIN not in sys.path:
    sys.path.insert(0, _TRAIN)

from eve_bench.cerebrovascular import MechanicalThrombectomy  # noqa: E402

PATH_FILE = os.path.join(
    ROOT, "data/ica_paths/brain_stitched/brain_branch_37_smoothed.npy"
)
BRANCH_JSON = os.path.join(
    ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json"
)
COLLISION_OBJ = os.path.join(
    ROOT, "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
)
VISUAL_OBJ = os.path.join(
    ROOT, "repositories/stEVE_bench/data/cerebrovascular/cerebral_visual.obj"
)
RAW_STL = "/data1/wangtao/lerobot_training/vascular_navigation/data/raw/brain/brain_vascular.stl"

# 冻结物理/器械配置（与 A0 相同；只记录，不在本模块里改）
FROZEN: Dict[str, Any] = {
    "reference_path_file": PATH_FILE,
    "path_unit": "mm",
    "path_lookahead_mm": 10.0,
    "guidewire_tip_radius_mm": 2.0,
    "guidewire_tip_angle_deg": 72.0,
    "catheter_shape": "jshaped",
    "catheter_tip_radius_mm": 2.0,
    "catheter_tip_angle_deg": 72.0,
    "guidewire_young_modulus_tip": 423600.0,
    "guidewire_young_modulus_straight": 83700.0,
    "catheter_young_modulus_tip": 79400.0,
    "catheter_young_modulus_straight": 79400.0,
    "friction": 0.1,
    "dt_simulation": 0.003,
    "lmd_alarm_mm": 0.5,
    "lmd_contact_mm": 0.15,
    "lcp_tolerance": 1e-4,
    "lcp_max_iterations": 3000,
    "lcp_build": False,
    "velocity_limit_guidewire": [40.0, 3.14],
    "velocity_limit_catheter": [40.0, 3.14],
    "image_frequency_hz": 7.5,
    "fluoroscopy_image_rot_zx": [20, 5],
}

TARGET_SEQUENCE = ["brain_branch_1", "brain_branch_156", "brain_branch_48",
                   "brain_branch_49", "brain_branch_51", "brain_branch_116",
                   "brain_branch_65", "brain_branch_37"]


# --------------------------------------------------------------------------
# 环境构建
# --------------------------------------------------------------------------
def make_intervention() -> MechanicalThrombectomy:
    return MechanicalThrombectomy(
        reference_path_file=PATH_FILE,
        path_unit="mm",
        path_lookahead_mm=10.0,
        guidewire_tip_radius=2.0,
        guidewire_tip_angle=math.radians(72.0),
        catheter_shape="jshaped",
        catheter_tip_length=15.0,
        catheter_tip_radius=2.0,
        catheter_tip_angle=math.radians(72.0),
        guidewire_young_modulus_tip=423600.0,
        guidewire_young_modulus_straight=83700.0,
        catheter_young_modulus_tip=79400.0,
        catheter_young_modulus_straight=79400.0,
        friction=0.1,
        dt_simulation=0.003,
        lcp_max_iterations=3000,
        lcp_build=False,
    )


def make_runner(impl: str = "nonmp", step_timeout: float = 600.0):
    """返回 intervention。impl = 'nonmp' | 'mp'。"""
    inter = make_intervention()
    if impl == "mp":
        inter.make_mp(step_timeout=step_timeout)
    elif impl != "nonmp":
        raise ValueError(impl)
    return inter


def reset_episode(inter, seed: int) -> None:
    """等价于 eve.Env.reset：intervention.reset(...) + InsertionPoint.reset()->reset_devices()。"""
    inter.reset(0, seed)
    inter.reset_devices()


def _up(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros_like(v)


# --------------------------------------------------------------------------
# 参考路径几何（vessel CS）
# --------------------------------------------------------------------------
class PathIndex:
    def __init__(self, path: np.ndarray) -> None:
        self.path = np.asarray(path, dtype=np.float64)
        seg = self.path[1:] - self.path[:-1]
        seg_len = np.linalg.norm(seg, axis=-1)
        u = seg / np.maximum(seg_len, 1e-12)[:, None]
        self.tangents = np.vstack([u, u[-1:]])
        self.s = np.concatenate([[0.0], np.cumsum(seg_len)])
        self.length = float(self.s[-1])
        # 与 eve_bench.pathfinder._compute_geometry 相同的法向定义（此处用 vessel CS 重算）
        normals = np.zeros_like(self.tangents)
        prev_n = np.array([1.0, 0.0, 0.0])
        if abs(float(np.dot(prev_n, self.tangents[0]))) > 0.9:
            prev_n = np.array([0.0, 1.0, 0.0])
        prev_n = prev_n - np.dot(prev_n, self.tangents[0]) * self.tangents[0]
        prev_n /= np.linalg.norm(prev_n)
        for i in range(len(self.path) - 1):
            dn = self.tangents[i + 1] - self.tangents[i]
            nd = float(np.linalg.norm(dn))
            if nd > 1e-6:
                prev_n = dn / nd
            normals[i] = prev_n
        normals[-1] = normals[-2] if len(self.path) > 1 else prev_n
        self.normals = normals
        self.binormals = np.cross(self.tangents, normals)

    def project(self, p: np.ndarray) -> Tuple[float, int, float, float]:
        """精确投影到折线；返回 (弧长 s, 最近顶点 idx, 距离, 段内 t)。"""
        a = self.path[:-1]
        b = self.path[1:]
        ab = b - a
        den = np.einsum("ij,ij->i", ab, ab)
        den = np.maximum(den, 1e-12)
        ap = p[None, :] - a
        t = np.clip(np.einsum("ij,ij->i", ap, ab) / den, 0.0, 1.0)
        q = a + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=-1)
        k = int(np.argmin(d))
        idx = k + 1 if t[k] > 0.5 else k
        return float(self.s[k] + t[k] * math.sqrt(den[k])), idx, float(d[k]), float(t[k])

    def tangent(self, idx: int) -> np.ndarray:
        return self.tangents[int(np.clip(idx, 0, len(self.tangents) - 1))]

    def frame(self, idx: int):
        j = int(np.clip(idx, 0, len(self.path) - 1))
        return self.tangents[j], self.normals[j], self.binormals[j]


# --------------------------------------------------------------------------
# 血管中心线索引 / 稳健分支识别
# --------------------------------------------------------------------------
class VesselIndex:
    def __init__(self, vessel_tree) -> None:
        pts, rad, names, owner = [], [], [], []
        self.coords: Dict[str, np.ndarray] = {}
        self.radii: Dict[str, np.ndarray] = {}
        for name in vessel_tree.keys():
            br = vessel_tree[name]
            if not hasattr(br, "radii"):
                continue
            c = np.asarray(br.coordinates, dtype=np.float64)
            r = np.asarray(br.radii, dtype=np.float64)
            if len(c) < 2:
                continue
            self.coords[name] = c
            self.radii[name] = r
            pts.append(c)
            rad.append(r)
            names.extend([name] * len(c))
            owner.extend([(name, j) for j in range(len(c))])
        self.tree = cKDTree(np.vstack(pts))
        self.rad = np.concatenate(rad)
        self.names = np.asarray(names)
        self.owner = owner

    def nearest(self, p: np.ndarray):
        d, i = self.tree.query(p)
        return str(self.names[i]), float(d), int(i), float(self.rad[i])

    def branch_distance(self, p: np.ndarray, name: str):
        c = self.coords.get(name)
        if c is None:
            return float("inf"), -1, float("nan")
        d = np.linalg.norm(c - p, axis=1)
        k = int(np.argmin(d))
        return float(d[k]), k, float(self.radii[name][k])

    def branch_arc_from_end(self, p: np.ndarray, name: str, from_end: bool = True):
        """投影到某支中心线，返回 (距离, 顶点索引, 距该支端点的弧长)。"""
        c = self.coords[name]
        seg = np.linalg.norm(np.diff(c, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg)])
        d = np.linalg.norm(c - p, axis=1)
        k = int(np.argmin(d))
        arc = float(s[-1] - s[k]) if from_end else float(s[k])
        return float(d[k]), k, arc

    def identify(self, p: np.ndarray, direction: np.ndarray,
                 prev: Optional[str] = None,
                 junction_radius: float = 1.0, margin: float = 0.12):
        """位置 + 方向 + 历史的稳健分支识别；交汇区返回 junction（不强行贴标签）。"""
        dmin, imin = self.tree.query(p)
        local_r = float(self.rad[imin])
        near = self.tree.query_ball_point(p, junction_radius)
        cand: Dict[str, Tuple[float, float, int]] = {}
        for k in near:
            n, idx = self.owner[k]
            c = self.coords[n]
            q = c[idx]
            dd = float(np.linalg.norm(p - q))
            j0, j1 = max(idx - 1, 0), min(idx + 1, len(c) - 1)
            t = c[j1] - c[j0]
            nt = float(np.linalg.norm(t))
            align = float(np.dot(direction, t / nt)) if nt > 1e-9 else 0.0
            if n not in cand or dd < cand[n][0]:
                cand[n] = (dd, align, idx)
        if not cand:
            return str(self.names[imin]), "out", float(dmin), 0.0, local_r
        ranked = sorted(cand.items(), key=lambda kv: kv[1][0])
        best_n, (best_d, best_align, _) = ranked[0]
        ambiguous = len(ranked) >= 2 and (ranked[1][1][0] - best_d) < margin
        if ambiguous:
            if prev in cand:
                return prev, "junction", best_d, best_align, local_r
            return "junction", "junction", best_d, best_align, local_r
        if prev in cand and (best_d - cand[prev][0]) < margin:
            return prev, "junction", best_d, best_align, local_r
        if best_d < max(0.6 * local_r, 0.2) and best_align > 0.2:
            return best_n, "in", best_d, best_align, local_r
        return best_n, "wall", best_d, best_align, local_r

    def path_label_intervals(self, path: np.ndarray, path_s: np.ndarray):
        d, i = self.tree.query(path)
        raw = np.asarray([self.owner[k][0] for k in i])
        chg = np.flatnonzero(raw[1:] != raw[:-1])
        starts = np.r_[0, chg + 1]
        ends = np.r_[chg, len(path) - 1]
        return raw, [(str(raw[a]), float(path_s[a]), float(path_s[b])) for a, b in zip(starts, ends)]


# --------------------------------------------------------------------------
# 仿真状态读取
# --------------------------------------------------------------------------
def read_state(inter, with_internals: bool = True) -> Dict[str, Any]:
    sim = inter.simulation
    dof = np.asarray(sim.dof_positions, dtype=np.float64)
    out: Dict[str, Any] = {
        "dof": dof,
        "ins": np.asarray(sim.inserted_lengths, dtype=np.float64),
        "rot": np.asarray(sim.rotations, dtype=np.float64),
        "sim_error": bool(sim.simulation_error),
        "error_reason": getattr(sim, "_error_reason", None),
        "vel": None,
        "index_first_node": None,
    }
    if with_internals:
        try:
            out["vel"] = np.asarray(
                sim._instruments_combined.DOFs.velocity.value, dtype=np.float64
            )
        except Exception:
            pass
        try:
            out["index_first_node"] = int(
                sim._instruments_combined.m_ircontroller.indexFirstNode.value
            )
        except Exception:
            pass
    return out


def tip_frame(dof: np.ndarray) -> Tuple[np.ndarray, np.ndarray, float, float]:
    """返回 (tip, tip 方向, J 弯曲角 rad, 近端轴段方向)。dof 为 distal-first。

    注意：只有“已插入”的节点是 active 的，更近端的节点全部停在 insertion point。
    因此轴段基线取 tip 后方 4~8 个节点；退化时逐级缩短。
    """
    tip = dof[0]
    d_tip = _up(dof[0] - dof[1])
    n = len(dof)
    # active 链：未插入的节点全部重合在 insertion point，累积弧长到此饱和
    seg = np.linalg.norm(np.diff(dof[:, :3], axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    last = int(np.argmax(cum >= total - 1e-9)) if total > 1e-9 else 1
    last = int(np.clip(last, 1, n - 1))
    target = min(5.0, max(total * 0.8, 0.2))
    j = int(np.searchsorted(cum[: last + 1], target, side="left"))
    j = int(np.clip(j, 1, max(last - 1, 1)))
    axis = _up(dof[j] - dof[j + 1]) if j + 1 < n else np.zeros(3)
    if float(np.linalg.norm(axis)) < 1e-9:
        axis = d_tip.copy()
    if np.dot(axis, d_tip) < 0:
        axis = -axis
    bend = float(np.arccos(np.clip(np.dot(d_tip, axis), -1.0, 1.0)))
    return tip, d_tip, bend, axis


def bend_phase(d_tip: np.ndarray, axis: np.ndarray) -> float:
    """J 头弯曲方向的绝对相位（rad），用于区分 rotationInstrument 与实际 J-tip 方向。

    参考系由轴段方向 axis 构造（e1 = normalize(axis × z_world)，e2 = axis × e1），
    不依赖路径法向，因此不会因路径 Frenet 框架翻转而跳变。
    """
    b = d_tip - float(np.dot(d_tip, axis)) * axis
    n = float(np.linalg.norm(b))
    if n < 1e-9:
        return float("nan")
    b = b / n
    ref = np.array([0.0, 0.0, 1.0])
    if float(np.linalg.norm(np.cross(axis, ref))) < 0.1:
        ref = np.array([0.0, 1.0, 0.0])
    e1 = _up(np.cross(axis, ref))
    e2 = np.cross(axis, e1)
    return float(math.atan2(float(np.dot(b, e2)), float(np.dot(b, e1))))


def contact_counts(sim) -> Tuple[int, int]:
    cp = cl = -1
    try:
        cp = len(sim._contact_listener.getContactPoints() or [])
    except Exception:
        pass
    try:
        cl = len(sim._line_contact_listener.getContactPoints() or [])
    except Exception:
        pass
    return int(cp), int(cl)


def lcp_info(sim) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    try:
        lcp = sim.root.getObject("LCP")
        for nm in ("tolerance", "maxIt", "build_lcp", "mu"):
            d = lcp.getData(nm)
            out[nm] = None if d is None else d.value
        out["f_graph_available"] = lcp.getData("f_graph") is not None
    except Exception as exc:  # noqa: BLE001
        out["error"] = str(exc)
    return out


# --------------------------------------------------------------------------
# 网格安全判据（G0-C）
# --------------------------------------------------------------------------
_MESH_CACHE: Dict[str, Any] = {}


def load_mesh(path: str):
    if path in _MESH_CACHE:
        return _MESH_CACHE[path]
    import pyvista as pv

    m = pv.read(path).triangulate()
    m.compute_normals(cell_normals=True, point_normals=False, inplace=True,
                      consistent_normals=True, auto_orient_normals=False,
                      split_vertices=False)
    _MESH_CACHE[path] = m
    return m


def mesh_distance(points: np.ndarray, path: str) -> np.ndarray:
    """点到三角网格表面的无符号距离（mm）。原始 STL 用这个口径。"""
    m = load_mesh(path)
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    cid, closest = m.find_closest_cell(p, return_closest_point=True)
    closest = np.asarray(closest, dtype=float).reshape(-1, 3)
    return np.linalg.norm(p - closest, axis=1)


def signed_clearance(points: np.ndarray, path: str) -> np.ndarray:
    """点到闭合碰撞网格的有符号距离：腔内为正，腔外为负。

    仅用于“是否穿壁”的几何核验，不参与仿真。法向来自 mesh.compute_normals；
    调用方需用入口点（已知在腔内）做符号自检。
    """
    m = load_mesh(path)
    p = np.asarray(points, dtype=float).reshape(-1, 3)
    cid, closest = m.find_closest_cell(p, return_closest_point=True)
    cid = np.asarray(cid, dtype=int).reshape(-1)
    closest = np.asarray(closest, dtype=float).reshape(-1, 3)
    dist = np.linalg.norm(p - closest, axis=1)
    normals = np.asarray(m.cell_data["Normals"], dtype=float)[cid]
    side = np.einsum("ij,ij->i", p - closest, normals)
    # 该网格的法向整体朝腔内：入口点（已知在腔内）side>0。
    # 用入口点做过自检（见 analyze_g0.py 的 initial 值）。
    return np.where(side > 0, dist, -dist)


def polyline_distance(points: np.ndarray, polyline: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    a = polyline[:-1]
    b = polyline[1:]
    ab = b - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    out = np.empty(len(pts))
    for i, p in enumerate(pts):
        ap = p[None, :] - a
        t = np.clip(np.einsum("ij,ij->i", ap, ab) / den, 0.0, 1.0)
        q = a + t[:, None] * ab
        out[i] = float(np.min(np.linalg.norm(p[None, :] - q, axis=-1)))
    return out


def branch_progress(p: np.ndarray, name: str, from_end: bool = True,
                    vidx: Optional[VesselIndex] = None):
    """返回 (中心线距离, 该支弧长坐标)。分支方向以 from_end 指定从哪端起算。"""
    if vidx is None:
        raise ValueError("vidx required")
    d, k, arc = vidx.branch_arc_from_end(p, name, from_end=from_end)
    return d, arc


# --------------------------------------------------------------------------
# 记录
# --------------------------------------------------------------------------
def jsonable(x):
    if isinstance(x, dict):
        return {k: jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [jsonable(v) for v in x]
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, np.ndarray):
        return x.tolist()
    return x
