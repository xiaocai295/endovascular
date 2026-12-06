"""参考路径与目标分支几何：只读、可复现、运行前固定。

- 参考路径：`data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy`
  （CA-DFR 优化 + Laplacian 平滑，manifest `out` 字段；起点与插入点逐位一致，
  前 66.7 mm 与 `brain_branch_1_smoothed.npy` 最大偏差 < 0.01 mm，
  之后明确进入 branch_155）。
- 交叉校验：`brain_branch_1_smoothed.npy`（只在入口→首分叉，终点=分叉）。
- 目标分支：brain_branch_155（从分叉 J=[79.7302,109.7202,35.0614] 到
  [75.61,109.34,38.53]，长 5.47 mm，半径 0.69–0.97 mm）。
- 对照分支：brain_branch_156（另一支，用于“是否误入”的归属判定）。

坐标单位统一为 mm，与 branches.json / 碰撞网格一致。
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

ENDO_ROOT = Path(__file__).resolve().parents[3]
BRANCHES_JSON = ENDO_ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
MANIFEST_JSON = ENDO_ROOT / "data/ica_paths/brain_ca_dfr/manifest.json"


def _arc_lengths(p: np.ndarray) -> np.ndarray:
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def _tangents(p: np.ndarray) -> np.ndarray:
    u = np.diff(p, axis=0)
    u /= np.maximum(np.linalg.norm(u, axis=1)[:, None], 1e-12)
    return np.vstack([u, u[-1]])


def _curvature(p: np.ndarray, s: np.ndarray) -> np.ndarray:
    t = _tangents(p)
    k = np.zeros(len(p))
    if len(p) > 2:
        du = t[2:] - t[:-2]
        li = (np.diff(s)[1:] + np.diff(s)[:-1]) / 2.0
        k[1:-1] = np.linalg.norm(du, axis=1) / (2.0 * np.maximum(li, 1e-9))
        k[0] = k[1]
        k[-1] = k[-2]
    return k


@dataclass
class Polyline:
    name: str
    points: np.ndarray
    s: np.ndarray
    tangents: np.ndarray
    curvature: np.ndarray
    radii: Optional[np.ndarray] = None

    @property
    def length(self) -> float:
        return float(self.s[-1])


def load_manifest_entry(branch_name: str) -> Dict:
    with open(MANIFEST_JSON, encoding="utf-8") as f:
        man = json.load(f)
    for e in man["paths"]:
        if e["branch"] == branch_name:
            return e
    raise KeyError(f"manifest 中不存在 {branch_name}")


def load_path(branch_name: str, expect_sha: bool = True) -> Polyline:
    e = load_manifest_entry(branch_name)
    p = ENDO_ROOT / e["out"]
    if not p.exists():
        raise FileNotFoundError(f"参考路径不存在: {p}")
    import hashlib
    sha = hashlib.sha256(p.read_bytes()).hexdigest()
    if expect_sha and sha != e["sha256"]:
        raise ValueError(f"参考路径 SHA256 不匹配: {p}")
    arr = np.load(p).astype(np.float64)
    if arr.ndim != 2 or arr.shape[1] != 3:
        raise ValueError(f"参考路径形状非法: {arr.shape}")
    units = str(e.get("units"))
    if units == "m":
        arr = arr * 1000.0
    elif units != "mm":
        raise ValueError(f"参考路径单位非法: {units!r}（只允许 mm 或 m）: {p}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"参考路径含 NaN/Inf: {p}")
    if len(arr) < 2:
        raise ValueError(f"参考路径点数不足: {arr.shape}")
    seg = np.linalg.norm(np.diff(arr, axis=0), axis=1)
    if float(seg.min()) <= 1e-9:
        raise ValueError(f"参考路径含重复点/零长度段: {p}")
    if np.linalg.norm(arr[-1] - np.asarray(e["goal_mm"], float)) > 2.0:
        raise ValueError("参考路径终点与 manifest goal 不一致")
    return Polyline(branch_name, arr, _arc_lengths(arr), _tangents(arr), _curvature(arr, _arc_lengths(arr)))


class BranchSet:
    """分支中心线集合（branches.json），用于分叉归属与目标分支进度。"""

    def __init__(self, names: List[str]):
        with open(BRANCHES_JSON, encoding="utf-8") as f:
            data = json.load(f)
        by = {b["name"]: b for b in data["branches"]}
        self.lines: Dict[str, Polyline] = {}
        for n in names:
            b = by[n]
            p = np.asarray(b["coordinates"], float)
            self.lines[n] = Polyline(n, p, _arc_lengths(p), _tangents(p),
                                     _curvature(p, _arc_lengths(p)),
                                     np.asarray(b["radii"], float))
        self._trees = {n: cKDTree(l.points) for n, l in self.lines.items()}

    def branch(self, name: str) -> Polyline:
        return self.lines[name]

    def nearest(self, name: str, point: np.ndarray) -> Tuple[int, float]:
        d, i = self._trees[name].query(np.asarray(point, float))
        return int(i), float(d)

    def attribution(self, point: np.ndarray, candidates: List[str]) -> Dict:
        out = {}
        for n in candidates:
            i, d = self.nearest(n, point)
            out[n] = {"index": i, "lateral_mm": d, "arc_mm": float(self.lines[n].s[i])}
        best = min(candidates, key=lambda n: out[n]["lateral_mm"])
        return {"distances": out, "nearest": best,
                "margin_mm": float(sorted(out[n]["lateral_mm"] for n in candidates)[1]
                                   - out[best]["lateral_mm"]) if len(candidates) > 1 else float("nan")}


def oriented_from_junction(line: Polyline, junction: np.ndarray) -> Tuple[Polyline, float]:
    """把分支中心线定向为“从分叉点出发”。返回 (定向后的折线, 分叉点侧端点距离)。

    注意：坐标顺序若被反转，半径序列必须同步反转，否则 J 端半径会错配到
    远端。切向/曲率/弧长都在反转后的坐标上重新计算。
    """
    d0 = float(np.linalg.norm(line.points[0] - junction))
    d1 = float(np.linalg.norm(line.points[-1] - junction))
    radii = line.radii
    if d0 <= d1:
        p = line.points
        attach = d0
    else:
        p = line.points[::-1]
        if radii is not None:
            radii = np.asarray(radii, float)[::-1]
        attach = d1
    s = _arc_lengths(p)
    return Polyline(line.name, p, s, _tangents(p), _curvature(p, s), radii), attach


@dataclass
class ContinuousProjection:
    """折线中心线的连续（线段）投影结果。"""
    arc_mm: float          # 从分支起点（J）起算的弧长
    lateral_mm: float      # 到中心线的垂直距离
    segment: int
    t: float               # 段内参数 [0,1]
    point: np.ndarray      # 投影点
    tangent: np.ndarray    # 投影处插值切向（单位）
    radius_mm: float       # 投影处插值半径（无半径数据则 NaN）

    def as_dict(self) -> Dict:
        return {
            "arc_mm": float(self.arc_mm),
            "lateral_mm": float(self.lateral_mm),
            "segment": int(self.segment),
            "t": float(self.t),
            "point": np.asarray(self.point, float).tolist(),
            "tangent": np.asarray(self.tangent, float).tolist(),
            "radius_mm": float(self.radius_mm),
        }


def project_continuous(line: Polyline, point) -> ContinuousProjection:
    """把点连续投影到折线（逐段 clamp），而不是吸附到最近离散顶点。

    - 弧长 = s[k] + t*(s[k+1]-s[k])，从定向后的起点（J）起算；
    - 切向 = 段两端切向按 t 插值后归一化；
    - 半径 = 段两端半径按 t 插值（与坐标顺序同步）。
    """
    P = np.asarray(line.points, float)
    p = np.asarray(point, float).reshape(3)
    if len(P) < 2:
        d = float(np.linalg.norm(p - P[0]))
        return ContinuousProjection(float(line.s[0]), d, 0, 0.0, P[0].copy(),
                                    np.asarray(line.tangents[0], float),
                                    float(line.radii[0]) if line.radii is not None else float("nan"))
    A = P[:-1]
    B = P[1:]
    ab = B - A
    L2 = np.einsum("ij,ij->i", ab, ab)
    ap = p[None, :] - A
    t = np.where(L2 > 1e-18, np.einsum("ij,ij->i", ap, ab) / np.maximum(L2, 1e-18), 0.0)
    t = np.clip(t, 0.0, 1.0)
    q = A + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    tk = float(t[k])
    tangent = (1.0 - tk) * np.asarray(line.tangents[k], float) \
        + tk * np.asarray(line.tangents[k + 1], float)
    n = float(np.linalg.norm(tangent))
    tangent = tangent / n if n > 1e-12 else np.asarray(line.tangents[k], float)
    radius = float("nan")
    if line.radii is not None:
        radius = float((1.0 - tk) * float(line.radii[k]) + tk * float(line.radii[k + 1]))
    arc = float(line.s[k] + tk * (line.s[k + 1] - line.s[k]))
    return ContinuousProjection(arc, float(d[k]), k, tk, q[k].copy(), tangent, radius)


class ContinuousBranch:
    """连续投影版分支评价（弧长从 J 起算）。"""

    def __init__(self, line: Polyline):
        self.line = line

    def project(self, point) -> ContinuousProjection:
        return project_continuous(self.line, point)

    def tangent_at(self, arc_mm: float) -> np.ndarray:
        """按弧长线性插值切向（越界 clamp 到两端）。"""
        s = self.line.s
        i = int(np.clip(np.searchsorted(s, arc_mm), 0, len(s) - 1))
        if i == 0:
            return np.asarray(self.line.tangents[0], float)
        x0, x1 = s[i - 1], s[i]
        t = 0.0 if x1 - x0 < 1e-12 else float(np.clip((arc_mm - x0) / (x1 - x0), 0.0, 1.0))
        v = (1 - t) * self.line.tangents[i - 1] + t * self.line.tangents[i]
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-12 else np.asarray(self.line.tangents[i], float)

    def point_at(self, arc_mm: float) -> np.ndarray:
        """按弧长线性插值中心线点（越界 clamp）。"""
        s = self.line.s
        i = int(np.clip(np.searchsorted(s, arc_mm), 0, len(s) - 1))
        if i == 0:
            return np.asarray(self.line.points[0], float)
        x0, x1 = s[i - 1], s[i]
        t = 0.0 if x1 - x0 < 1e-12 else float(np.clip((arc_mm - x0) / (x1 - x0), 0.0, 1.0))
        return (1 - t) * np.asarray(self.line.points[i - 1], float) \
            + t * np.asarray(self.line.points[i], float)

    def mean_tangent(self, arc_lo: float, arc_hi: float) -> np.ndarray:
        """弧长区间上的平均方向（区段弦方向），用于“实际进入方向”判据。"""
        p0 = self.point_at(float(arc_lo))
        p1 = self.point_at(float(arc_hi))
        d = p1 - p0
        n = float(np.linalg.norm(d))
        if n < 1e-12:
            return self.tangent_at(float(arc_hi))
        return d / n


class PathTracker:
    """带时间连续性约束的局部弧长投影（避免分叉/自接近处跳变）。

    提供两种投影：
    - `project()`        最近离散点（历史口径，仅保留兼容性）；
    - `project_continuous()` 线段连续投影（弧长/横向/切向都在线段上插值），
      用于真实空间增量、受阻窗口与推进效率评价。
    """

    def __init__(self, line: Polyline, window_mm: float = 6.0):
        self.line = line
        self.window_mm = float(window_mm)
        self.index: Optional[int] = None

    def reset(self, index: int = 0) -> None:
        self.index = int(index)

    def project(self, point: np.ndarray) -> Dict:
        p = np.asarray(point, float)
        if self.index is None:
            lo, hi = 0, len(self.line.points)
        else:
            s0 = float(self.line.s[self.index])
            lo = int(np.searchsorted(self.line.s, s0 - self.window_mm, side="left"))
            hi = int(np.searchsorted(self.line.s, s0 + self.window_mm, side="right"))
            hi = max(lo + 1, hi)
        seg = self.line.points[lo:hi]
        d = np.linalg.norm(seg - p[None, :], axis=1)
        j = int(np.argmin(d))
        self.index = lo + j
        return {
            "index": self.index,
            "arc_mm": float(self.line.s[self.index]),
            "lateral_mm": float(d[j]),
            "tangent": self.line.tangents[self.index].tolist(),
            "curvature_1_per_mm": float(self.line.curvature[self.index]),
        }

    def project_continuous(self, point: np.ndarray) -> Dict:
        """线段连续投影：不做 0.1 mm 离散量化，弧长/切向/曲率按段内参数插值。"""
        line = self.line
        p = np.asarray(point, float).reshape(3)
        n_pts = len(line.points)
        if n_pts < 2:
            return {"index": 0, "arc_mm": float(line.s[0]),
                    "lateral_mm": float(np.linalg.norm(p - line.points[0])),
                    "tangent": line.tangents[0].tolist(),
                    "curvature_1_per_mm": float(line.curvature[0]),
                    "segment_t": 0.0, "continuous": True}
        if self.index is None:
            lo, hi = 0, n_pts
        else:
            s0 = float(line.s[self.index])
            lo = int(np.searchsorted(line.s, s0 - self.window_mm, side="left"))
            hi = int(np.searchsorted(line.s, s0 + self.window_mm, side="right"))
            hi = max(lo + 2, min(hi, n_pts))
        A = line.points[lo:hi - 1]
        B = line.points[lo + 1:hi]
        ab = B - A
        L2 = np.einsum("ij,ij->i", ab, ab)
        ap = p[None, :] - A
        t = np.where(L2 > 1e-18, np.einsum("ij,ij->i", ap, ab) / np.maximum(L2, 1e-18), 0.0)
        t = np.clip(t, 0.0, 1.0)
        q = A + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=1)
        k = int(np.argmin(d))
        seg = lo + k
        tk = float(t[k])
        self.index = seg
        tan = (1.0 - tk) * np.asarray(line.tangents[seg], float) \
            + tk * np.asarray(line.tangents[seg + 1], float)
        nn = float(np.linalg.norm(tan))
        tan = tan / nn if nn > 1e-12 else np.asarray(line.tangents[seg], float)
        return {
            "index": seg,
            "arc_mm": float(line.s[seg] + tk * (line.s[seg + 1] - line.s[seg])),
            "lateral_mm": float(d[k]),
            "tangent": tan.tolist(),
            "curvature_1_per_mm": float((1 - tk) * line.curvature[seg]
                                        + tk * line.curvature[seg + 1]),
            "segment_t": tk,
            "continuous": True,
        }

    def at(self, arc_mm: float) -> Dict:
        i = int(np.clip(np.searchsorted(self.line.s, arc_mm), 0, len(self.line.points) - 1))
        return {"index": i, "arc_mm": float(self.line.s[i]),
                "tangent": self.line.tangents[i].tolist(),
                "point": self.line.points[i].tolist()}


def build_evidence() -> Dict:
    """运行前解析：起终点、拓扑序列、分叉弧长、目标分支几何。"""
    ref = load_path("brain_branch_131")
    base = load_path("brain_branch_1")
    branches = BranchSet(["brain_branch_1", "brain_branch_155", "brain_branch_156",
                          "brain_branch_154", "brain_branch_153", "brain_branch_48"])
    J = branches.branch("brain_branch_1").points[-1]
    s_j = float(ref.s[int(np.argmin(np.linalg.norm(ref.points - J[None, :], axis=1)))])
    b155 = branches.branch("brain_branch_155")
    b156 = branches.branch("brain_branch_156")
    o155, a155 = oriented_from_junction(b155, J)
    o156, a156 = oriented_from_junction(b156, J)
    # 参考路径共享前缀偏差（按弧长分段）
    m = ref.s <= s_j
    tree_base = cKDTree(base.points)
    dpre, _ = tree_base.query(ref.points[m])
    def seg_max(lo, hi):
        sel = (ref.s[m] >= lo) & (ref.s[m] < hi)
        return float(dpre[sel].max()) if np.any(sel) else None
    # 真分叉入射方向：branch_1 中心线末段切向
    incoming = base.tangents[-1]
    i_j = int(np.searchsorted(ref.s, s_j))
    ref_tan_j = ref.tangents[min(i_j, len(ref.points) - 1)]
    # 参考路径在分叉后 5 mm 内的分支归属
    post = (ref.s > s_j) & (ref.s <= s_j + 5.0)
    att = []
    for p in ref.points[post][::3]:
        i155, d155 = branches.nearest("brain_branch_155", p)
        i156, d156 = branches.nearest("brain_branch_156", p)
        att.append((min(d155, d156), "155" if d155 < d156 else "156"))
    # 参考路径前 75 mm 的最近分支序列（不按名字猜）
    names = ["brain_branch_1", "brain_branch_155", "brain_branch_156",
             "brain_branch_154", "brain_branch_153", "brain_branch_48"]
    seq = []
    for p in ref.points[ref.s <= 75.0][::4]:
        dd = {n: branches.nearest(n, p)[1] for n in names}
        best = min(names, key=lambda n: dd[n])
        if not seq or seq[-1] != best:
            seq.append(best)
    return {
        "reference": {
            "branch": ref.name,
            "n_points": int(len(ref.points)),
            "length_mm": ref.length,
            "start_mm": ref.points[0].tolist(),
            "end_mm": ref.points[-1].tolist(),
            "kappa_max_1_per_mm": float(ref.curvature.max()),
            "kappa_p95_1_per_mm": float(np.percentile(ref.curvature, 95)),
        },
        "branch_1_path": {
            "length_mm": base.length,
            "start_mm": base.points[0].tolist(),
            "end_mm": base.points[-1].tolist(),
            "kappa_max_1_per_mm": float(base.curvature.max()),
        },
        "junction_J_mm": J.tolist(),
        "junction_arc_on_reference_mm": s_j,
        "incoming_tangent_branch_1_end": np.asarray(incoming, float).tolist(),
        "reference_tangent_at_junction": np.asarray(ref_tan_j, float).tolist(),
        "prefix_deviation_vs_branch_1_path_mm": {
            "n_points": int(m.sum()), "max": float(dpre.max()), "mean": float(dpre.mean()),
            "max_0_to_60mm": seg_max(0.0, 60.0),
            "max_60mm_to_junction": seg_max(60.0, s_j + 1e-6),
        },
        "nearest_branch_sequence_0_75mm": seq,
        "target_branch_155": {
            "length_mm": o155.length,
            "attach_distance_to_J_mm": a155,
            "from_J_first_dir": o155.tangents[0].tolist(),
            "from_J_end_mm": o155.points[-1].tolist(),
            "radius_min_mm": float(np.min(o155.radii)),
            "radius_max_mm": float(np.max(o155.radii)),
            "angle_vs_branch_1_end_deg": float(np.degrees(np.arccos(np.clip(
                np.dot(o155.tangents[0], incoming), -1, 1)))),
            "angle_vs_reference_at_junction_deg": float(np.degrees(np.arccos(np.clip(
                np.dot(o155.tangents[0], ref_tan_j), -1, 1)))),
        },
        "other_branch_156": {
            "length_mm": o156.length,
            "attach_distance_to_J_mm": a156,
            "from_J_first_dir": o156.tangents[0].tolist(),
            "from_J_end_mm": o156.points[-1].tolist(),
            "angle_vs_branch_1_end_deg": float(np.degrees(np.arccos(np.clip(
                np.dot(o156.tangents[0], incoming), -1, 1)))),
            "angle_vs_reference_at_junction_deg": float(np.degrees(np.arccos(np.clip(
                np.dot(o156.tangents[0], ref_tan_j), -1, 1)))),
        },
        "angle_between_target_and_other_deg": float(np.degrees(np.arccos(np.clip(
            np.dot(o155.tangents[0], o156.tangents[0]), -1, 1)))),
        "post_junction_reference_attribution_0_5mm": {
            "n_sampled": len(att),
            "n_target_155": int(sum(1 for _, n in att if n == "155")),
            "n_other_156": int(sum(1 for _, n in att if n == "156")),
            "max_nearest_distance_mm": float(max(a for a, _ in att)) if att else None,
        },
    }
