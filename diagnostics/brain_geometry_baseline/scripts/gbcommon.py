"""brain_geometry_baseline 共用工具。

只读几何查询，不修改任何生产代码或数据。
复用已有资产：
  - 原始 STL: vascular_navigation/data/raw/brain/brain_vascular.stl
  - 对齐体素网格: vascular_navigation/data/processed/brain/{meta.yaml, esdf.npy, inside.npy}
  - 中心线: vascular_navigation/data/processed/brain/centerline_graph.json
  - SOFA 碰撞/可视 OBJ: endovascular/repositories/stEVE_bench/data/cerebrovascular/
  - 拼接路径: endovascular/data/ica_paths/brain_stitched/
"""
from __future__ import annotations

import json
import struct
from pathlib import Path
from typing import Tuple

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

ROOT = Path("/data1/wangtao/lerobot_training")
RAW_STL = ROOT / "vascular_navigation/data/raw/brain/brain_vascular.stl"
PROCESSED = ROOT / "vascular_navigation/data/processed/brain"
SCENE_MANIFEST = ROOT / "vascular_navigation/data/manifests/scene_manifest.json"
EVEDATA = ROOT / "endovascular/repositories/stEVE_bench/data/cerebrovascular"
COLL_OBJ = EVEDATA / "cerebral_collision.obj"
VISU_OBJ = EVEDATA / "cerebral_visual.obj"
BRANCHES_JSON = EVEDATA / "branches.json"
STITCHED_DIR = ROOT / "endovascular/data/ica_paths/brain_stitched"
OUT_DIR = ROOT / "endovascular/diagnostics/brain_geometry_baseline"


# ---------------------------------------------------------------- 读取
def read_binary_stl(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    """返回 (V (N,3) float32, F (N,3) int64)，每个三角形独立顶点。"""
    with open(path, "rb") as f:
        header = f.read(84)
        n = struct.unpack("<I", header[80:84])[0]
        dt = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("attr", "<u2")])
        data = np.fromfile(f, dtype=dt, count=n)
    if len(data) != n:
        raise ValueError(f"STL 截断: 期望 {n} 三角形，读到 {len(data)}")
    v = data["v"].reshape(-1, 3).astype(np.float32)
    f = np.arange(n * 3, dtype=np.int64).reshape(n, 3)
    return v, f


def read_obj(path: Path) -> Tuple[np.ndarray, np.ndarray]:
    """解析 OBJ（v/f，兼容 1-based 与负索引）。"""
    verts, faces = [], []
    with open(path, encoding="utf-8", errors="ignore") as fh:
        for line in fh:
            if line.startswith("v "):
                parts = line.split()
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
            elif line.startswith("f "):
                idx = []
                for tok in line.split()[1:]:
                    i = int(tok.split("/")[0])
                    idx.append(i - 1 if i > 0 else len(verts) + i)
                if len(idx) == 3:
                    faces.append(idx)
    return np.asarray(verts, np.float64), np.asarray(faces, np.int64)


def polydata(V: np.ndarray, F: np.ndarray) -> vtk.vtkPolyData:
    pd = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.ascontiguousarray(V, dtype=np.float32), deep=True))
    pd.SetPoints(pts)
    nf = len(F)
    arr = np.empty((nf, 4), dtype=np.int64)
    arr[:, 0] = 3
    arr[:, 1:] = F
    ca = vtk.vtkCellArray()
    ca.SetCells(nf, numpy_to_vtkIdTypeArray(arr.ravel(), deep=True))
    pd.SetPolys(ca)
    return pd


def weld(V: np.ndarray, F: np.ndarray, tol: float = 1e-4) -> Tuple[np.ndarray, np.ndarray]:
    """按 tol(mm) 合并重复顶点，用于拓扑审计。"""
    key = np.round(V / tol).astype(np.int64)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    # 取每个聚类第一个顶点坐标
    first = np.full(len(uniq), -1, dtype=np.int64)
    order = np.arange(len(key))
    first[inv[order[::-1]]] = order[::-1]  # 反向写入 => 保留最小索引
    Vw = V[first]
    Fw = inv.reshape(-1)[F]
    return Vw, Fw


# ---------------------------------------------------------------- 查询
class SurfaceQuery:
    """精确点到三角网最近点查询 + 射线求交。"""

    def __init__(self, V: np.ndarray, F: np.ndarray, name: str = ""):
        self.name = name
        self.V = np.asarray(V, dtype=np.float64)
        self.F = np.asarray(F, dtype=np.int64)
        self.pd = polydata(self.V, self.F)
        self.locator = vtk.vtkStaticCellLocator()
        self.locator.SetDataSet(self.pd)
        self.locator.BuildLocator()
        self._cpp = [0.0, 0.0, 0.0]
        self._cid = vtk.reference(0)
        self._sid = vtk.reference(0)
        self._d2 = vtk.reference(0.0)
        tri = self.V[self.F]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        self.face_normals = n / np.maximum(ln, 1e-30)
        self.face_areas = 0.5 * ln[:, 0]
        self._obb = None

    def closest(self, P: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """P (N,3) -> (最近点, 距离, 面索引)。"""
        P = np.atleast_2d(np.asarray(P, dtype=np.float64))
        Q = np.empty_like(P)
        cid = np.empty(len(P), dtype=np.int64)
        for i, p in enumerate(P):
            self._cpp[:] = (0.0, 0.0, 0.0)
            self.locator.FindClosestPoint(p, self._cpp, self._cid, self._sid, self._d2)
            Q[i] = self._cpp
            cid[i] = self._cid
        return Q, np.linalg.norm(Q - P, axis=1), cid

    def signed_distance(self, P: np.ndarray, normals: np.ndarray | None = None) -> np.ndarray:
        """沿面法向的有符号距离；法向朝内时，腔内点为 +。"""
        P = np.atleast_2d(np.asarray(P, dtype=np.float64))
        Q, d, cid = self.closest(P)
        n = self.face_normals[cid] if normals is None else normals[cid]
        sign = np.sign(np.einsum("ij,ij->i", P - Q, n))
        return sign * d

    def ray_hits(self, origin: np.ndarray, direction: np.ndarray) -> np.ndarray:
        """单条射线所有交点参数 t（>0），用于截面扫描。"""
        if self._obb is None:
            self._obb = vtk.vtkOBBTree()
            self._obb.SetDataSet(self.pd)
            self._obb.BuildLocator()
        direction = np.asarray(direction, dtype=np.float64)
        p2 = np.asarray(origin, dtype=np.float64) + direction * 500.0
        pts = vtk.vtkPoints()
        cells = vtk.vtkIdList()
        self._obb.IntersectWithLine(
            list(map(float, origin)), list(map(float, p2)), pts, cells
        )
        if pts.GetNumberOfPoints() == 0:
            return np.array([], dtype=np.float64)
        arr = vtk_to_numpy(pts.GetData()).astype(np.float64)
        return np.linalg.norm(arr - np.asarray(origin, dtype=np.float64), axis=1)

    def cross_section_radius(self, origin, tangent, n_rays: int = 64) -> Tuple[float, np.ndarray]:
        """在法平面内扫描 n_rays 个方向，返回最小与全部命中距离。"""
        t = np.asarray(tangent, dtype=np.float64)
        t = t / np.linalg.norm(t)
        # 构造法平面基
        ref = np.array([1.0, 0.0, 0.0])
        if abs(np.dot(ref, t)) > 0.9:
            ref = np.array([0.0, 1.0, 0.0])
        e1 = ref - np.dot(ref, t) * t
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(t, e1)
        angles = np.linspace(0, 2 * np.pi, n_rays, endpoint=False)
        best = np.inf
        all_d = np.full(n_rays, np.nan)
        for k, a in enumerate(angles):
            d = np.cos(a) * e1 + np.sin(a) * e2
            ts = self.ray_hits(origin, d)
            ts = ts[ts > 1e-6]
            if len(ts):
                all_d[k] = ts.min()
                best = min(best, ts.min())
        return best, all_d


# ---------------------------------------------------------------- ESDF
class ESDFField:
    """BAND-ESDF 三线性采样（mm 输入）。语义: 腔内(距壁<=band) > 0, 壁=0, 外/未知=-trunc。"""

    def __init__(self, scene: str = "brain"):
        import yaml

        with open(PROCESSED / "meta.yaml", encoding="utf-8") as f:
            self.meta = yaml.safe_load(f)
        self.origin_mm = np.array(self.meta["origin_xyz"], dtype=np.float64) * 1000.0
        self.voxel_mm = float(self.meta["voxel"]) * 1000.0
        self.shape = tuple(int(x) for x in self.meta["shape_zyx"])
        self.esdf = np.load(PROCESSED / "esdf.npy", mmap_mode="r")

    def sample(self, P_mm: np.ndarray) -> np.ndarray:
        """三线性插值；返回 mm，越界返回 NaN。"""
        P = np.atleast_2d(np.asarray(P_mm, dtype=np.float64))
        g = (P - self.origin_mm) / self.voxel_mm  # (N,3) xyz
        z = g[:, 2]
        y = g[:, 1]
        x = g[:, 0]
        nz, ny, nx = self.shape
        out = np.full(len(P), np.nan)
        ok = (x >= 0) & (y >= 0) & (z >= 0) & (x < nx - 1) & (y < ny - 1) & (z < nz - 1)
        if not ok.any():
            return out
        x0 = np.floor(x[ok]).astype(np.int64)
        y0 = np.floor(y[ok]).astype(np.int64)
        z0 = np.floor(z[ok]).astype(np.int64)
        fx = x[ok] - x0
        fy = y[ok] - y0
        fz = z[ok] - z0
        acc = np.zeros(ok.sum())
        for dz in (0, 1):
            wz = fz if dz else 1 - fz
            for dy in (0, 1):
                wy = fy if dy else 1 - fy
                for dx in (0, 1):
                    wx = fx if dx else 1 - fx
                    block = np.asarray(
                        self.esdf[z0 + dz, y0 + dy, x0 + dx], dtype=np.float64
                    )
                    acc += wx * wy * wz * block
        out[ok] = acc * 1000.0
        return out


# ---------------------------------------------------------------- 路径
def load_branches() -> dict:
    with open(BRANCHES_JSON, encoding="utf-8") as f:
        return json.load(f)


def branch_by_name(branches: dict, name: str) -> dict:
    for b in branches["branches"]:
        if b["name"] == name:
            return b
    raise KeyError(name)


def load_stitched_path(branch: str) -> np.ndarray:
    """brain_stitched 的 *_smoothed.npy，单位 mm。"""
    p = STITCHED_DIR / f"{branch}_smoothed.npy"
    a = np.load(p).astype(np.float64)
    if a.ndim != 2 or a.shape[1] != 3:
        raise ValueError(f"bad path {p} {a.shape}")
    return a


def arclen(P: np.ndarray) -> np.ndarray:
    if len(P) < 2:
        return np.zeros(len(P))
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])


def mesh_topology(V: np.ndarray, F: np.ndarray) -> dict:
    """焊接后统计连通域 / 边界边 / 非流形边 / 朝向一致性。"""
    Vw, Fw = weld(V, F)
    nv, nf = len(Vw), len(Fw)
    e = np.concatenate([Fw[:, [0, 1]], Fw[:, [1, 2]], Fw[:, [2, 0]]], axis=0)
    lo = np.minimum(e[:, 0], e[:, 1])
    hi = np.maximum(e[:, 0], e[:, 1])
    und = lo.astype(np.int64) * nv + hi
    u, cnt = np.unique(und, return_counts=True)
    n_boundary = int((cnt == 1).sum())
    n_nonmanifold = int((cnt > 2).sum())
    # 有向边重复 => 朝向不一致
    directed = Fw[:, 0].astype(np.int64) * nv + Fw[:, 1]
    d2 = Fw[:, 1].astype(np.int64) * nv + Fw[:, 2]
    d3 = Fw[:, 2].astype(np.int64) * nv + Fw[:, 0]
    dirc = np.concatenate([directed, d2, d3])
    du, dcnt = np.unique(dirc, return_counts=True)
    n_inconsistent = int((dcnt > 1).sum())
    # 连通域（用 scipy）
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    graph = coo_matrix(
        (np.ones(len(e)), (e[:, 0], e[:, 1])), shape=(nv, nv)
    ).tocsr()
    ncc, labels = connected_components(graph, directed=False)
    sizes = np.bincount(labels)
    order = np.argsort(-sizes)
    tri = Vw[Fw]
    vol = np.sum(
        np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2]))
    ) / 6.0
    return {
        "n_vertices_welded": int(nv),
        "n_faces": int(nf),
        "n_components": int(ncc),
        "component_sizes_top": [int(sizes[i]) for i in order[:10]],
        "n_boundary_edges": n_boundary,
        "n_nonmanifold_edges": n_nonmanifold,
        "n_inconsistent_orientation_edges": n_inconsistent,
        "signed_volume_mm3": float(vol),
        "bounds_min": Vw.min(0).tolist(),
        "bounds_max": Vw.max(0).tolist(),
    }


def face_quality(V: np.ndarray, F: np.ndarray) -> dict:
    tri = np.asarray(V, dtype=np.float64)[np.asarray(F)]
    e = np.stack(
        [
            np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1),
            np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1),
            np.linalg.norm(tri[:, 0] - tri[:, 2], axis=1),
        ],
        1,
    )
    area = 0.5 * np.linalg.norm(
        np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1
    )
    emax = e.max(1)
    emin = e.min(1)
    aspect = emax / np.maximum(emin, 1e-12)
    # 高/长宽比: 面积与最长边
    height = 2 * area / np.maximum(emax, 1e-12)
    aspect2 = emax / np.maximum(height, 1e-12)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30)
    # 相邻面法向变化（按共享边配对抽样）
    lo = np.concatenate([F[:, 0], F[:, 1], F[:, 2]])
    hi = np.concatenate([F[:, 1], F[:, 2], F[:, 0]])
    key = np.minimum(lo, hi).astype(np.int64) * len(V) + np.maximum(lo, hi)
    owner = np.tile(np.arange(len(F)), 3)
    order = np.argsort(key, kind="stable")
    ks = key[order]
    os_ = owner[order]
    same = ks[1:] == ks[:-1]
    a = os_[:-1][same]
    b = os_[1:][same]
    dot = np.clip(np.einsum("ij,ij->i", n[a], n[b]), -1, 1)
    ang = np.degrees(np.arccos(dot))
    return {
        "n_faces": int(len(F)),
        "edge_len_mm": {
            "p01": float(np.percentile(e, 1)),
            "p05": float(np.percentile(e, 5)),
            "p50": float(np.percentile(e, 50)),
            "p95": float(np.percentile(e, 95)),
            "p99": float(np.percentile(e, 99)),
            "max": float(e.max()),
            "min": float(e.min()),
        },
        "aspect_ratio": {
            "p50": float(np.percentile(aspect2, 50)),
            "p95": float(np.percentile(aspect2, 95)),
            "p99": float(np.percentile(aspect2, 99)),
            "max": float(aspect2.max()),
        },
        "min_area_mm2": float(area.min()),
        "n_degenerate_faces": int((area < 1e-10).sum()),
        "dihedral_angle_deg": {
            "p50": float(np.percentile(ang, 50)),
            "p95": float(np.percentile(ang, 95)),
            "p99": float(np.percentile(ang, 99)),
            "max": float(ang.max()) if len(ang) else float("nan"),
        },
        "n_adjacent_pairs": int(len(ang)),
    }
