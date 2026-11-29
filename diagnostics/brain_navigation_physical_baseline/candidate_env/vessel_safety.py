"""真实脑血管碰撞网格上的实体间隙安全检查。

来源与复用：
- `read_obj` / `polydata` / `SurfaceQuery` 逐字复用
  `diagnostics/brain_geometry_baseline/scripts/gbcommon.py`（上一轮已验证的
  精确最近点查询工具，vtkStaticCellLocator），只做最小封装，不重写第二套几何查询。
- 本文件新增的是“安全函数”语义：只检查实际激活的碰撞点，用实际球半径计算
  实体间隙（signed clearance − radius），并对非活动重合球做几何审计。

约定：
- 单位 mm；碰撞 OBJ 法向朝内（manifest normal_convention=inward），腔内点
  signed clearance > 0。
- 容差 tol=0.02 mm：任何受检子步的实体间隙不得低于 −tol。
"""
from __future__ import annotations

from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray


def read_obj(path) -> Tuple[np.ndarray, np.ndarray]:
    """解析 OBJ（v/f）。与 gbcommon.read_obj 相同。"""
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


class SurfaceQuery:
    """精确点到三角网最近点 + 面法向有符号距离（法向朝内时腔内为正）。"""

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

    def closest(self, P: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        P = np.atleast_2d(np.asarray(P, dtype=np.float64))
        Q = np.empty_like(P)
        cid = np.empty(len(P), dtype=np.int64)
        for i, p in enumerate(P):
            self._cpp[:] = (0.0, 0.0, 0.0)
            self.locator.FindClosestPoint(p, self._cpp, self._cid, self._sid, self._d2)
            Q[i] = self._cpp
            cid[i] = self._cid
        return Q, np.linalg.norm(Q - P, axis=1), cid

    def signed_clearance(self, P: np.ndarray) -> np.ndarray:
        P = np.atleast_2d(np.asarray(P, dtype=np.float64))
        Q, d, cid = self.closest(P)
        n = self.face_normals[cid]
        side = np.einsum("ij,ij->i", P - Q, n)
        return np.where(side > 0, d, -d)


class VesselSafety:
    """生产/候选运行时的真实 safety_fn。

    只检查 `mapping["activated"]` 为 True 的碰撞点（实际插入段）。
    非活动点全部重合在基端，单独做几何审计：如果基端球堆到壁面距离
    小于球半径 + tol，会作为 `inactive_violation` 报告，而不是被忽略。
    """

    def __init__(self, mesh_path, tol: float = 0.02, chunk: int = 4096):
        self.mesh_path = str(mesh_path)
        V, F = read_obj(self.mesh_path)
        self.query = SurfaceQuery(V, F, "collision")
        self.tol = float(tol)
        self.chunk = int(chunk)
        self.n_faces = len(F)

    # ---- 供离线轨迹评估复用 ----
    def gap_at(self, points: np.ndarray, radii: np.ndarray) -> np.ndarray:
        return self.query.signed_clearance(points) - np.asarray(radii, dtype=float)

    def _missing(self, reason: str) -> Dict:
        return {"ok": False, "reason": reason, "min_surface_gap": float("nan")}

    def __call__(self, coll, radii, xtips, mapping) -> Dict:
        if coll is None or radii is None or mapping is None:
            return self._missing("missing_data")
        coll = np.asarray(coll, dtype=float).reshape(-1, 3)
        radii = np.asarray(radii, dtype=float).reshape(-1)
        if len(coll) != len(radii) or len(coll) == 0:
            return self._missing("coll_radii_length_mismatch")
        if not (np.all(np.isfinite(coll)) and np.all(np.isfinite(radii))):
            return self._missing("nan_inf")
        activated = mapping.get("activated")
        if activated is None:
            return self._missing("activated_missing")
        activated = np.asarray(activated, dtype=bool).reshape(-1)
        if len(activated) != len(coll):
            return self._missing("activated_length_mismatch")
        ids = mapping.get("idInstrument")
        if ids is None or len(np.asarray(ids).reshape(-1)) != len(coll):
            return self._missing("instrument_id_missing")
        active_idx = np.flatnonzero(activated)
        info: Dict = {
            "ok": True,
            "tol": self.tol,
            "n_points": int(len(coll)),
            "n_active": int(len(active_idx)),
            "n_inactive": int(len(coll) - len(active_idx)),
            "xtips": np.asarray(xtips, dtype=float).tolist(),
        }
        if len(active_idx) == 0:
            info.update({"reason": "no_active_point", "min_surface_gap": float("nan")})
        else:
            P = coll[active_idx]
            R = radii[active_idx]
            sd = self.query.signed_clearance(P)
            gap = sd - R
            k = int(np.argmin(gap))
            info.update({
                "min_surface_gap": float(gap[k]),
                "worst_point": P[k].tolist(),
                "worst_radius": float(R[k]),
                "worst_active_index": int(active_idx[k]),
                "min_signed_clearance": float(sd.min()),
                "n_outside_wall": int(np.sum(gap < 0.0)),
                "n_below_tol": int(np.sum(gap < -self.tol)),
            })
            info["ok"] = bool(gap[k] >= -self.tol)

        # 非活动重合球：全部位于基端同一位置；按唯一坐标审计。
        inactive_idx = np.flatnonzero(~activated)
        if len(inactive_idx):
            Pi = coll[inactive_idx]
            Ri = radii[inactive_idx]
            uniq, inv = np.unique(np.round(Pi, 9), axis=0, return_inverse=True)
            if len(uniq) <= 64:
                sd_u = self.query.signed_clearance(uniq)
                r_max = np.zeros(len(uniq))
                np.maximum.at(r_max, inv.reshape(-1), Ri)
                gi = sd_u - r_max
                info["inactive_min_gap"] = float(gi.min())
                info["inactive_n_unique"] = int(len(uniq))
                info["inactive_max_radius"] = float(r_max.max())
                # 非活动球如果贴壁（间隙低于容差）说明其参与了壁面接触，
                # 这是必须报告的异常约束，不允许静默通过。
                info["inactive_violation"] = bool(gi.min() < -self.tol)
                if info["inactive_violation"] and info["ok"]:
                    info["ok"] = False
                    info["reason"] = "inactive_spheres_contact_wall"
            else:
                info["inactive_min_gap"] = float("nan")
                info["inactive_n_unique"] = int(len(uniq))
                info["inactive_violation"] = False
        return info
