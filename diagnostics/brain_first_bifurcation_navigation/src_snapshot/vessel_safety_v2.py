"""v2 实体间隙安全检查：离散球 + 连续梁包络 + 显式不可判定失败。

相对上一轮 `vessel_safety.py` 的最小修复（按外部审查意见）：

1. **不能把球心间距当成材料间距**：新增相邻活动点“实际空间距离”统计
   （max / p95）。材料采样 0.1 mm 在拉伸/压缩后空间间距可达 0.4 mm+，
   球间会出现未覆盖的“腰部”。
2. **连续实体检查**：对相邻活动点之间的弦做细分采样，半径按真实材料坐标
   逐段取外包络（导丝 0.1015 / 导管覆盖 0.25），并用 BeamInterpolation 的
   Bezier 控制点给出“曲线相对弦”的严格偏移上界 h，检查半径取 r + h。
   跨越导管覆盖边界时按真实材料坐标在该边界两侧分别取半径。
3. **空活动点**：如果全部 xtip <= 1e-9，定义为合法“零插入”，单独审计基端
   折叠点；只要存在插入却没有活动点，直接失败。
4. **不可判定内外状态**：最近点落在三角形棱/顶点邻域时，收集该顶点相邻面
   的有符号平面距离；出现正负号冲突即判为 `inside_outside_undecidable`。
5. **非活动球审计不得默认通过**：全量检查所有唯一位置，无法检查即失败。

单位 mm；碰撞 OBJ 法向朝内（腔内 signed clearance > 0）。
"""
from __future__ import annotations

import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray

from collision_radius import section_radius

DEFAULT_TOL = 0.02


# --------------------------------------------------------------------- 几何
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
    """精确点到三角网最近点 + 面法向有符号距离 + 内外不可判定检测。"""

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
        self.face_v0 = tri[:, 0]
        # 每条边到对顶点的高：h_i = 2A / |edge_i|
        e0 = np.linalg.norm(tri[:, 2] - tri[:, 1], axis=1)
        e1 = np.linalg.norm(tri[:, 0] - tri[:, 2], axis=1)
        e2 = np.linalg.norm(tri[:, 1] - tri[:, 0], axis=1)
        self.face_heights = np.stack([
            2.0 * self.face_areas / np.maximum(e0, 1e-30),
            2.0 * self.face_areas / np.maximum(e1, 1e-30),
            2.0 * self.face_areas / np.maximum(e2, 1e-30),
        ], axis=1)
        # 顶点 -> 面 CSR
        flat = self.F.reshape(-1)
        face_ids = np.repeat(np.arange(len(self.F)), 3)
        order = np.argsort(flat, kind="stable")
        self._vf_faces = face_ids[order]
        counts = np.bincount(flat, minlength=len(self.V))
        self._vf_offsets = np.zeros(len(self.V) + 1, dtype=np.int64)
        np.cumsum(counts, out=self._vf_offsets[1:])

    # ------------------------------------------------------------------
    def closest(self, P: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        P = np.atleast_2d(np.asarray(P, dtype=np.float64))
        Q = np.empty_like(P)
        cid = np.empty(len(P), dtype=np.int64)
        dist = np.empty(len(P), dtype=float)
        for i, p in enumerate(P):
            self._cpp[:] = (0.0, 0.0, 0.0)
            self.locator.FindClosestPoint(p, self._cpp, self._cid, self._sid, self._d2)
            Q[i] = self._cpp
            cid[i] = self._cid
            dist[i] = np.linalg.norm(self._cpp - p)
        return Q, dist, cid

    @staticmethod
    def _barycentric(P: np.ndarray, tri: np.ndarray) -> np.ndarray:
        """P 在三角面上的重心坐标 (n,3)。"""
        v0 = tri[:, 1] - tri[:, 0]
        v1 = tri[:, 2] - tri[:, 0]
        v2 = P - tri[:, 0]
        d00 = np.einsum("ij,ij->i", v0, v0)
        d01 = np.einsum("ij,ij->i", v0, v1)
        d11 = np.einsum("ij,ij->i", v1, v1)
        d20 = np.einsum("ij,ij->i", v2, v0)
        d21 = np.einsum("ij,ij->i", v2, v1)
        den = d00 * d11 - d01 * d01
        den = np.where(np.abs(den) < 1e-30, 1e-30, den)
        v = (d11 * d20 - d01 * d21) / den
        w = (d00 * d21 - d01 * d20) / den
        u = 1.0 - v - w
        return np.stack([u, v, w], axis=1)

    def signed_clearance(self, P: np.ndarray, edge_band_mm: float = 0.05
                         ) -> Tuple[np.ndarray, np.ndarray, Dict]:
        """返回 (signed_clearance, ambiguous_mask, stats)。

        `ambiguous_mask` 为 True 表示该点处于棱/顶点邻域且相邻面给出互相
        冲突的内外符号 —— 属于不可判定的内外状态，调用方必须失败处理。
        """
        P = np.atleast_2d(np.asarray(P, dtype=np.float64))
        Q, d, cid = self.closest(P)
        n = self.face_normals[cid]
        side = np.einsum("ij,ij->i", P - Q, n)
        sd = np.where(side > 0, d, -d)
        ambiguous = np.zeros(len(P), dtype=bool)
        n_checked = 0
        if len(P) and edge_band_mm > 0:
            tri = self.F[cid]
            bary = self._barycentric(Q, self.V[tri])
            # Q 到三条边的距离 = bary_i * h_i；落在棱附近才需要一致性检查
            dist_edge = bary * self.face_heights[cid]
            near = np.min(dist_edge, axis=1) < edge_band_mm
            for i in np.flatnonzero(near):
                amb, ok = self._face_sign_conflict(P[i], cid[i], d[i], edge_band_mm)
                n_checked += 1
                ambiguous[i] = amb
                if not ok:
                    ambiguous[i] = True
        stats = {
            "n_points": int(len(P)),
            "n_ambiguity_checked": int(n_checked),
            "n_ambiguous": int(ambiguous.sum()),
        }
        return sd, ambiguous, stats

    def _face_sign_conflict(self, p: np.ndarray, cell: int, dist: float,
                            band: float) -> Tuple[bool, bool]:
        tri = self.F[cell]
        faces: List[int] = []
        for v in tri:
            a, b = self._vf_offsets[v], self._vf_offsets[v + 1]
            faces.extend(self._vf_faces[a:b].tolist())
        if not faces:
            return False, False
        faces = np.unique(np.asarray(faces, dtype=np.int64))
        tri_f = self.V[self.F[faces]]
        # 到三角面的垂直平面距离 + 投影是否落在面内
        n = self.face_normals[faces]
        sd = np.einsum("ij,ij->i", p[None, :] - self.face_v0[faces], n)
        proj = p[None, :] - sd[:, None] * n
        bary = self._barycentric(proj, tri_f)
        inside = np.all(bary >= -1e-9, axis=1)
        near_plane = np.abs(sd) <= dist + 1e-6
        use = inside & near_plane
        if not np.any(use):
            return False, True
        signs = np.sign(sd[use])
        magn = np.abs(sd[use])
        signs = signs[magn > 1e-9]
        if signs.size == 0:
            return False, True
        has_pos = np.any(signs > 0)
        has_neg = np.any(signs < 0)
        return bool(has_pos and has_neg), True

    def signed_clearance_simple(self, P: np.ndarray) -> np.ndarray:
        Q, d, cid = self.closest(P)
        n = self.face_normals[cid]
        side = np.einsum("ij,ij->i", P - Q, n)
        return np.where(side > 0, d, -d)


# ------------------------------------------------------------- 半径包络
def envelope_radius_global(profiles: Sequence, xtips: Sequence[float], x_global: float) -> float:
    """按真实材料坐标计算外包络半径（所有覆盖该坐标的器械截面半径最大值）。"""
    xt = np.asarray(xtips, dtype=float)
    cover = []
    for j, p in enumerate(profiles):
        xb = xt[j] - p.length
        if xb - 1e-9 <= x_global <= xt[j] + 1e-9:
            cover.append(section_radius(p, x_global - xb))
    if cover:
        return float(max(cover))
    # 无覆盖：取最近的器械，按其局部坐标外推（保守取该器械远端半径）
    j = int(np.argmax(xt))
    xb = xt[j] - profiles[j].length
    return float(section_radius(profiles[j], x_global - xb))


def _segment_radius_max(profiles, xtips, m0: float, m1: float,
                        r0: float, r1: float) -> float:
    vals = [float(r0), float(r1),
            envelope_radius_global(profiles, xtips, 0.5 * (m0 + m1))]
    for j, p in enumerate(profiles):
        xb = float(np.asarray(xtips)[j] - p.length)
        if m0 < xb < m1:
            vals.append(envelope_radius_global(profiles, xtips, xb + 1e-9))
    return float(max(vals))


# ------------------------------------------------------------- 安全函数
class VesselSafetyV2:
    def __init__(
        self,
        mesh_path,
        tol: float = DEFAULT_TOL,
        step_mm: float = 0.04,
        edge_band_mm: float = 0.02,
        max_inactive_unique: int = 20000,
        max_capsule_samples: int = 4000,
        require_curve_bound: bool = True,
        chunk: int = 4096,
    ):
        self.mesh_path = str(mesh_path)
        V, F = read_obj(self.mesh_path)
        self.query = SurfaceQuery(V, F, "collision")
        self.tol = float(tol)
        self.step_mm = float(step_mm)
        self.edge_band_mm = float(edge_band_mm)
        self.max_inactive_unique = int(max_inactive_unique)
        self.max_capsule_samples = int(max_capsule_samples)
        self.require_curve_bound = bool(require_curve_bound)
        self.chunk = int(chunk)
        self.n_faces = len(F)

    # ------------------------------------------------------------------
    def gap_at(self, points: np.ndarray, radii: np.ndarray) -> np.ndarray:
        return self.query.signed_clearance_simple(points) - np.asarray(radii, dtype=float)

    @staticmethod
    def _fail(reason: str, **kw) -> Dict:
        out = {"ok": False, "reason": reason, "min_surface_gap": float("nan")}
        out.update(kw)
        return out

    def __call__(self, coll, radii, xtips, mapping, ctx: Optional[Dict] = None) -> Dict:
        t_all0 = time.time()
        ctx = dict(ctx or {})
        profiles = ctx.get("profiles")
        dofs = ctx.get("dofs")
        kin = ctx.get("kinematics")
        if coll is None or radii is None or mapping is None or profiles is None:
            return self._fail("missing_data")
        coll = np.asarray(coll, dtype=float).reshape(-1, 3)
        radii = np.asarray(radii, dtype=float).reshape(-1)
        xtips = np.asarray(xtips, dtype=float).reshape(-1)
        if len(coll) != len(radii) or len(coll) == 0:
            return self._fail("coll_radii_length_mismatch")
        if not (np.all(np.isfinite(coll)) and np.all(np.isfinite(radii))
                and np.all(np.isfinite(xtips))):
            return self._fail("nan_inf")
        activated = mapping.get("activated")
        if activated is None:
            return self._fail("activated_missing")
        activated = np.asarray(activated, dtype=bool).reshape(-1)
        if len(activated) != len(coll):
            return self._fail("activated_length_mismatch")
        ids = mapping.get("idInstrument")
        if ids is None or len(np.asarray(ids).reshape(-1)) != len(coll):
            return self._fail("instrument_id_missing")
        ids = np.asarray(ids, dtype=int).reshape(-1)
        xpl = mapping.get("xPointList")
        if xpl is None or len(np.asarray(xpl).reshape(-1)) != len(coll):
            return self._fail("material_coordinate_missing")
        xpl = np.asarray(xpl, dtype=float).reshape(-1)
        if np.any(ids < 0) or np.any(ids >= len(profiles)):
            return self._fail("instrument_id_out_of_range")

        lengths = np.array([float(p.length) for p in profiles])
        global_material = xpl + (xtips[ids] - lengths[ids])

        info: Dict = {
            "ok": True,
            "tol": self.tol,
            "n_points": int(len(coll)),
            "n_active": int(activated.sum()),
            "n_inactive": int(len(coll) - activated.sum()),
            "xtips": xtips.tolist(),
        }

        # ---- 空活动点：零插入是合法状态，其余必须失败 ----
        if not np.any(activated):
            return self._zero_insertion(coll, radii, xtips, info, dofs, profiles)

        order = np.flatnonzero(activated)
        order = order[np.argsort(global_material[order], kind="stable")]
        P = coll[order]
        R = radii[order]
        GM = global_material[order]

        # ---- 1) 离散球 ----
        t0 = time.time()
        sd, amb, qstats = self.query.signed_clearance(P, self.edge_band_mm)
        gap = sd - R
        t_sphere = time.time() - t0
        k = int(np.argmin(gap))
        info.update({
            "min_surface_gap": float(gap[k]),
            "worst_point": P[k].tolist(),
            "worst_radius": float(R[k]),
            "worst_material_mm": float(GM[k]),
            "worst_global_index": int(order[k]),
            "min_signed_clearance": float(sd.min()),
            "n_outside_wall": int(np.sum(gap < 0.0)),
            "n_below_tol": int(np.sum(gap < -self.tol)),
            "n_ambiguous": int(amb.sum()),
            "sphere_query": qstats,
        })
        if amb.any():
            info["ok"] = False
            info["reason"] = "inside_outside_undecidable"
            info["ambiguous_points"] = P[amb][:10].tolist()

        # ---- 2) 相邻点实际空间距离 ----
        seg_vec = np.diff(P, axis=0)
        seg_len = np.linalg.norm(seg_vec, axis=1)
        mat_gap = np.diff(GM)
        info["adjacent_spacing_max_mm"] = float(seg_len.max()) if len(seg_len) else 0.0
        info["adjacent_spacing_p95_mm"] = float(np.percentile(seg_len, 95)) if len(seg_len) else 0.0
        info["material_gap_max_mm"] = float(mat_gap.max()) if len(mat_gap) else 0.0

        # ---- 3) 连续梁 / 细分折线实体间隙 ----
        t0 = time.time()
        cap = self._capsule_check(P, R, GM, order, gap, profiles, xtips, ids, xpl,
                                  dofs, kin, info)
        t_capsule = time.time() - t0
        info["capsule_check"] = cap
        if cap.get("status") == "failed":
            info["ok"] = False
            info["reason"] = cap.get("reason", "capsule_check_failed")
        elif cap.get("min_gap") is not None:
            if cap["min_gap"] < -self.tol and info["ok"]:
                info["ok"] = False
                info["reason"] = "continuous_solid_gap_below_tol"

        # ---- 4) 非活动球审计（全量，不得默认通过）----
        t0 = time.time()
        inact = self._inactive_audit(coll, radii, activated)
        t_inactive = time.time() - t0
        info["inactive_audit"] = inact
        if inact.get("status") == "failed":
            info["ok"] = False
            info["reason"] = inact.get("reason", "inactive_audit_failed")
        elif inact.get("min_gap") is not None:
            info["inactive_min_gap"] = inact["min_gap"]
            info["inactive_n_unique"] = inact["n_unique"]
            info["inactive_max_radius"] = inact["max_radius"]
            info["inactive_violation"] = bool(inact["min_gap"] < -self.tol)
            if info["inactive_violation"]:
                info["ok"] = False
                info["reason"] = "inactive_spheres_contact_wall"

        info["timing_s"] = {
            "sphere": t_sphere,
            "capsule": t_capsule,
            "inactive": t_inactive,
            "total": time.time() - t_all0,
        }
        return info

    # ------------------------------------------------------------------
    def _zero_insertion(self, coll, radii, xtips, info, dofs, profiles) -> Dict:
        """零插入（全部 xtip<=1e-9）：合法，但必须单独审计基端折叠点。"""
        if not np.all(xtips <= 1e-9):
            info["ok"] = False
            info["reason"] = "no_active_points_with_insertion"
            return info
        uniq, inv = np.unique(np.round(coll, 9), axis=0, return_inverse=True)
        if len(uniq) == 0:
            info["ok"] = False
            info["reason"] = "zero_insertion_no_base_point"
            return info
        r_max = np.zeros(len(uniq))
        np.maximum.at(r_max, inv.reshape(-1), radii)
        sd, amb, qstats = self.query.signed_clearance(uniq, self.edge_band_mm)
        gap = sd - r_max
        info.update({
            "reason": "legitimate_zero_insertion",
            "min_surface_gap": float(gap.min()),
            "zero_insertion_base_points": int(len(uniq)),
            "n_ambiguous": int(amb.sum()),
            "sphere_query": qstats,
        })
        if amb.any():
            info["ok"] = False
            info["reason"] = "inside_outside_undecidable"
        elif gap.min() < -self.tol:
            info["ok"] = False
            info["reason"] = "zero_insertion_base_outside_wall"
        return info

    # ------------------------------------------------------------------
    def _capsule_check(self, P, R, GM, order, gap, profiles, xtips, ids, xpl,
                       dofs, kin, info) -> Dict:
        if len(P) < 2:
            return {"status": "skipped", "reason": "single_active_point", "min_gap": None}
        if self.require_curve_bound and (kin is None or dofs is None):
            return {"status": "failed",
                    "reason": "curve_bound_unavailable",
                    "min_gap": None}
        h_max = 0.0
        min_gap = float("inf")
        worst = None
        n_samples = 0
        n_checked_segments = 0
        xt = np.asarray(xtips, dtype=float)
        boundaries = [float(xt[j] - profiles[j].length) for j in range(len(profiles))]
        for k in range(len(P) - 1):
            p0, p1 = P[k], P[k + 1]
            r0, r1 = float(R[k]), float(R[k + 1])
            m0, m1 = float(GM[k]), float(GM[k + 1])
            seg = p1 - p0
            L = float(np.linalg.norm(seg))
            if L < 1e-12:
                continue
            r_caps = _segment_radius_max(profiles, xtips, m0, m1, r0, r1)
            h = 0.0
            if kin is not None and dofs is not None:
                try:
                    h = kin.chord_deviation_bound(int(ids[order[k]]), float(xpl[order[k]]),
                                                  float(xpl[order[k + 1]]), dofs, p0, p1)
                    h2 = kin.chord_deviation_bound(int(ids[order[k + 1]]),
                                                   float(xpl[order[k + 1]]),
                                                   float(xpl[order[k]]), dofs, p0, p1)
                    h = max(h, h2)
                except Exception as exc:
                    return {"status": "failed",
                            "reason": f"curve_bound_error: {type(exc).__name__}: {exc}",
                            "min_gap": None}
            h_max = max(h_max, h)
            # 端点已经检查过；只有当可能接近壁面时才细分
            bound = (r_caps - min(r0, r1)) + h + self.tol + 0.02
            if min(gap[k], gap[k + 1]) > bound:
                continue
            if kin is None or dofs is None:
                return {"status": "failed",
                        "reason": "curve_sampling_unavailable",
                        "min_gap": None}
            n = int(np.clip(np.ceil(L / self.step_mm), 2, 16))
            dev_k = int(ids[order[k]])
            try:
                pts_s, ms = kin.curve_samples(
                    dev_k, float(xpl[order[k]]), float(xpl[order[k + 1]]),
                    dofs, n)
            except Exception as exc:
                return {"status": "failed",
                        "reason": f"curve_sampling_error: {type(exc).__name__}: {exc}",
                        "min_gap": None}
            if len(pts_s) == 0:
                continue
            if n_samples + len(pts_s) > self.max_capsule_samples:
                return {"status": "failed",
                        "reason": "capsule_sample_budget_exceeded",
                        "min_gap": min_gap if np.isfinite(min_gap) else None}
            sd_s, amb_s, _ = self.query.signed_clearance(pts_s, self.edge_band_mm)
            n_samples += len(pts_s)
            n_checked_segments += 1
            if amb_s.any():
                return {"status": "failed",
                        "reason": "capsule_inside_outside_undecidable",
                        "min_gap": None}
            # 半径按真实材料坐标逐点取外包络；跨覆盖边界时逐点计算
            crosses = any(m0 < float(xb) < m1 for xb in boundaries)
            if crosses:
                r_s = np.array([envelope_radius_global(profiles, xtips, float(m))
                                for m in ms])
            else:
                r_s = np.full(len(ms), float(r_caps))
            g_s = sd_s - r_s
            # 有符号距离场 1-Lipschitz：用实际折线弧长/子段数收紧下界
            chain = np.vstack([p0[None, :], pts_s, p1[None, :]])
            span = float(np.sum(np.linalg.norm(np.diff(chain, axis=0), axis=1)))
            slack = 0.5 * span / n
            j = int(np.argmin(g_s))
            g_min_seg = float(g_s[j]) - slack
            if g_min_seg < min_gap:
                min_gap = g_min_seg
                worst = {
                    "point": pts_s[j].tolist(),
                    "material_mm": float(ms[j]),
                    "segment": int(k),
                    "radius_capsule": float(r_s[j]),
                    "chord_deviation_bound": float(h),
                    "lipschitz_slack_mm": float(slack),
                }
        return {
            "status": "ok",
            "min_gap": (min_gap if np.isfinite(min_gap) else None),
            "worst": worst,
            "n_segments_checked": int(n_checked_segments),
            "n_samples": int(n_samples),
            "max_chord_deviation_bound_mm": float(h_max),
            "step_mm": self.step_mm,
        }

    # ------------------------------------------------------------------
    def _inactive_audit(self, coll, radii, activated) -> Dict:
        idx = np.flatnonzero(~activated)
        if len(idx) == 0:
            return {"status": "ok", "n_unique": 0, "min_gap": None, "max_radius": 0.0}
        Pi = coll[idx]
        Ri = radii[idx]
        if not (np.all(np.isfinite(Pi)) and np.all(np.isfinite(Ri))):
            return {"status": "failed", "reason": "inactive_audit_nonfinite"}
        uniq, inv = np.unique(np.round(Pi, 9), axis=0, return_inverse=True)
        if len(uniq) > self.max_inactive_unique:
            return {"status": "failed",
                    "reason": f"inactive_audit_undecidable_unique={len(uniq)}"}
        r_max = np.zeros(len(uniq))
        np.maximum.at(r_max, inv.reshape(-1), Ri)
        gaps = []
        for lo in range(0, len(uniq), self.chunk):
            block = uniq[lo:lo + self.chunk]
            sd, amb, _ = self.query.signed_clearance(block, self.edge_band_mm)
            if amb.any():
                return {"status": "failed",
                        "reason": "inactive_audit_inside_outside_undecidable"}
            gaps.append(sd - r_max[lo:lo + self.chunk])
        g = np.concatenate(gaps)
        return {
            "status": "ok",
            "n_unique": int(len(uniq)),
            "n_points": int(len(idx)),
            "min_gap": float(g.min()),
            "max_radius": float(r_max.max()),
        }
