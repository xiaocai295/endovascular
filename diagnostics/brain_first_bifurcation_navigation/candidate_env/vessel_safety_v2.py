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


# --------------------------------------------------- 局部连续间隙认证（Round 5）
def _bezier_eval(cp: np.ndarray, ts: np.ndarray) -> np.ndarray:
    b = np.asarray(ts, float).reshape(-1, 1)
    p0, p1, p2, p3 = (np.asarray(cp, float)[i][None, :] for i in range(4))
    return (((1 - b) ** 3) * p0 + (3 * b * (1 - b) ** 2) * p1
            + (3 * b * b * (1 - b)) * p2 + (b ** 3) * p3)


def _split_bezier_local(cp: np.ndarray, t: float):
    """de Casteljau：返回 [0,t] 与 [t,1] 两段子曲线的 4 个控制点。"""
    p0, p1, p2, p3 = (np.asarray(cp, float)[i] for i in range(4))
    t = float(np.clip(t, 0.0, 1.0))
    p01 = p0 + t * (p1 - p0)
    p12 = p1 + t * (p2 - p1)
    p23 = p2 + t * (p3 - p2)
    p012 = p01 + t * (p12 - p01)
    p123 = p12 + t * (p23 - p12)
    p0123 = p012 + t * (p123 - p012)
    return (np.stack([p0, p01, p012, p0123]),
            np.stack([p0123, p123, p23, p3]))


def _sub_bezier_local(cp: np.ndarray, t0: float, t1: float) -> np.ndarray:
    t0 = float(np.clip(t0, 0.0, 1.0))
    t1 = float(np.clip(t1, 0.0, 1.0))
    if t1 < t0:
        t0, t1 = t1, t0
    if t0 <= 1e-12:
        left, right = np.asarray(cp, float), None
    else:
        _, right = _split_bezier_local(cp, t0)
        left = right
    if t1 >= 1.0 - 1e-12:
        return left
    u = (t1 - t0) / max(1.0 - t0, 1e-12)
    sub, _ = _split_bezier_local(left, float(np.clip(u, 0.0, 1.0)))
    return sub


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


def envelope_radius_global_many(profiles: Sequence, xtips: Sequence[float],
                                X: np.ndarray) -> np.ndarray:
    """`envelope_radius_global` 的向量化版本（X 可为任意形状，逐元素同一规则）。

    规则与 C++ 一致：覆盖该全局材料坐标的所有器械截面半径取最大值；
    若无器械覆盖，取插入最远器械按局部坐标外推的半径（保守）。
    """
    X = np.asarray(X, dtype=float)
    xt = np.asarray(xtips, dtype=float)
    out = np.full(X.shape, -np.inf)
    for j, p in enumerate(profiles):
        xb = xt[j] - p.length
        cover = (X >= xb - 1e-9) & (X <= xt[j] + 1e-9)
        local = X - xb
        r = np.where(local > p.straight_length, p.radius_extremity, p.radius)
        out = np.maximum(out, np.where(cover, r, -np.inf))
    if np.any(~np.isfinite(out)):
        j = int(np.argmax(xt))
        p = profiles[j]
        xb = xt[j] - p.length
        local = X - xb
        fallback = np.where(local > p.straight_length, p.radius_extremity, p.radius)
        out = np.where(np.isfinite(out), out, fallback)
    return out


def split_by_instrument(profiles: Sequence, xtips: Sequence[float],
                        m_a: float, m_b: float) -> List[Tuple[int, float, float]]:
    """把全局材料区间 [m_a,m_b] 按器械覆盖边界拆成 [(dev, m_lo, m_hi), ...]。

    器械 j 覆盖 [xtip_j - length_j, xtip_j]。边界处严格按全局坐标切开，
    每段只用一个器械的局部 rest 坐标（这是跨器械曲线采样正确性的前提）。
    """
    lo, hi = (float(m_a), float(m_b)) if m_a <= m_b else (float(m_b), float(m_a))
    cuts = {lo, hi}
    for j, p in enumerate(profiles):
        xb = float(np.asarray(xtips)[j] - p.length)
        xt = float(np.asarray(xtips)[j])
        if lo < xb < hi:
            cuts.add(xb)
        if lo < xt < hi:
            cuts.add(xt)
    pts = sorted(cuts)
    pieces: List[Tuple[int, float, float]] = []
    for a, b in zip(pts[:-1], pts[1:]):
        mid = 0.5 * (a + b)
        cover = [j for j, p in enumerate(profiles)
                 if float(np.asarray(xtips)[j] - p.length) - 1e-9 <= mid
                 <= float(np.asarray(xtips)[j]) + 1e-9]
        if not cover:
            raise ValueError(
                f"材料区间 [{a:.6f},{b:.6f}] 无器械覆盖，无法确定曲线归属")
        j = int(min(cover))  # 与 C++ m_idInstrumentCurvAbsTable[node][0] 一致
        pieces.append((j, a, b))
    return pieces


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
        # 离散球必须独立判定：最小实体间隙低于 -tol 直接失败，
        # 不允许只依赖连续检查在该位置是否恰好采样到。
        if info["ok"] and info["min_surface_gap"] < -self.tol:
            info["ok"] = False
            info["sphere_violation"] = True
            info["reason"] = "sphere_solid_gap_below_tol"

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
            info["capsule_reason"] = cap.get("reason")
            info.setdefault("reason", cap.get("reason", "capsule_check_failed"))
        elif cap.get("min_gap") is not None:
            violation = bool(cap["min_gap"] < -self.tol)
            info["capsule_violation_conservative"] = violation
            if violation:
                # Round 5：连续保守界不足时，**先做局部认证精化**，不降低容差。
                # 只在离散球与其余硬判据仍通过时才有资格精化；
                # 球间隙失败/精化失败/不可判定 → 仍然锁存。
                viol = cap.get("violated_segments") or []
                if not info["ok"]:
                    info["capsule_violation"] = True
                    info.setdefault("reason", "continuous_solid_gap_below_tol")
                elif len(viol) == 0:
                    info["capsule_violation"] = True
                    info["ok"] = False
                    info["reason"] = "continuous_violation_without_segment_evidence"
                elif len(viol) > 8:
                    info["capsule_violation"] = True
                    info["ok"] = False
                    info["reason"] = "continuous_violation_too_broad"
                else:
                    t0 = time.time()
                    refs = []
                    all_pass = True
                    bounds = []
                    for seg in viol:
                        try:
                            r = self.local_continuous_refine(
                                profiles, xtips, dofs, kin,
                                float(seg["m0"]), float(seg["m1"]), self.tol)
                        except Exception as exc:
                            r = {"status": "failed", "passed": False,
                                 "reason": f"refine_exception: {type(exc).__name__}: {exc}",
                                 "bound_mm": None}
                        refs.append({"segment": seg, "refine": r})
                        if not r.get("passed", False):
                            all_pass = False
                        if r.get("bound_mm") is not None:
                            bounds.append(float(r["bound_mm"]))
                    info["continuous_refinement"] = {
                        "all_passed": bool(all_pass),
                        "bound_mm": (float(min(bounds)) if bounds else None),
                        "n_segments": int(len(refs)),
                        "elapsed_s": float(time.time() - t0),
                        "segments": refs,
                    }
                    outcomes = [((r.get("refine") or {}).get("outcome"))
                                for r in refs]
                    if all_pass:
                        outcome = "certified_safe"
                    elif "confirmed_violation" in outcomes:
                        outcome = "confirmed_violation"
                    else:
                        outcome = "undecidable"
                    info["continuous_refinement"]["outcome"] = outcome
                    info["continuous_refinement_outcome"] = outcome
                    if all_pass:
                        # 认证通过：连续实物间隙下界 >= -tol，保留保守值作诊断
                        info["capsule_violation"] = False
                        info["capsule_refined_pass"] = True
                        info["capsule_refined_bound_mm"] = float(min(bounds))
                    else:
                        info["capsule_violation"] = True
                        info["ok"] = False
                        info["reason"] = "continuous_solid_gap_below_tol_after_refinement"
            else:
                info["capsule_violation"] = False

        # ---- 4) 非活动球审计（全量，不得默认通过）----
        t0 = time.time()
        inact = self._inactive_audit(coll, radii, activated)
        t_inactive = time.time() - t0
        info["inactive_audit"] = inact
        if inact.get("status") == "failed":
            info["ok"] = False
            info["inactive_reason"] = inact.get("reason")
            info.setdefault("reason", inact.get("reason", "inactive_audit_failed"))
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
        """连续实体间隙：真实 Bezier 曲线的细分包络 + 严格局部弧长余量。

        判据（与上一轮相比只收紧、不放宽）：
        1) 预筛必须考虑端点间距（弦长 L）、曲线偏离弦的严格上界 h、半径变化
           与 tol，不能只用 h + 常数；
        2) 采样余量 slack = 0.5 * stretch * 材料区间长度 / n，其中 stretch 是
           `|B'(t)| <= 3*max_edge` 给出的严格拉长因子上界，不能把平均折线
           段长当作最大间距上界；
        3) 跨器械段按全局材料坐标切开，逐段用各自器械的局部 rest 坐标采样，
           半径逐点取外包络。
        """
        if len(P) < 2:
            return {"status": "failed",
                    "reason": "capsule_undecidable_single_active_point",
                    "min_gap": None}
        if self.require_curve_bound and (kin is None or dofs is None):
            return {"status": "failed",
                    "reason": "curve_bound_unavailable",
                    "min_gap": None}
        # 真实运动学必须同时提供批量曲线界与严格拉长因子；缺失即失败，
        # 不允许按“曲线是直线”默认放行。
        has_batch = hasattr(kin, "chord_deviation_bounds_batch")
        has_stretch = hasattr(kin, "curve_stretch")
        if self.require_curve_bound and not (has_batch and has_stretch):
            return {"status": "failed",
                    "reason": "curve_bound_api_incomplete",
                    "min_gap": None}

        K = len(P) - 1
        seg = P[1:] - P[:-1]
        L = np.linalg.norm(seg, axis=1)
        m0, m1 = GM[:-1], GM[1:]
        r0, r1 = R[:-1], R[1:]
        dev_a = np.asarray(ids, dtype=int)[order[:-1]]
        dev_b = np.asarray(ids, dtype=int)[order[1:]]
        xa = np.asarray(xpl, dtype=float)[order[:-1]]
        xb = np.asarray(xpl, dtype=float)[order[1:]]

        # ---- 半径包络（向量化，含跨覆盖边界两侧）----
        r_caps = self._segment_radius_max_many(profiles, xtips, m0, m1, r0, r1)

        # ---- 曲线偏离弦的严格上界 h（向量化；跨梁/跨器械用标量路径）----
        h = np.zeros(K)
        if kin is not None and dofs is not None and has_batch:
            cross_instr = dev_a != dev_b
            h[:] = np.nan
            for dev in np.unique(dev_a[~cross_instr]):
                sel = (~cross_instr) & (dev_a == dev)
                try:
                    h[sel] = kin.chord_deviation_bounds_batch(
                        int(dev), xa[sel], xb[sel], dofs, P[:-1][sel], P[1:][sel],
                        np.zeros(int(sel.sum()), dtype=bool))
                except Exception as exc:
                    return {"status": "failed",
                            "reason": f"curve_bound_batch_error: {type(exc).__name__}: {exc}",
                            "min_gap": None}
            for kk in np.flatnonzero(~np.isfinite(h)):
                try:
                    if cross_instr[kk]:
                        # 跨器械：分别用两侧器械的局部 rest 区间取最大
                        h1 = kin.chord_deviation_bound(int(dev_a[kk]), float(xa[kk]),
                                                       float(xb[kk]), dofs, P[kk], P[kk + 1])
                        h2 = kin.chord_deviation_bound(int(dev_b[kk]), float(xb[kk]),
                                                       float(xa[kk]), dofs, P[kk], P[kk + 1])
                        h[kk] = max(h1, h2)
                    else:
                        h[kk] = kin.chord_deviation_bound(int(dev_a[kk]), float(xa[kk]),
                                                          float(xb[kk]), dofs, P[kk], P[kk + 1])
                except Exception as exc:
                    return {"status": "failed",
                            "reason": f"curve_bound_error: {type(exc).__name__}: {exc}",
                            "min_gap": None}
            if not np.all(np.isfinite(h)):
                return {"status": "failed", "reason": "curve_bound_nonfinite",
                        "min_gap": None}

        # ---- 严格拉长因子（每台器械一条，取最大；弧长 <= stretch*dm）----
        stretch = 1.0
        if kin is not None and dofs is not None and has_stretch:
            for dev in np.unique(np.concatenate([dev_a, dev_b])):
                try:
                    stretch = max(stretch, float(kin.curve_stretch(int(dev), dofs)))
                except Exception as exc:
                    return {"status": "failed",
                            "reason": f"curve_stretch_error: {type(exc).__name__}: {exc}",
                            "min_gap": None}

        # ---- 严格预筛：端点间隙下界必须考虑 L + 2h 与半径变化 ----
        near = self._near_wall_mask(gap[:-1], gap[1:], L, h, r0, r1, r_caps)

        min_gap = float("inf")
        min_gap_old_slack = float("inf")
        dbg = []
        violated = []
        worst = None
        n_samples = 0
        n_checked_segments = 0
        max_slack = 0.0
        for k in np.flatnonzero(near):
            p0, p1 = P[k], P[k + 1]
            Lk = float(L[k])
            n = int(np.clip(np.ceil(Lk / self.step_mm), 2, 16))
            if kin is None or dofs is None:
                return {"status": "failed",
                        "reason": "curve_sampling_unavailable",
                        "min_gap": None}
            try:
                if dev_a[k] == dev_b[k]:
                    pts_s, ms = kin.curve_samples(int(dev_a[k]), float(xa[k]),
                                                  float(xb[k]), dofs, n)
                else:
                    pts_s, ms = self._curve_samples_split(
                        profiles, xtips, kin, dofs, float(m0[k]), float(m1[k]),
                        int(dev_a[k]), int(dev_b[k]), float(xa[k]), float(xb[k]), n)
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
            # 采样点等分材料区间：全局材料坐标 = m0 + i/n * (m1-m0)。
            # 半径必须按**全局材料坐标**取包络（不能把器械局部 rest 坐标当全局坐标）。
            fracs = np.arange(1, n) / float(n)
            gm_s = float(m0[k]) + fracs * (float(m1[k]) - float(m0[k]))
            r_s = envelope_radius_global_many(profiles, xtips, gm_s)
            g_s = sd_s - r_s

            # 严格余量：逐区间子曲线控制多边形长度的一半（弧长 <= 控制多边形）
            dm = np.abs(np.diff(np.concatenate([[float(m0[k])], gm_s,
                                                [float(m1[k])]])))
            dm_max = float(dm.max()) if len(dm) else 0.0
            bounds = None
            if kin is not None and dofs is not None and hasattr(kin, "arc_interval_bounds"):
                try:
                    if dev_a[k] == dev_b[k]:
                        bounds = kin.arc_interval_bounds(int(dev_a[k]), float(xa[k]),
                                                         float(xb[k]), dofs, n)
                except Exception:
                    bounds = None
            if bounds is not None and len(bounds) > 0:
                slack = 0.5 * float(np.max(bounds))
                slack_source = "subcurve_polygon"
            else:
                # 跨梁/跨器械段：用**局部梁**的严格拉长因子（不是全器械最大值）
                local_stretch = stretch
                if kin is not None and dofs is not None and hasattr(kin, "beam_stretch"):
                    try:
                        local_stretch = max(
                            float(kin.beam_stretch(int(dev_a[k]), float(xa[k]), dofs)),
                            float(kin.beam_stretch(int(dev_b[k]), float(xb[k]), dofs)))
                    except Exception:
                        local_stretch = stretch
                slack = 0.5 * local_stretch * dm_max
                slack_source = "local_beam_derivative_bound"
            slack = max(0.0, float(slack))
            max_slack = max(max_slack, slack)
            j = int(np.argmin(g_s))
            g_min_seg = float(g_s[j]) - slack
            if g_min_seg < -self.tol:
                violated.append({
                    "segment": int(k),
                    "m0": float(m0[k]), "m1": float(m1[k]),
                    "conservative_gap_mm": float(g_min_seg),
                    "sampled_gap_mm": float(g_s[j]),
                    "slack_mm": float(slack),
                    "slack_source": slack_source,
                    "point": pts_s[j].tolist(),
                    "material_mm": float(gm_s[j]),
                    "radius_envelope_mm": float(r_s[j]),
                })
            if g_min_seg < min_gap:
                min_gap = g_min_seg
                worst = {
                    "point": pts_s[j].tolist(),
                    "material_mm": float(gm_s[j]),
                    "local_rest_mm": float(ms[j]),
                    "segment": int(k),
                    "radius_capsule": float(r_s[j]),
                    "chord_deviation_bound": float(h[k]),
                    "slack_mm": float(slack),
                    "slack_source": slack_source,
                    "material_interval_mm": float(abs(xb[k] - xa[k])),
                    "curve_stretch": float(stretch),
                }
            # 旧口径（平均折线段长）仅作对照记录，不参与判定
            chain = np.vstack([p0[None, :], pts_s, p1[None, :]])
            span = float(np.sum(np.linalg.norm(np.diff(chain, axis=0), axis=1)))
            old_slack = 0.5 * span / max(n, 1)
            min_gap_old_slack = min(min_gap_old_slack,
                                    float(g_s[j]) - old_slack)
            dbg.append((float(g_s[j]) - old_slack, int(k), int(n), float(g_s[j]),
                        float(slack), float(old_slack), float(span), float(L[k])))
        info["near_wall_segments"] = int(near.sum())
        info["segment_total"] = int(K)
        if dbg:
            dbg.sort()
            info["capsule_check_dbg"] = [
                {"old_min": d[0], "segment": d[1], "n": d[2], "gmin": d[3],
                 "slack_new": d[4], "slack_old": d[5], "span": d[6], "L": d[7]}
                for d in dbg[:3]]
        return {
            "status": "ok",
            "min_gap": (min_gap if np.isfinite(min_gap) else None),
            "min_gap_old_slack": (min_gap_old_slack
                                  if np.isfinite(min_gap_old_slack) else None),
            "max_slack_mm": float(max_slack),
            "curve_stretch": float(stretch),
            "worst": worst,
            "violated_segments": violated,
            "n_segments_checked": int(n_checked_segments),
            "n_samples": int(n_samples),
            "max_chord_deviation_bound_mm": float(h.max()) if K else 0.0,
            "step_mm": self.step_mm,
        }

    # ------------------------------------------------------------------
    def _near_wall_mask(self, gap0, gap1, L, h, r0, r1, r_caps):
        """连续检查的严格预筛（不得只用 h + 常数）。

        signed distance 1-Lipschitz：线段上任意点的有符号距离不小于端点
        最小值减去 `L + 2h`（弦长 + 曲线相对弦的偏移上界）；半径变化最多
        `r_caps - min(r0,r1)`。因此该下界仍 >= -tol 时才能安全跳过。
        """
        delta_r = np.asarray(r_caps, float) - np.minimum(r0, r1)
        lower = (np.asarray(L, float) + 2.0 * np.asarray(h, float)) + delta_r
        ok = (np.minimum(gap0, gap1) - lower) <= -self.tol
        return ok & (np.asarray(L, float) > 1e-12)

    def _segment_radius_max_many(self, profiles, xtips, m0, m1, r0, r1) -> np.ndarray:
        """每个相邻点对的保守包络半径（向量化）。

        候选 = 两端真实半径 + 中点包络 + 落在区间内的器械覆盖边界两侧包络。
        """
        K = len(m0)
        cand = np.stack([m0, m1, 0.5 * (m0 + m1)], axis=1)  # (K,3)
        vals = np.stack([r0, r1, np.zeros(K)], axis=1)
        vals[:, 2] = envelope_radius_global_many(profiles, xtips, cand[:, 2])
        extra = []
        for j, p in enumerate(profiles):
            xb = float(np.asarray(xtips)[j] - p.length)
            inside = (xb > m0) & (xb < m1)
            if np.any(inside):
                v = envelope_radius_global_many(
                    profiles, xtips, np.where(inside, xb + 1e-9, m0))
                extra.append(np.where(inside, v, -np.inf))
        if extra:
            vals = np.concatenate([vals, np.stack(extra, axis=1)], axis=1)
        return vals.max(axis=1)

    # ------------------------------------------------------------------
    @staticmethod
    def _curve_samples_split(profiles, xtips, kin, dofs, m_a, m_b, dev_a, dev_b,
                             xa, xb, n):
        """跨器械段的曲线采样：按全局材料坐标分段，各段用自身器械局部 rest 坐标。"""
        pieces = split_by_instrument(profiles, xtips, m_a, m_b)
        # 采样点按全局材料坐标等分，落在哪个器械段就用哪个器械的局部坐标求值
        fracs = np.arange(1, n) / float(n)
        ms = m_a + fracs * (m_b - m_a)
        pts = []
        for m in ms:
            dev = None
            for j, p in enumerate(profiles):
                xbase = float(np.asarray(xtips)[j] - p.length)
                if xbase - 1e-9 <= m <= float(np.asarray(xtips)[j]) + 1e-9:
                    dev = j
                    break
            if dev is None:
                raise ValueError(f"采样点材料坐标 {m} 无器械覆盖")
            xbase = float(np.asarray(xtips)[dev] - profiles[dev].length)
            pos, _, _, _, _ = kin.sample(int(dev), float(m - xbase), dofs)
            pts.append(pos)
        return np.asarray(pts, float), ms

    # ------------------------------------------------------------------
    # Round 5：局部连续实体间隙认证下界（不降低容差，只把过松的保守界收紧）
    # ------------------------------------------------------------------
    def _certify_bezier(self, cp, r_env: float, depth: int, max_depth: int,
                        n_sub: int, budget: Dict, tol: float,
                        state: Dict = None) -> Dict:
        """对一段真实 Bezier 子曲线做递归认证。

        分类（严格区分，不再把“认证精度不足”混为“真实违规”）：
        - `confirmed_violation`：任一真实采样点 `sd - r_env < -tol`，立即记录真实违规；
        - `certified_safe`：认证下界 `min(sd-r_env) - S_max/(2N) >= -tol`；
        - `undecidable`：下界不足但所有采样点都在容差内（深度/预算用尽）或内外不可判定。

        严格下界：`S_max = 3*max(|P1-P0|,|P2-P1|,|P3-P2|)` 是 |B'(u)| 的严格上界，
        有符号距离 1-Lipschitz。
        """
        cp = np.asarray(cp, float)
        edges = np.linalg.norm(np.diff(cp, axis=0), axis=1)
        s_max = 3.0 * float(edges.max())
        ts = np.linspace(0.0, 1.0, int(n_sub) + 1)
        pts = _bezier_eval(cp, ts)
        budget["n_points"] += int(len(pts))
        if budget["n_points"] > budget["max_points"]:
            return {"status": "undecidable", "outcome": "undecidable",
                    "reason": "refine_point_budget_exceeded", "bound_mm": None,
                    "gap_min_sampled_mm": None}
        sd, amb, _ = self.query.signed_clearance(pts, self.edge_band_mm)
        if amb.any():
            return {"status": "undecidable", "outcome": "undecidable",
                    "reason": "refine_inside_outside_undecidable", "bound_mm": None,
                    "gap_min_sampled_mm": None}
        gap = sd - float(r_env)
        j = int(np.argmin(gap))
        g_min = float(gap[j])
        bound = g_min - s_max / (2.0 * float(n_sub))
        if state is not None and g_min < float(state.get("worst_gap", np.inf)):
            state["worst_gap"] = g_min
            state["worst_point"] = pts[j].tolist()
            state["worst_u"] = float(ts[j])
            state["worst_depth"] = int(depth)
        rec = {
            "depth": int(depth), "n_sub": int(n_sub), "s_max_mm": float(s_max),
            "gap_min_sampled_mm": g_min, "bound_mm": float(bound),
            "u_at_min": float(ts[j]), "point_at_min": pts[j].tolist(),
            "radius_env_mm": float(r_env),
        }
        if g_min < -float(tol):
            rec["status"] = "fail"
            rec["outcome"] = "confirmed_violation"
            return rec
        if bound >= -float(tol):
            rec["status"] = "pass"
            rec["outcome"] = "certified_safe"
            return rec
        if depth >= int(max_depth):
            rec["status"] = "undecidable"
            rec["outcome"] = "undecidable"
            return rec
        left, right = _split_bezier_local(cp, 0.5)
        a = self._certify_bezier(left, r_env, depth + 1, max_depth, n_sub,
                                 budget, tol, state)
        if a.get("outcome") == "confirmed_violation":
            a["parent"] = rec
            return a
        b = self._certify_bezier(right, r_env, depth + 1, max_depth, n_sub,
                                 budget, tol, state)
        if b.get("outcome") == "confirmed_violation":
            b["parent"] = rec
            return b
        if a.get("outcome") == "undecidable" or b.get("outcome") == "undecidable":
            rec["status"] = "undecidable"
            rec["outcome"] = "undecidable"
            rec["bound_mm"] = float(min(
                [x["bound_mm"] for x in (a, b) if x.get("bound_mm") is not None]
                or [rec["bound_mm"]]))
            return rec
        rec["status"] = "pass"
        rec["outcome"] = "certified_safe"
        rec["bound_mm"] = float(min(a["bound_mm"], b["bound_mm"]))
        rec["gap_min_sampled_mm"] = float(min(a["gap_min_sampled_mm"],
                                               b["gap_min_sampled_mm"]))
        rec["children"] = [a, b]
        return rec

    def local_continuous_refine(self, profiles, xtips, dofs, kin,
                                m_a: float, m_b: float, tol: float,
                                max_depth: int = 8, n_sub: int = 12,
                                max_points: int = 20000) -> Dict:
        """对全局材料区间 [m_a,m_b] 计算认证的连续实体间隙下界。

        分区依据：
        - 器械覆盖边界（xtip_j - length_j、xtip_j）；
        - 器械半径分段边界（xtip_j - length_j + straight_length_j）；
        - 曲线所属器械的全部梁 rest 边界（转换为共享全局材料坐标）。
        每个分区只用**单一器械的局部 rest 区间**取真实 Bezier 子曲线；
        半径取该分区内所有覆盖器械的外包络。
        """
        xt = np.asarray(xtips, float).reshape(-1)
        lengths = np.array([float(p.length) for p in profiles])
        lo, hi = (float(m_a), float(m_b)) if m_a <= m_b else (float(m_b), float(m_a))
        cuts = {lo, hi}
        for j, p in enumerate(profiles):
            xb = float(xt[j] - lengths[j])
            for c in (xb, float(xt[j]), xb + float(p.straight_length)):
                if lo + 1e-9 < c < hi - 1e-9:
                    cuts.add(float(c))
            tbl = kin.tables[j]
            if getattr(tbl, "n_beams", 0):
                for c0, c1 in np.asarray(tbl.curv_abs, float):
                    for c in (float(c0), float(c1)):
                        g = c + xb
                        if lo + 1e-9 < g < hi - 1e-9:
                            cuts.add(float(g))
        pts = sorted(cuts)
        budget = {"n_points": 0, "max_points": int(max_points)}
        pieces = []
        overall = float("inf")
        ok = True
        worst = {"gap": float("inf"), "global_mm": None, "point": None,
                 "piece": None, "u": None}
        n_confirmed = 0
        n_undecidable = 0
        for a, b in zip(pts[:-1], pts[1:]):
            if b - a <= 1e-12:
                continue
            mid = 0.5 * (a + b)
            cover = [j for j in range(len(profiles))
                     if xt[j] - lengths[j] - 1e-9 <= mid <= xt[j] + 1e-9]
            if not cover:
                ok = False
                n_undecidable += 1
                pieces.append({"global_rest_mm": [a, b], "status": "fail",
                               "outcome": "undecidable",
                               "reason": "no_instrument_cover"})
                continue
            owner = int(min(cover))
            xb_o = float(xt[owner] - lengths[owner])
            la, lb = a - xb_o, b - xb_o
            # 用区间中点确定梁：端点恰好落在梁边界时，searchsorted(side="left")
            # 会把起点归到前一根梁、终点归到后一根梁，造成“跨梁”误判。
            lm = 0.5 * (la + lb)
            beam_mid, _, tbl = kin._beam_for(owner, lm)
            x0, x1 = np.asarray(tbl.curv_abs, float)[beam_mid]
            if la < x0 - 1e-6 or lb > x1 + 1e-6:
                ok = False
                n_undecidable += 1
                pieces.append({"global_rest_mm": [a, b], "status": "fail",
                               "outcome": "undecidable",
                               "reason": "beam_crossing_not_split",
                               "local_rest_mm": [float(la), float(lb)],
                               "beam_rest_mm": [float(x0), float(x1)]})
                continue
            ta = float(np.clip((la - x0) / max(x1 - x0, 1e-12), 0.0, 1.0))
            tb = float(np.clip((lb - x0) / max(x1 - x0, 1e-12), 0.0, 1.0))
            cp_full, _, _ = kin.control_points(owner, lm, dofs)
            sub_cp = _sub_bezier_local(np.asarray(cp_full, float), ta, tb)
            r_env = max(float(section_radius(profiles[j], mid - float(xt[j] - lengths[j])))
                        for j in cover)
            st = {"worst_gap": float("inf"), "worst_point": None,
                  "worst_u": None, "worst_depth": -1}
            rec = self._certify_bezier(sub_cp, r_env, 0, max_depth, n_sub,
                                       budget, tol, st)
            # 最差真实采样点换算到共享全局材料坐标
            w_global = None
            if st.get("worst_u") is not None:
                t_w = ta + float(st["worst_u"]) * (tb - ta)
                local_w = x0 + t_w * (x1 - x0)
                w_global = float(local_w + xb_o)
            piece = {
                "global_rest_mm": [float(a), float(b)],
                "owner_instrument": owner,
                "cover_instruments": [int(j) for j in cover],
                "local_rest_mm": [float(la), float(lb)],
                "beam_id": int(beam_mid),
                "beam_rest_mm": [float(x0), float(x1)],
                "bezier_t": [float(ta), float(tb)],
                "control_points": np.asarray(sub_cp, float).tolist(),
                "radius_env_mm": float(r_env),
                "status": rec.get("status"),
                "outcome": rec.get("outcome"),
                "bound_mm": rec.get("bound_mm"),
                "gap_min_sampled_mm": st.get("worst_gap"),
                "worst_sample_global_mm": w_global,
                "worst_sample_point": st.get("worst_point"),
                "refine": rec,
            }
            pieces.append(piece)
            if rec.get("outcome") == "confirmed_violation":
                n_confirmed += 1
                ok = False
            elif rec.get("outcome") == "undecidable":
                n_undecidable += 1
                ok = False
            if st.get("worst_gap") is not None and float(st["worst_gap"]) < worst["gap"]:
                worst = {"gap": float(st["worst_gap"]), "global_mm": w_global,
                         "point": st.get("worst_point"), "piece": [float(a), float(b)],
                         "u": st.get("worst_u")}
            if rec.get("bound_mm") is not None:
                overall = min(overall, float(rec["bound_mm"]))
        outcome = ("certified_safe" if ok else
                   ("confirmed_violation" if n_confirmed > 0 else "undecidable"))
        return {
            "status": "ok" if ok else "failed",
            "passed": bool(ok and np.isfinite(overall)),
            "outcome": outcome,
            "n_confirmed_violation_pieces": int(n_confirmed),
            "n_undecidable_pieces": int(n_undecidable),
            "bound_mm": (float(overall) if np.isfinite(overall) else None),
            "worst_sampled_gap_mm": (float(worst["gap"])
                                     if np.isfinite(worst["gap"]) else None),
            "worst_sampled_global_mm": worst["global_mm"],
            "worst_sampled_point": worst["point"],
            "worst_piece_mm": worst["piece"],
            "tol_mm": float(tol),
            "n_points": int(budget["n_points"]),
            "n_pieces": int(len(pieces)),
            "global_interval_mm": [lo, hi],
            "pieces": pieces,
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
