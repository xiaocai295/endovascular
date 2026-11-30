"""v4：安全距离符号判定的最小修复（只修符号，不改距离/半径/连续界/容差/精化）。

背景（v3 运行实测）：
- 碰撞网格 `cerebral_collision.obj` 经独立校验为闭合、方向一致、无非流形边
  （272772 条边全部恰好 2 面、0 边界边、0 非流形边、0 方向不一致边、0 重复面）；
- v3 在 step169 / 子步 7403 触发 `sphere_solid_gap_below_tol`，记录 −0.648511 mm；
- 该失败球单子步位移 0.013491 mm，前后两帧 16/16 方向射线均为奇数穿越且射线终点
  在网格 bbox 之外 → 球心始终在闭合网格内部，真实无符号距离 0.545963 / 0.547011 mm，
  物理净空 +0.4445 / +0.4455 mm（导丝半径 0.1015）→ 无接触、无穿透；
- 失败球最近特征为一条边（最近点落在三角形边上），VTK 返回的最近面在前后两帧不同，
  两个相邻面法向夹角 103.2°，而该点到两面的距离仅相差 4.8e-5 mm → 单一面法向的
  符号在“刀口/嵴”处不可靠。

修复原则：
1. **不改**无符号最近距离（仍由 vtkStaticCellLocator 精确给出）、器械半径、连续实体
   包络、局部精化与 −0.02 mm 容差；
2. 符号改为“闭合网格内外”语义：
   a) 最近特征（面 / 棱 / 顶点）用**角度加权伪法向**给符号（闭合流形网格的标准构造）；
   b) 当偏移向量与伪法向的余弦 |ratio| < 0.5（刀口/嵴处的固有歧义，实测正常点
      ratio >= 0.72、失败点 0.040）时，改用**稳健射线奇偶判定**（OBB 射线，最长 300 mm，
      终点在网格 bbox 之外；≥4 票且全票一致才给出结论）；
   c) 任何不可判定情形（非流形棱、伪法向退化、射线票不一致）→ `ambiguous=True`，
      由调用方 fail-safe 锁存，绝不默认通过；
3. 不做“取绝对值”、不按坐标/面编号/球编号/路径位置放行；
4. 全部消费方（离散球、连续梁采样、局部精化、非激活点审计）都走同一个
   `SurfaceQueryV3.signed_clearance`，保证口径一致；
5. 记录原符号（面法向）、新符号（内外判定）、无符号距离、判定依据、歧义次数与耗时。

历史结论不被自动改写：v2 的 −0.3411 mm 事件仍保持“未确定”，本模块不引用它。
"""
from __future__ import annotations

import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import vtk

import vessel_safety_v2 as _v2
from vessel_safety_v2 import SurfaceQuery, VesselSafetyV2

__all__ = ["SurfaceQueryV3", "VesselSafetyV3", "VesselSafetyV2"]


class SurfaceQueryV3(SurfaceQuery):
    """与 v2 完全相同的最近距离；仅把“内外符号”改成可验证的判定。"""

    RATIO_THRESHOLD = 0.5      # 偏移向量与伪法向余弦低于此值 → 走射线内外判定
    RAY_MAX_DIRS = 12          # 射线方向上限
    RAY_MIN_UNANIMOUS = 4      # 至少票数且需全一致
    RAY_LENGTH_MM = 300.0      # 固定 300 mm（> 网格 bbox 对角线 239.5 mm）

    def __init__(self, V: np.ndarray, F: np.ndarray, name: str = ""):
        super().__init__(V, F, name)
        self._obb = None
        self._ray_dirs = None
        self._ray_len = self.RAY_LENGTH_MM
        self.reset_audit()

    # ------------------------------------------------------------------ 审计
    def reset_audit(self) -> None:
        self._audit = {
            "n_calls": 0, "n_points": 0,
            "n_face": 0, "n_edge": 0, "n_vertex": 0, "n_degenerate": 0,
            "n_ray_checked": 0, "n_ray_inside": 0, "n_ray_outside": 0,
            "n_ray_undecided": 0, "n_ambiguous": 0,
            "n_flipped_vs_face_normal": 0,
            "elapsed_s": 0.0, "examples": [],
        }

    def take_audit(self) -> Dict:
        out = self._audit
        self.reset_audit()
        return out

    # ------------------------------------------------------------------ 伪法向
    def _edge_faces(self, a: int, b: int) -> Optional[np.ndarray]:
        fa = self._vf_faces[self._vf_offsets[a]:self._vf_offsets[a + 1]]
        fb = self._vf_faces[self._vf_offsets[b]:self._vf_offsets[b + 1]]
        inter = np.intersect1d(fa, fb)
        return inter if len(inter) == 2 else None

    def _angle_at(self, face: int, vi: int) -> float:
        tri = self.V[self.F[face]]
        idx = int(np.flatnonzero(self.F[face] == vi)[0])
        a = tri[(idx + 1) % 3] - tri[idx]
        b = tri[(idx + 2) % 3] - tri[idx]
        na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
        if na < 1e-12 or nb < 1e-12:
            return 0.0
        return float(np.arccos(np.clip(float(np.dot(a, b)) / (na * nb), -1.0, 1.0)))

    def _pseudo_normals(self, P: np.ndarray, Q: np.ndarray, cid: np.ndarray
                        ) -> Tuple[np.ndarray, np.ndarray, Dict]:
        n = len(P)
        nvec = np.array(self.face_normals[cid], dtype=float, copy=True)
        kind = np.zeros(n, dtype=np.int8)   # 0 face / 1 edge / 2 vertex / -1 degenerate
        if n == 0:
            return nvec, kind, {"n_face": 0, "n_edge": 0, "n_vertex": 0, "n_degenerate": 0}
        bary = self._barycentric(Q, self.V[self.F[cid]])
        zc = (bary <= 1e-9).sum(axis=1)
        n_edge = n_vertex = n_bad = 0
        for i in np.flatnonzero(zc > 0):
            vs = self.F[cid[i]]
            b = bary[i]
            zi = np.flatnonzero(b <= 1e-9)
            ok = False
            if len(zi) == 1:
                k = int(zi[0])
                a, c = int(vs[(k + 1) % 3]), int(vs[(k + 2) % 3])
                fs = self._edge_faces(a, c)
                if fs is not None:
                    nv = np.zeros(3)
                    for f in fs:
                        third = [int(v) for v in self.F[int(f)] if int(v) != a and int(v) != c]
                        w = self._angle_at(int(f), third[0]) if third else 0.0
                        nv += w * self.face_normals[int(f)]
                    ln = float(np.linalg.norm(nv))
                    if ln > 0.05:
                        nvec[i] = nv / ln
                        kind[i] = 1
                        ok = True
                        n_edge += 1
            elif len(zi) == 2:
                vi = int(vs[int(np.argmax(b))])
                fs = self._vf_faces[self._vf_offsets[vi]:self._vf_offsets[vi + 1]]
                if len(fs):
                    nv = np.zeros(3)
                    for f in fs:
                        nv += self._angle_at(int(f), vi) * self.face_normals[int(f)]
                    ln = float(np.linalg.norm(nv))
                    if ln > 0.05:
                        nvec[i] = nv / ln
                        kind[i] = 2
                        ok = True
                        n_vertex += 1
            if not ok:
                kind[i] = -1
                n_bad += 1
        meta = {"n_face": int(n - int(np.sum(zc > 0))), "n_edge": int(n_edge),
                "n_vertex": int(n_vertex), "n_degenerate": int(n_bad)}
        return nvec, kind, meta

    # ------------------------------------------------------------------ 射线内外
    def _ensure_rays(self) -> None:
        if self._obb is not None:
            return
        obb = vtk.vtkOBBTree()
        obb.SetDataSet(self.pd)
        obb.SetMaxLevel(12)
        obb.BuildLocator()
        diag = float(np.linalg.norm(self.V.max(axis=0) - self.V.min(axis=0)))
        self._ray_len = float(max(self.RAY_LENGTH_MM, 1.5 * diag))
        rng = np.random.default_rng(20261130)
        dirs = []
        for _ in range(self.RAY_MAX_DIRS):
            d = rng.normal(size=3)
            dirs.append(d / float(np.linalg.norm(d)))
        self._ray_dirs = np.asarray(dirs, dtype=float)
        self._obb = obb

    def _ray_inside(self, p: np.ndarray) -> Tuple[Optional[bool], List[int]]:
        """闭合网格内外：射线奇偶。返回 (inside|None=不可判定, 每方向穿越数)。"""
        self._ensure_rays()
        votes: List[int] = []
        for k in range(self.RAY_MAX_DIRS):
            d = self._ray_dirs[k]
            pts = vtk.vtkPoints()
            cells = vtk.vtkIdList()
            self._obb.IntersectWithLine(list(map(float, p)),
                                        list(map(float, p + d * self._ray_len)),
                                        pts, cells)
            votes.append(int(pts.GetNumberOfPoints()))
            if len(votes) >= self.RAY_MIN_UNANIMOUS:
                par = [v % 2 for v in votes]
                if len(set(par)) == 1:
                    break
        par = [v % 2 for v in votes]
        if all(par):
            return True, votes
        if not any(par):
            return False, votes
        return None, votes

    # ------------------------------------------------------------------ 主入口
    def signed_clearance(self, P: np.ndarray, edge_band_mm: float = 0.05
                         ) -> Tuple[np.ndarray, np.ndarray, Dict]:
        P = np.atleast_2d(np.asarray(P, dtype=np.float64))
        t0 = time.time()
        Q, d, cid = self.closest(P)
        cid = np.asarray(cid).reshape(-1)
        off = P - Q
        n_face = self.face_normals[cid]
        dot_face = np.einsum("ij,ij->i", off, n_face)
        sd_face = np.where(dot_face > 0, d, -d)

        nvec, kind, pmeta = self._pseudo_normals(P, Q, cid)
        dot = np.einsum("ij,ij->i", off, nvec)
        ratio = dot / np.maximum(d, 1e-12)
        sd = np.where(dot > 0, d, -d)
        amb = np.zeros(len(P), dtype=bool)
        amb |= (kind < 0)
        amb |= (np.abs(dot) <= 1e-12)

        # ---- 低 ratio（刀口/嵴）→ 稳健射线内外 ----
        need = (kind >= 0) & (np.abs(ratio) < self.RATIO_THRESHOLD)
        n_ray = n_in = n_out = n_und = 0
        flipped = 0
        examples: List[Dict] = []
        for i in np.flatnonzero(need):
            inside, votes = self._ray_inside(P[i])
            n_ray += 1
            if inside is None:
                n_und += 1
                amb[i] = True
                continue
            sd_new = float(d[i]) if inside else float(-d[i])
            sd[i] = sd_new
            if inside:
                n_in += 1
            else:
                n_out += 1
            if np.sign(sd_new) != np.sign(sd_face[i]):
                flipped += 1
                if len(examples) < 6:
                    examples.append({
                        "point": P[i].tolist(), "unsigned_mm": float(d[i]),
                        "sd_face_normal_mm": float(sd_face[i]),
                        "sd_final_mm": float(sd_new),
                        "feature_kind": int(kind[i]),
                        "ratio": float(ratio[i]),
                        "ray_votes": votes,
                        "basis": "ray_parity_inside" if inside else "ray_parity_outside",
                    })

        # ---- 保留 v2 的棱/顶点邻域符号冲突检测（额外歧义检测，不放宽）----
        n_checked = 0
        if len(P) and edge_band_mm > 0:
            tri = self.F[cid]
            bary = self._barycentric(Q, self.V[tri])
            dist_edge = bary * self.face_heights[cid]
            near = np.min(dist_edge, axis=1) < edge_band_mm
            for i in np.flatnonzero(near):
                conflict, ok = self._face_sign_conflict(P[i], cid[i], d[i], edge_band_mm)
                n_checked += 1
                if conflict or not ok:
                    amb[i] = True

        stats = {
            "n_points": int(len(P)),
            "n_ambiguity_checked": int(n_checked),
            "n_ambiguous": int(amb.sum()),
            "sign": {
                "ratio_threshold": float(self.RATIO_THRESHOLD),
                "n_face": int(pmeta["n_face"]), "n_edge": int(pmeta["n_edge"]),
                "n_vertex": int(pmeta["n_vertex"]),
                "n_degenerate": int(pmeta["n_degenerate"]),
                "n_ratio_below_threshold": int(n_ray),
                "n_ray_inside": int(n_in), "n_ray_outside": int(n_out),
                "n_ray_undecided": int(n_und),
                "n_flipped_vs_face_normal": int(flipped),
                "elapsed_s": float(time.time() - t0),
            },
        }
        a = self._audit
        a["n_calls"] += 1
        a["n_points"] += int(len(P))
        a["n_face"] += pmeta["n_face"]; a["n_edge"] += pmeta["n_edge"]
        a["n_vertex"] += pmeta["n_vertex"]; a["n_degenerate"] += pmeta["n_degenerate"]
        a["n_ray_checked"] += n_ray; a["n_ray_inside"] += n_in
        a["n_ray_outside"] += n_out; a["n_ray_undecided"] += n_und
        a["n_ambiguous"] += int(amb.sum())
        a["n_flipped_vs_face_normal"] += flipped
        a["elapsed_s"] += float(time.time() - t0)
        a["examples"].extend(examples)
        if len(a["examples"]) > 8:
            a["examples"] = a["examples"][:8]
        return sd, amb, stats

    def signed_clearance_simple(self, P: np.ndarray) -> np.ndarray:
        sd, _, _ = self.signed_clearance(P, 0.0)
        return np.asarray(sd, float).reshape(-1)


class VesselSafetyV3(VesselSafetyV2):
    """与 v2 同一套球/连续界/精化/审计流程，只把 SurfaceQuery 换成 V3。"""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        V, F = self.query.V, self.query.F
        self.query = SurfaceQueryV3(V, F, "collision_v3")

    def __call__(self, coll, radii, xtips, mapping, ctx: Optional[Dict] = None) -> Dict:
        self.query.reset_audit()
        info = super().__call__(coll, radii, xtips, mapping, ctx)
        if isinstance(info, dict):
            info["sign_audit"] = self.query.take_audit()
        return info
