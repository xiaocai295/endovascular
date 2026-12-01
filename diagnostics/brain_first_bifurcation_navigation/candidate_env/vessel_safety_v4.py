"""v5：连续实体采样资源上限（有推导）+ 棱边伪法向标准实现。

本模块只做两件事，几何安全标准（最近距离、半径、连续界、−0.02 mm 容差、
采样步长 0.02 mm、采样位置、半径包络、局部精化判据/深度/独立预算）一律不变。

1) 采样资源上限（`VesselSafetyV4._capsule_check`）
   - 生产采样函数：`InstrumentKinematics.curve_samples` 与
     `VesselSafetyV2._curve_samples_split` 都在段内按
     `fracs = arange(1,n)/n` 取点，返回 **n−1** 个内部点；
   - `n = clip(ceil(L/step_mm), 2, 16)`，step_mm=0.02 → 单段内部点 **≤15**；
   - 段数 K = 激活点数 − 1，本场景两台器械碰撞点总数固定 3002 →
     理论全局上界 = 15 × (3002 − 1) = **45015** 点；
   - 预算取 `min(45015, max(4000, 15·K))`：对小构型保持历史 4000 语义，
     对长构型按 K 线性放大，且永不超过可证明的全局上界；
   - 预算只允许原检查**跑完**，不减少采样、不跳过近壁段、不用部分结果放行。

2) 棱边伪法向（`SurfaceQueryV4._pseudo_normals`）
   - 按 Bærentzen & Aanæs, "Signed Distance Computation Using the Angle
     Weighted Pseudonormal", IEEE TVCG 2005（DOI: 10.1109/TVCG.2005.49）：
     **棱边** = 两个邻接面单位法向的等权和；**顶点** = 按该顶点邻接面的
     内角加权；
   - v3 的棱边分支用了“共享棱的对边顶角”作权重，不是标准定义；本版改正；
   - 射线复核（|ratio|<0.5）与不可判定 fail-safe 机制保持不变。

历史结论不被自动改写：v2 的 −0.3411 mm 事件仍为“未确定”。
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import numpy as np

from vessel_safety_v2 import VesselSafetyV2
from vessel_safety_v3 import SurfaceQueryV3, VesselSafetyV3

__all__ = [
    "SurfaceQueryV4", "VesselSafetyV4",
    "PER_SEGMENT_MAX_INTERNAL_SAMPLES", "HARD_CAP_SAMPLES",
]

# n = clip(ceil(L/0.02), 2, 16) → 内部采样点 = n − 1 ≤ 15
PER_SEGMENT_MAX_INTERNAL_SAMPLES = 15
# 本场景两台器械的碰撞点总数（simplified_research_v1，冻结配置）
TOTAL_COLLISION_POINTS = 3002
# 可证明的全局采样上界（任何激活子集的段数都 ≤ 3001）
HARD_CAP_SAMPLES = PER_SEGMENT_MAX_INTERNAL_SAMPLES * (TOTAL_COLLISION_POINTS - 1)


class SurfaceQueryV4(SurfaceQueryV3):
    """只改棱边伪法向的权重定义；其余（距离、射线复核、歧义）与 v3 相同。"""

    def _pseudo_normals(self, P: np.ndarray, Q: np.ndarray, cid: np.ndarray
                        ) -> Tuple[np.ndarray, np.ndarray, Dict]:
        n = len(P)
        nvec = np.array(self.face_normals[cid], dtype=float, copy=True)
        kind = np.zeros(n, dtype=np.int8)   # 0 face / 1 edge / 2 vertex / -1 degenerate
        if n == 0:
            return nvec, kind, {"n_face": 0, "n_edge": 0, "n_vertex": 0,
                                "n_degenerate": 0, "n_edge_equal_weight": 0}
        bary = self._barycentric(Q, self.V[self.F[cid]])
        zc = (bary <= 1e-9).sum(axis=1)
        n_edge = n_vertex = n_bad = 0
        for i in np.flatnonzero(zc > 0):
            vs = self.F[cid[i]]
            b = bary[i]
            zi = np.flatnonzero(b <= 1e-9)
            ok = False
            if len(zi) == 1:
                # ---- 棱边：两邻接面单位法向等权和（Bærentzen & Aanæs 2005）----
                k = int(zi[0])
                a, c = int(vs[(k + 1) % 3]), int(vs[(k + 2) % 3])
                fs = self._edge_faces(a, c)
                if fs is not None:
                    nv = self.face_normals[int(fs[0])] + self.face_normals[int(fs[1])]
                    ln = float(np.linalg.norm(nv))
                    if ln > 0.05:
                        nvec[i] = nv / ln
                        kind[i] = 1
                        ok = True
                        n_edge += 1
            elif len(zi) == 2:
                # ---- 顶点：按该顶点的邻接面内角加权 ----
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
                "n_vertex": int(n_vertex), "n_degenerate": int(n_bad),
                "n_edge_equal_weight": int(n_edge)}
        return nvec, kind, meta


class VesselSafetyV4(VesselSafetyV3):
    """连续实体检查资源上限按段数放大（有推导的硬上限），其余完全继承。"""

    def __init__(self, mesh_path, **kw):
        kw.setdefault("max_capsule_samples", 4000)   # 历史配置语义（小构型仍用 4000）
        super().__init__(mesh_path, **kw)
        V, F = self.query.V, self.query.F
        self.query = SurfaceQueryV4(V, F, "collision_v4")
        self.configured_sample_cap = int(self.max_capsule_samples)
        self.hard_cap_samples = int(HARD_CAP_SAMPLES)
        self.reset_budget_audit()

    # ------------------------------------------------------------------ 审计
    def reset_budget_audit(self) -> None:
        self._budget_audit = {
            "n_calls": 0, "max_segments": 0, "max_budget": 0,
            "max_samples_used": 0, "max_required_theoretical": 0,
            "n_budget_binding": 0, "n_aborted": 0,
        }

    def take_budget_audit(self) -> Dict:
        out = self._budget_audit
        self.reset_budget_audit()
        return out

    def config_summary(self) -> Dict:
        return {
            "class": "VesselSafetyV4",
            "configured_sample_cap": int(self.configured_sample_cap),
            "per_segment_max_internal_samples": int(PER_SEGMENT_MAX_INTERNAL_SAMPLES),
            "hard_cap_samples": int(self.hard_cap_samples),
            "budget_rule": "min(hard_cap, max(configured_cap, 15*(n_active-1)))",
            "step_mm": float(self.step_mm),
            "tol_mm": float(self.tol),
        }

    def _capsule_check(self, P, R, GM, order, gap, profiles, xtips, ids, xpl,
                       dofs, kin, info) -> Dict:
        K = max(0, len(P) - 1)
        need_max = int(PER_SEGMENT_MAX_INTERNAL_SAMPLES) * int(K)
        budget = int(min(self.hard_cap_samples,
                         max(self.configured_sample_cap, need_max)))
        prev = self.max_capsule_samples
        self.max_capsule_samples = budget
        try:
            cap = super()._capsule_check(P, R, GM, order, gap, profiles, xtips,
                                        ids, xpl, dofs, kin, info)
        finally:
            self.max_capsule_samples = prev
        cap["sample_budget"] = {
            "budget": budget,
            "configured_cap": int(self.configured_sample_cap),
            "hard_cap": int(self.hard_cap_samples),
            "n_segments": int(K),
            "theoretical_max_samples": need_max,
            "n_samples_used": (int(cap["n_samples"])
                               if cap.get("n_samples") is not None else None),
            "n_segments_checked": (int(cap["n_segments_checked"])
                                   if cap.get("n_segments_checked") is not None else None),
        }
        a = self._budget_audit
        a["n_calls"] += 1
        a["max_segments"] = max(a["max_segments"], int(K))
        a["max_budget"] = max(a["max_budget"], budget)
        a["max_required_theoretical"] = max(a["max_required_theoretical"], need_max)
        if cap.get("n_samples") is not None:
            a["max_samples_used"] = max(a["max_samples_used"], int(cap["n_samples"]))
        if budget < need_max:
            a["n_budget_binding"] += 1
        if cap.get("reason") == "capsule_sample_budget_exceeded":
            a["n_aborted"] += 1
        return cap
