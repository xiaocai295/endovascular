"""统一分支归属评价 v3（修复 v2 的两个系统性缺陷，在线/离线共用）。

v2 缺陷（服务器源码审计确认）：
1. **归一化优势方向写反**：v2 用 `q_C - q_T >= rel_lead` 判竞争支，其中
   `q = d / max(R, floor)`。`q_C > q_T` 表示竞争支**更远**，是目标支更优的方向，
   因此真实竞争支进入（A_phase/C_ratchet step194–204：q_C≈0.4–0.7、
   q_T≈1.8–4.2）永远不会被判为 COMPETITOR（实测 0 帧）。
2. **缺失观测被当成"目标支更近"**：v2 的 `lead is None or lead >= lead_mm`
   在竞争支几何缺失时直接放行，并把状态认证为 TARGET。

v3 规则（每条都对所有声明的竞争支成立）：
- 必需几何缺失 / 非有限距离、深度、半径 / 安全观测未知或失败 → OBSERVATION_INVALID。
- `adv_abs[c]  = d_C - d_T`        （<0 竞争支更近，>0 目标支更近）
- `adv_norm[c] = q_C - q_T`        （<0 竞争支相对更近，q = d/max(R, floor)）
- 竞争支成立：`inside_C ∧ depth_C ≥ comp_depth ∧ adv_abs ≤ -lead_mm ∧ adv_norm ≤ -rel_lead`
- 目标支成立：`inside_T ∧ depth_T ≥ depth_min ∧ ∀c(adv_abs ≥ +lead_mm ∧ adv_norm ≥ +rel_lead)`
- 两个证据方向冲突（一个说目标近、一个说竞争近）→ JUNCTION_UNKNOWN，绝不强行归属。
- 两支走廊同时 inside → JUNCTION_UNKNOWN（共享交汇区）。
- 安全失败不是"已退出"，也不是"已进入"：直接 INVALID。

状态：APPROACH / TARGET / COMPETITOR / JUNCTION_UNKNOWN / OUTSIDE_LOCAL_REGION /
      OBSERVATION_INVALID
"""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence

import numpy as np

APPROACH = "APPROACH"
TARGET = "TARGET"
COMPETITOR = "COMPETITOR"
JUNCTION_UNKNOWN = "JUNCTION_UNKNOWN"
OUTSIDE_LOCAL_REGION = "OUTSIDE_LOCAL_REGION"
OBSERVATION_INVALID = "OBSERVATION_INVALID"

DEFAULTS_V3: Dict[str, object] = {
    "neigh_mm": 12.0,
    "pre_mm": 1.0,
    "tol_mm": 0.10,          # 走廊容差（与局部半径相加）
    "depth_min_mm": 0.50,    # 目标支确认所需最小沿支深度
    "comp_depth_mm": 0.55,   # 竞争支成立所需最小沿支深度
    "lead_mm": 0.15,         # 绝对距离优势阈值
    "rel_lead": 0.15,        # 半径归一化优势阈值
    "radius_floor_mm": 0.30,
    "require_competitor_geometry": True,
}


def _finite(*vals) -> bool:
    for v in vals:
        if v is None:
            return False
        try:
            if not np.isfinite(float(v)):
                return False
        except Exception:
            return False
    return True


class JunctionStateEvaluatorV3:
    """单分叉六状态评价器（无内部状态，逐帧纯函数 + 窗口工具）。"""

    def __init__(self, junction: Dict, geoms: Dict, cfg: Optional[Dict] = None):
        self.name = str(junction["name"])
        self.arc = float(junction["arc"])
        self.target = str(junction["target"])
        self.competitors = list(junction.get("competitors") or [])
        self.parent = junction.get("incoming")
        self.grp = geoms
        self.cfg = dict(DEFAULTS_V3)
        for k, v in (cfg or {}).items():
            if v is not None:
                self.cfg[k] = v

    # ------------------------------------------------------------------
    def evaluate(self, tip, s_w: float, safety_ok: Optional[bool],
                 u_tip=None, step: Optional[int] = None) -> Dict:
        c = self.cfg
        out = {
            "junction": self.name, "step": step, "s_w": None, "arc": self.arc,
            "state": OBSERVATION_INVALID, "valid": False, "reasons": [],
            "target": {}, "competitors": {}, "competitor_id": None,
            "d_target": None, "depth_target": None, "radius_target": None,
            "d_comp_min": None, "lead_mm": None, "rel_lead": None,
            "adv_abs_best": None, "adv_norm_best": None,
            "safety_ok": (None if safety_ok is None else bool(safety_ok)),
            "c_theta": None, "cfg": {k: c[k] for k in
                                     ("lead_mm", "rel_lead", "comp_depth_mm")},
        }
        # ---- 1) 观测有效性（fail-safe，绝不用缺失值填 0）----
        if tip is None or not np.all(np.isfinite(np.asarray(tip, float))):
            out["reasons"].append("tip_invalid")
            return out
        if s_w is None or not _finite(s_w):
            out["reasons"].append("s_w_invalid")
            return out
        out["s_w"] = float(s_w)
        if safety_ok is None:
            out["reasons"].append("safety_unknown")
            return out
        if self.grp.get(self.target) is None:
            out["reasons"].append("target_geom_missing")
            return out
        missing = [n for n in self.competitors if self.grp.get(n) is None]
        if missing and bool(c["require_competitor_geometry"]):
            out["reasons"].append("competitor_geom_missing:" + ",".join(missing))
            return out
        # ---- 2) 邻域 ----
        if abs(float(s_w) - self.arc) > float(c["neigh_mm"]):
            out["state"] = OUTSIDE_LOCAL_REGION
            out["valid"] = True
            out["reasons"].append("out_of_neighbourhood")
            return out
        # ---- 3) 投影（全部只读几何）----
        p = np.asarray(tip, float).reshape(3)
        t = self.grp[self.target].project(p)
        dT, depT, RT = float(t["d_mm"]), float(t["depth_mm"]), float(t["radius_mm"])
        if not _finite(dT, depT, RT):
            out["reasons"].append("target_projection_invalid")
            return out
        rf = float(c["radius_floor_mm"])
        qT = dT / max(RT, rf)
        comps: Dict[str, Dict] = {}
        for n in self.competitors:
            g = self.grp.get(n)
            if g is None:
                comps[n] = {"missing": True}
                continue
            pr = g.project(p)
            d, dep, R = float(pr["d_mm"]), float(pr["depth_mm"]), float(pr["radius_mm"])
            if not _finite(d, dep, R):
                out["reasons"].append(f"competitor_projection_invalid:{n}")
                return out
            q = d / max(R, rf)
            # adv_*：**目标支**的优势（>0 表示目标支更近/相对更近）
            comps[n] = {"missing": False, "d_mm": d, "depth_mm": dep, "radius_mm": R,
                        "q": q, "inside": bool(pr["inside_corridor"]),
                        "tangent": pr["tangent"],
                        "adv_abs": d - dT, "adv_norm": q - qT,
                        "depth_ok": bool(dep >= float(c["comp_depth_mm"]))}
        out["target"] = {"d_mm": dT, "depth_mm": depT, "radius_mm": RT, "q": qT,
                         "inside": bool(t["inside_corridor"]),
                         "tangent": t["tangent"]}
        out["competitors"] = comps
        out["d_target"], out["depth_target"], out["radius_target"] = dT, depT, RT
        known = {n: v for n, v in comps.items() if not v.get("missing")}
        if known:
            nb = min(known.items(), key=lambda kv: kv[1]["d_mm"])
            out["d_comp_min"] = float(nb[1]["d_mm"])
            out["lead_mm"] = float(nb[1]["adv_abs"])
            out["rel_lead"] = float(nb[1]["adv_norm"])
            out["adv_abs_best"] = float(nb[1]["adv_abs"])
            out["adv_norm_best"] = float(nb[1]["adv_norm"])
        if u_tip is not None:
            tg = np.asarray(t["tangent"], float)
            nn = float(np.linalg.norm(tg))
            uu = np.asarray(u_tip, float)
            nu = float(np.linalg.norm(uu))
            if nn > 1e-9 and nu > 1e-9:
                out["c_theta"] = float(np.dot(uu / nu, tg / nn))

        # ---- 4) 安全：失败/未知不算"已退出"，直接 INVALID ----
        if not bool(safety_ok):
            out["state"] = OBSERVATION_INVALID
            out["reasons"].append("safety_fail")
            out["valid"] = False
            return out

        tol = float(c["tol_mm"])
        lead = float(c["lead_mm"])
        rel = float(c["rel_lead"])
        insideT = bool(t["inside_corridor"]) or (dT <= RT + tol)
        dep_ok_T = depT >= float(c["depth_min_mm"])

        # 竞争支成立（绝对与归一化同向，且都超过阈值）
        accepted: List[str] = []
        conflict = False
        for n, v in known.items():
            if v["missing"]:
                continue
            abs_ok = bool(v["adv_abs"] <= -lead)
            norm_ok = bool(v["adv_norm"] <= -rel)
            if v["inside"] and v["depth_ok"]:
                if abs_ok and norm_ok:
                    accepted.append(n)
                elif abs_ok != norm_ok:
                    conflict = True
        # 目标支成立（对每个已观测竞争支都同向领先）
        target_ok = True
        for n, v in known.items():
            if v["missing"]:
                continue
            if not (v["adv_abs"] >= lead and v["adv_norm"] >= rel):
                target_ok = False
        any_comp_inside = any(v["inside"] for v in known.values())

        if accepted and not insideT:
            best = max(accepted, key=lambda n: (
                known[n]["depth_mm"], -known[n]["d_mm"]))
            out["state"] = COMPETITOR
            out["competitor_id"] = best
            out["reasons"].append("competitor_inside_depth_abs_norm_adv:" + ",".join(accepted))
        elif accepted and insideT:
            out["state"] = JUNCTION_UNKNOWN
            out["reasons"].append("both_corridors_inside:" + ",".join(accepted))
        elif conflict:
            out["state"] = JUNCTION_UNKNOWN
            out["reasons"].append("abs_norm_evidence_conflict")
        elif insideT and any_comp_inside:
            out["state"] = JUNCTION_UNKNOWN
            out["reasons"].append("shared_carina_ambiguous")
        elif insideT and dep_ok_T and target_ok:
            out["state"] = TARGET
            out["reasons"].append("target_corridor_depth_lead_safety")
        elif float(s_w) < self.arc - float(c["pre_mm"]) and depT < float(c["depth_min_mm"]):
            out["state"] = APPROACH
            out["reasons"].append("pre_junction")
        else:
            out["state"] = JUNCTION_UNKNOWN
            out["reasons"].append("insufficient_evidence")
        out["valid"] = True
        return out

    # ------------------------------------------------------------------
    def parent_membership(self, tip, s_w: float) -> Dict:
        """父支（incoming）归属：用于"退出后是否回到父支/交汇邻域"。"""
        g = self.grp.get(self.parent) if self.parent else None
        out = {"parent": self.parent, "available": g is not None,
               "inside": False, "depth_mm": None, "d_mm": None,
               "in_junction_neighbourhood": bool(
                   abs(float(s_w) - self.arc) <= 2.0),
               "behind_junction_mm": float(self.arc) - float(s_w)}
        if g is None:
            return out
        pr = g.project(np.asarray(tip, float).reshape(3))
        out.update({"inside": bool(pr["inside_corridor"]),
                    "depth_mm": float(pr["depth_mm"]),
                    "d_mm": float(pr["d_mm"]),
                    "radius_mm": float(pr["radius_mm"])})
        return out

    # ------------------------------------------------------------------
    @staticmethod
    def window_all(history: Sequence[Dict], state: str, need: int,
                   require_safety: bool = True,
                   require_consecutive: bool = True,
                   forbid_states: Sequence[str] = ()) -> Dict:
        """窗口内**所有**帧都必须满足 state（及安全/连续性），返回证据或失败原因。"""
        if len(history) < need:
            return {"ok": False, "why": "window_too_short", "n": len(history)}
        w = list(history[-need:])
        if require_consecutive:
            for a, b in zip(w[:-1], w[1:]):
                if int(b.get("step") or 0) != int(a.get("step") or 0) + 1:
                    return {"ok": False, "why": "non_consecutive_env_steps",
                            "steps": [x.get("step") for x in w]}
        bad = [x for x in w if x.get("state") != state]
        if bad:
            return {"ok": False, "why": f"not_all_{state}",
                    "first_bad": bad[0].get("step"),
                    "states": [x.get("state") for x in w]}
        for s in forbid_states:
            hit = [x for x in w if x.get("state") == s]
            if hit:
                return {"ok": False, "why": f"forbidden_state_{s}_in_window",
                        "first_bad": hit[0].get("step")}
        if require_safety:
            unsafe = [x for x in w if not bool(x.get("safety_ok"))]
            if unsafe:
                return {"ok": False, "why": "safety_fail_in_window",
                        "first_bad": unsafe[0].get("step")}
        return {"ok": True, "window": [x.get("step") for x in w]}

    @staticmethod
    def window_exit(history: Sequence[Dict], competitor_id: str, need: int,
                    depth_max_mm: float, tol_mm: float = 0.10,
                    require_parent: bool = True) -> Dict:
        """退出认证：对**锁定的** C* 连续 need 帧的独立几何证据。

        每帧要求：
          - 状态有效且安全（INVALID/UNKNOWN 不算退出证据）
          - C* 局部深度 < depth_max_mm
          - C* 走廊归属消失，或 d_C* > R_C* + tol
          - 父支归属成立，或仍在交汇邻域内（不得 OUTSIDE_LOCAL_REGION 单独充当证据）
          - 其他竞争支未进入
        """
        if len(history) < need:
            return {"ok": False, "why": "window_too_short"}
        w = list(history[-need:])
        for a, b in zip(w[:-1], w[1:]):
            if int(b.get("step") or 0) != int(a.get("step") or 0) + 1:
                return {"ok": False, "why": "non_consecutive_env_steps"}
        ev = []
        for x in w:
            if x.get("state") in (OBSERVATION_INVALID, JUNCTION_UNKNOWN,
                                  OUTSIDE_LOCAL_REGION):
                return {"ok": False,
                        "why": f"state_not_exit_evidence:{x.get('state')}",
                        "step": x.get("step")}
            if not bool(x.get("safety_ok")):
                return {"ok": False, "why": "safety_fail_in_window"}
            cv = (x.get("competitors") or {}).get(competitor_id)
            if cv is None or cv.get("missing"):
                return {"ok": False, "why": "locked_competitor_missing"}
            dep = cv.get("depth_mm")
            if dep is None or float(dep) >= float(depth_max_mm):
                return {"ok": False, "why": "competitor_depth_not_below",
                        "depth": dep, "step": x.get("step")}
            geom_out = (not bool(cv.get("inside"))) or \
                (cv.get("d_mm") is not None
                 and cv.get("radius_mm") is not None
                 and float(cv["d_mm"]) > float(cv["radius_mm"]) + float(tol_mm))
            if not geom_out:
                return {"ok": False, "why": "competitor_still_inside_corridor",
                        "step": x.get("step")}
            pm = x.get("parent") or {}
            if require_parent and not (pm.get("inside")
                                      or pm.get("in_junction_neighbourhood")):
                return {"ok": False, "why": "parent_region_not_restored",
                        "step": x.get("step")}
            others = [n for n, v in (x.get("competitors") or {}).items()
                      if n != competitor_id and not v.get("missing")
                      and v.get("inside") and float(v.get("depth_mm") or 0.0) >= 0.55]
            if others:
                return {"ok": False, "why": "other_competitor_entered:" + ",".join(others)}
            ev.append({"step": x.get("step"), "depth": dep,
                       "d": cv.get("d_mm"), "R": cv.get("radius_mm")})
        return {"ok": True, "evidence": ev}

    @staticmethod
    def advance(history: Sequence[Dict], need: int, key: str = "depth_target") -> Optional[float]:
        if len(history) < need:
            return None
        w = list(history[-need:])
        a, b = w[0].get(key), w[-1].get(key)
        if a is None or b is None:
            return None
        return float(b) - float(a)
