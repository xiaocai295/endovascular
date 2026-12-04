"""统一分支归属与分叉状态评价（在线控制与离线评价共用同一接口）。

设计目标（对应 v2 计划书 §3.2/§3.3）：
1. **不得仅用投影深度判断归属**：深度只表示"沿支的投影弧长"，在共享交汇区两支走廊
   重叠时都会很大（v1 J1 step153：竞争支投影深度 1.01 mm，真实距离 5.27 mm）。
2. 归属使用：连续中心线段投影距离 + 局部半径归一化距离 + 相对距离优势 + 邻域 + 运动方向。
3. 六状态，模糊即 UNKNOWN，观测缺失即 INVALID，**都不当作"已进入"或"已退出"**。
4. 提供窗口级唯一判据：进入/退出必须在**连续环境步**上全部满足，逐帧全检。

状态：
  APPROACH              在分叉前、尚未进入任何支
  TARGET                明确在目标支（走廊内、深度达标、相对领先）
  COMPETITOR            明确在竞争支（走廊内、深度达标、且显著更近）
  JUNCTION_UNKNOWN      共享交汇区/证据不足（两支都像、或差距小于 lead）
  OUTSIDE_LOCAL_REGION  不在该分叉邻域
  OBSERVATION_INVALID   必需观测缺失或安全状态无效（fail-safe）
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

DEFAULTS = {
    "neigh_mm": 12.0,        # 邻域（评价范围）
    "pre_mm": 1.0,           # 分叉前多少 mm 内不再算 APPROACH 而是进入交汇评价
    "tol_mm": 0.10,          # 走廊容差（与半径相加）
    "depth_min_mm": 0.50,    # 进入某支所需最小沿支深度
    "lead_mm": 0.15,         # 相对距离优势（目标支必须比竞争支近这么多）
    "rel_lead": 0.15,        # 半径归一化优势：d_C/R_C - d_T/R_T >= rel_lead
    "comp_depth_mm": 0.55,   # 判为竞争支所需最小沿支深度
    "radius_floor_mm": 0.30,  # 归一化时的半径下限，避免极小半径放大比值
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


class JunctionStateEvaluator:
    """单个分叉的归属评价器（无状态：输入逐帧观测，输出状态与证据）。"""

    def __init__(self, junction: Dict, geoms: Dict, cfg: Optional[Dict] = None):
        self.name = str(junction["name"])
        self.arc = float(junction["arc"])
        self.target = str(junction["target"])
        self.competitors = list(junction.get("competitors") or [])
        self.grp = geoms
        self.cfg = dict(DEFAULTS)
        for k, v in (cfg or {}).items():
            if v is not None:
                self.cfg[k] = v

    # ------------------------------------------------------------------
    def evaluate(self, tip, s_w: float, safety_ok: Optional[bool],
                 u_tip=None, step: Optional[int] = None) -> Dict:
        c = self.cfg
        out = {"junction": self.name, "step": step, "s_w": float(s_w),
               "state": OBSERVATION_INVALID, "valid": False,
               "reasons": [], "target": {}, "competitors": {},
               "d_target": None, "depth_target": None, "radius_target": None,
               "d_comp_min": None, "lead_mm": None, "rel_lead": None,
               "c_theta": None}
        # 1) 观测有效性
        if tip is None or not np.all(np.isfinite(np.asarray(tip, float))):
            out["reasons"].append("tip_invalid")
            return out
        if s_w is None or not _finite(s_w):
            out["reasons"].append("s_w_invalid")
            return out
        if safety_ok is None:
            out["reasons"].append("safety_unknown")
            return out
        if self.grp.get(self.target) is None:
            out["reasons"].append("target_geom_missing")
            return out
        # 2) 邻域
        if abs(float(s_w) - self.arc) > float(c["neigh_mm"]):
            out["state"] = OUTSIDE_LOCAL_REGION
            out["valid"] = True
            out["reasons"].append("out_of_neighbourhood")
            return out
        # 3) 投影
        p = np.asarray(tip, float).reshape(3)
        t = self.grp[self.target].project(p)
        dT, depT, RT = float(t["d_mm"]), float(t["depth_mm"]), float(t["radius_mm"])
        comps = {}
        for n in self.competitors:
            g = self.grp.get(n)
            if g is None:
                comps[n] = {"missing": True}
                continue
            pr = g.project(p)
            comps[n] = {"missing": False, "d_mm": float(pr["d_mm"]),
                        "depth_mm": float(pr["depth_mm"]),
                        "radius_mm": float(pr["radius_mm"]),
                        "inside": bool(pr["inside_corridor"]),
                        "tangent": pr["tangent"]}
        out["target"] = {"d_mm": dT, "depth_mm": depT, "radius_mm": RT,
                         "inside": bool(t["inside_corridor"]),
                         "tangent": t["tangent"]}
        out["competitors"] = comps
        out["d_target"], out["depth_target"], out["radius_target"] = dT, depT, RT
        if not _finite(dT, depT, RT):
            out["reasons"].append("projection_invalid")
            return out

        known = {n: v for n, v in comps.items() if not v.get("missing")}
        dC = min([v["d_mm"] for v in known.values()], default=None)
        out["d_comp_min"] = dC
        lead = (dC - dT) if dC is not None else None
        out["lead_mm"] = lead
        rf = float(c["radius_floor_mm"])
        rel_lead = None
        if known:
            rel_lead = min([v["d_mm"] / max(v["radius_mm"], rf) for v in known.values()]) \
                - dT / max(RT, rf)
        out["rel_lead"] = rel_lead
        # 4) 目标方向一致性（供恢复评价使用，不参与归属硬判定）
        if u_tip is not None:
            tg = np.asarray(t["tangent"], float)
            n = float(np.linalg.norm(tg))
            if n > 1e-9:
                u = np.asarray(u_tip, float)
                nu = float(np.linalg.norm(u))
                if nu > 1e-9:
                    out["c_theta"] = float(np.dot(u / nu, tg / n))
        # 5) 归属
        tol = float(c["tol_mm"])
        insideT = dT <= RT + tol
        dep_ok_T = depT >= float(c["depth_min_mm"])
        comp_hit = []
        for n, v in known.items():
            if (v["inside"] and v["depth_mm"] >= float(c["comp_depth_mm"])
                    and (not insideT or v["d_mm"] < dT - float(c["lead_mm"]))
                    and (rel_lead is None or
                         (v["d_mm"] / max(v["radius_mm"], rf)
                          - dT / max(RT, rf)) >= float(c["rel_lead"]))):
                comp_hit.append(n)
        ambiguous = bool(known) and lead is not None and abs(lead) < float(c["lead_mm"]) \
            and insideT and any(v["inside"] for v in known.values())

        if comp_hit:
            out["state"] = COMPETITOR
            out["reasons"].append("competitor_corridor_and_nearer:" + ",".join(comp_hit))
        elif ambiguous:
            out["state"] = JUNCTION_UNKNOWN
            out["reasons"].append("shared_carina_ambiguous")
        elif (insideT and dep_ok_T
              and (lead is None or lead >= float(c["lead_mm"]))
              and safety_ok):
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
    @staticmethod
    def window_all(history: Sequence[Dict], state: str, need: int,
                   require_safety: bool = True,
                   require_consecutive: bool = True) -> Dict:
        """窗口内**所有**帧都必须满足 state（及可选安全），返回证据或失败原因。"""
        if len(history) < need:
            return {"ok": False, "why": "window_too_short", "n": len(history)}
        w = list(history[-need:])
        if require_consecutive:
            for a, b in zip(w[:-1], w[1:]):
                if int(b.get("step") or 0) != int(a.get("step") or 0) + 1:
                    return {"ok": False, "why": "non_consecutive_env_steps"}
        bad = [x for x in w if x.get("state") != state]
        if bad:
            return {"ok": False, "why": f"not_all_{state}",
                    "first_bad": bad[0].get("step")}
        if require_safety:
            unsafe = [x for x in w if not bool(x.get("safety_ok"))]
            if unsafe:
                return {"ok": False, "why": "safety_fail_in_window",
                        "first_bad": unsafe[0].get("step")}
        return {"ok": True, "window": [x.get("step") for x in w]}

    @staticmethod
    def advance(history: Sequence[Dict], need: int, key: str = "depth_target") -> Optional[float]:
        if len(history) < need:
            return None
        w = list(history[-need:])
        a, b = w[0].get(key), w[-1].get(key)
        if a is None or b is None:
            return None
        return float(b) - float(a)
