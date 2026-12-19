"""Experimental simulation candidate for C1. Updated logic below supersedes the V5 baseline notes.
V5 统一分岔恢复控制器（诊断研究版，最小差异修复）。

与 V4 rev5 的差异（唯一策略变量 = 退出后方向决策）：
- F1 重复再入证据触发一次有限预对齐：同分岔"捕获→认证退出→再次捕获同一竞争支"
  证据成立后，下一次退出认证完成时，先执行 ≤1.32 rad 的有界基端滚转
  （v3.1 验证量级，方向沿用冻结 roll_sign），再重新接近；预对齐每分岔最多 2 轮，
  之后若仍重复再入同一竞争支 → 显式停止（不再原样重试）。
- F2 支口浅停滞分级：同一分岔连续 mouth_no_gain 循环且相对序列起点无深度进展时，
  第 1 次短卸载不变（保护 b137 的 5 次卸载式恢复），第 2 次升级深卸载，
  第 3 次显式停止。
- F3 记账语义修正（物理动作数不变）：probe feed_mm 只统计实际执行的试探步
  （b131 修正为 0.1848 mm）；release 记录 planned/executed 步数。
- F4 接管观测修正：_begin_handover 先用当前物理观测刷新入口监测，
  不再把前缀末步 _cur_entry 与当前 tip 混用。
- F5 可达性修复（C2/C3）：_decide_after_probe 在 search=None 且位于有效选支区时
  创建搜索进入 REALIGN，消除"搜索永远不创建"的死代码路径。

其余状态机、权限、预算、安全、到达判据与 V4 rev5 完全一致。

设计目标（对应计划书 §5–§8）
------------------------------
1. **单一控制权**：每个控制步只有一个动作决策者。正常导航完全委托冻结链路
   （PracticalController → LongRangeController）；只有可靠异常证据
   （真实受阻 / 竞争支真实捕获 / 前缀接管时已捕获）才由本类接管同一分岔。
2. **统一状态语义**：NORMAL / APPROACH / TARGET_TRANSITION / JAMMED /
   COMPETITOR_CAPTURED / RELEASE / REAPPROACH / REALIGN / PROBE /
   TARGET_VERIFY / TARGET_RECOVERED / STOP。
3. **单一动作权限入口** `ActionPermission`：前推 / 回撤 / 滚转 / 导管跟随 /
   支撑 / 控制权交接全部经过同一处判据。
4. **五种判据分离**（§5.2）：
   - 竞争支捕获：深度 ≥0.50 且距竞争支更近 ≥0.05 且观测完整；
   - 退出认证：深度 <0.40、连续 3 个不同物理观测、最近分支非竞争支、
     观测完整、安全；**只用于有真实捕获历史且正在执行退出的状态**；
   - 目标支趋近 / 目标支进入确认（2.0 mm 三帧）/ 持续推进确认。
5. **三值观测**：TRUE / FALSE / UNKNOWN；UNKNOWN 不得解释为“未捕获/已退出/
   可推进”。缺失、NaN、Inf 一律 UNKNOWN。
6. **三个空间阶段分离**（§7.1）：支口内保护构型；有效选支区才允许滚转；
   分岔之前只评价重新接近，不要求目标支深度增长，禁止滚转搜索。
7. **有界连续评价**（§7.3）：三步窗口只是采样单元；固定预算内允许连续
   多窗口观察，全部无改善 / 真实捕获 / 预算耗尽才改变候选或相位。
8. **粗到细相位搜索**（§8）：30° 粗搜索；只有粗搜索出现可信远端方向改善
   且分辨率足够时，才在有利角域做 15° / 7.5° 细化；预算在动作前裁剪。
9. **统一预算账本**：单分岔 / 跨分岔分项记账，动作返回前预检。
10. **真实相位反馈**：无前缀运行同样在首个控制步绑定真实基端旋转参考；
    命令积分只作交叉验证并显式标注来源。
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

from controller_unified import UnifiedController, _finite_or_none

TRUE = "TRUE"
FALSE = "FALSE"
UNKNOWN = "UNKNOWN"


def _wrap(a: float) -> float:
    return float((float(a) + math.pi) % (2.0 * math.pi) - math.pi)


# ---------------------------------------------------------------------------
# 全局参数（批次前固定；不含任何 branch ID / 绝对弧长）
# ---------------------------------------------------------------------------
V5_DEFAULTS: Dict[str, object] = {
    "mouth_depth_mm": 0.25,
    "mouth_tol_mm": 0.15,
    "near_mouth_tol_mm": 0.40,
    "select_tol_mm": 0.05,
    "select_tip_mm": 2.50,
    "capture_depth_mm": 0.50,
    "capture_lead_mm": 0.05,
    "exit_depth_mm": 0.40,
    "exit_frames": 3,
    "enter_depth_mm": 2.00,
    "enter_frames": 3,
    "enter_lead_mm": 0.30,
    "enter_budget_steps": 16,
    "jam_win": 4,
    "jam_feed_mm": 0.22,
    "jam_gain_mm": 0.10,
    "jam_depth_mm": 0.15,
    "jam_min_depth": 0.45,
    "probe_v": 0.70,
    "probe_steps": 3,
    "probe_window_steps": 3,
    "probe_max_windows": 4,
    "probe_max_feed_mm": 1.20,
    "accept_depth_mm": 0.15,
    "accept_lead_mm": 0.05,
    "transport_arc_mm": 0.10,
    "no_gain_windows": 2,
    "release_v": -2.50,
    "deep_v": -3.00,
    "release_steps": 8,
    "deep_steps": 10,
    "release_retreat_mm": 0.55,
    "release_depth_mm": 0.55,
    "release_unload_partial_mm": 0.20,
    "keep_expo_mm": 3.20,
    "max_over_retract_mm": 0.60,
    "reapp_v_far": 2.00,
    "reapp_v_near": 0.70,
    "reapp_near_mm": 1.50,
    "reapp_steps": 24,
    "reapp_max_cycles": 4,
    "coarse_deg": [0.0, 30.0, 60.0, 90.0, -30.0, -60.0, -90.0],
    "refine1_deg": 15.0,
    "refine2_deg": 7.5,
    "roll_omega": 2.50,
    "min_phase_rad": 0.02,
    "phase_tol_rad": 0.04,
    "g_min_local": 0.10,
    "err_improve_rad": 0.05,
    "refine_need_response_rad": 0.03,
    "max_junction_roll_rad": 8.00,
    "max_junction_retract_mm": 24.00,
    "max_capture_wire_retract_mm": 36.00,
    "max_junction_steps": 200,
    "max_cum_roll_rad": 32.00,
    "max_cum_retract_mm": 45.00,
    "max_cum_steps": 260,
    "dir_unknown_hold_max": 3,
    # -- V5 新增（F1/F2；其余与 V4 rev5 一致） -----------------------------
    # Experimental C1 simulation policy. All other interventions retain V5.
    "exit_cos_margin": 0.05, "exit_scales": [1., 1.5, 2.],
    "plateau_moves": 20, "plateau_feed_r": 2., "plateau_motion_r": 0.5,
    "plateau_efficiency": 0.10, "retained_extra_cycles": 2,
    "prealign_rad": 1.32,            # 退出后预对齐量级（v3.1 b22-B 实测 1.32 rad/轮）
    "prealign_omega": 2.50,          # 预对齐滚转角速度 rad/s（与 roll_omega 一致）
    "prealign_max_rounds": 2,        # 同分岔预对齐最多轮数；超出且仍重复再入 → 停止
    "mouth_no_gain_max_cycles": 3,   # 1=短卸载(不变) 2=深卸载 3=显式停止
    "mouth_seq_gain_mm": 0.15,       # 相对序列起点最大深度进展阈值（区分 b137 与 b131）
}

V5_INTERVENTIONS: Dict[str, Dict[str, object]] = {
    "C0": {"passthrough": True},
    "C1": {"reapproach_split": False, "continuous_eval": False,
           "refinement": False, "capture_gate": True},
    "C2": {"reapproach_split": True, "continuous_eval": False,
           "refinement": False, "capture_gate": True},
    "C3": {"reapproach_split": True, "continuous_eval": True,
           "refinement": True, "capture_gate": True},
}


# ---------------------------------------------------------------------------
# 观测（三值）
# ---------------------------------------------------------------------------
class Obs:
    __slots__ = ("obs_id", "junction", "state", "complete", "safety_ok",
                 "target", "target_depth", "target_d", "target_radius",
                 "target_inside", "competitors", "nearest", "s_w", "expo",
                 "xtip_w", "xtip_c", "tip", "tip_junction_mm", "junction_point",
                 "capture_depth_mm", "capture_lead_mm", "mouth_depth_mm",
                 "mouth_tol_mm", "near_mouth_tol_mm", "select_tip_mm",
                 "enter_depth_mm", "enter_lead_mm")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))

    # -- 三值原语 ---------------------------------------------------------
    def capture(self) -> Tuple[str, Optional[str], Dict]:
        if not self.complete:
            return UNKNOWN, None, {"why": "observation_incomplete"}
        dT = _finite_or_none(self.target_d)
        if dT is None:
            return UNKNOWN, None, {"why": "target_distance_missing"}
        # 必要字段存在但为 NaN/Inf 同样不可用（三值：UNKNOWN）
        for n, v in (self.competitors or {}).items():
            if (_finite_or_none(v.get("depth_mm")) is None
                    or _finite_or_none(v.get("d_mm")) is None):
                return UNKNOWN, None, {"why": "competitor_field_invalid",
                                       "competitor": n}
        best = None
        for n, v in (self.competitors or {}).items():
            d = _finite_or_none(v.get("depth_mm"))
            dS = _finite_or_none(v.get("d_mm"))
            if d is None or dS is None:
                continue
            if (float(d) >= float(self.capture_depth_mm)
                    and float(dS) < float(dT) - float(self.capture_lead_mm)):
                if best is None or dS < best[1]:
                    best = (n, float(dS), float(d))
        if best is not None:
            return TRUE, best[0], {"depth_mm": best[2], "d_mm": best[1],
                                   "d_target_mm": float(dT),
                                   "lead_mm": float(dT) - best[1]}
        return FALSE, None, {"why": "not_captured"}

    def nearest_is_competitor(self) -> str:
        if not self.complete or self.nearest is None:
            return UNKNOWN
        return TRUE if self.nearest in (self.competitors or {}) else FALSE

    def target_known(self) -> bool:
        return bool(self.complete
                    and _finite_or_none(self.target_depth) is not None
                    and _finite_or_none(self.target_d) is not None
                    and _finite_or_none(self.target_radius) is not None)

    def in_corridor(self) -> str:
        if not self.target_known():
            return UNKNOWN
        return TRUE if float(self.target_d) <= float(self.target_radius) else FALSE

    def in_mouth(self) -> str:
        if not self.target_known():
            return UNKNOWN
        ok = (float(self.target_depth) >= float(self.mouth_depth_mm)
              and float(self.target_d) <= float(self.target_radius)
              + float(self.mouth_tol_mm))
        return TRUE if ok else FALSE

    def near_mouth(self) -> str:
        if not self.target_known():
            return UNKNOWN
        ok = (float(self.target_depth) >= float(self.mouth_depth_mm)
              and float(self.target_d) <= float(self.target_radius)
              + float(self.near_mouth_tol_mm))
        return TRUE if ok else FALSE

    def in_selection_region(self) -> str:
        inc = self.in_corridor()
        if inc == TRUE:
            if self.tip_junction_mm is None:
                return UNKNOWN
            return TRUE if float(self.tip_junction_mm) <= float(
                self.select_tip_mm) else FALSE
        mouth = self.in_mouth()
        if mouth == TRUE:
            if self.tip_junction_mm is None:
                return UNKNOWN
            return TRUE if float(self.tip_junction_mm) <= float(
                self.select_tip_mm) else FALSE
        if inc == UNKNOWN or mouth == UNKNOWN:
            return UNKNOWN
        return FALSE

    def entry_ok(self) -> Tuple[bool, str]:
        if not self.complete:
            return False, "observation_incomplete"
        dep = _finite_or_none(self.target_depth)
        dT = _finite_or_none(self.target_d)
        if dep is None or dT is None:
            return False, "depth_or_distance_missing"
        if float(dep) < float(self.enter_depth_mm):
            return False, "depth_below_enter"
        if bool(self.target_inside):
            return True, "inside"
        dS = None
        for v in (self.competitors or {}).values():
            d = _finite_or_none(v.get("d_mm"))
            if d is not None and (dS is None or d < dS):
                dS = d
        if dS is not None and float(dS) - float(dT) >= float(self.enter_lead_mm):
            return True, "deep_lead"
        return False, "not_inside_or_lead"


def build_obs(ctrl, st: Dict) -> Obs:
    es = ctrl._cur_entry or {}
    name = es.get("junction")
    geom = ctrl._j2_geom(name) if name else None
    depth = _finite_or_none(es.get("depth_target_mm"))
    dT = _finite_or_none(es.get("d_target_mm"))
    rad = None
    inside = bool(es.get("target_inside"))
    if geom is not None:
        pr = geom.project(st["tip_w"])
        rad = _finite_or_none(pr.get("radius_mm"))
        if dT is None:
            dT = _finite_or_none(pr.get("d_mm"))
            inside = bool(pr.get("inside_corridor"))
        if depth is None:
            depth = _finite_or_none(pr.get("depth_mm"))
    comps = {}
    for n, v in (es.get("competitors") or {}).items():
        comps[str(n)] = {"depth_mm": _finite_or_none(v.get("depth_mm")),
                         "d_mm": _finite_or_none(v.get("d_mm")),
                         "inside": bool(v.get("inside"))}
    expected = set()
    mon = ctrl.mons.get(name) if name else None
    if mon is not None:
        expected = set(str(x) for x in (mon.competitors or []))
    present = set(comps)
    complete = bool(
        es.get("junction") == name
        and bool(es.get("observation_complete", False))
        and expected.issubset(present)
        and all(v.get("depth_mm") is not None for v in comps.values()))
    tip = (np.asarray(st.get("tip_w"), float)
           if st.get("tip_w") is not None else None)
    jp = ctrl._junction_point(name) if name else None
    tipj = None
    if tip is not None and jp is not None:
        tipj = float(np.linalg.norm(tip - np.asarray(jp, float)))
    c = ctrl.cfg_v4
    return Obs(
        obs_id=int(st.get("control_step", ctrl._step_idx)),
        junction=name, state=es.get("state"), complete=complete,
        safety_ok=bool(st.get("safety_ok")), target=es.get("target"),
        target_depth=depth, target_d=dT, target_radius=rad,
        target_inside=inside, competitors=comps,
        nearest=ctrl._nearest_branch(), s_w=_finite_or_none(st.get("s_w")),
        expo=_finite_or_none(float(st.get("xtip_w", 0.0))
                             - float(st.get("xtip_c", 0.0))),
        xtip_w=_finite_or_none(st.get("xtip_w")),
        xtip_c=_finite_or_none(st.get("xtip_c")), tip=tip,
        tip_junction_mm=tipj, junction_point=jp,
        capture_depth_mm=float(c["capture_depth_mm"]),
        capture_lead_mm=float(c["capture_lead_mm"]),
        mouth_depth_mm=float(c["mouth_depth_mm"]),
        mouth_tol_mm=float(c["mouth_tol_mm"]),
        near_mouth_tol_mm=float(c["near_mouth_tol_mm"]),
        select_tip_mm=float(c["select_tip_mm"]),
        enter_depth_mm=float(c["enter_depth_mm"]),
        enter_lead_mm=float(c["enter_lead_mm"]),
    )


# ---------------------------------------------------------------------------
# 统一动作权限
# ---------------------------------------------------------------------------
class ActionPermission:
    def __init__(self, ctrl):
        self.c = ctrl

    def forward(self, obs: Obs) -> Dict:
        info = {"junction": obs.junction, "allowed": False, "why": "",
                "capture": UNKNOWN, "capture_name": None,
                "sib_depth": None, "nearest": obs.nearest,
                "observation_complete": obs.complete}
        if not obs.safety_ok:
            info["why"] = "safety_not_ok"
            return info
        if not obs.complete:
            info["why"] = "observation_incomplete"
            return info
        cap, name, ev = obs.capture()
        info["capture"] = cap
        info["capture_name"] = name
        info["capture_evidence"] = ev
        known = [v["depth_mm"] for v in obs.competitors.values()
                 if v["depth_mm"] is not None]
        info["sib_depth"] = max(known) if known else None
        if cap == TRUE:
            info["why"] = "competitor_captured"
            return info
        if cap == UNKNOWN:
            info["why"] = "capture_unknown"
            return info
        if self.c.rec_state.get("capture_pending"):
            info["why"] = "exit_not_certified"
            return info
        info["allowed"] = True
        info["why"] = "not_captured"
        return info

    def retract(self, obs: Obs, need_mm: float) -> Dict:
        info = {"junction": obs.junction, "allowed": False, "why": ""}
        if not obs.safety_ok:
            info["why"] = "safety_not_ok"
            return info
        capture = bool(self.c.rec_state.get("capture_pending"))
        if not self.c.ledger_can(
                retract_mm=need_mm,
                wire_retract_mm=(need_mm if capture else 0.0)):
            info["why"] = "retract_budget"
            return info
        info["allowed"] = True
        info["why"] = "ok"
        return info

    def roll(self, obs: Obs, need_rad: float) -> Dict:
        info = {"junction": obs.junction, "allowed": False, "why": "",
                "selection": UNKNOWN, "capture": UNKNOWN}
        if not obs.safety_ok:
            info["why"] = "safety_not_ok"
            return info
        if not obs.complete:
            info["why"] = "observation_incomplete"
            return info
        cap, cap_name, ev = obs.capture()
        info["capture"] = cap
        info["capture_name"] = cap_name
        info["capture_evidence"] = ev
        if cap != FALSE:
            info["why"] = ("competitor_captured" if cap == TRUE
                           else "capture_unknown")
            return info
        if self.c.rec_state.get("capture_pending"):
            info["why"] = "exit_not_certified"
            return info
        sel = obs.in_selection_region()
        info["selection"] = sel
        if self.c.cfg_v4["reapproach_split"]:
            if sel != TRUE:
                info["why"] = ("not_in_selection_region" if sel == FALSE
                               else "selection_unknown")
                return info
        else:
            if obs.in_mouth() == TRUE:
                info["why"] = "in_mouth_roll_forbidden"
                return info
        if not self.c.ledger_can(roll_rad=abs(need_rad)):
            info["why"] = "roll_budget"
            return info
        info["allowed"] = True
        info["why"] = "ok"
        return info

    def cath_follow(self, st: Dict, v_w: float, expo: float) -> float:
        return float(self.c._cath_follow(st, v_w, expo))

    def cath_support(self, obs: Obs) -> Dict:
        info = {"junction": obs.junction, "allowed": False, "why": ""}
        if not obs.safety_ok:
            info["why"] = "safety_not_ok"
            return info
        if not self.c.ledger_can(support_steps=1):
            info["why"] = "support_budget"
            return info
        info["allowed"] = True
        return info

    def handover(self, name: str, reason: str, evidence: Dict) -> Dict:
        return {"junction": name, "reason": reason, "evidence": evidence,
                "allowed": self.c.j2 is None}


# ---------------------------------------------------------------------------
# V5 控制器（最小差异：与 V4 rev5 的差异见文件头）
# ---------------------------------------------------------------------------
class V5Controller(UnifiedController):
    MODE = "V5"

    def __init__(self, *args, **kw):
        self._v4_intervention = str(
            os.environ.get("RESEARCH_V5_INTERVENTION", "C1")).upper()
        self.cfg_v4 = dict(V5_DEFAULTS)
        self.cfg_v4.update(V5_INTERVENTIONS.get(self._v4_intervention, {}))
        self._passthrough = bool(self.cfg_v4.get("passthrough"))
        self._outdir = Path(os.environ.get("RESEARCH_OUTDIR", ".")).resolve()
        self._v4_fh = None
        self._ledger: Dict[str, object] = {}
        self.rec_state: Dict[str, object] = {}
        self._obs: Optional[Obs] = None
        self._obs_id: Optional[int] = None
        self._rot_ref: Optional[float] = None
        self._phase_source = "unknown"
        self._base_phase = 0.0
        self._phase_cmd = 0.0
        self._prev_obs: Optional[Obs] = None
        self._prefix = None
        self._prefix_actions: Dict[int, list] = {}
        self._prefix_before: Dict[int, dict] = {}
        self._prefix_n = 0
        self._handover_done = True
        self._handover_step = None
        super().__init__(*args, **kw)
        # V3Controller 会把 _outdir 写成 PRAC_OUTDIR 字符串；统一恢复为 Path
        try:
            self._outdir = Path(
                os.environ.get("RESEARCH_OUTDIR")
                or getattr(self, "_outdir", None) or ".").resolve()
        except Exception:
            self._outdir = Path(".").resolve()
        # 观测层：三值完整性（只读包装；不改冻结监测器）
        from v5_monitor import wrap_monitors_v4
        self.mons = wrap_monitors_v4(self.mons, self.cfg_v4)
        self._reset_ledger()
        self.perm = ActionPermission(self)
        self._open_log()
        self._load_prefix()
        self._write_manifest()

    # ------------------------------------------------------------------
    def _open_log(self):
        try:
            self._outdir.mkdir(parents=True, exist_ok=True)
            self._v4_fh = open(self._outdir / "v4_events.jsonl", "a",
                               encoding="utf-8")
        except Exception:
            self._v4_fh = None

    @staticmethod
    def _clean(o):
        if isinstance(o, dict):
            return {str(k): V5Controller._clean(v) for k, v in o.items()}
        if isinstance(o, (list, tuple)):
            return [V5Controller._clean(v) for v in o]
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, np.generic):
            return o.item()
        return o

    def _ev4(self, ev: Dict) -> None:
        rec = self._clean(dict(ev))
        try:
            rec.setdefault("control_step", int(self._step_idx))
            rec.setdefault("observation_id", self._obs_id)
            rec.setdefault("v4_state", self._v4_state_name())
            rec.setdefault("intervention", self._v4_intervention)
            rec.setdefault("phase_source", self._phase_source)
            rec.setdefault("base_phase_rad", float(self._base_phase))
            if self._v4_fh is not None:
                self._v4_fh.write(json.dumps(rec, ensure_ascii=False,
                                             default=float) + "\n")
                self._v4_fh.flush()
        except Exception:
            pass
        try:
            super()._ev(rec)
        except Exception:
            pass

    def _write_manifest(self):
        payload = {
            "schema": "branch_recovery_research_v5_manifest",
            "intervention": self._v4_intervention,
            "effective_cfg": {k: (list(v) if isinstance(v, tuple) else v)
                              for k, v in self.cfg_v4.items()},
            "recovery": {k: (list(v) if isinstance(v, tuple) else v)
                         for k, v in self.rec.items()},
            "prefix": None if self._prefix is None else {
                "n_prefix": self._prefix_n,
                "handover_step": self._handover_step,
                "sha256": self._prefix.get("sha256"),
                "source_run": self._prefix.get("source_run"),
            },
        }
        try:
            (self._outdir / "v4_manifest.json").write_text(
                json.dumps(payload, ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception:
            pass

    # ------------------------------------------------------------------
    def _reset_ledger(self):
        self._ledger = {
            "steps": 0, "wire_retract_mm": 0.0, "cath_retract_mm": 0.0,
            "wire_roll_rad": 0.0, "cath_roll_rad": 0.0,
            "support_steps": 0, "probe_steps": 0, "release_steps": 0,
            "capture_wire_retract_mm": 0.0, "capture_cath_retract_mm": 0.0,
            "by_junction": {},
        }

    def _jledger(self, name: str) -> Dict:
        return self._ledger["by_junction"].setdefault(
            str(name), {"steps": 0, "wire_retract_mm": 0.0,
                        "cath_retract_mm": 0.0, "wire_roll_rad": 0.0,
                        "cath_roll_rad": 0.0, "support_steps": 0,
                        "capture_wire_retract_mm": 0.0,
                        "capture_cath_retract_mm": 0.0})

    def ledger_can(self, retract_mm: float = 0.0, roll_rad: float = 0.0,
                   support_steps: int = 0, steps: int = 1,
                   name: Optional[str] = None,
                   wire_retract_mm: float = 0.0) -> bool:
        c = self.cfg_v4
        jn = name or (self.j2 or {}).get("name") or ""
        j = self._jledger(jn)
        if not all([
            float(self._ledger["wire_roll_rad"]) + roll_rad
            <= float(c["max_cum_roll_rad"]),
            int(self._ledger["steps"]) + steps <= int(c["max_cum_steps"]),
            float(j["wire_roll_rad"]) + roll_rad
            <= float(c["max_junction_roll_rad"]),
            int(j["steps"]) + steps <= int(c["max_junction_steps"]),
            int(self._ledger["support_steps"]) + support_steps <= 8,
        ]):
            return False
        if float(wire_retract_mm) > 0.0:
            # 真实捕获退出：独立记账，以导丝回撤为界（v3.1 b22-B/J3 累计 30.29 mm）；
            # 不计入短周期 24 mm 界，否则退出成功后重新接近会被误拦（b22-B rev4）。
            return bool(
                float(self._ledger["capture_wire_retract_mm"])
                + float(wire_retract_mm)
                <= float(c["max_capture_wire_retract_mm"])
                and float(j["capture_wire_retract_mm"])
                + float(wire_retract_mm)
                <= float(c["max_capture_wire_retract_mm"]))
        return bool(
            float(self._ledger["wire_retract_mm"])
            + float(self._ledger["cath_retract_mm"]) + retract_mm
            <= float(c["max_cum_retract_mm"])
            and float(j["wire_retract_mm"]) + float(j["cath_retract_mm"])
            + retract_mm <= float(c["max_junction_retract_mm"]))

    def _ledger_add(self, name: str, v_w: float, w_w: float, v_c: float,
                    w_c: float, tag: str):
        dt = float(self.step_dt)
        j = self._jledger(name)
        wr = max(-float(v_w), 0.0) * dt
        cr = max(-float(v_c), 0.0) * dt
        wrl = abs(float(w_w)) * dt
        crl = abs(float(w_c)) * dt
        if bool(self.rec_state.get("capture_pending")):
            # 捕获退出：独立记账，不消耗短周期预算（b22-B rev4 证据）
            self._ledger["capture_wire_retract_mm"] += wr
            self._ledger["capture_cath_retract_mm"] += cr
            j["capture_wire_retract_mm"] += wr
            j["capture_cath_retract_mm"] += cr
        else:
            self._ledger["wire_retract_mm"] += wr
            self._ledger["cath_retract_mm"] += cr
            j["wire_retract_mm"] += wr
            j["cath_retract_mm"] += cr
        self._ledger["wire_roll_rad"] += wrl
        self._ledger["cath_roll_rad"] += crl
        self._ledger["steps"] += 1
        j["wire_roll_rad"] += wrl
        j["cath_roll_rad"] += crl
        j["steps"] += 1
        if str(tag).startswith("probe"):
            self._ledger["probe_steps"] += 1
        if str(tag).startswith(("release", "deep_release")):
            self._ledger["release_steps"] += 1
        if str(tag).startswith("m4_support"):
            self._ledger["support_steps"] += 1
            j["support_steps"] += 1

    def _ledger_summary(self) -> Dict:
        return {"cum": {k: v for k, v in self._ledger.items()
                        if k != "by_junction"},
                "junction": {k: dict(v) for k, v in
                             (self._ledger.get("by_junction") or {}).items()}}

    # ------------------------------------------------------------------
    def _load_prefix(self):
        path = os.environ.get("RESEARCH_PREFIX")
        if not path:
            return
        p = Path(path)
        if not p.is_file():
            raise SystemExit(f"前缀不存在: {p}")
        data = json.loads(p.read_text(encoding="utf-8"))
        self._prefix = data
        self._prefix_actions = {int(k): v for k, v in
                                (data.get("actions") or {}).items()}
        self._prefix_before = {int(k): v for k, v in
                               (data.get("before") or {}).items()}
        self._prefix_n = int(data.get("n_prefix") or 0)
        self._handover_done = self._prefix_n <= 0
        self._handover_step = int(data.get("handover_step")
                                  or (self._prefix_n + 1))
        self._ev4({"event": "v4_prefix_loaded", "path": str(p),
                   "n_prefix": self._prefix_n,
                   "handover_step": self._handover_step,
                   "action_sha256": data.get("action_sha256")})

    def _prefix_check(self, st: Dict, exp: Optional[dict]) -> Optional[dict]:
        if not exp:
            return None
        bad = []
        if exp.get("arc_mm") is not None:
            if abs(float(st["s_w"]) - float(exp["arc_mm"])) > 0.05:
                bad.append("arc")
        if exp.get("xtip_w") is not None:
            if abs(float(st["xtip_w"]) - float(exp["xtip_w"])) > 0.10:
                bad.append("xtip")
        if exp.get("tip_pos_mm") is not None:
            d = float(np.linalg.norm(np.asarray(st["tip_w"], float)
                                     - np.asarray(exp["tip_pos_mm"], float)))
            if d > 0.10:
                bad.append("tip")
        if not bad:
            return None
        return {"fields": bad, "expected": exp,
                "actual": {"arc_mm": float(st["s_w"]),
                           "xtip_w": float(st["xtip_w"]),
                           "tip_pos_mm": list(map(float, st["tip_w"]))}}

    # ------------------------------------------------------------------
    def step(self, st: Dict) -> Dict:
        if not self._handover_done:
            cs = int(st.get("control_step", -1))
            if cs <= self._prefix_n:
                act = self._prefix_actions.get(cs)
                if act is None:
                    return self._stop_raw("prefix_action_missing")
                bad = self._prefix_check(st, self._prefix_before.get(cs))
                if bad is not None:
                    return self._stop_raw("prefix_mismatch", bad)
                self._observe_only(st, cs)
                v = [float(x) for x in np.asarray(act, float).reshape(-1)]
                return {"action": np.asarray(act, float).reshape(2, 2),
                        "log": {"mode": "prefix_replay",
                                "prefix_step": int(cs),
                                "v_cmd_wire": v[0], "omega_cmd_wire": v[1],
                                "v_cmd_cath": v[2], "omega_cmd_cath": v[3]}}
            bad = self._prefix_check(st, (self._prefix or {}).get(
                "handover_expected"))
            if bad is not None:
                return self._stop_raw("prefix_handover_mismatch", bad)
            self._handover_done = True
            self._begin_handover(st)
        rot = _finite_or_none(st.get("rot_w_actual"))
        if rot is not None:
            if self._rot_ref is None:
                self._rot_ref = float(rot)
                self._ev4({"event": "v4_phase_ref_init",
                           "rot_w_actual": float(rot)})
            self._phase_source = "actual"
            self._base_phase = float(rot) - float(self._rot_ref)
        else:
            self._phase_source = "command"
            self._base_phase = float(self._phase_cmd)
        st = dict(st)
        st["v4_phase_rad"] = float(self._base_phase)
        st["v4_phase_source"] = self._phase_source
        self._prev_obs = self._obs
        out = super().step(st)
        if out.get("action") is not None:
            a = np.asarray(out["action"], float).reshape(2, 2)
            self._phase_cmd += float(a[0, 1]) * float(self.roll_sign) \
                * float(self.step_dt)
        log = out.get("log")
        if isinstance(log, dict) and not self._passthrough:
            log["state"] = self._v4_state_name()
            log["v4"] = {"state": self._v4_state_name(),
                         "phase_rad": float(self._base_phase),
                         "phase_cmd_rad": float(self._phase_cmd),
                         "phase_source": self._phase_source,
                         "ledger": self._ledger_summary(),
                         "intervention": self._v4_intervention}
            out["log"] = log
        return out

    def _observe_only(self, st: Dict, cs: int):
        self._last_st = st
        # 前缀阶段与 runner 的控制步编号对齐（受阻历史按步唯一）
        self._step_idx = int(cs)
        self._observe_entry(st, int(cs))
        s_w = float(st["s_w"])
        tip = np.asarray(st["tip_w"], float)
        # 前缀阶段同步维护受阻历史（否则接管首步 _jam_now 无窗口）
        try:
            nm = self._j2_name_at(s_w, pad=6.0, fwd=3.5)
            if nm is not None:
                self._j2_state(st, nm)
        except Exception:
            pass
        self._j2_tip.append(tip.copy())
        if len(self._j2_tip) > 5:
            self._j2_tip = self._j2_tip[-5:]

    def _observe_entry(self, st: Dict, cs: int):
        """用当前物理观测更新入口监测（前缀回放与接管首步共用）。"""
        s_w = float(st["s_w"])
        tip = np.asarray(st["tip_w"], float)
        best = None
        for name, mon in self.mons.items():
            near = abs(s_w - mon.arc) <= 12.0
            active = mon.state in ("entered_target", "entered_competitor")
            if not (near or active):
                continue
            es = mon.update(int(cs), tip, s_w)
            if best is None or abs(s_w - mon.arc) < abs(
                    s_w - self.mons[best["junction"]].arc):
                best = es
        if best is not None:
            self._cur_entry = best
            self.entry_log.append(best)
            if len(self.entry_log) > 2000:
                self.entry_log = self.entry_log[-2000:]

    def _begin_handover(self, st: Dict):
        self.j2 = None
        self.jr = None
        self.prac = None
        self.script = []
        self.ego = None
        self.recovering = False
        self.stop_reason = None
        self.j2_done = {n: False for n in self.j2_names}
        # 保留前缀阶段的受阻历史：接管首步的 jam 判据必须与冻结运行一致
        self._reset_ledger()
        self._step_idx = max(int(self._step_idx), int(self._prefix_n))
        self._last_st = st
        # V5 F4：接管首步必须基于最新物理观测重建几何，
        # 不再把前缀末步的 _cur_entry 与当前 tip 混用（b22-B 深度 0.555/0.787 差异）。
        self._observe_entry(st, int(st.get("control_step", self._step_idx)))
        self._obs = build_obs(self, st)
        self._ev4({"event": "v4_handover", "control_step": int(self._step_idx),
                   "s_w": float(st["s_w"]),
                   "depth": (self._cur_entry or {}).get("depth_target_mm"),
                   "competitors": (self._cur_entry or {}).get("competitors"),
                   "prefix_n": self._prefix_n})
        es = self._cur_entry or {}
        name = es.get("junction")
        if (name and es.get("state") == "entered_competitor"
                and name in self.jx_cfg):
            obs = self._obs
            cap, cname, ev = obs.capture()
            if cap == TRUE:
                self._v4_start(name, st, "handover_captured")
                self._capture_detected(obs, "handover")
                self._set_phase("COMPETITOR_CAPTURED")

    def _stop_raw(self, why: str, detail: Optional[dict] = None) -> Dict:
        self.stop_reason = why
        if detail:
            try:
                (self._outdir / "v4_prefix_mismatch.json").write_text(
                    json.dumps(detail, ensure_ascii=False, indent=1),
                    encoding="utf-8")
            except Exception:
                pass
        self._ev4({"event": "v4_stop_raw", "why": why, "detail": detail})
        return {"action": None, "log": {"mode": "stopped",
                                        "stop_reason": why}, "stop": why}

    # ------------------------------------------------------------------
    def _junction_point(self, name: str):
        mon = self.mons.get(name)
        if mon is not None and getattr(mon, "grp", None):
            g = mon.grp.get(mon.target)
            if g is not None:
                return np.asarray(g.P[0], float)
        return None

    def _nearest_branch(self) -> Optional[str]:
        att = (self._last_st or {}).get("attribution") or {}
        known = {}
        for n, v in att.items():
            f = _finite_or_none(v)
            if f is not None:
                known[str(n)] = float(f)
        if not known:
            return None
        return min(known, key=known.get)

    def _build_obs(self, st: Dict) -> Obs:
        self._last_st = st
        return build_obs(self, st)

    def _target_dir_error(self, st: Dict, name: str) -> Optional[float]:
        g = self._j2_geom(name)
        desired = np.asarray(g.T[0], float) if g is not None else None
        if desired is None or st.get("axis") is None or st.get("bend") is None:
            return None
        try:
            return self.roll_error(st.get("axis"), st.get("bend"), desired)
        except Exception:
            return None

    def _target_lookahead(self, name: str, depth, lookahead: float):
        g = self._j2_geom(name)
        if g is None or depth is None:
            return None
        s = min(float(g.length), float(depth) + float(lookahead))
        try:
            i = int(np.searchsorted(g.s, s)) - 1
            i = max(0, min(i, len(g.P) - 2))
            t = (s - float(g.s[i])) / max(float(g.s[i + 1] - g.s[i]), 1e-9)
            return np.asarray(g.P[i] + t * (g.P[i + 1] - g.P[i]), float)
        except Exception:
            return None

    # ------------------------------------------------------------------
    def _v4_state_name(self) -> str:
        if self._passthrough or self.j2 is None:
            return "NORMAL"
        return str(self.j2.get("v4_phase") or "STOP")

    def _set_phase(self, phase: str):
        if self.j2 is not None:
            prev = self.j2.get("v4_phase")
            self.j2["v4_phase"] = phase
            if prev != phase:
                self._ev4({"event": "v4_transition",
                           "junction": self.j2.get("name"),
                           "from": prev, "to": phase,
                           "depth": None if self._obs is None
                           else self._obs.target_depth,
                           "d_target": None if self._obs is None
                           else self._obs.target_d,
                           "s_w": None if self._obs is None else self._obs.s_w})

    def _v4_start(self, name: str, st: Dict, reason: str):
        s_w = float(st["s_w"])
        arc = float([a for n, a in self.junctions if n == name][0])
        if self.prac is not None:
            self._end(False, f"v4_takeover:{reason}", s_w)
        g = None
        eff = False
        for e in reversed([x for x in self.prac_events
                           if x.get("junction") == name]):
            if e.get("event") == "calibration":
                g = e.get("g")
                eff = bool(e.get("eff"))
                break
        obs = self._build_obs(st)
        phase = "JAMMED" if reason in ("takeover", "jam") else "APPROACH"
        self.j2 = {
            "name": name, "arc": arc, "g": g, "eff": eff,
            "v4_phase": phase, "steps": 0, "left": 1,
            "trial": 0, "max_depth": float(obs.target_depth or 0.0),
            "reason": reason, "entry_frames": 0, "entry_obs": -1,
            "capture_pending": False, "capture": None,
            "exit_frames": 0, "exit_obs": -1,
            "reapp": 0, "release_layer": 0, "release_from": None,
            "release_from_xtip": None, "force_deep": False, "no_gain": 0,
            "probe": None, "search": None, "pending_roll": None,
            "last_roll": None, "dir_unknown": 0, "verify_active": False,
            "approach_expo": float(self.j2p["expo_target"]),
            # V5 新增状态
            "capture_log": [], "prealign": None, "prealign_count": 0,
            "mouth_seq": None, "release_planned": 0, "release_executed": 0,
        }
        self.rec_state = {"capture_pending": False, "capture": None,
                          "exit_certified": False}
        self._ev4({"event": "v4_begin", "junction": name, "reason": reason,
                   "s_w": s_w, "arc": arc,
                   "depth": obs.target_depth, "d_target": obs.target_d,
                   "sib_depth": obs.competitors, "expo": obs.expo,
                   "complete": obs.complete,
                   "tip_junction_mm": obs.tip_junction_mm})

    def _stop_junction(self, obs: Optional[Obs], why: str) -> Dict:
        j = self.j2
        self.stop_reason = why
        self._ev4({"event": "v4_stop",
                   "junction": None if j is None else j.get("name"),
                   "why": why,
                   "s_w": None if obs is None else obs.s_w,
                   "depth": None if obs is None else obs.target_depth,
                   "d_target": None if obs is None else obs.target_d,
                   "capture": self.rec_state.get("capture"),
                   "exit_certified": self.rec_state.get("exit_certified"),
                   "ledger": self._ledger_summary()})
        self.j2 = None
        return {"action": None,
                "log": {"mode": "stopped_v4", "stop_reason": why},
                "stop": why}

    # ------------------------------------------------------------------
    def _act(self, st: Dict, obs: Optional[Obs], v_w: float, w_w: float,
             v_c: float, tag: str, extra: Optional[Dict] = None) -> Dict:
        j = self.j2
        name = str(j.get("name"))
        w_c = float(w_w) if str(self.actuator) == "both" else 0.0
        need_ret = (max(-float(v_w), 0.0)
                    + max(-float(v_c), 0.0)) * float(self.step_dt)
        capture = bool(self.rec_state.get("capture_pending"))
        if not self.ledger_can(
                retract_mm=need_ret,
                wire_retract_mm=((max(-float(v_w), 0.0) * float(self.step_dt))
                                 if capture else 0.0),
                roll_rad=abs(float(w_w)) * float(self.step_dt),
                steps=1, name=name):
            return self._stop_junction(obs, f"v4_budget_exhausted:{name}")
        self._ledger_add(name, v_w, w_w, v_c, w_c, tag)
        j["steps"] = int(j["steps"]) + 1
        # V5 F3：记录实际执行的回撤步数（planned 与 executed 分离）
        if str(tag).startswith(("release", "deep_release")):
            j["release_executed"] = int(j.get("release_executed", 0)) + 1
        if v_w <= 0:
            self._push_anchor_s = None
            self._push_steps = 0
        if obs is None:
            obs = self._build_obs(st)
        log = {
            "s_w": float(st["s_w"]), "lateral_mm": float(st["lateral_w"]),
            "v_cmd_wire": float(v_w), "omega_cmd_wire": float(w_w),
            "v_cmd_cath": float(v_c),
            "mode": f"v4[{name}:{j['v4_phase']}]:{tag}",
            "v4": {"junction": name, "phase": j["v4_phase"],
                   "trial": int(j["trial"]),
                   "depth": obs.target_depth, "d_target": obs.target_d,
                   "radius": obs.target_radius,
                   "target_inside": obs.target_inside,
                   "sib_depth": {k: v.get("depth_mm") for k, v in
                                 (obs.competitors or {}).items()},
                   "sib_d": {k: v.get("d_mm") for k, v in
                             (obs.competitors or {}).items()},
                   "nearest": obs.nearest,
                   "observation_complete": obs.complete,
                   "expo": obs.expo,
                   "capture_pending": bool(
                       self.rec_state.get("capture_pending")),
                   "phase_rad": float(self._base_phase),
                   "phase_source": self._phase_source,
                   "ledger_junction": dict(self._jledger(name))},
        }
        if extra:
            log["v4"].update(extra)
        return {"action": np.array([[float(v_w), float(w_w)],
                                    [float(v_c), float(w_c)]], float),
                "log": log}

    # ------------------------------------------------------------------
    def _prac_step(self, st: Dict) -> Optional[Dict]:
        if self._passthrough:
            return super()._prac_step(st)
        self._last_st = st
        self._obs = self._build_obs(st)
        self._obs_id = int(self._obs.obs_id) if self._obs is not None else None
        # 冻结恢复层（jr / script / ego）优先，V4 不与其竞争控制权
        if self.jr is not None or self.script or self.ego is not None:
            return None
        # 维护受阻判据的历史窗口（只读观测；父类 _jam_now 依赖它）
        nm_hist = (self.j2.get("name") if self.j2 is not None
                   else self._j2_name_at(float(st["s_w"]), pad=6.0, fwd=3.5))
        if nm_hist is not None:
            try:
                self._j2_state(st, nm_hist)
            except Exception:
                pass
        if self.j2 is not None:
            return self._v4_step(st)
        nm = self._j2_name_at(float(st["s_w"]))
        if nm is not None:
            if self._jam_now(nm):
                self._v4_start(nm, st, "takeover")
                return self._v4_step(st)
            if self._obs is not None and self._obs.capture()[0] == TRUE:
                self._v4_start(nm, st, "captured")
                self._capture_detected(self._obs, "takeover_capture")
                return self._v4_step(st)
        out = super()._prac_step(st)
        if (out is None and self.prac is None and self.jr is None
                and not self.script and self.ego is None
                and not self.recovering):
            nm = self._j2_name_at(float(st["s_w"]), pad=1.0, fwd=2.0)
            if nm is not None:
                self._v4_start(nm, st, "prep_end")
                return self._v4_step(st)
        return out

    def _capture_detected(self, obs: Obs, source: str):
        cap, cname, ev = obs.capture()
        if cap != TRUE:
            return
        self.rec_state["capture_pending"] = True
        self.rec_state["capture"] = {"competitor": cname, "source": source,
                                     "obs_id": obs.obs_id, "evidence": ev,
                                     "junction": obs.junction}
        self.rec_state["exit_certified"] = False
        if self.j2 is not None:
            self.j2["capture_pending"] = True
            self.j2["capture"] = self.rec_state["capture"]
            if self._v4_intervention == "C1":
                self.j2["exit_margins"] = []
                self.j2["mouth_seq"] = None
            self.j2["exit_frames"] = 0
            self.j2["exit_obs"] = -1
            # Track the current capture independently of the previous exit.
            # 用于"退出后再次捕获同一竞争支"的重复再入证据。
            clog = self.j2.setdefault("capture_log", [])
            clog.append({"competitor": str(cname),
                         "capture_step": int(obs.obs_id),
                         "exit_step": None, "source": source})
        self._ev4({"event": "v4_competitor_captured",
                   "junction": obs.junction, "competitor": cname,
                   "source": source, "evidence": ev,
                   "depth": obs.target_depth, "d_target": obs.target_d,
                   "sib_depth": obs.competitors.get(cname)})

    def _jam_now(self, name: str) -> bool:
        try:
            return bool(super()._jam_now(name))
        except Exception:
            return False

    def _at_mouth(self, obs) -> bool:
        """支口判据：目标深度 > 0 或尖端距分岔点 ≤0.5 mm。

        计划 §7.1：分岔之前只评价重新接近，不要求目标支深度增长，
        禁止滚转搜索；因此支口之前的“无深度增益”不得判为 jam。
        """
        dep = _finite_or_none(getattr(obs, "target_depth", None))
        if dep is not None and float(dep) > 0.0:
            return True
        tj = _finite_or_none(getattr(obs, "tip_junction_mm", None))
        return bool(tj is not None and float(tj) <= 0.5)

    # ------------------------------------------------------------------
    def _v4_step(self, st: Dict) -> Dict:
        j = self.j2
        if "v4_phase" not in j:
            # 父类路径若已建立旧式 j2 状态，统一迁移到 V4 语义（单控制权）
            j["v4_phase"] = "APPROACH"
            j.setdefault("entry_frames", 0)
            j.setdefault("entry_obs", -1)
            j.setdefault("exit_frames", 0)
            j.setdefault("exit_obs", -1)
            j.setdefault("reapp", 0)
            j.setdefault("release_layer", 1)
            j.setdefault("search", None)
            j.setdefault("pending_roll", None)
            j.setdefault("last_roll", None)
            j.setdefault("probe", None)
            j.setdefault("dir_unknown", 0)
            j.setdefault("approach_expo", float(self.j2p["expo_target"]))
            j.setdefault("capture_log", [])
            j.setdefault("prealign", None)
            j.setdefault("prealign_count", 0)
            j.setdefault("mouth_seq", None)
            j.setdefault("release_planned", 0)
            j.setdefault("release_executed", 0)
        obs = self._obs
        if obs is None or obs.junction != j["name"]:
            self._ev4({"event": "v4_observation_hold",
                       "junction": j["name"],
                       "obs_junction": None if obs is None else obs.junction,
                       "obs_complete": None if obs is None else obs.complete})
            return self._act(st, obs, 0.0, 0.0, 0.0, "hold_observation",
                             {"obs_junction": None if obs is None
                              else obs.junction})
        if (obs.target_depth is not None
                and float(obs.target_depth) > float(j["max_depth"])):
            j["max_depth"] = float(obs.target_depth)
        cap, cname, cev = obs.capture()
        if cap == TRUE and not self.rec_state.get("capture_pending"):
            self._capture_detected(obs, f"{str(j['v4_phase']).lower()}_capture")
            self._set_phase("COMPETITOR_CAPTURED")
            # 安全最高优先级：真实捕获取消未执行的预对齐/滚转
            j["prealign"] = None
        if j.get("pending_roll") is not None:
            return self._roll_step(st, obs)
        return self._v4_dispatch(st, obs)

    def _v4_dispatch(self, st: Dict, obs: Obs) -> Dict:
        phase = str(self.j2["v4_phase"])
        gate = self.perm.forward(obs)
        if phase == "PREALIGN":
            return self._phase_prealign(st, obs, gate)
        if phase == "APPROACH":
            return self._phase_approach(st, obs, gate)
        if phase == "TARGET_TRANSITION":
            return self._phase_transition(st, obs, gate)
        if phase == "JAMMED":
            return self._phase_jammed(st, obs, gate)
        if phase == "COMPETITOR_CAPTURED":
            return self._phase_captured(st, obs, gate)
        if phase == "RELEASE":
            return self._phase_release(st, obs, gate)
        if phase == "REAPPROACH":
            return self._phase_reapproach(st, obs, gate)
        if phase == "REALIGN":
            return self._phase_realign(st, obs, gate)
        if phase == "PROBE":
            return self._phase_probe(st, obs, gate)
        if phase == "TARGET_VERIFY":
            return self._phase_verify(st, obs, gate)
        if phase == "TARGET_RECOVERED":
            return self._phase_recovered(st, obs)
        return self._stop_junction(obs, f"v4_unknown_phase:{phase}")

    # -- APPROACH ---------------------------------------------------------
    def _phase_approach(self, st, obs, gate) -> Dict:
        j = self.j2
        if gate["capture"] == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if not gate["allowed"]:
            return self._decide_after_block(st, obs, gate, "approach_blocked")
        ok, why = obs.entry_ok()
        n_entry = self._entry_count(obs, ok)
        if ok and n_entry >= int(self.cfg_v4["enter_frames"]):
            self._enter_verify()
            return self._phase_verify(st, obs, gate)
        if obs.in_mouth() == TRUE:
            self._set_phase("TARGET_TRANSITION")
            j["left"] = int(self.cfg_v4["enter_budget_steps"])
            return self._phase_transition(st, obs, gate)
        if self._v4_intervention == "C1" and self._low_transmission(obs):
            self._set_phase("JAMMED")
            j["left"] = 1
            return self._act(st, obs, 0., 0., 0., "jam_hold")
        if self._jam_now(j["name"]):
            self._set_phase("JAMMED")
            j["left"] = 1
            self._ev4({"event": "v4_jam", "junction": j["name"],
                       "s_w": obs.s_w, "depth": obs.target_depth,
                       "sib_depth": obs.competitors})
            return self._act(st, obs, 0.0, 0.0, 0.0, "jam_hold")
        d_j = float(j["arc"]) - float(obs.s_w or 0.0)
        v = (float(self.rec["approach2_v"]) if d_j > 1.5
             else float(self.rec["approach2_v_near"]))
        w = 0.0
        if j.get("eff") and j.get("g") and abs(float(j["g"])) > 1e-6:
            desired, _ = self.desired_dir(float(obs.s_w))
            err = self.roll_error(st.get("axis"), st.get("bend"), desired)
            if err is not None and abs(err) > 0.20:
                w = float(np.clip(-0.8 * float(err)
                                  / (abs(float(j["g"])) * self.step_dt),
                                  -1.5, 1.5))
        v_c = self.perm.cath_follow(
            st, v, float(j.get("approach_expo", self.j2p["expo_target"])))
        return self._act(st, obs, v, w, v_c, "approach")

    # -- TARGET_TRANSITION -------------------------------------------------
    def _phase_transition(self, st, obs, gate) -> Dict:
        j = self.j2
        ok, why = obs.entry_ok()
        n_entry = self._entry_count(obs, ok)
        if ok and n_entry >= int(self.cfg_v4["enter_frames"]):
            self._enter_verify()
            return self._phase_verify(st, obs, gate)
        if gate["capture"] == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if not gate["allowed"]:
            return self._decide_after_block(st, obs, gate, "transition_blocked")
        j["left"] = int(j.get("left", 0)) - 1
        if int(j["left"]) <= 0:
            self._set_phase("PROBE")
            self._probe_begin(obs, "transition_probe")
            return self._phase_probe(st, obs, gate)
        v = float(self.rec["enter_v"])
        v_c = (self.perm.cath_follow(st, v, 2.0)
               if obs.expo is not None and float(obs.expo) < 2.0 else 0.0)
        return self._act(st, obs, v, 0.0, v_c, "transition",
                         {"left": int(j["left"])})

    # -- JAMMED -----------------------------------------------------------
    def _phase_jammed(self, st, obs, gate) -> Dict:
        j = self.j2
        j["left"] = int(j.get("left", 1)) - 1
        if int(j["left"]) <= 0:
            self._set_phase("PROBE")
            self._probe_begin(obs, "jam_probe")
            return self._phase_probe(st, obs, gate)
        return self._act(st, obs, 0.0, 0.0, 0.0, "jam_unload")

    # -- COMPETITOR_CAPTURED ----------------------------------------------
    def _phase_captured(self, st, obs, gate) -> Dict:
        if not self.rec_state.get("capture_pending"):
            self._capture_detected(obs, "captured_phase")
        self.j2["prealign"] = None
        self._release_begin(obs, force_deep=False,
                            reason="competitor_captured")
        return self._phase_release(st, obs, self.perm.forward(obs))

    # -- RELEASE ----------------------------------------------------------
    def _release_begin(self, obs: Obs, force_deep: bool, reason: str):
        j = self.j2
        j["release_layer"] = 2 if force_deep else 1
        j["left"] = int(self.cfg_v4["deep_steps"] if force_deep
                        else self.cfg_v4["release_steps"])
        j["release_from"] = float(obs.s_w or 0.0)
        j["release_from_xtip"] = float(obs.xtip_w or 0.0)
        j["release_reason"] = reason
        j["force_deep"] = bool(force_deep)
        # V5 F3：记录本段 planned 与 executed 计数（物理动作数不变）
        j["release_planned"] = int(j.get("release_planned", 0)) + int(j["left"])
        j["release_executed"] = int(j.get("release_executed", 0))
        self._set_phase("RELEASE")
        self._ev4({"event": "v4_release_begin", "junction": j["name"],
                   "reason": reason, "force_deep": bool(force_deep),
                   "s_w": obs.s_w, "depth": obs.target_depth,
                   "sib_depth": obs.competitors,
                   "planned_steps": int(j["left"]),
                   "capture_pending": bool(
                       self.rec_state.get("capture_pending"))})

    def _phase_release(self, st, obs, gate) -> Dict:
        j = self.j2
        need = abs(float(self.cfg_v4["deep_v"])) * float(self.step_dt)
        pr = self.perm.retract(obs, need)
        if not pr["allowed"]:
            if pr["why"] == "retract_budget":
                return self._stop_junction(obs, f"v4_retract_budget:{j['name']}")
            return self._stop_junction(obs, f"v4_release_{pr['why']}:{j['name']}")
        dmoved = float(j.get("release_from_xtip") or 0.0) - float(
            obs.xtip_w if obs.xtip_w is not None else 0.0)
        # 有真实捕获历史：严格退出认证后才允许结束
        if self.rec_state.get("capture_pending"):
            self._observe_exit_margin(st, obs)
            certified = self._exit_certified(obs)
            if certified and dmoved >= float(
                    self.cfg_v4["release_retreat_mm"]):
                self.rec_state["capture_pending"] = False
                self.rec_state["exit_certified"] = True
                j["capture_pending"] = False
                # V5 F1：给最后一次未认证的捕获记录补 exit_step
                for e in reversed(j.get("capture_log") or []):
                    if e.get("exit_step") is None:
                        e["exit_step"] = int(obs.obs_id)
                        break
                self._ev4({"event": "v4_exit_certified",
                           "junction": j["name"], "s_w": obs.s_w,
                           "depth": obs.target_depth, "nearest": obs.nearest,
                           "material_retract_mm": dmoved,
                           "release_planned": int(j.get("release_planned", 0)),
                           "release_executed": int(
                               j.get("release_executed", 0)),
                           "capture_log": list(j.get("capture_log") or [])})
                return self._post_release(st, obs)
        # 无真实捕获：过度回撤保护（b137 第 206–236 步反例）
        if (not self.rec_state.get("capture_pending")
                and obs.s_w is not None
                and float(obs.s_w) < float(j["arc"])
                - float(self.cfg_v4["max_over_retract_mm"])):
            self._ev4({"event": "v4_over_retract_guard",
                       "junction": j["name"], "s_w": obs.s_w,
                       "arc": float(j["arc"]),
                       "limit_mm": float(self.cfg_v4["max_over_retract_mm"])})
            return self._post_release(st, obs)
        j["left"] = int(j.get("left", 0)) - 1
        if int(j["left"]) <= 0:
            if self.rec_state.get("capture_pending"):
                # 真实捕获退出：认证完成前不得转入后续阶段；
                # 继续深回撤，直到认证或导丝回撤界耗尽（retract() 预检停止）。
                j["release_layer"] = 2
                j["left"] = int(self.cfg_v4["deep_steps"])
                j["release_from_xtip"] = float(obs.xtip_w or 0.0)
                self._ev4({"event": "v4_release_continue",
                           "junction": j["name"], "s_w": obs.s_w,
                           "depth": obs.target_depth,
                           "material_retract_mm": dmoved,
                           "why": "exit_not_certified"})
            else:
                unload = bool(
                    dmoved >= float(self.cfg_v4["release_retreat_mm"])
                    or (obs.target_depth is not None
                        and float(obs.target_depth) <= float(
                            self.cfg_v4["release_depth_mm"])
                        and dmoved >= float(
                            self.cfg_v4["release_unload_partial_mm"])))
                layer = int(j.get("release_layer", 1))
                if unload:
                    self._ev4({"event": "v4_release_done",
                               "junction": j["name"],
                               "s_w": obs.s_w, "depth": obs.target_depth,
                               "material_retract_mm": dmoved,
                               "state": "unloaded", "layer": layer,
                               "release_planned": int(
                                   j.get("release_planned", 0)),
                               "release_executed": int(
                                   j.get("release_executed", 0))})
                    return self._post_release(st, obs)
                if layer == 1:
                    j["release_layer"] = 2
                    j["left"] = int(self.cfg_v4["deep_steps"])
                    j["release_from"] = float(obs.s_w or 0.0)
                    j["release_from_xtip"] = float(obs.xtip_w or 0.0)
                    self._ev4({"event": "v4_release_escalate",
                               "junction": j["name"], "s_w": obs.s_w,
                               "depth": obs.target_depth,
                               "material_retract_mm": dmoved,
                               "why": "unload_insufficient"})
                else:
                    return self._stop_junction(
                        obs, f"v4_release_unverified:{j['name']}")
        deep = int(j.get("release_layer", 1)) == 2
        v_w = float(self.cfg_v4["deep_v"] if deep else self.cfg_v4["release_v"])
        keep = float(self.cfg_v4["keep_expo_mm"]) + (0.5 if deep else 0.0)
        v_c = v_w if (obs.expo is not None and float(obs.expo) <= keep) else 0.0
        return self._act(st, obs, v_w, 0.0, v_c,
                         "deep_release" if deep else "release",
                         {"layer": int(j.get("release_layer", 1)),
                          "material_retract_mm": dmoved})

    def _exit_certified(self, obs: Obs) -> bool:
        if not obs.safety_ok or not obs.complete:
            return False
        j = self.j2
        if j is None:
            return False
        if int(j.get("exit_obs", -1)) == int(obs.obs_id):
            return False
        j["exit_obs"] = int(obs.obs_id)
        known = [v["depth_mm"] for v in obs.competitors.values()
                 if v["depth_mm"] is not None]
        ok = bool(known and max(known) < float(self.cfg_v4["exit_depth_mm"]))
        if obs.nearest_is_competitor() == TRUE:
            ok = False
        j["exit_frames"] = int(j["exit_frames"]) + 1 if ok else 0
        self._ev4({"event": "v4_exit_frame", "junction": obs.junction,
                   "ok": bool(ok), "frames": int(j["exit_frames"]),
                   "need": int(self.cfg_v4["exit_frames"]),
                   "sib_depth": max(known) if known else None,
                   "nearest": obs.nearest, "complete": obs.complete})
        return bool(int(j["exit_frames"]) >= int(self.cfg_v4["exit_frames"]))

    def _post_release(self, st, obs) -> Dict:
        j = self.j2
        if self.rec_state.get("capture_pending"):
            # 防御：未认证的捕获退出不得进入后续阶段（b22-B 递归崩溃根因）
            return self._stop_junction(
                obs, f"v4_exit_unverified:{j['name']}")
        j["trial"] = int(j["trial"]) + 1
        # C1 additionally allows adverse geometry at a certified first exit.

        if self._prealign_due(obs):
            if int(j.get("prealign_count", 0)) >= int(
                    self.cfg_v4["prealign_max_rounds"]):
                # 预对齐轮数用尽且仍重复再入：不再原样重试（止损协议 §5）
                self._ev4({"event": "v4_repeat_loop_stop",
                           "junction": j["name"], "s_w": obs.s_w,
                           "depth": obs.target_depth,
                           "prealign_count": int(j.get("prealign_count", 0)),
                           "capture_log": list(j.get("capture_log") or [])})
                return self._stop_junction(
                    obs, f"v4_repeat_loop:{j['name']}")
            if self._prealign_begin(obs):
                return self._phase_prealign(st, obs, self.perm.forward(obs))
            # 预对齐被权限拒绝：落回 REAPPROACH（与 V4 一致）并记录原因
        # 计划 §7.1/§10.3：回撤后一律先重新接近；
        # 只有回到支口/选支区（_at_mouth）才允许试探或滚转（b116-B 证据）。
        self._set_phase("REAPPROACH")
        j["left"] = int(self.cfg_v4["reapp_steps"])
        self._ev4({"event": "v4_after_release", "junction": j["name"],
                   "state": "reapproach", "depth": obs.target_depth,
                   "d_target": obs.target_d, "s_w": obs.s_w,
                   "selection": obs.in_selection_region()})
        return self._phase_reapproach(st, obs, self.perm.forward(obs))

    # -- V5 F1：退出后预对齐 ------------------------------------------------
    def _exit_margin(self, st, obs, comp):
        """Cosine advantage of target over last captured sibling. No future pose."""
        m = self.mons.get(obs.junction)
        if not (m and obs.complete and obs.safety_ok and comp in m.competitors):
            return None
        try:
            t, c = m.grp[m.target], m.grp[comp]
            radius = float(t.R[0])
            p = np.asarray(st["tip_w"], float).reshape(3)
            u = np.asarray(st["tan_w"], float).reshape(3)
            if (not np.all(np.isfinite([*p, *u, radius])) or radius <= 0
                    or np.linalg.norm(u) < 1e-8):
                return None
            u = u / np.linalg.norm(u)
            vals = []
            for scale in self.cfg_v4["exit_scales"]:
                length = radius * float(scale)
                if length > min(t.length, c.length):
                    return None
                score = []
                for g in (t, c):
                    q = np.array([np.interp(length, g.s, v) for v in g.P.T])
                    v = q - p
                    if not np.all(np.isfinite(v)) or np.linalg.norm(v) < 1.e-8:
                        return None
                    score.append(float(u @ (v / np.linalg.norm(v))))
                vals.append(score[0] - score[1])
            return float(np.median(vals))
        except (TypeError, KeyError, ValueError, IndexError, AttributeError):
            return None

    def _observe_exit_margin(self, st, obs):
        j = self.j2
        hist = j.get("capture_log") or []
        if self._v4_intervention != "C1" or not hist:
            return
        item = hist[-1]
        if item.get("exit_step") is not None:
            return
        buf = j.setdefault("exit_margins", [])
        k = int(obs.obs_id)
        if buf and buf[-1][0] == k:
            return
        if buf and buf[-1][0] != k - 1:
            buf.clear()
        buf.append((k, self._exit_margin(st, obs, item.get("competitor"))))
        del buf[:-3]

    def _prealign_due(self, obs: Obs) -> bool:
        j = self.j2
        hist = j.get("capture_log") or []
        if not hist or not hist[-1].get("competitor"):
            return False
        last = hist[-1]
        repeated = any(e.get("competitor") == last["competitor"]
                       and e.get("exit_step") is not None for e in hist[:-1])
        if self._v4_intervention != "C1":
            return repeated
        # Never reuse a previous exit when releasing a shallow stall.
        if last.get("exit_step") != obs.obs_id:
            exhausted = (int(j.get("prealign_count", 0)) >= int(
                self.cfg_v4["prealign_max_rounds"]))
            return repeated and last.get("exit_step") is None and bool(
                exhausted or self.rec_state.get("exit_certified"))
        buf = j.get("exit_margins", [])
        adverse = (len(buf) == 3 and buf[-1][0] == obs.obs_id and
                   all(v is not None and v < -float(self.cfg_v4["exit_cos_margin"])
                       for _, v in buf))
        self._ev4({"event": "exit_direction_decision", "junction": j["name"],
                   "repeated": repeated, "adverse": adverse, "history": list(buf),
                   "request_prealign": bool(repeated or adverse)})
        return bool(repeated or adverse)

    def _low_transmission(self, obs):
        """Only the APPROACH mode close to a target mouth may open a probe."""
        j, c = self.j2, self.cfg_v4
        buf = j.setdefault("approach_motion", [])
        if not (obs.complete and obs.safety_ok and obs.tip is not None
                and obs.xtip_w is not None and obs.s_w is not None
                and np.isfinite(obs.tip).all()
                and obs.target_radius and obs.target_radius > 0
                and obs.target_depth is not None and obs.target_depth > 0
                and obs.nearest == obs.target and obs.near_mouth() == TRUE
                and obs.capture()[0] == FALSE):
            buf.clear()
            return False
        k = int(obs.obs_id)
        if buf and buf[-1][0] == k:
            return False
        if buf and (k != buf[-1][0] + 1 or obs.xtip_w < buf[-1][1] - 1e-6):
            # 回撤/跳帧本身不进入新窗口：窗口必须全部由无反向进给的连续动作构成
            buf.clear()
            return False
        n = int(c["plateau_moves"])
        buf.append((k, obs.xtip_w, obs.s_w, obs.target_depth, obs.tip.copy()))
        del buf[:-(n + 1)]
        if len(buf) != n + 1:
            return False
        _, x, s0, d0, p = buf[0]
        feed = obs.xtip_w - x
        excursion = max(float(np.linalg.norm(z[4] - p)) for z in buf)
        if (feed >= c["plateau_feed_r"] * obs.target_radius and
                abs(obs.s_w - s0) <= c["plateau_efficiency"] * feed and
                max(z[3] for z in buf) - d0 < c["mouth_seq_gain_mm"] and
                excursion <= c["plateau_motion_r"] * obs.target_radius):
            self._ev4({"event": "low_transmission_probe", "junction": j["name"],
                       "actual_feed_mm": feed, "net_arc_mm": obs.s_w - s0,
                       "excursion_mm": excursion, "radius_mm": obs.target_radius})
            buf.clear()
            return True
        return False

    def _prealign_begin(self, obs: Obs) -> bool:
        j = self.j2
        need = abs(float(self.cfg_v4["prealign_rad"]))
        perm = self.perm.roll(obs, need)
        if not perm["allowed"]:
            self._ev4({"event": "v4_prealign_denied", "junction": j["name"],
                       "why": perm["why"], "capture": perm.get("capture"),
                       "selection": perm.get("selection"),
                       "s_w": obs.s_w, "depth": obs.target_depth})
            return False
        steps = max(1, int(math.ceil(
            need / max(float(self.cfg_v4["prealign_omega"])
                       * float(self.step_dt), 1e-9))))
        err0 = self._target_dir_error(self._last_st or {}, j["name"])
        clog = j.get("capture_log") or []
        last = clog[-1] if clog else {}
        j["prealign"] = {
            "left": int(steps), "omega": float(self.cfg_v4["prealign_omega"]),
            "target_rad": need, "roll_done": 0.0, "signed_roll": 0.0,
            "err_before": err0, "err_after": None,
            "depth_before": obs.target_depth, "d_target_before": obs.target_d,
            "s_w_before": obs.s_w, "phase_before": float(self._base_phase),
            "competitor": last.get("competitor"),
            "round": int(j.get("prealign_count", 0)) + 1,
            "begin_step": int(self._step_idx),
        }
        j["prealign_count"] = int(j.get("prealign_count", 0)) + 1
        self._set_phase("PREALIGN")
        self._ev4({"event": "v4_prealign_begin", "junction": j["name"],
                   "planned_rad": need, "steps": int(steps),
                   "round": j["prealign"]["round"],
                   "competitor": last.get("competitor"),
                   "err_before": err0, "phase_source": self._phase_source,
                   "phase_before": float(self._base_phase),
                   "s_w": obs.s_w, "depth": obs.target_depth,
                   "d_target": obs.target_d,
                   "selection": obs.in_selection_region(),
                   "capture_log": list(clog)})
        return True

    def _phase_prealign(self, st, obs, gate) -> Dict:
        j = self.j2
        pr = j.get("prealign") or {}
        # 安全最高优先级：真实捕获 / 安全失效 → 取消未执行滚转
        if gate["capture"] == TRUE:
            j["prealign"] = None
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if not gate["allowed"]:
            j["prealign"] = None
            if gate["why"] == "safety_not_ok":
                return self._stop_junction(
                    obs, f"v4_prealign_safety:{j['name']}")
            self._set_phase("REAPPROACH")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            return self._phase_reapproach(st, obs, self.perm.forward(obs))
        left = int(pr.get("left", 0))
        if left <= 0:
            # 滚转结束后的第一帧：记录真实基端转角与远端方向响应后重新接近
            err_after = self._target_dir_error(st, j["name"])
            g = None
            if (err_after is not None and pr.get("err_before") is not None
                    and abs(float(pr.get("signed_roll", 0.0))) > 1e-6):
                g = float(_wrap(float(err_after)
                                - float(pr["err_before"]))) / float(
                    pr["signed_roll"])
            self._ev4({"event": "v4_prealign_done", "junction": j["name"],
                       "round": pr.get("round"),
                       "roll_cmd_rad": float(pr.get("roll_done", 0.0)),
                       "signed_roll_rad": float(pr.get("signed_roll", 0.0)),
                       "base_phase_rad": float(self._base_phase),
                       "phase_source": self._phase_source,
                       "err_before": pr.get("err_before"),
                       "err_after": err_after, "g_local": g,
                       "depth_before": pr.get("depth_before"),
                       "depth_after": obs.target_depth,
                       "d_target_before": pr.get("d_target_before"),
                       "d_target_after": obs.target_d,
                       "s_w_before": pr.get("s_w_before"),
                       "s_w_after": obs.s_w,
                       "selection": obs.in_selection_region(),
                       "nearest": obs.nearest,
                       "sib_depth": {k: v.get("depth_mm") for k, v in
                                     (obs.competitors or {}).items()}})
            j["prealign"] = None
            self._set_phase("REAPPROACH")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            return self._phase_reapproach(st, obs, self.perm.forward(obs))
        remaining = float(pr.get("target_rad", 0.0)) - float(
            pr.get("roll_done", 0.0))
        omega = float(pr.get("omega", self.cfg_v4["prealign_omega"]))
        if left <= 1 or remaining <= omega * self.step_dt * 0.75:
            w_phys = remaining / max(self.step_dt, 1e-9)
        else:
            w_phys = math.copysign(omega, remaining)
        w_phys = float(np.clip(w_phys, -omega, omega))
        per = self.perm.roll(obs, abs(w_phys) * self.step_dt)
        if not per["allowed"]:
            j["prealign"] = None
            if per["why"] == "competitor_captured":
                self._set_phase("COMPETITOR_CAPTURED")
                return self._phase_captured(st, obs, self.perm.forward(obs))
            if per["why"] == "roll_budget":
                return self._stop_junction(obs, f"v4_roll_budget:{j['name']}")
            self._ev4({"event": "v4_prealign_denied", "junction": j["name"],
                       "why": per["why"], "s_w": obs.s_w,
                       "depth": obs.target_depth})
            self._set_phase("REAPPROACH")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            return self._phase_reapproach(st, obs, self.perm.forward(obs))
        sign = (float(self.roll_sign) if abs(float(self.roll_sign)) > 1e-9
                else 1.0)
        w_cmd = w_phys / sign
        pr["left"] = int(left) - 1
        pr["roll_done"] = float(pr.get("roll_done", 0.0)) + abs(
            w_phys * self.step_dt)
        pr["signed_roll"] = float(pr.get("signed_roll", 0.0)) + float(
            w_phys * self.step_dt)
        j["prealign"] = pr
        self._ev4({"event": "v4_prealign_roll", "junction": j["name"],
                   "round": pr.get("round"),
                   "omega_cmd_rad_s": float(w_cmd),
                   "omega_phys_rad_s": float(w_phys),
                   "remaining_rad": float(remaining),
                   "base_phase_rad": float(self._base_phase),
                   "phase_source": self._phase_source})
        return self._act(st, obs, 0.0, w_cmd, 0.0, "prealign",
                         {"round": pr.get("round"),
                          "remaining_rad": float(remaining),
                          "roll_rad": float(pr["roll_done"])})

    # -- REAPPROACH -------------------------------------------------------
    def _phase_reapproach(self, st, obs, gate) -> Dict:
        j = self.j2
        if gate["capture"] == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if gate["why"] == "exit_not_certified":
            return self._phase_release(st, obs, gate)
        if gate["why"] in ("observation_incomplete", "capture_unknown"):
            return self._act(st, obs, 0.0, 0.0, 0.0, "reapproach_hold_unknown")
        ok, why = obs.entry_ok()
        n_entry = self._entry_count(obs, ok)
        if ok and n_entry >= int(self.cfg_v4["enter_frames"]):
            self._enter_verify()
            return self._phase_verify(st, obs, gate)
        at_mouth = self._at_mouth(obs)
        if (self.cfg_v4["reapproach_split"] and at_mouth
                and obs.in_selection_region() == TRUE):
            # 已重新进入有效选支区：先做有界试探，不直接滚转
            self._set_phase("PROBE")
            self._probe_begin(obs, "reapproach_entered_region")
            self._ev4({"event": "v4_reapproach_region",
                       "junction": j["name"], "s_w": obs.s_w,
                       "depth": obs.target_depth, "d_target": obs.target_d})
            return self._phase_probe(st, obs, self.perm.forward(obs))
        if at_mouth and self._jam_now(j["name"]):
            if self.cfg_v4["reapproach_split"]:
                self._set_phase("PROBE")
                self._probe_begin(obs, "reapproach_jam")
                self._ev4({"event": "v4_reapproach_jam",
                           "junction": j["name"], "s_w": obs.s_w,
                           "depth": obs.target_depth})
                return self._phase_probe(st, obs, self.perm.forward(obs))
            self._set_phase("JAMMED")
            j["left"] = 1
            return self._act(st, obs, 0.0, 0.0, 0.0, "reapproach_jam")
        j["left"] = int(j.get("left", 0)) - 1
        d_j = float(j["arc"]) - float(obs.s_w or 0.0)
        v = (float(self.cfg_v4["reapp_v_far"]) if d_j > float(
            self.cfg_v4["reapp_near_mm"])
            else float(self.cfg_v4["reapp_v_near"]))
        v_c = self.perm.cath_follow(
            st, v, float(j.get("approach_expo", self.j2p["expo_target"])))
        if int(j["left"]) <= 0:
            j["reapp"] = int(j.get("reapp", 0)) + 1
            if int(j["reapp"]) > int(self.cfg_v4["reapp_max_cycles"]):
                return self._stop_junction(
                    obs, f"v4_reapproach_budget:{j['name']}")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            self._ev4({"event": "v4_reapproach_cycle",
                       "junction": j["name"], "cycle": int(j["reapp"]),
                       "s_w": obs.s_w, "depth": obs.target_depth,
                       "d_target": obs.target_d, "gate": gate["why"]})
        return self._act(st, obs, v, 0.0, v_c, "reapproach",
                         {"left": int(j["left"])})

    # -- REALIGN ----------------------------------------------------------
    def _phase_realign(self, st, obs, gate) -> Dict:
        j = self.j2
        if gate["capture"] == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if gate["why"] == "exit_not_certified":
            if int(j.get("left", 0)) > 0:
                return self._phase_release(st, obs, gate)
            return self._stop_junction(
                obs, f"v4_exit_unverified:{j['name']}")
        s = j.get("search")
        if s is None:
            if gate["capture"] != FALSE:
                self._set_phase("REAPPROACH")
                j["left"] = int(self.cfg_v4["reapp_steps"])
                return self._phase_reapproach(st, obs, self.perm.forward(obs))
            err = self._target_dir_error(st, j["name"])
            if err is None:
                j["dir_unknown"] = int(j.get("dir_unknown", 0)) + 1
                if int(j["dir_unknown"]) > int(
                        self.cfg_v4["dir_unknown_hold_max"]):
                    return self._stop_junction(
                        obs, f"v4_direction_observation_missing:{j['name']}")
                return self._act(st, obs, 0.0, 0.0, 0.0, "direction_hold")
            s = {"ref_phase": float(self._base_phase),
                 "cands": self._coarse_candidates(),
                 "i": -1, "attempted": 0, "err0": float(err),
                 "g_local": None, "last_roll": None}
            j["search"] = s
            self._ev4({"event": "v4_search_begin", "junction": j["name"],
                       "ref_phase": s["ref_phase"],
                       "phase_source": self._phase_source,
                       "err0": float(err), "cfg": self._v4_intervention,
                       "in_selection": obs.in_selection_region()})
        nxt = self._next_candidate(st, obs, s)
        if str(j["v4_phase"]) != "REALIGN":
            return self._v4_dispatch(st, obs)
        if nxt is None:
            return self._stop_junction(
                obs, f"v4_phase_search_exhausted:{j['name']}")
        if nxt.get("kind") == "push":
            return self._phase_probe(st, obs, self.perm.forward(obs))
        return self._roll_step(st, obs)

    def _coarse_candidates(self) -> List[Dict]:
        return [{"theta_deg": float(p), "src": "coarse"}
                for p in self.cfg_v4["coarse_deg"]]

    def _next_candidate(self, st, obs, s) -> Optional[Dict]:
        j = self.j2
        while True:
            s["i"] = int(s["i"]) + 1
            if int(s["i"]) >= len(s["cands"]):
                return None
            cand = dict(s["cands"][int(s["i"])])
            target = float(s["ref_phase"]) + math.radians(
                float(cand["theta_deg"]))
            delta = _wrap(target - float(self._base_phase))
            cand["target_phase_rad"] = target
            cand["delta"] = float(delta)
            if abs(delta) < float(self.cfg_v4["min_phase_rad"]):
                if abs(float(cand["theta_deg"])) <= 1e-9:
                    cand["kind"] = "push"
                    self._probe_begin(obs, "candidate_0deg", cand=cand)
                    self._ev4({"event": "v4_candidate_begin",
                               "junction": j["name"], "theta_deg": 0.0,
                               "kind": "push", "delta_rad": 0.0})
                    return cand
                self._ev4({"event": "v4_candidate_noop",
                           "junction": j["name"],
                           "theta_deg": cand["theta_deg"],
                           "reason": "phase_equals_current"})
                continue
            need = abs(float(delta))
            perm = self.perm.roll(obs, need)
            if not perm["allowed"]:
                self._ev4({"event": "v4_roll_denied",
                           "junction": j["name"],
                           "theta_deg": cand["theta_deg"],
                           "why": perm["why"],
                           "selection": perm.get("selection"),
                           "capture": perm.get("capture")})
                if perm["why"] in ("not_in_selection_region",
                                   "selection_unknown", "in_mouth_roll_forbidden"):
                    self._set_phase("REAPPROACH")
                    j["left"] = int(self.cfg_v4["reapp_steps"])
                elif perm["why"] == "competitor_captured":
                    self._set_phase("COMPETITOR_CAPTURED")
                elif perm["why"] == "roll_budget":
                    self._set_phase("STOP")
                else:
                    self._set_phase("REAPPROACH")
                    j["left"] = int(self.cfg_v4["reapp_steps"])
                return None
            omega = float(self.cfg_v4["roll_omega"])
            steps = max(1, int(math.ceil(
                need / max(omega * self.step_dt, 1e-9))))
            self._ev4({"event": "v4_candidate_begin", "junction": j["name"],
                       "theta_deg": cand["theta_deg"], "kind": "roll",
                       "delta_rad": float(delta), "steps": int(steps),
                       "src": cand.get("src"),
                       "phase_begin": float(self._base_phase),
                       "phase_source": self._phase_source})
            j["pending_roll"] = {
                "cand": cand, "cand_target": float(target), "left": int(steps),
                "omega": omega, "delta": need, "roll_done": 0.0,
                "signed_roll": 0.0, "err_before": s.get("err0"),
                "begin_step": int(self._step_idx),
            }
            j["trial"] = int(j["trial"]) + 1
            s["attempted"] = int(s.get("attempted", 0)) + 1
            return cand

    def _roll_step(self, st, obs) -> Dict:
        j = self.j2
        pr = j.get("pending_roll") or {}
        left = int(pr.get("left", 0))
        remaining = _wrap(float(pr.get("cand_target", 0.0))
                          - float(self._base_phase))
        tol = float(self.cfg_v4["phase_tol_rad"])
        if left <= 0 or abs(remaining) <= tol:
            # 滚转结束后的第一帧：测量真实远端方向响应
            lr = {"theta_deg": (pr.get("cand") or {}).get("theta_deg"),
                  "signed_roll": float(pr.get("signed_roll", 0.0)),
                  "roll_rad": float(pr.get("roll_done", 0.0)),
                  "err_before": pr.get("err_before"),
                  "err_after": self._target_dir_error(st, j["name"])}
            g = None
            if (lr["err_after"] is not None and lr["err_before"] is not None
                    and abs(lr["signed_roll"]) > 1e-6):
                g = float(_wrap(float(lr["err_after"])
                                - float(lr["err_before"]))) / float(
                    lr["signed_roll"])
            lr["g_local"] = g
            j["last_roll"] = lr
            s = j.get("search") or {}
            s["g_local"] = g
            s["last_roll"] = lr
            j["search"] = s
            self._ev4({"event": "v4_roll_response", "junction": j["name"],
                       "theta_deg": lr["theta_deg"],
                       "signed_roll_rad": lr["signed_roll"],
                       "roll_rad": lr["roll_rad"],
                       "err_before": lr["err_before"],
                       "err_after": lr["err_after"], "g_local": g,
                       "phase_rad": float(self._base_phase),
                       "phase_source": self._phase_source})
            j["pending_roll"] = None
            self._probe_begin(obs, f"roll_done_{lr['theta_deg']}",
                              cand=pr.get("cand"))
            return self._act(st, obs, 0.0, 0.0, 0.0, "roll_settle",
                             {"theta_deg": lr["theta_deg"],
                              "g_local": g})
        omega = float(pr.get("omega", self.cfg_v4["roll_omega"]))
        if left <= 1 or abs(remaining) <= omega * self.step_dt * 0.75:
            w_phys = remaining / max(self.step_dt, 1e-9)
        else:
            w_phys = math.copysign(omega, remaining)
        w_phys = float(np.clip(w_phys, -omega, omega))
        per = self.perm.roll(obs, abs(w_phys) * self.step_dt)
        if not per["allowed"]:
            j["pending_roll"] = None
            if per["why"] == "competitor_captured":
                self._set_phase("COMPETITOR_CAPTURED")
                return self._phase_captured(st, obs, self.perm.forward(obs))
            if per["why"] == "roll_budget":
                return self._stop_junction(obs, f"v4_roll_budget:{j['name']}")
            self._set_phase("REAPPROACH")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            return self._phase_reapproach(st, obs, self.perm.forward(obs))
        sign = (float(self.roll_sign) if abs(float(self.roll_sign)) > 1e-9
                else 1.0)
        w_cmd = w_phys / sign
        pr["left"] = left - 1
        pr["roll_done"] = float(pr.get("roll_done", 0.0)) + abs(
            w_phys * self.step_dt)
        pr["signed_roll"] = float(pr.get("signed_roll", 0.0)) + float(
            w_phys * self.step_dt)
        j["pending_roll"] = pr
        return self._act(st, obs, 0.0, w_cmd, 0.0, "roll",
                         {"theta_deg": (pr.get("cand") or {}).get("theta_deg"),
                          "remaining_rad": float(remaining),
                          "roll_rad": float(pr["roll_done"])})

    # -- PROBE ------------------------------------------------------------
    def _probe_begin(self, obs: Obs, why: str, cand: Optional[Dict] = None):
        j = self.j2
        j["probe"] = {"windows": 0, "feed_mm": 0.0,
                      "anchor": self._anchor(obs), "why": why,
                      "cand": cand, "no_gain": 0}
        j["left"] = int(self.cfg_v4["probe_steps"])
        self._set_phase("PROBE")
        self._ev4({"event": "v4_probe_begin", "junction": j["name"],
                   "why": why, "depth": obs.target_depth,
                   "d_target": obs.target_d, "s_w": obs.s_w,
                   "theta_deg": None if not cand else cand.get("theta_deg"),
                   "anchor": j["probe"]["anchor"]})

    def _anchor(self, obs: Obs) -> Dict:
        look = None
        dj = None
        if obs.junction:
            look = self._target_lookahead(obs.junction, obs.target_depth, 2.0)
            if look is not None and obs.tip is not None:
                dj = float(np.linalg.norm(obs.tip - look))
        return {"depth": obs.target_depth, "d_target": obs.target_d,
                "s_w": obs.s_w, "xtip_w": obs.xtip_w, "expo": obs.expo,
                "look": look, "d_look": dj, "obs_id": obs.obs_id}

    def _phase_probe(self, st, obs, gate) -> Dict:
        j = self.j2
        p = j.get("probe") or {}
        if gate["capture"] == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if not gate["allowed"]:
            return self._decide_after_block(st, obs, gate, "probe_blocked")
        ok, why = obs.entry_ok()
        n_entry = self._entry_count(obs, ok)
        if ok and n_entry >= int(self.cfg_v4["enter_frames"]):
            self._enter_verify()
            return self._phase_verify(st, obs, gate)
        j["left"] = int(j.get("left", 0)) - 1
        if int(j["left"]) <= 0:
            verdict = self._probe_eval(st, obs, p)
            # V5 F3：feed_mm 只统计实际执行的试探步（b131 修正：0.1848 mm）。
            # 物理动作数不变（probe_steps=3 仍实际执行 2 次推送 + 1 次评价转换）。
            if verdict["action"] == "enter":
                self._set_phase("TARGET_VERIFY")
                return self._phase_verify(st, obs, gate)
            if verdict["action"] == "continue":
                p["windows"] = int(p.get("windows", 0)) + 1
                if (not self.cfg_v4["continuous_eval"]
                        or int(p["windows"]) >= int(
                            self.cfg_v4["probe_max_windows"])
                        or float(p["feed_mm"]) >= float(
                            self.cfg_v4["probe_max_feed_mm"])):
                    return self._decide_after_probe(st, obs, p, verdict)
                j["left"] = int(self.cfg_v4["probe_window_steps"])
                p["feed_mm"] = float(p.get("feed_mm", 0.0)) + float(
                    self.cfg_v4["probe_v"]) * float(self.step_dt)
                return self._act(st, obs, float(self.cfg_v4["probe_v"]),
                                 0.0, 0.0, "probe_continue",
                                 {"verdict": verdict["verdict"]})
            if verdict["action"] == "accept":
                p["windows"] = int(p.get("windows", 0)) + 1
                self._record_candidate_response(st, obs, p)
                self._set_phase("REAPPROACH")
                j["left"] = int(self.cfg_v4["reapp_steps"])
                self._ev4({"event": "v4_probe_accept", "junction": j["name"],
                           "verdict": verdict["verdict"],
                           "d_depth": verdict["d_depth"],
                           "d_target": verdict["d_target"],
                           "theta_deg": (p.get("cand") or {}).get("theta_deg")})
                return self._phase_reapproach(st, obs, gate)
            return self._decide_after_probe(st, obs, p, verdict)
        p["feed_mm"] = float(p.get("feed_mm", 0.0)) + float(
            self.cfg_v4["probe_v"]) * float(self.step_dt)
        v = float(self.cfg_v4["probe_v"])
        return self._act(st, obs, v, 0.0, 0.0, "probe",
                         {"window": int(p.get("windows", 0)),
                          "left": int(j["left"])})

    def _probe_eval(self, st, obs, p) -> Dict:
        j = self.j2
        a = p.get("anchor") or {}
        dep = obs.target_depth
        dT = obs.target_d
        d_depth = (float(dep) - float(a["depth"])
                   if dep is not None and a.get("depth") is not None else None)
        d_t = (float(dT) - float(a["d_target"])
               if dT is not None and a.get("d_target") is not None else None)
        d_s = (float(obs.s_w) - float(a["s_w"])
               if obs.s_w is not None and a.get("s_w") is not None else None)
        look = self._target_lookahead(j["name"], dep, 2.0)
        d_look = None
        if look is not None and obs.tip is not None:
            d_look = float(np.linalg.norm(obs.tip - look))
        d_look0 = a.get("d_look")
        cap, cname, cev = obs.capture()
        verdict = "reject"
        if not obs.safety_ok:
            verdict = "unsafe"
        elif not obs.complete:
            verdict = "incomplete"
        elif cap != FALSE:
            verdict = "competitor"
        elif (d_depth is not None
              and float(d_depth) >= float(self.cfg_v4["accept_depth_mm"])
              and (d_t is None
                   or float(d_t) <= float(self.cfg_v4["accept_lead_mm"]))):
            verdict = "approach"
        elif (d_s is not None
              and float(d_s) >= float(self.cfg_v4["transport_arc_mm"])):
            verdict = "transport_only"
        improving = bool(
            (d_depth is not None and float(d_depth) >= 0.05)
            or (d_look is not None and d_look0 is not None
                and float(d_look) <= float(d_look0) - 0.05)
            or (d_t is not None and float(d_t) <= -0.05))
        if verdict == "reject" and improving:
            p["no_gain"] = 0
            action = "continue"
            verdict = "improving"
        else:
            p["no_gain"] = 0 if improving else int(p.get("no_gain", 0)) + 1
            if verdict in ("approach", "transport_only"):
                action = "accept"
            elif verdict in ("competitor", "unsafe", "incomplete"):
                action = "stop"
            else:
                action = ("continue" if int(p["no_gain"]) < int(
                    self.cfg_v4["no_gain_windows"]) else "next")
        self._ev4({"event": "v4_probe_eval", "junction": j["name"],
                   "window": int(p.get("windows", 0)),
                   "theta_deg": (p.get("cand") or {}).get("theta_deg"),
                   "verdict": verdict, "d_depth": d_depth, "d_target": d_t,
                   "d_arc": d_s,
                   "d_look": (None if d_look is None or d_look0 is None
                              else float(d_look) - float(d_look0)),
                   "depth": dep,
                   "sib_depth": {k: v.get("depth_mm")
                                 for k, v in obs.competitors.items()},
                   "feed_mm": float(p.get("feed_mm", 0.0)),
                   "capture": cap, "competitor": cname,
                   "complete": obs.complete, "safety": obs.safety_ok,
                   "no_gain": int(p.get("no_gain", 0))})
        return {"action": action, "verdict": verdict, "d_depth": d_depth,
                "d_target": d_t, "d_arc": d_s, "capture": cap}

    def _decide_after_probe(self, st, obs, p, verdict) -> Dict:
        j = self.j2
        cap = verdict.get("capture")
        if cap == UNKNOWN:
            return self._stop_junction(
                obs, f"v4_observation_unknown:{j['name']}")
        if cap == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, self.perm.forward(obs))
        self._record_candidate_response(st, obs, p)
        # 支口附近但窗口无改善：短回撤卸载（v9 已验证机制），保持构型。
        # V5 F2：同一分岔连续 mouth_no_gain 且相对序列起点无深度进展时，
        # C1 counts consecutive stagnant trials. Retained progress earns finite grace.
        if (obs.target_depth is not None
                and float(obs.target_depth) >= float(
                    self.cfg_v4["mouth_depth_mm"])
                and obs.near_mouth() == TRUE):
            seq = j.get("mouth_seq")
            if seq is None:
                seq = j["mouth_seq"] = {"start_max": float(j["max_depth"]),
                                        "cycles": 0}
            seq["cycles"] = int(seq.get("cycles", 0)) + 1
            gain = float(j["max_depth"]) - float(seq["start_max"])
            cycles = int(seq["cycles"])
            self._ev4({"event": "v4_mouth_no_gain", "junction": j["name"],
                       "cycles": cycles, "start_max": seq["start_max"],
                       "max_depth": float(j["max_depth"]),
                       "gain_mm": gain, "s_w": obs.s_w,
                       "depth": obs.target_depth,
                       "verdict": verdict.get("verdict")})
            stop_at = int(self.cfg_v4["mouth_no_gain_max_cycles"])
            stale, escalate = cycles, (cycles >= 2 and gain < float(
                self.cfg_v4["mouth_seq_gain_mm"]))
            if self._v4_intervention == "C1":
                # A new frontier has to be earned again. Stale walks forward
                # even after progress. No change to absolute recovery limits.
                peak = float(j["max_depth"])
                anchor = float(seq.get("anchor", seq["start_max"]))
                advanced = peak - anchor >= float(self.cfg_v4["mouth_seq_gain_mm"])
                stale = 0 if advanced else int(seq.get("stale", cycles - 1)) + 1
                if advanced:
                    seq["anchor"] = peak
                seq["stale"] = stale
                retained = (seq.get("anchor") is not None and obs.complete
                            and obs.nearest == obs.target
                            and obs.target_depth >= float(self.cfg_v4["capture_depth_mm"])
                            and obs.target_d is not None and bool(obs.competitors)
                            and all(v.get("d_mm") is not None and
                                    v["d_mm"] - obs.target_d >= self.cfg_v4["capture_lead_mm"]
                                    for v in obs.competitors.values()))
                if retained:
                    stop_at += int(self.cfg_v4["retained_extra_cycles"])
                escalate = stale >= stop_at - 1
                self._ev4({"event": "progress_decision", "junction": j["name"],
                           "cycles": cycles, "peak": peak, "advanced": advanced,
                           "retained": bool(retained), "stale": stale, "stop_at": stop_at})
            if stale >= stop_at:
                self._ev4({"event": "v4_shallow_stall_stop",
                           "junction": j["name"], "cycles": cycles,
                           "gain_mm": gain, "s_w": obs.s_w,
                           "depth": obs.target_depth})
                return self._stop_junction(
                    obs, f"v4_shallow_stall:{j['name']}")
            if escalate:
                self._ev4({"event": "v4_mouth_no_gain_escalate",
                           "junction": j["name"], "cycles": cycles,
                           "gain_mm": gain, "s_w": obs.s_w,
                           "depth": obs.target_depth,
                           "why": "no_depth_progress_since_sequence_start"})
                self._release_begin(obs, force_deep=True,
                                    reason="mouth_no_gain_deep")
                return self._phase_release(st, obs, self.perm.forward(obs))
            self._release_begin(obs, force_deep=False, reason="mouth_no_gain")
            return self._phase_release(st, obs, self.perm.forward(obs))
        # 深度进展成立时重置浅停滞序列（accept/approach 等已另行处理）
        if (self._v4_intervention != "C1" and j.get("mouth_seq") is not None
                and obs.target_depth is not None):
            if float(obs.target_depth) > float(j["mouth_seq"]["start_max"]):
                j["mouth_seq"] = None
        if self.cfg_v4["reapproach_split"] and obs.in_selection_region() != TRUE:
            self._set_phase("REAPPROACH")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            self._ev4({"event": "v4_probe_to_reapproach",
                       "junction": j["name"],
                       "selection": obs.in_selection_region(),
                       "depth": obs.target_depth, "d_target": obs.target_d})
            return self._phase_reapproach(st, obs, self.perm.forward(obs))
        if j.get("search") is None:
            # V5 F5：C2/C3 在有效选支区创建搜索进入 REALIGN（修复死代码）；
            # C1 不使用该路径（退出后方向决策由 F1 预对齐承担）。
            if (self.cfg_v4["reapproach_split"]
                    and obs.in_selection_region() == TRUE):
                self._set_phase("REALIGN")
                return self._phase_realign(st, obs,
                                           self.perm.forward(obs))
            self._set_phase("REAPPROACH")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            return self._phase_reapproach(st, obs, self.perm.forward(obs))
        self._set_phase("REALIGN")
        return self._phase_realign(st, obs, self.perm.forward(obs))

    def _record_candidate_response(self, st, obs, p):
        j = self.j2
        s = j.get("search") or {}
        cand = p.get("cand") or {}
        lr = s.get("last_roll") or {}
        g = lr.get("g_local")
        self._ev4({"event": "v4_candidate_eval", "junction": j["name"],
                   "theta_deg": cand.get("theta_deg"),
                   "verdict": (p.get("last_verdict")
                               if p.get("last_verdict") else None),
                   "g_local": g,
                   "err_before": lr.get("err_before"),
                   "err_after": lr.get("err_after"),
                   "signed_roll_rad": lr.get("signed_roll")})
        if (self.cfg_v4["refinement"] and cand.get("src") == "coarse"
                and g is not None
                and abs(float(g)) >= float(self.cfg_v4["g_min_local"])):
            err0 = lr.get("err_before")
            err1 = lr.get("err_after")
            if (err0 is not None and err1 is not None
                    and abs(float(err1)) <= abs(float(err0)) - float(
                        self.cfg_v4["err_improve_rad"])):
                self._queue_refinement(cand, float(g))

    def _queue_refinement(self, cand, g_local):
        j = self.j2
        s = j.get("search") or {}
        theta = float(cand.get("theta_deg", 0.0))
        step = float(self.cfg_v4["refine1_deg"])
        measured = abs(float(g_local)) * math.radians(step)
        if measured < float(self.cfg_v4["refine_need_response_rad"]):
            self._ev4({"event": "v4_refinement_rejected",
                       "junction": j["name"], "theta_deg": theta,
                       "measured_response_rad": measured,
                       "need": float(self.cfg_v4["refine_need_response_rad"]),
                       "reason": "below_measurement_resolution"})
            return
        extra = [{"theta_deg": theta + step, "src": "refine1"},
                 {"theta_deg": theta - step, "src": "refine1"}]
        s["cands"] = list(s.get("cands") or []) + extra
        j["search"] = s
        self._ev4({"event": "v4_refinement_queued", "junction": j["name"],
                   "base_theta_deg": theta, "g_local": g_local,
                   "added": [e["theta_deg"] for e in extra],
                   "measured_response_rad": measured})
        step2 = float(self.cfg_v4["refine2_deg"])
        measured2 = abs(float(g_local)) * math.radians(step2)
        if measured2 >= float(self.cfg_v4["refine_need_response_rad"]):
            extra2 = [{"theta_deg": theta + step2, "src": "refine2"},
                      {"theta_deg": theta - step2, "src": "refine2"}]
            s["cands"] = list(s.get("cands") or []) + extra2
            j["search"] = s
            self._ev4({"event": "v4_refinement_queued2",
                       "junction": j["name"], "base_theta_deg": theta,
                       "added": [e["theta_deg"] for e in extra2]})

    def _decide_after_block(self, st, obs, gate, tag) -> Dict:
        j = self.j2
        why = gate.get("why")
        self._ev4({"event": "v4_forward_blocked", "junction": j["name"],
                   "phase": j["v4_phase"], "why": why,
                   "capture": gate.get("capture"),
                   "sib_depth": gate.get("sib_depth"),
                   "nearest": gate.get("nearest")})
        if why == "competitor_captured":
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if why in ("observation_incomplete", "capture_unknown"):
            return self._act(st, obs, 0.0, 0.0, 0.0, "hold_unknown")
        if why == "exit_not_certified":
            return self._phase_release(st, obs, gate)
        if why == "safety_not_ok":
            return self._stop_junction(obs, f"v4_safety_stop:{j['name']}")
        return self._act(st, obs, 0.0, 0.0, 0.0, f"hold_{tag}")

    # -- TARGET_VERIFY ----------------------------------------------------
    def _entry_count(self, obs: Obs, ok: bool) -> int:
        j = self.j2
        if not ok:
            j["entry_frames"] = 0
            j["entry_obs"] = int(obs.obs_id)
            return 0
        if int(j.get("entry_obs", -1)) == int(obs.obs_id):
            return int(j.get("entry_frames", 0))
        j["entry_obs"] = int(obs.obs_id)
        j["entry_frames"] = int(j.get("entry_frames", 0)) + 1
        self._ev4({"event": "v4_entry_frame", "junction": obs.junction,
                   "frame": int(j["entry_frames"]),
                   "need": int(self.cfg_v4["enter_frames"]),
                   "depth": obs.target_depth, "inside": obs.target_inside,
                   "d_target": obs.target_d, "complete": obs.complete})
        return int(j["entry_frames"])

    def _enter_verify(self):
        """从已有进入证据的相位转入确认：保留已计数的连续帧。"""
        j = self.j2
        j["verify_active"] = True
        j["left"] = int(self.cfg_v4["enter_budget_steps"])
        self._set_phase("TARGET_VERIFY")

    def _phase_verify(self, st, obs, gate) -> Dict:
        j = self.j2
        if not j.get("verify_active"):
            j["verify_active"] = True
            j["left"] = int(self.cfg_v4["enter_budget_steps"])
            j["entry_frames"] = 0
            j["entry_obs"] = -1
        if gate["capture"] == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        ok, why = obs.entry_ok()
        n = self._entry_count(obs, ok)
        if n >= int(self.cfg_v4["enter_frames"]):
            self._set_phase("TARGET_RECOVERED")
            return self._phase_recovered(st, obs)
        if j.get("left") is None:
            j["left"] = int(self.cfg_v4["enter_budget_steps"])
        j["left"] = int(j["left"]) - 1
        if int(j["left"]) <= 0:
            j["trial"] = int(j["trial"]) + 1
            if int(j["trial"]) > 6:
                return self._stop_junction(obs, f"v4_entry_timeout:{j['name']}")
            j["verify_active"] = False
            self._set_phase("REAPPROACH")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            self._ev4({"event": "v4_entry_timeout", "junction": j["name"],
                       "why": why, "depth": obs.target_depth,
                       "d_target": obs.target_d})
            return self._phase_reapproach(st, obs, gate)
        v = float(self.rec["enter_v"])
        w = 0.0
        if (int(j["steps"]) % max(int(self.rec["enter_dither_every"]), 1)) == 0:
            w = float(self.rec["enter_dither_w"]) * (
                1.0 if (int(j["steps"]) // 2) % 2 == 0 else -1.0) * self.roll_sign
        v_c = 0.0
        if obs.expo is not None and float(obs.expo) < 2.0:
            v_c = self.perm.cath_follow(st, 0.0, 2.0)
        return self._act(st, obs, v, w, v_c, "verify",
                         {"entry_frames": int(n), "why": why})

    def _phase_recovered(self, st, obs) -> Dict:
        j = self.j2
        self.j2_done[j["name"]] = True
        self._ev4({"event": "v4_target_recovered", "junction": j["name"],
                   "s_w": obs.s_w, "depth": obs.target_depth,
                   "d_target": obs.target_d, "nearest": obs.nearest,
                   "trials": int(j["trial"]),
                   "ledger": self._ledger_summary(),
                   "capture_history": self.rec_state.get("capture")})
        trials = int(j["trial"])
        name = str(j["name"])
        self.j2 = None
        self.rec_state = {"capture_pending": False, "capture": None,
                          "exit_certified": False}
        v_c = self.perm.cath_follow(st, 0.0, float(self.j2p["expo_target"]))
        return {"action": np.array([[0.0, 0.0], [float(v_c), 0.0]], float),
                "log": {"s_w": float(st["s_w"]), "mode": "v4_restore",
                        "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0,
                        "v_cmd_cath": float(v_c),
                        "v4": {"junction": name, "phase": "TARGET_RECOVERED",
                               "depth": obs.target_depth, "trials": trials}}}

    # ------------------------------------------------------------------
    # 父类钩子（统一由 V4 状态机接管，避免两套并行逻辑）
    # ------------------------------------------------------------------
    def _j2_start(self, name: str, st: Dict, reason: str) -> None:
        """父类任何接管路径都统一进入 V4 状态机，禁止建立第二套 j2 状态。"""
        if self._passthrough:
            return super()._j2_start(name, st, reason)
        self._v4_start(name, st, reason)

    def _j2_step(self, st: Dict) -> Dict:
        return self._v4_step(st)

    def _j2_success(self, st: Dict, js: Dict) -> Dict:
        obs = self._obs or self._build_obs(st)
        self._set_phase("TARGET_VERIFY")
        return self._phase_verify(st, obs, self.perm.forward(obs))

    def _after_release(self, j: Dict, tdep, js: Dict, s_w: float) -> None:
        return None

    def _next_attempt(self, st: Dict, js: Dict, why: str) -> Dict:
        obs = self._obs or self._build_obs(st)
        return self._decide_after_probe(
            st, obs, self.j2.get("probe") or {},
            {"action": "next", "verdict": why, "capture": FALSE,
             "d_depth": None, "d_target": None, "d_arc": None})


def make_controller_class(mode: str = "V5"):
    m = str(mode).upper()
    if m in ("V4", "V5", "M4", "C1", "C2", "C3"):
        return V5Controller
    raise SystemExit(f"未知 V5 模式: {mode}")
