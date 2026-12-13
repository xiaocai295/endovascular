"""分支引导与偏离恢复研究版控制器（M1 / M2 / M3）。

独立于冻结 v9：不修改 `controller_unified.py`、`runner_unified.py`、
物理/安全/器件参数与历史运行产物。研究版通过继承复用既有能力：

    V3Controller → UnifiedController → ResearchController(M1) → M2 → M3

动作仍只下发基端四维命令，所有动作经 runner 的 `validate_action()`。

M1（基础判据修复，任务 §4）
--------------------------
M1-1 竞争支进入/退出阈值重叠：exit(0.40) < enter(0.50)，且退出门控要求
     连续 `sib_exit_frames`(3) 帧清空；观测不完整（缺任一竞争支/非有限）
     一律不清空。
M1-2 竞争支未退出时的动作权限：`approach` / `enter` 相位在竞争支真实捕获时
     不得继续正向推进，直接进入有限回撤。
M1-3 单帧进入认证：`_j2_success` 前统一经过连续 `enter_steps` 帧确认；
     不足则退回 `enter` 相位继续确认，不再单帧宣布成功。
M1-4 分岔口部推进受阻盲区：受阻判据增加“已到口部 + 目标深度低于
     `jam_min_depth` + 尖端中心在走廊外（d_target−radius ≥ slack）+
     材料在进给而弧长不增”的分支。
M1-5 恢复预算遗漏：script / jr / ego / j2 动作统一计入 `_rec_cum`
     （纯记账；已由 `_j2_action` 计入的不重复）。
M1-6 无进展相位语义：`_account_progress` 按 push / exit / reestablish 分类，
     只有 push 相位的无进展计数进入停止判据。
M1-7 快速穿越漏判：研究版监测器增加“目标支内累计深度 ≥1.0 mm”认证通道。

M2（仅在 M1 无效时启用，任务 §5）
--------------------------------
M2-1 目标支方向反馈：用目标支口部切向与尖端钩头方向的 roll_error 作为
     方向依据，先做有限纯滚转对准（≤4 步/分岔）。
M2-2 有限交替滚转搜索：±0.6 / ±1.2 / ±1.31 rad 共 6 个候选，每个候选后
     接 3 步 0.7 mm/s 试探推进；不重复近似状态下已判定无效的候选。
M2-3 试探推进与动作响应记忆：记录每个候选的 Δdepth/Δs/ΔdT/ΔdS/roll 响应，
     接受条件为 Δdepth ≥0.15 mm 或 Δs ≥0.10 mm；否则进入下一候选。
M2-4 搜索预算：每分岔最多 6 候选 × 2 轮，累计滚转 ≤8 rad；超限显式停止。

M3（仅当 M2 仍失败，任务 §5）
---------------------------
M3-1 有限导管支撑位置调整：依次尝试导管后退 2 mm（增大自由段）与
     前进 1.5 mm（增加支撑），每个支撑位置只重复 2 个滚转候选。
M3-2 支撑调整同样计入恢复预算，且受安全层与单步超时守护。
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import time
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np

from branch_entry import RetryBudget
from controller_unified import UnifiedController, _finite_or_none
from controller_v3 import _unit
from research_monitor import wrap_monitors

M1_DEFAULTS: Dict[str, object] = {
    # M1-1 滞回与多帧退出
    "sib_exit_depth_mm": 0.40,
    "sib_exit_frames": 3,
    # M1-4 口部受阻
    "jam_mouth_min_depth_mm": 0.10,
    "jam_mouth_slack_mm": -0.05,
    "jam_mouth_back_mm": 0.50,
    "jam_mouth_fwd_mm": 1.00,
    # M1-7 快速穿越
    "traversal_min_mm": 1.00,
    "traversal_confirm_depth_mm": 1.00,
    "traversal_lead_mm": 0.05,
}

# V3（D31–D38）研究版配置。所有阈值在批次启动前固定；不得按路径名调整。
M2R_DEFAULTS: Dict[str, object] = {
    # D33：低累计成本遍历顺序。0→+30→+60→+90→-30→-60→-90 的绝对滚转
    # 累计 4.712 rad（v2 的 ±30/±60/±90 交错顺序为 10.996 rad）。
    "m2r_phases_deg": [0.0, 30.0, 60.0, 90.0, -30.0, -60.0, -90.0],
    "m2r_flip_phases_deg": [0.0, -30.0, -60.0, -90.0, 30.0, 60.0, 90.0],
    "m2r_roll_omega": 2.50,
    "m2r_push_v": 0.70,
    "m2r_push_steps": 3,          # F03：实际执行 3 步
    "m2r_max_cycles": 1,          # 一轮完整 7 候选
    "m2r_accept_depth_mm": 0.15,
    "m2r_accept_arc_mm": 0.10,    # 只作辅助证据，不单独接受
    "m2r_max_roll_rad": 8.00,     # F07：单分岔搜索硬约束，动作前裁剪
    "m2r_min_phase_rad": 0.02,
    "m2r_phase_reach_tol_rad": 0.04,
    "m2r_lookahead_mm": 2.00,     # geometry 变体
    "m2r_geom_lead_mm": 0.05,
    # D32：geometry 距离优势按“优势变化”判定（dS-dT 不得变差）。
    "m2r_geom_adv_lead_mm": 0.05,
    "m2r_support_targets": [
        {"kind": "retract", "delta_expo_mm": 2.0, "v_c": -2.0, "steps": 8},
        {"kind": "advance", "delta_expo_mm": -1.5, "v_c": 1.5, "steps": 6},
    ],
    "m2r_support_min_achieved_mm": 0.50,
    "m2r_support_target_tol_mm": 0.60,   # 计划达成误差上限
    "m2r_support_min_direction_mm": 0.20,  # 真实方向位移下限
    "m2r_support_cath_min_mm": 0.15,       # 导管真实轴向位移下限
    "m2r_support_chord_min_mm": 0.05,      # 自由段弦长同向变化下限
    "m2r_support_phases_deg": [30.0, -30.0],
    # V3 控制权与门控
    "v3_forward_gate_captured": True,   # approach2/enter 只被“真实捕获”阻断
    "v3_retain_m2_after_accept": True,  # 接受后保留 M2 所有权，失败可续搜
    "v3_entry_require_complete": True,  # 观测不完整不得累计进入确认
    "v3_exit_require_topology": True,   # 退出门控要求最近分支非竞争支
    "v3_sustained_min_depth_mm": 2.00,
    "v3_sustained_steps": 5,
    "v3_sustained_min_feed_mm": 0.10,
    "v3_slow_push_budget_steps": 24,
    "v3_slow_push_cycle_steps": 3,
    "max_junction_recovery_steps": 260,
}

# E2–E5 统一实验干预参数（批次启动前固定，不按路径调整）
V3_INTERVENTIONS: Dict[str, Dict[str, object]] = {
    "E0": {"compat_v2": True},
    "E1": {"compat_v2": False},
    # E1b：在 E1 基础上把前向权限（安全+观测完整+未被真实捕获）从
    # approach2 扩展到父状态机的 push 相位；退出门控不变。
    # 注意：启动脚本传入的干预名会被 upper()，故键名为 E1B。
    "E1B": {"compat_v2": False, "push_permission": True},
    "E2": {"compat_v2": False, "slow_push": True},
    "E3": {"compat_v2": False, "slow_push": True, "cath_mode": "hold"},
    "E4": {"compat_v2": False, "slow_push": True, "cath_mode": "retract",
           "cath_delta_mm": 2.0, "cath_v": -1.0},
    "E5": {"compat_v2": False, "slow_push": True, "cath_mode": "advance",
           "cath_delta_mm": 1.5, "cath_v": 1.0},
}

_RESEARCH_SOURCES = (
    "research_controller.py",
    "research_monitor.py",
    "entry_eval_research.py",
    "runner_research.py",
)


def _sha(path: Path) -> str:
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except Exception:
        return ""


def _flat_action(a) -> Tuple[float, float, float, float]:
    arr = np.asarray(a, float).reshape(-1)
    return (float(arr[0]), float(arr[1]), float(arr[2]), float(arr[3]))


def _wrap_angle(a: float) -> float:
    """把角度差 wrap 到 (-π, π]。"""
    return float((float(a) + math.pi) % (2.0 * math.pi) - math.pi)


class ResearchController(UnifiedController):
    """M1：必要基础判据修复；保留原有方向控制与恢复机制。"""

    MODE = "M1"

    def __init__(self, *args, **kw):
        self.mode = str(os.environ.get("RESEARCH_MODE", self.MODE)).upper()
        self._variant = str(os.environ.get("RESEARCH_VARIANT",
                                           self.mode)).upper()
        self._m2r_flip = (self._variant in ("M2R_FLIP", "M2_R_FLIP")
                          or str(os.environ.get("RESEARCH_M2_FLIP", "0")) == "1")
        self._n_substeps = int(os.environ.get("RESEARCH_N_SUBSTEPS", "44"))
        self._last_control_step = -1
        self._base_phase_rad = 0.0
        self._base_phase_cmd = 0.0
        self._phase_source = "command"
        self._rot_ref: Optional[float] = None
        self._confirm_step: Dict[str, int] = {}
        self._entry_frames: Dict[str, int] = {}
        self._entry_frame_step: Dict[str, int] = {}
        self._last_st: Optional[Dict] = None
        self._v3_intervention = str(
            os.environ.get("RESEARCH_V3_INTERVENTION", "")).upper()
        self._v3_cfg: Dict[str, object] = dict(
            V3_INTERVENTIONS.get(self._v3_intervention, {}))
        if str(os.environ.get("RESEARCH_V3_COMPAT_V2", "0")) == "1":
            self._v3_cfg["compat_v2"] = True
        self._v3_compat_v2 = bool(self._v3_cfg.get("compat_v2"))
        self._v3_slow_push = bool(self._v3_cfg.get("slow_push", False))
        self._v3_push_perm = bool(self._v3_cfg.get("push_permission", False))
        self._v3_cath_plan = None
        self._v3_cath_done = 0.0
        self._v3_sustained_streak = 0
        self._res_dir = Path(__file__).resolve().parent
        self._outdir = Path(os.environ.get("RESEARCH_OUTDIR", ".")).resolve()
        self._res_fh = None
        self._prefix = None
        self._prefix_actions: Dict[int, list] = {}
        self._prefix_before: Dict[int, dict] = {}
        self._prefix_n = 0
        self._handover_done = True
        self._handover_step: Optional[int] = None
        self._accounted_step: Optional[int] = None
        self._prefix_shadow = False
        self._clear_streak: Dict[str, int] = {}
        self._clear_streak_step: Dict[str, int] = {}
        self._m2 = None
        self._m2_mem: Dict[str, dict] = {}
        self._m2_guidance: Dict[str, int] = {}
        self._m2_g_est: Optional[float] = None
        self._m3 = None
        self._last_prefix_err: Dict[int, dict] = {}
        self._prefix_violation = None
        super().__init__(*args, **kw)
        # V3Controller 会把 _outdir 写成 PRAC_OUTDIR 字符串；研究层统一为 Path
        try:
            self._outdir = Path(
                os.environ.get("RESEARCH_OUTDIR")
                or getattr(self, "_outdir", None) or ".").resolve()
        except Exception:
            self._outdir = Path(".").resolve()
        # M1 阈值必须在冻结 recovery 默认值之后覆盖
        self.rec.update(M1_DEFAULTS)
        if self._v3_compat_v2:
            # E0：与 v2 完全一致的行为（用于同源对照），不改变 v2 归档
            self.rec["sib_exit_depth_mm"] = 0.40
            self.rec["m2r_phases_deg"] = [0.0, 30.0, -30.0, 60.0, -60.0,
                                          90.0, -90.0]
        # D35：统一预算的分项记账（不改变父类既有字段）
        self._rec_cum.update({
            "wire_retract_mm": 0.0, "cath_retract_mm": 0.0,
            "wire_roll_rad": 0.0, "cath_roll_total_rad": 0.0,
            "support_steps": 0, "junction_steps": {},
            "junction_roll_rad": {}, "junction_retract_mm": {},
        })
        self.rec_effective["recovery"] = dict(self.rec)
        self.rec_effective["mode"] = self.mode
        self.rec_effective["v3"] = dict(self._v3_cfg)
        # 观测层：快速穿越 + 观测完整性
        self.mons = wrap_monitors(self.mons, self.rec)
        self._load_prefix()
        self._open_research_log()
        self._write_manifest()

    # ------------------------------------------------------------------
    # 研究运行记录
    # ------------------------------------------------------------------
    def _open_research_log(self) -> None:
        try:
            self._outdir.mkdir(parents=True, exist_ok=True)
            self._res_fh = open(self._outdir / "research_events.jsonl", "a",
                                encoding="utf-8")
        except Exception:
            self._res_fh = None

    def _write_manifest(self) -> None:
        try:
            payload = {
                "schema": "branch_recovery_research_v3_1",
                "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "mode": self.mode,
                "variant": self._variant,
                "intervention": self._v3_intervention,
                "v3_effective": dict(self._v3_cfg),
                "v3_compat_v2": bool(self._v3_compat_v2),
                "m2r_flip": bool(self._m2r_flip),
                "n_substeps_per_step": int(self._n_substeps),
                "controller_class": type(self).__name__,
                "sources": {n: _sha(self._res_dir / n) for n in _RESEARCH_SOURCES},
                "recovery_effective": {
                    k: (list(v) if isinstance(v, tuple) else v)
                    for k, v in self.rec.items()},
                "m2_effective": ({k: v for k, v in self.rec.items()
                                  if str(k).startswith("m2")}
                                 if self._variant.startswith("M2R") else {}),
                "m3_effective": ({k: v for k, v in self.rec.items()
                                  if str(k).startswith("m3")}
                                 if self._variant == "M2R_SUPPORT" else {}),
                "prefix": None if self._prefix is None else {
                    "path": os.environ.get("RESEARCH_PREFIX"),
                    "sha256": self._prefix.get("sha256"),
                    "source_run": self._prefix.get("source_run"),
                    "n_prefix": self._prefix.get("n_prefix"),
                    "handover_step": self._prefix.get("handover_step"),
                },
                "frozen_v9_controller_sha256": _sha(
                    self._res_dir.parent / "unified_long_range_navigation_v1"
                    / "controller_unified.py"),
                "frozen_v9_runner_sha256": _sha(
                    self._res_dir.parent / "unified_long_range_navigation_v1"
                    / "runner_unified.py"),
            }
            (self._outdir / "research_manifest.json").write_text(
                json.dumps(payload, ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception:
            pass

    def _ev(self, ev: Dict) -> None:
        super()._ev(ev)
        if self._res_fh is None:
            return
        try:
            rec = dict(ev)
            rec.setdefault("research_mode", self.mode)
            rec.setdefault("research_variant", self._variant)
            rec.setdefault("research_intervention", self._v3_intervention)
            rec.setdefault("m2r_flip", bool(self._m2r_flip))
            rec.setdefault("junction_phase",
                           None if self.j2 is None else self.j2.get("phase"))
            cs = int(self._last_control_step)
            rec.setdefault("control_step", cs)
            rec.setdefault("decision_step", cs)
            rec.setdefault("observation_id_before",
                           max(0, (cs - 1) * int(self._n_substeps)))
            rec.setdefault("observation_id_after",
                           max(0, cs * int(self._n_substeps)))
            self._res_fh.write(json.dumps(rec, ensure_ascii=False,
                                          default=float) + "\n")
            self._res_fh.flush()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # 前缀回放与接管（相同冷启动 + 真实历史动作前缀）
    # ------------------------------------------------------------------
    def _load_prefix(self) -> None:
        path = os.environ.get("RESEARCH_PREFIX")
        if not path:
            return
        p = Path(path)
        if not p.is_file():
            raise SystemExit(f"研究前缀不存在: {p}")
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
        self._ev({"event": "research_prefix_loaded",
                  "path": str(p), "n_prefix": self._prefix_n,
                  "handover_step": self._handover_step,
                  "source_run": data.get("source_run"),
                  "prefix_action_sha256": data.get("action_sha256")})

    def _prefix_state_check(self, st: Dict, step: int,
                            exp: Optional[dict]) -> Optional[dict]:
        if not exp:
            return None
        da = (abs(float(st["s_w"]) - float(exp["arc_mm"]))
              if exp.get("arc_mm") is not None else None)
        dx = (abs(float(st["xtip_w"]) - float(exp["xtip_w"]))
              if exp.get("xtip_w") is not None else None)
        dtip = None
        if exp.get("tip_pos_mm") is not None:
            dtip = float(np.linalg.norm(
                np.asarray(st["tip_w"], float)
                - np.asarray(exp["tip_pos_mm"], float)))
        bad = []
        if da is not None and da > 0.05:
            bad.append("arc")
        if dx is not None and dx > 0.10:
            bad.append("xtip")
        if dtip is not None and dtip > 0.10:
            bad.append("tip")
        if not bad:
            return None
        return {"step": int(step), "arc_err_mm": da, "xtip_err_mm": dx,
                "tip_err_mm": dtip, "fields": bad,
                "expected": exp,
                "actual": {"arc_mm": float(st["s_w"]),
                           "xtip_w": float(st["xtip_w"]),
                           "tip_pos_mm": list(map(float, st["tip_w"]))}}

    def _prefix_stop(self, why: str, detail: dict) -> Dict:
        self.stop_reason = why
        self._prefix_violation = detail
        try:
            (self._outdir / "research_prefix_mismatch.json").write_text(
                json.dumps(detail, ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception:
            pass
        self._ev({"event": "prefix_mismatch", "why": why, **(detail or {})})
        return {"action": None,
                "log": {"mode": "stopped_prefix_mismatch",
                        "stop_reason": why},
                "stop": why}

    def _begin_handover(self, st: Dict) -> None:
        self._handover_step = int(st.get("control_step", self._handover_step))
        # 决策层状态清零：M1/M2 从同一物理状态、同一干净决策状态开始
        self.j2 = None
        self.jr = None
        self.prac = None
        self.script = []
        self.ego = None
        self.recovering = False
        self.stop_reason = None
        self.j2_done = {n: False for n in self.j2_names}
        self._hist_by = {}
        self._clear_streak = {}
        self._clear_streak_step = {}
        self._rec_cum = {"steps": 0, "retract_mm": 0.0, "roll_rad": 0.0,
                         "cath_roll_rad": 0.0, "trials": 0, "recoveries": 0,
                         "wire_retract_mm": 0.0, "cath_retract_mm": 0.0,
                         "wire_roll_rad": 0.0, "cath_roll_total_rad": 0.0,
                         "support_steps": 0, "junction_steps": {},
                         "junction_roll_rad": {}, "junction_retract_mm": {}}
        self._accounted_step = None
        self.budget = RetryBudget(self.lim)
        self._m2 = None
        self._m2_guidance = {}
        self._m3 = None
        self._step_idx = max(int(getattr(self, "_step_idx", -1)),
                             int(self._prefix_n))
        self._base_phase_rad = 0.0
        self._base_phase_cmd = 0.0
        self._phase_source = "command"
        rot = _finite_or_none(st.get("rot_w_actual"))
        self._rot_ref = rot
        self._confirm_step = {}
        self._entry_frames = {}
        self._entry_frame_step = {}
        self._v3_cath_plan = None
        self._v3_cath_done = 0.0
        self._v3_sustained_streak = 0
        self._last_st = st
        self._last_control_step = int(self._handover_step)
        engaged = self._handover_engage_competitor(st)
        self._ev({"event": "research_handover",
                  "control_step": self._handover_step,
                  "s_w": float(st["s_w"]), "xtip_w": float(st["xtip_w"]),
                  "depth": (self._cur_entry or {}).get("depth_target_mm"),
                  "competitors": (self._cur_entry or {}).get("competitors"),
                  "prefix_n": self._prefix_n,
                  "engaged_junction": engaged,
                  "mode": self.mode})

    def _handover_engage_competitor(self, st: Dict) -> Optional[str]:
        """B 类初始状态：接管时尖端已在竞争支内，必须在该分岔继续恢复。

        真实反例（离线复现）：b116/B 接管时 s_w=78.963 > J2.arc=78.628，
        PracticalController 只准备“前方”分岔，于是跳过 J2 去 prep J3，
        竞争支捕获从未进入恢复状态机。这里在接管时显式启动同一 `_j2` 状态机
        （不是第二套控制器），相位从 hold 开始，第一步就会因竞争支未清空
        转入 release。
        """
        es = self._cur_entry or {}
        name = es.get("junction")
        if not name or es.get("state") != "entered_competitor":
            return None
        comps = es.get("competitors") or {}
        depths = [_finite_or_none(v.get("depth_mm"))
                  for v in comps.values()]
        known = [d for d in depths if d is not None]
        best = max(known) if known else None
        if best is None or float(best) < float(self.rec["sib_enter_depth_mm"]):
            return None
        arc = None
        for n, a in self.junctions:
            if n == name:
                arc = float(a)
                break
        if arc is None:
            return None
        s_w = float(st["s_w"])
        if not (arc - 3.0 <= s_w <= arc + 3.5):
            return None
        self._j2_start(name, st, "takeover")
        if self.j2 is None:
            return None
        self.j2["phase"] = "hold"
        self.j2["left"] = 1
        self.j2["handover_recovery"] = True
        self.j2["handover_competitor_depth"] = float(best)
        self._ev({"event": "handover_engage_competitor", "junction": name,
                  "s_w": s_w, "arc": arc, "competitor_depth": float(best),
                  "target_depth": es.get("depth_target_mm"),
                  "mode": self.mode})
        return str(name)

    def _observe_prefix(self, st: Dict, cs: int) -> None:
        """前缀阶段只更新观测/进入监测，不运行任何决策逻辑（F08）。"""
        self._last_control_step = int(cs)
        self._last_st = st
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
        self._j2_tip.append(tip.copy())
        if len(self._j2_tip) > 5:
            self._j2_tip = self._j2_tip[-5:]

    def step(self, st: Dict) -> Dict:
        if not self._handover_done:
            cs = int(st.get("control_step", -1))
            if cs <= self._prefix_n:
                act = self._prefix_actions.get(cs)
                if act is None:
                    return self._prefix_stop(
                        "prefix_action_missing", {"step": cs})
                bad = self._prefix_state_check(
                    st, cs, self._prefix_before.get(cs))
                if bad is not None:
                    return self._prefix_stop("prefix_mismatch", bad)
                self._observe_prefix(st, cs)
                v = [float(x) for x in np.asarray(act, float).reshape(-1)]
                return {"action": np.asarray(act, float).reshape(2, 2),
                        "log": {"mode": "prefix_replay",
                                "prefix_step": int(cs),
                                "v_cmd_wire": v[0], "omega_cmd_wire": v[1],
                                "v_cmd_cath": v[2], "omega_cmd_cath": v[3]}}
            # 接管前最后校验
            bad = self._prefix_state_check(
                st, self._handover_step,
                self._prefix.get("handover_expected"))
            if bad is not None:
                return self._prefix_stop("prefix_handover_mismatch", bad)
            self._begin_handover(st)
            self._handover_done = True
        self._last_control_step = int(st.get("control_step",
                                             self._last_control_step))
        self._last_st = st
        # D33：基端相位优先采用真实旋转反馈；命令积分仅作交叉验证。
        rot = _finite_or_none(st.get("rot_w_actual"))
        if rot is not None and self._rot_ref is not None:
            self._phase_source = "actual"
            self._base_phase_rad = float(rot) - float(self._rot_ref)
        else:
            self._phase_source = "command"
        out = super().step(st)
        self._account_unified_recovery(out)
        if out.get("action") is not None:
            v_w, w_w, _v_c, _w_c = _flat_action(out["action"])
            self._base_phase_cmd += float(w_w) * float(
                self.roll_sign) * float(self.step_dt)
            if self._phase_source != "actual":
                self._base_phase_rad = float(self._base_phase_cmd)
        return out

    # ------------------------------------------------------------------
    # D35 统一预算：所有恢复动作在四维动作执行前检查并分项记账
    # ------------------------------------------------------------------
    def _j2_action(self, st: Dict, v_w: float, w_w: float, v_c: float,
                   tag: str, extra: Optional[Dict] = None) -> Dict:
        j = self.j2
        if j is None:
            return super()._j2_action(st, v_w, w_w, v_c, tag, extra)
        dt = float(self.step_dt)
        name = str(j.get("name"))
        d_ret = (max(-float(v_w), 0.0) + max(-float(v_c), 0.0)) * dt
        d_roll = abs(float(w_w)) * dt
        d_cath_roll = d_roll if str(self.actuator) == "both" else 0.0
        d_steps = 1
        cum = self._rec_cum
        lim_ret = float(self.rec["max_cum_retract_mm"])
        lim_roll = float(self.rec["max_cum_roll_rad"])
        lim_steps = int(self.rec["max_cum_recovery_steps"])
        lim_j = int(self.rec.get("max_junction_recovery_steps", lim_steps))
        jsteps = int((cum.get("junction_steps") or {}).get(name, 0))
        why = None
        if float(cum["retract_mm"]) + d_ret > lim_ret:
            why = f"recovery_budget_retract_exhausted:{name}"
        elif float(cum["roll_rad"]) + d_roll > lim_roll:
            why = f"recovery_budget_roll_exhausted:{name}"
        elif int(cum["steps"]) + d_steps > lim_steps:
            why = f"recovery_budget_steps_exhausted:{name}"
        elif jsteps + d_steps > lim_j:
            why = f"recovery_budget_junction_steps_exhausted:{name}"
        if why is not None:
            try:
                js = self._j2_state(st, name)
            except Exception:
                js = {"s_w": st.get("s_w")}
            self._ev({"event": "v3_budget_precheck_stop", "junction": name,
                      "why": why, "planned": {"v_w": float(v_w),
                                               "w_w": float(w_w),
                                               "v_c": float(v_c),
                                               "tag": tag},
                      "cum": dict(cum)})
            return self._stop_j2(st, js, why)
        out = super()._j2_action(st, v_w, w_w, v_c, tag, extra)
        if out.get("action") is None:
            return out
        cum["wire_retract_mm"] = float(cum.get("wire_retract_mm", 0.0)) \
            + max(-float(v_w), 0.0) * dt
        cum["cath_retract_mm"] = float(cum.get("cath_retract_mm", 0.0)) \
            + max(-float(v_c), 0.0) * dt
        cum["wire_roll_rad"] = float(cum.get("wire_roll_rad", 0.0)) + d_roll
        cum["cath_roll_total_rad"] = float(
            cum.get("cath_roll_total_rad", 0.0)) + d_cath_roll
        jsteps_map = cum.setdefault("junction_steps", {})
        jsteps_map[name] = jsteps + 1
        jroll = cum.setdefault("junction_roll_rad", {})
        jroll[name] = float(jroll.get(name, 0.0)) + d_roll
        jret = cum.setdefault("junction_retract_mm", {})
        jret[name] = float(jret.get(name, 0.0)) + d_ret
        if str(tag).startswith("m2r_support"):
            cum["support_steps"] = int(cum.get("support_steps", 0)) + 1
        self._accounted_step = self._step_idx
        return out

    def _account_action(self, action) -> None:
        v_w, w_w, v_c, w_c = _flat_action(action)
        dt = float(self.step_dt)
        if v_w < 0:
            self._rec_cum["retract_mm"] += abs(v_w) * dt
            self._rec_cum["wire_retract_mm"] += abs(v_w) * dt
        if v_c < 0:
            self._rec_cum["retract_mm"] += abs(v_c) * dt
            self._rec_cum["cath_retract_mm"] += abs(v_c) * dt
        self._rec_cum["roll_rad"] += abs(w_w) * dt
        self._rec_cum["wire_roll_rad"] += abs(w_w) * dt
        if str(self.actuator) == "both":
            self._rec_cum["cath_roll_rad"] += abs(w_c) * dt
            self._rec_cum["cath_roll_total_rad"] += abs(w_c) * dt
        self._rec_cum["steps"] += 1
        if self.j2 is not None:
            name = str(self.j2.get("name"))
            m = self._rec_cum.setdefault("junction_steps", {})
            m[name] = int(m.get(name, 0)) + 1

    def _account_unified_recovery(self, out: Dict) -> None:
        if out.get("action") is None:
            return
        if self._accounted_step == self._step_idx:
            return
        mode = str((out.get("log") or {}).get("mode") or "")
        if not mode.startswith(("recover", "jr", "ego", "script", "stall",
                                "endgame")):
            return
        self._account_action(out["action"])
        self._accounted_step = self._step_idx

    # ------------------------------------------------------------------
    # M1-1 出口清空：滞回 + 多帧 + 完整性 + 拓扑
    # ------------------------------------------------------------------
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

    def _exit_topology(self, name: str) -> Tuple[bool, Optional[str], str]:
        mon = self.mons.get(name)
        comps = set(str(x) for x in (mon.competitors if mon else []))
        near = self._nearest_branch()
        if near is None:
            return False, None, "nearest_branch_missing"
        if near in comps:
            return False, near, "nearest_is_competitor"
        return True, near, "ok"

    def _competitors_clear(self, name: str) -> Tuple[bool, Dict]:
        ok, info = super()._competitors_clear(name)
        es = self._cur_entry or {}
        if not bool(es.get("observation_complete", False)):
            ok = False
            info["why"] = "observation_incomplete"
        if (not self._v3_compat_v2
                and bool(self.rec.get("v3_exit_require_topology", True))):
            topo, near, tw = self._exit_topology(name)
            info["nearest_branch"] = near
            info["topology_why"] = tw
            if not topo:
                ok = False
                if info.get("why") in (None, "", "cleared"):
                    info["why"] = tw
        if self._clear_streak_step.get(name) != self._step_idx:
            prev = int(self._clear_streak.get(name, 0))
            self._clear_streak[name] = prev + 1 if ok else 0
            self._clear_streak_step[name] = int(self._step_idx)
        need = int(self.rec["sib_exit_frames"])
        streak = int(self._clear_streak.get(name, 0))
        info["exit_streak"] = streak
        info["exit_need"] = need
        if ok and streak < need:
            ok = False
            info["why"] = "exit_confirmation_pending"
        return bool(ok), info

    def _forward_permission(self, name: str) -> Tuple[bool, Dict]:
        """D37：前向推进的统一门控 = 安全 + 观测完整 + 未被竞争支真实捕获。

        与离线认证一致：竞争支“捕获”必须同时满足深度与距离优势；
        仅投影深度越过口部（b22 第 384 步 b41=0.45 mm、dS≫dT）不是捕获。
        """
        es = self._cur_entry or {}
        st = self._last_st or {}
        info = {"junction": name, "why": "", "sib_depth": None,
                "nearest": None}
        if not bool(st.get("safety_ok", False)):
            info["why"] = "safety_not_ok"
            return False, info
        if not bool(es.get("observation_complete", False)):
            info["why"] = "observation_incomplete"
            return False, info
        cap, cap_name, cap_why = self._competitor_captured(es)
        comps = es.get("competitors") or {}
        known = [ _finite_or_none(v.get("depth_mm"))
                  for v in comps.values()]
        known = [x for x in known if x is not None]
        info["sib_depth"] = max(known) if known else None
        info["nearest"] = self._nearest_branch()
        info["captured"] = bool(cap)
        info["competitor"] = cap_name
        info["capture_why"] = cap_why
        if cap:
            info["why"] = "competitor_captured"
            return False, info
        info["why"] = "not_captured"
        return True, info

    def _outlets_clear(self, name: str) -> Tuple[bool, Dict]:
        ok, info = super()._outlets_clear(name)
        es = self._cur_entry or {}
        if not bool(es.get("observation_complete", False)):
            ok = False
            info["why"] = "observation_incomplete"
        return bool(ok), info

    # ------------------------------------------------------------------
    # M1-4 口部受阻盲区
    # ------------------------------------------------------------------
    def _push_hist(self, name: str, obs: Dict) -> None:
        super()._push_hist(name, obs)
        h = self._hist_by.get(name) or []
        if h:
            h[-1].update({"radius": obs.get("radius"),
                          "inside": obs.get("inside"),
                          "obs_complete": (self._cur_entry or {}).get(
                              "observation_complete")})

    def _jam_now(self, name: str) -> bool:
        if super()._jam_now(name):
            return True
        cfg = (self.jx_cfg.get(name, self.j2p)
               if hasattr(self, "jx_cfg") else self.j2p)
        h = self._hist_by.get(name) or []
        w = int(cfg["jam_win"])
        if len(h) < w + 1:
            return False
        h0, cur = h[-(w + 1)], h[-1]
        fed = (cur["xtip_w"] - h0["xtip_w"]) >= float(cfg["jam_feed_mm"])
        if not fed:
            return False
        if (cur["s_w"] - h0["s_w"]) > float(cfg["jam_gain_mm"]):
            return False
        if cur.get("obs_complete") is False:
            return False
        dep = _finite_or_none(cur.get("depth"))
        dT = _finite_or_none(cur.get("d_target"))
        rad = _finite_or_none(cur.get("radius"))
        arc = None
        for n, a in self.junctions:
            if n == name:
                arc = float(a)
                break
        if dep is None or dT is None or rad is None or arc is None:
            return False
        # 口部偏心卡滞：已有少量目标深度但远低于 jam_min_depth，
        # 尖端中心在走廊外（dT−R ≥ slack），且已在口部前后窗口内。
        if not (float(self.rec["jam_mouth_min_depth_mm"]) <= float(dep)
                < float(cfg["jam_min_depth"])):
            return False
        if float(dT) - float(rad) < float(self.rec["jam_mouth_slack_mm"]):
            return False
        if not (arc - float(self.rec["jam_mouth_back_mm"])
                <= cur["s_w"] <= arc + float(self.rec["jam_mouth_fwd_mm"])):
            return False
        self._ev({"event": "jam_mouth_detected", "junction": name,
                  "s_w": cur["s_w"], "depth": dep, "d_target": dT,
                  "radius": rad, "feed_mm": cur["xtip_w"] - h0["xtip_w"],
                  "gain_mm": cur["s_w"] - h0["s_w"]})
        return True

    # ------------------------------------------------------------------
    # D34 / D37 统一进入确认：同一物理观测只计数一次，缺失观测 fail closed
    # ------------------------------------------------------------------
    def _entry_observation_ok(self, st: Dict, js: Dict) -> Tuple[bool, str]:
        es = self._cur_entry or {}
        if not bool(st.get("safety_ok", False)):
            return False, "safety_not_ok"
        if (not self._v3_compat_v2
                and bool(self.rec.get("v3_entry_require_complete", True))
                and not bool(es.get("observation_complete", False))):
            return False, "observation_incomplete"
        if js.get("state") == "entered_competitor":
            return False, "in_competitor"
        dep = _finite_or_none(js.get("depth"))
        if dep is None:
            return False, "depth_missing"
        if float(dep) < float(self.rec["enter_depth"]):
            return False, "depth_below_enter"
        if not (bool(js.get("inside")) or self._deep_entry_ok(js)):
            return False, "not_inside_or_deep"
        return True, "ok"

    def _entry_confirm(self, st: Dict, js: Dict) -> int:
        j = self.j2
        if j is None:
            return 0
        name = str(j.get("name"))
        if int(self._entry_frame_step.get(name, -999)) == int(self._step_idx):
            # 同一观测只计数一次；父类 approach/approach2/enter 的直接
            # entry_ok 自增不再参与本计数（D34）。
            return int(self._entry_frames.get(name, 0))
        ok, why = self._entry_observation_ok(st, js)
        prev = int(self._entry_frames.get(name, 0))
        n = prev + 1 if ok else 0
        self._entry_frames[name] = n
        self._entry_frame_step[name] = int(self._step_idx)
        self._confirm_step[name] = int(self._step_idx)
        self._ev({"event": "entry_confirm_frame", "junction": name,
                  "frame_index": int(n), "need": int(self.rec["enter_steps"]),
                  "ok": bool(ok), "why": why,
                  "s_w": js.get("s_w"), "depth": js.get("depth"),
                  "inside": js.get("inside"),
                  "d_target": js.get("d_target"),
                  "d_sib": js.get("d_sib"),
                  "observation_complete": bool(
                      (self._cur_entry or {}).get("observation_complete",
                                                  False))})
        return int(n)

    def _j2_success(self, st: Dict, js: Dict) -> Dict:
        n = self._entry_confirm(st, js)
        need = int(self.rec["enter_steps"])
        if n < need:
            j = self.j2
            if j is not None:
                j["phase"] = "enter"
                j["entry_ok"] = int(n)
                j["left"] = int(self.rec["enter_budget"])
                self._ev({"event": "entry_confirmation_pending",
                          "junction": j["name"], "s_w": js.get("s_w"),
                          "depth": js.get("depth"), "confirm_frames": int(n),
                          "need": int(need)})
                return self._j2_action(st, 0.0, 0.0, 0.0, "entry_pending")
        self._v3_sustained_streak = 0
        if self._m2 is not None:
            self._m2 = None
        self._ev({"event": "target_entry_confirmed", "junction": (
            None if self.j2 is None else self.j2.get("name")),
            "confirm_frames": int(n), "need": int(need),
            "depth": js.get("depth"), "s_w": js.get("s_w"),
            # D37：进入确认 ≠ 持续恢复成功；持续推进由独立判据给出。
            "sustained_recovery": False})
        return super()._j2_success(st, js)

    def _j2_step(self, st: Dict) -> Dict:
        self._last_st = st
        j = self.j2
        if j is not None:
            j["_last_phase"] = str(j.get("phase"))
            j["_last_st"] = None
            if str(j.get("phase", "")).startswith("m2_"):
                return self._m2_step(st)
            phase = str(j.get("phase"))
            if phase in ("approach", "enter"):
                js = self._j2_state(st, j["name"])
                if self._v3_compat_v2:
                    cap, _n, _why = self._competitor_captured(
                        self._cur_entry)
                else:
                    allow, _pinfo = self._forward_permission(j["name"])
                    cap = not allow
                if cap:
                    # M1-2：竞争支真实捕获（深度 + 距离优势）时不得继续推进
                    self._ev({"event": "phase_gate_competitor",
                              "junction": j["name"],
                              "phase": phase,
                              "s_w": js.get("s_w"),
                              "depth": js.get("depth"),
                              "sib_depth": js.get("sib_depth")})
                    return self._enter_release(
                        st, js, f"{phase}_competitor_not_clear")
            if phase == "approach2" and not self._v3_compat_v2:
                # D37：前向推进只被“真实捕获”阻断；深度单独越口不阻断。
                allow, pinfo = self._forward_permission(j["name"])
                if not allow:
                    js = self._j2_state(st, j["name"])
                    self._ev({"event": "phase_gate_forward_denied",
                              "junction": j["name"], "phase": phase,
                              "why": pinfo.get("why"),
                              "sib_depth": pinfo.get("sib_depth"),
                              "nearest": pinfo.get("nearest"),
                              "captured": pinfo.get("captured")})
                    return self._enter_release(
                        st, js, f"approach2_{pinfo.get('why')}")
                # 复制父类 approach2 的动作语义，但用“真实捕获”替代
                # “竞争支深度清空”作为前向权限（父类 clear 门控会把
                # b22 第 384 步的目标支真实推进误判为竞争支未退出）。
                return self._v3_approach2_step(st, j)
            if (phase == "push" and not self._v3_compat_v2
                    and self._v3_push_perm):
                # E1b：push 相位与 approach2 使用同一前向权限；
                # 退出仍走 release 的严格门控（深度 + 3 帧 + 拓扑）。
                return self._v3_push_step(st, j)
            if phase in ("approach", "enter"):
                # D34：每个真实观测只在此处计数一次；不依赖父类在成功阈值
                # 时才触发的 _j2_success，也不读取父类的 entry_ok。
                js = self._j2_state(st, j["name"])
                n = self._entry_confirm(st, js)
                if n >= int(self.rec["enter_steps"]):
                    return self._j2_success(st, js)
        return super()._j2_step(st)

    def _v3_approach2_step(self, st: Dict, j: Dict) -> Dict:
        """父类 approach2 的同语义实现，仅替换竞争支门控。"""
        js = self._j2_state(st, j["name"])
        dep = _finite_or_none(js.get("depth"))
        dT = _finite_or_none(js.get("d_target"))
        if dep is not None and float(dep) > float(j.get("max_depth") or 0.0):
            j["max_depth"] = float(dep)
        ah = j.setdefault("adv_hist", [])
        ah.append((float(js.get("s_w") or 0.0), float(dep or 0.0)))
        if len(ah) > 8:
            j["adv_hist"] = ah[-8:]
        if self._wrong_entry_now(js):
            j["wrong_entry"] = True
            return self._enter_release(st, js, "approach2_wrong_entry")
        j["left"] = int(j["left"]) - 1
        d_j = float(j["arc"]) - float(js["s_w"])
        v = (float(self.rec["approach2_v"]) if d_j > 1.5
             else float(self.rec["approach2_v_near"]))
        v_c = self._cath_follow(
            st, v, float(j.get("approach_expo", self.j2p["expo_target"])))
        n = self._entry_confirm(st, js)
        if n >= int(self.rec["enter_steps"]):
            return self._j2_success(st, js)
        if self._jam_now(j["name"]):
            self._ev({"event": "jam_detected_2", "junction": j["name"],
                      "s_w": js.get("s_w"), "depth": dep, "d_target": dT})
            return self._enter_release(st, js, "approach2_jam")
        if int(j["left"]) <= 0:
            j["trial"] = int(j["trial"]) + 1
            self._rec_cum["trials"] += 1
            if int(j["trial"]) > int(self.rec["roll_max"]) or int(
                    j.get("reapproach", 0)) >= int(self.rec["reapproach_max"]):
                return self._stop_j2(st, js,
                                     f"j2_search_exhausted:{j['name']}")
            return self._next_attempt(st, js, "approach2_timeout")
        return self._j2_action(st, v, 0.0, v_c, "approach2")

    def _v3_push_step(self, st: Dict, j: Dict) -> Dict:
        """E1b：父类 push 的同语义实现，只替换竞争支门控。

        父类 push 用 `_competitors_clear` 判定，会把“目标支内真实推进、竞争支
        仅投影深度越口”误判为竞争支未退出并强制回撤（b137 第 189 步：目标
        深度 0.984、b48 深度 0.475，但 dT=0.911 < dS=1.440，最近分支非竞争支）。
        此实现与 approach2/enter 共用 `_forward_permission`：只有安全异常、
        观测不完整或**真实捕获**（深度≥0.50 且 dS<dT−0.05）才阻断推进。
        退出仍由 release 的严格门控认证，本函数不改变任何退出条件。
        """
        js = self._j2_state(st, j["name"])
        dep = _finite_or_none(js.get("depth"))
        if dep is not None and float(dep) > float(j.get("max_depth") or 0.0):
            j["max_depth"] = float(dep)
        ah = j.setdefault("adv_hist", [])
        ah.append((float(js.get("s_w") or 0.0), float(dep or 0.0)))
        if len(ah) > 8:
            j["adv_hist"] = ah[-8:]
        bstop = self._budget_stop(j["name"], "")
        if bstop is not None:
            return self._stop_j2(st, js, bstop)
        allow, pinfo = self._forward_permission(j["name"])
        if not allow:
            self._ev({"event": "push_forward_denied", "junction": j["name"],
                      "why": pinfo.get("why"), "s_w": js.get("s_w"),
                      "depth": dep, "sib_depth": pinfo.get("sib_depth"),
                      "nearest": pinfo.get("nearest"),
                      "captured": pinfo.get("captured")})
            return self._enter_release(st, js, f"push_{pinfo.get('why')}")
        j["left"] = int(j["left"]) - 1
        v = float(self.rec["push_v"])
        if (j.get("probe") is False and j.get("anchor") is not None
                and dep is not None):
            if (float(dep) - float(j["anchor"]["depth"] or 0.0)) < 0.03 \
                    and int(j["left"]) <= 2:
                j["left"] = 0
        if self._wrong_entry_now(js) and dep is not None and float(dep) < 0.3:
            return self._enter_release(st, js, "push_wrong_entry")
        if int(j["left"]) <= 0:
            j["phase"] = "eval"
            j["left"] = 1
        return self._j2_action(st, v, 0.0, 0.0,
                               "probe_push" if j.get("probe") else "push")

    # ------------------------------------------------------------------
    # M1-6 无进展相位语义
    # ------------------------------------------------------------------
    def _account_progress(self, j: Dict) -> int:
        phase = str(j.get("_last_phase") or j.get("phase") or "")
        if phase in ("release", "deep_retract"):
            cls = "exit"
        elif phase in ("roll", "approach2", "enter", "m2_roll", "m2_push",
                       "m2_eval"):
            cls = "reestablish"
        else:
            cls = "push"
        by = j.setdefault("no_progress_by_phase", {"push": 0, "exit": 0,
                                                   "reestablish": 0})
        best = float(j.get("max_depth") or 0.0)
        last = float(j.get("last_best_depth") or 0.0)
        if best - last >= 0.20:
            by["push"] = 0
            by["exit"] = 0
            by["reestablish"] = 0
        elif cls == "push":
            by["push"] = int(by.get("push", 0)) + 1
        elif cls == "exit":
            by["exit"] = int(by.get("exit", 0)) + 1
        else:
            by["reestablish"] = int(by.get("reestablish", 0)) + 1
        j["last_best_depth"] = best
        j["no_progress"] = int(by["push"])
        self._ev({"event": "progress_account", "junction": j.get("name"),
                  "phase_class": cls, "by_phase": dict(by),
                  "max_depth": best, "s_w": j.get("_last_s_w")})
        return int(by["push"])

    def _j2_state(self, st: Dict, name: str) -> Dict:
        out = super()._j2_state(st, name)
        if self.j2 is not None:
            self.j2["_last_s_w"] = float(st.get("s_w", 0.0))
        return out

    # ------------------------------------------------------------------
    # M2 hooks（M1 中为空）
    # ------------------------------------------------------------------
    def _m2_step(self, st: Dict) -> Dict:
        j = self.j2
        js = self._j2_state(st, j["name"])
        return super()._j2_step(st)

    def _m2_enabled(self) -> bool:
        return False


class M2RController(ResearchController):
    """M2-R：绝对相位有限搜索 + 完整步数试探 + 严格评价。

    修复 F01–F07：
    - F01：不使用动作记忆，候选只会被真实执行或因预算/相位无变化而显式记录；
    - F02：候选为目标绝对相位（相对释放后参考相位），最后一步执行剩余角度；
    - F03：试探推进严格执行 `m2r_push_steps` 步；
    - F05：只记录同一纯滚转动作前后的方向变化与有符号实际滚转量，
      不混入历史累计滚转或后续推进；
    - F06：先检查安全/完整性/竞争支，再区分 approach / transport / entry；
    - F07：滚转、回撤、步数在动作前裁剪，预算硬约束。
    """

    MODE = "M2R"

    def __init__(self, *args, **kw):
        self._last_st_for_m2 = None
        self._m2r_support_i = 0
        super().__init__(*args, **kw)
        self.rec.update(M2R_DEFAULTS)
        if self._v3_compat_v2:
            # E0 对照：恢复 v2 的绝对相位顺序与出口阈值
            self.rec["m2r_phases_deg"] = [0.0, 30.0, -30.0, 60.0, -60.0,
                                          90.0, -90.0]
            self.rec["sib_exit_depth_mm"] = 0.40
        self.rec_effective["recovery"] = dict(self.rec)
        self._write_manifest()

    # ------------------------------------------------------------------
    def _m2r_phase_order(self):
        if self._m2r_flip:
            phases = [float(x) for x in self.rec.get(
                "m2r_flip_phases_deg") or []]
        else:
            phases = [float(x) for x in self.rec["m2r_phases_deg"]]
        return phases

    def _target_dir_error(self, st: Dict, name: str) -> Optional[float]:
        g = self._j2_geom(name)
        desired = np.asarray(g.T[0], float) if g is not None else None
        axis = st.get("axis")
        bend = st.get("bend")
        if desired is None or axis is None or bend is None:
            return None
        try:
            return self.roll_error(axis, bend, desired)
        except Exception:
            return None

    def _m2r_candidates(self, st: Dict, js: Dict) -> list:
        return [{"theta_deg": float(p),
                 "target_phase_rad": float(math.radians(p))}
                for p in self._m2r_phase_order()]

    def _target_lookahead(self, name: str, depth, lookahead_mm: float):
        g = self._j2_geom(name)
        if g is None or depth is None:
            return None
        s = min(float(g.length), float(depth) + float(lookahead_mm))
        try:
            i = int(np.searchsorted(g.s, s)) - 1
            i = max(0, min(i, len(g.P) - 2))
            t = (s - float(g.s[i])) / max(float(g.s[i + 1] - g.s[i]), 1e-9)
            return np.asarray(g.P[i] + t * (g.P[i + 1] - g.P[i]), float)
        except Exception:
            return None

    def _m2r_new(self, st: Dict, js: Dict) -> Dict:
        j = self.j2
        name = j["name"]
        ref = float(self._base_phase_rad)
        return {
            "junction": name, "i": -1, "phase": "roll",
            "cands": self._m2r_candidates(st, js),
            "ref_phase": ref, "ref_phase_source": self._phase_source,
            "roll_rad": 0.0, "left": 0,
            "planned_delta": 0.0, "omega": 0.0,
            "anchor": None, "err0": self._target_dir_error(st, name),
            "post_roll_err": None, "g_local": None,
            "post_roll_pending": False, "cand": None,
            "attempted": 0, "completed": 0, "skipped_noop": 0,
            "evaluated": 0, "accepted": 0, "clipped": 0, "interrupted": 0,
            "resume": False, "cycles": 0, "budget_exhausted": False,
            "look0": self._target_lookahead(
                name, js.get("depth"), float(self.rec["m2r_lookahead_mm"])),
            "last": None, "support_verified": [], "accepted_candidate": None,
        }

    def _m2r_delta(self, target_phase_rad: float) -> float:
        d = float(target_phase_rad) - (
            float(self._base_phase_rad) - float(self._m2["ref_phase"]))
        return float((d + math.pi) % (2.0 * math.pi) - math.pi)

    def _m2r_anchor(self, st: Dict, js: Dict) -> Dict:
        look0 = self._target_lookahead(
            self.j2["name"] if self.j2 else "",
            js.get("depth"), float(self.rec["m2r_lookahead_mm"]))
        d_look0 = None
        try:
            if look0 is not None and st.get("tip_w") is not None:
                d_look0 = float(np.linalg.norm(
                    np.asarray(st["tip_w"], float)
                    - np.asarray(look0, float)))
        except Exception:
            d_look0 = None
        return {"depth": js.get("depth"), "d_target": js.get("d_target"),
                "d_sib": js.get("d_sib"), "s_w": js.get("s_w"),
                "xtip_w": js.get("xtip_w"), "expo": js.get("expo"),
                "look0": look0, "d_look0": d_look0}

    def _m2r_prepare_roll(self, st: Dict, js: Dict,
                          advance: bool = True) -> Optional[Dict]:
        m = self._m2
        if m is None:
            return None
        if advance:
            m["i"] = int(m["i"]) + 1
        elif int(m["i"]) < 0:
            m["i"] = 0
        omega = float(self.rec["m2r_roll_omega"])
        min_phase = float(self.rec["m2r_min_phase_rad"])
        while int(m["i"]) < len(m["cands"]):
            c = m["cands"][int(m["i"])]
            delta = self._m2r_delta(c["target_phase_rad"])
            current_phase = float(self._base_phase_rad - m["ref_phase"])
            if abs(delta) < min_phase and abs(c["theta_deg"]) <= 1e-9:
                # 0° 候选 = 纯推进基线：不产生零滚转步
                m["planned_delta"] = 0.0
                m["left"] = int(self.rec["m2r_push_steps"])
                m["phase"] = "push"
                m["post_roll_pending"] = False
                m["anchor"] = self._m2r_anchor(st, js)
                m["err0"] = self._target_dir_error(st, m["junction"])
                m["cand"] = {
                    "index": int(m["i"]), "theta_deg": 0.0,
                    "target_phase_rad": float(c["target_phase_rad"]),
                    "planned_delta": 0.0, "planned_steps": 0,
                    "planned_target_phase_rad": float(c["target_phase_rad"]),
                    "phase_at_begin_rad": current_phase,
                    "phase_source": self._phase_source,
                    "clipped": False, "pure_push": True,
                    "began_step": int(self._step_idx),
                    "base_rot_at_begin": _finite_or_none(
                        st.get("rot_w_actual")),
                    "status": "started",
                }
                m["attempted"] = int(m["attempted"]) + 1
                j = self.j2
                j["phase"] = "m2r_push"
                j["left"] = int(m["left"])
                self._ev({"event": "m2r_candidate_begin",
                          "junction": m["junction"],
                          "candidate": int(m["i"]),
                          "theta_deg": 0.0, "target_phase_rad": 0.0,
                          "current_phase_rad": current_phase,
                          "phase_source": self._phase_source,
                          "delta_rad": 0.0, "steps": 0,
                          "pure_push": True,
                          "s_w": js.get("s_w"), "depth": js.get("depth")})
                return c
            if abs(delta) < min_phase and abs(c["theta_deg"]) > 1e-9:
                # 目标相位与当前相位相同：这是零动作，不是“已验证无效”
                m["skipped_noop"] = int(m["skipped_noop"]) + 1
                self._ev({"event": "m2r_candidate_noop_phase",
                          "junction": m["junction"],
                          "candidate": int(m["i"]),
                          "theta_deg": float(c["theta_deg"]),
                          "delta_rad": float(delta),
                          "status": "noop",
                          "reason": "target_phase_equals_current"})
                m["i"] = int(m["i"]) + 1
                continue
            remaining = float(self.rec["m2r_max_roll_rad"]) - float(
                m["roll_rad"])
            if remaining <= min_phase:
                m["budget_exhausted"] = True
                return None
            clipped = False
            planned = float(delta)
            if abs(delta) > remaining:
                planned = math.copysign(remaining, delta)
                clipped = True
            m["planned_delta"] = float(planned)
            m["left"] = max(1, int(math.ceil(
                abs(planned) / max(omega * self.step_dt, 1e-9))))
            m["omega"] = omega
            m["phase"] = "roll"
            m["post_roll_pending"] = False
            m["anchor"] = self._m2r_anchor(st, js)
            m["err0"] = self._target_dir_error(st, m["junction"])
            m["cand"] = {
                "index": int(m["i"]), "theta_deg": float(c["theta_deg"]),
                "target_phase_rad": float(c["target_phase_rad"]),
                "planned_delta": float(planned),
                "planned_steps": int(m["left"]),
                "planned_target_phase_rad": float(
                    current_phase + planned),
                "phase_at_begin_rad": current_phase,
                "phase_source": self._phase_source,
                "clipped": bool(clipped), "pure_push": False,
                "began_step": int(self._step_idx),
                "base_rot_at_begin": _finite_or_none(
                    st.get("rot_w_actual")),
                "candidate_roll_rad": 0.0,
                "candidate_roll_cmd_rad": 0.0,
                "status": ("clipped" if clipped else "started"),
            }
            if clipped:
                m["clipped"] = int(m.get("clipped", 0)) + 1
            m["attempted"] = int(m["attempted"]) + 1
            j = self.j2
            j["phase"] = "m2r_roll"
            j["left"] = int(m["left"])
            self._ev({"event": "m2r_candidate_begin",
                      "junction": m["junction"],
                      "candidate": int(m["i"]),
                      "theta_deg": float(c["theta_deg"]),
                      "target_phase_rad": float(c["target_phase_rad"]),
                      "current_phase_rad": current_phase,
                      "phase_source": self._phase_source,
                      "delta_rad": float(planned),
                      "delta_unclipped_rad": float(delta),
                      "steps": int(m["left"]),
                      "clipped": bool(clipped),
                      "status": ("clipped" if clipped else "started"),
                      "s_w": js.get("s_w"), "depth": js.get("depth")})
            return c
        return None

    def _m2r_enter_release(self, st: Dict, js: Dict, why: str) -> Dict:
        j = self.j2
        if j is None:
            return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_no_j2")
        if float(self._rec_cum["retract_mm"]) >= float(
                self.rec["max_cum_retract_mm"]) - 0.20:
            return self._stop_j2(
                st, js, f"recovery_budget_retract_exhausted:{j['name']}")
        if int(self._rec_cum["steps"]) >= int(
                self.rec["max_cum_recovery_steps"]) - 1:
            return self._stop_j2(
                st, js, f"recovery_budget_steps_exhausted:{j['name']}")
        if self._m2 is not None:
            self._m2["resume"] = True
            c = self._m2.get("cand") or {}
            if c.get("status") in ("started", "roll_complete",
                                    "roll_complete_clipped"):
                c["status"] = "interrupted"
                self._m2["interrupted"] = int(
                    self._m2.get("interrupted", 0)) + 1
                self._ev({"event": "m2r_candidate_interrupted",
                          "junction": j["name"],
                          "candidate": int(self._m2.get("i", -1)),
                          "theta_deg": c.get("theta_deg"),
                          "reason": why,
                          "planned_delta": c.get("planned_delta"),
                          "executed_roll_rad": c.get(
                              "candidate_actual_roll_rad")})
        return self._enter_release(st, js, why)

    def _enter_release(self, st: Dict, js: Dict, why: str,
                       force_deep: bool = False) -> Dict:
        # D37 控制权：M2 接受候选后仍保留所有权；任何回撤都不静默退回基类搜索
        if (self._m2 is not None and not self._v3_compat_v2
                and bool(self.rec.get("v3_retain_m2_after_accept", True))):
            self._m2["resume"] = True
            self._ev({"event": "m2r_ownership_retained",
                      "junction": None if self.j2 is None else self.j2.get(
                          "name"),
                      "why": why,
                      "m2_phase": self._m2.get("phase"),
                      "accepted_candidate": self._m2.get(
                          "accepted_candidate")})
        return super()._enter_release(st, js, why, force_deep=force_deep)

    def _release_step(self, st: Dict, js: Dict, comp_ok: bool,
                      cinfo: Dict) -> Dict:
        # F07：回撤动作前裁剪，避免最后一层回撤越过累计预算
        need = abs(float(self.rec["deep_retract_v"])) * float(self.step_dt)
        if float(self.rec["max_cum_retract_mm"]) - float(
                self._rec_cum["retract_mm"]) < need:
            return self._stop_j2(
                st, js, f"recovery_budget_retract_exhausted:{self.j2['name']}")
        return super()._release_step(st, js, comp_ok, cinfo)

    # ------------------------------------------------------------------
    def _m2r_post_roll(self, st: Dict, js: Dict) -> None:
        """D31：用最后一步滚转动作之后的第一帧观测计算局部滚转响应。"""
        m = self._m2
        c = m.get("cand") or {}
        post = self._target_dir_error(st, m["junction"])
        err0 = m.get("err0")
        m["post_roll_err"] = post
        m["post_roll_pending"] = False
        actual_rot = _finite_or_none(st.get("rot_w_actual"))
        rot_begin = _finite_or_none(c.get("base_rot_at_begin"))
        rot_delta = (None if actual_rot is None or rot_begin is None
                     else float(actual_rot) - float(rot_begin))
        cand_roll = float(c.get("candidate_actual_roll_rad") or 0.0)
        cand_roll_signed = float(c.get("candidate_roll_signed_rad") or 0.0)
        m["g_local"] = None
        wrapped = None
        if post is not None and err0 is not None:
            wrapped = _wrap_angle(float(post) - float(err0))
            if abs(cand_roll_signed) > 1e-6:
                m["g_local"] = float(wrapped) / float(cand_roll_signed)
        c["status"] = ("roll_complete_clipped" if c.get("clipped")
                       else "roll_complete")
        self._ev({"event": "m2r_roll_response", "junction": m["junction"],
                  "candidate": int(m.get("i", -1)),
                  "theta_deg": c.get("theta_deg"),
                  "err_before_rad": err0, "err_after_rad": post,
                  "err_wrapped_delta_rad": wrapped,
                  "candidate_actual_roll_rad": cand_roll,
                  "candidate_signed_roll_rad": cand_roll_signed,
                  "candidate_commanded_roll_rad": c.get(
                      "candidate_roll_cmd_rad"),
                  "actual_base_rotation_rad": actual_rot,
                  "candidate_actual_base_rotation_delta_rad": rot_delta,
                  "g_local": m.get("g_local"),
                  "phase_source": self._phase_source,
                  "roll_cum_rad": float(m.get("roll_rad", 0.0))})

    def _m2r_step(self, st: Dict) -> Dict:
        self._last_st = st
        j = self.j2
        if j is None:
            return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_no_j2")
        js = self._j2_state(st, j["name"])
        if int(self._rec_cum["steps"]) >= int(
                self.rec["max_cum_recovery_steps"]) - 1:
            return self._stop_j2(
                st, js, f"recovery_budget_steps_exhausted:{j['name']}")
        if self._m2 is None:
            self._m2 = self._m2r_new(st, js)
        m = self._m2
        phase = str(m.get("phase"))
        if str(j.get("phase", "")) == "m2r_support" or phase == "support":
            return self._m2r_support_step(st, js)
        if phase == "exhausted":
            hook = self._m2r_exhausted(st, js)
            if hook is not None:
                return hook
            why = ("m2r_roll_budget_exhausted" if m.get("budget_exhausted")
                   else "m2r_search_exhausted")
            return self._stop_j2(st, js, f"{why}:{j['name']}")
        comp_ok, cinfo = self._competitors_clear(j["name"])

        # D31：滚转结束后的第一帧观测 → 计算本候选局部响应
        if m.get("post_roll_pending"):
            self._m2r_post_roll(st, js)

        if phase == "roll":
            if not bool(st.get("safety_ok")):
                return self._stop_j2(
                    st, js, f"m2r_safety_not_ok:{j['name']}")
            if not comp_ok:
                self._ev({"event": "m2r_roll_blocked_not_clear",
                          "junction": j["name"], "why": cinfo.get("why"),
                          "sib_depth": cinfo.get("sib_depth"),
                          "nearest": cinfo.get("nearest_branch")})
                return self._m2r_enter_release(
                    st, js, "m2r_roll_not_clear")
            left = int(m.get("left", 0))
            remaining = self._m2r_delta(
                float(m["cands"][int(m["i"])]["target_phase_rad"]))
            tol = float(self.rec["m2r_phase_reach_tol_rad"])
            if left <= 0 or abs(remaining) <= tol:
                m["cand"]["status"] = (
                    "roll_reached" if abs(remaining) <= tol else "roll_done")
                m["phase"] = "push"
                m["left"] = int(self.rec["m2r_push_steps"])
                m["post_roll_pending"] = True
                j["phase"] = "m2r_push"
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_roll_settle")
            omega = float(m["omega"])
            if left <= 1 or abs(remaining) <= omega * self.step_dt * 0.75:
                w_phys = remaining / max(self.step_dt, 1e-9)
            else:
                w_phys = math.copysign(omega, remaining)
            w_phys = float(np.clip(w_phys, -omega, omega))
            allowed = float(self.rec["m2r_max_roll_rad"]) - float(
                m["roll_rad"])
            if allowed <= float(self.rec["m2r_min_phase_rad"]):
                m["budget_exhausted"] = True
                m["phase"] = "exhausted"
                self._ev({"event": "m2r_candidate_interrupted",
                          "junction": j["name"],
                          "candidate": int(m["i"]),
                          "reason": "roll_budget_exhausted",
                          "planned_delta": m.get("planned_delta"),
                          "executed_roll_rad": m.get("roll_rad")})
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_roll_budget")
            if abs(w_phys) * self.step_dt > allowed:
                w_phys = math.copysign(
                    allowed / max(self.step_dt, 1e-9), w_phys)
            sign = float(self.roll_sign) if abs(self.roll_sign) > 1e-9 else 1.0
            w_cmd = w_phys / sign
            m["left"] = left - 1
            m["roll_rad"] = float(m["roll_rad"]) + abs(
                w_phys * self.step_dt)
            c = m.get("cand") or {}
            c["candidate_actual_roll_rad"] = float(
                c.get("candidate_actual_roll_rad", 0.0)) + abs(
                    w_phys * self.step_dt)
            c["candidate_roll_signed_rad"] = float(
                c.get("candidate_roll_signed_rad", 0.0)) + float(
                    w_phys * self.step_dt)
            c["candidate_roll_cmd_rad"] = float(
                c.get("candidate_roll_cmd_rad", 0.0)) + abs(
                    w_cmd * self.step_dt)
            j["left"] = int(m["left"])
            if m["left"] <= 0:
                m["phase"] = "push"
                m["left"] = int(self.rec["m2r_push_steps"])
                m["post_roll_pending"] = True
                j["phase"] = "m2r_push"
            return self._j2_action(
                st, 0.0, float(w_cmd), 0.0, "m2r_roll",
                {"m2r_candidate": int(m["i"]),
                 "m2r_phase_rad": float(
                     self._base_phase_rad - m["ref_phase"]),
                 "m2r_phase_source": self._phase_source,
                 "m2r_roll_rad": float(m["roll_rad"]),
                 "m2r_candidate_roll_rad": float(
                     c.get("candidate_actual_roll_rad", 0.0))})

        if phase == "push":
            if int(self._rec_cum["steps"]) >= int(
                    self.rec["max_cum_recovery_steps"]) - 1:
                return self._stop_j2(
                    st, js, f"recovery_budget_steps_exhausted:{j['name']}")
            if not bool(st.get("safety_ok")):
                return self._stop_j2(
                    st, js, f"m2r_safety_not_ok:{j['name']}")
            if self._v3_compat_v2:
                allow = bool(comp_ok)
                pinfo = cinfo
            else:
                allow, pinfo = self._forward_permission(j["name"])
            if not allow:
                self._ev({"event": "m2r_push_blocked",
                          "junction": j["name"],
                          "why": pinfo.get("why"),
                          "sib_depth": pinfo.get("sib_depth"),
                          "captured": pinfo.get("captured")})
                return self._m2r_enter_release(
                    st, js, f"m2r_push_{pinfo.get('why')}")
            plan = self._v3_cath_plan
            if plan is not None and int(plan.get("left", 0)) <= 0:
                self._ev({"event": "v3_cath_plan_end",
                          "kind": plan.get("kind"),
                          "v": float(plan.get("v", 0.0)),
                          "planned_mm": float(plan.get("planned_mm", 0.0)),
                          "commanded_mm": float(self._v3_cath_done),
                          "junction": j["name"]})
                self._v3_cath_plan = None
                plan = None
            if plan is not None and int(plan.get("left", 0)) > 0:
                plan["left"] = int(plan["left"]) - 1
                self._v3_cath_done = float(self._v3_cath_done) + abs(
                    float(plan["v"])) * self.step_dt
                return self._j2_action(
                    st, 0.0, 0.0, float(plan["v"]), "m2r_cath_adjust",
                    {"m2r_cath_mode": plan.get("kind"),
                     "m2r_cath_left": int(plan["left"])})
            left = int(m.get("left", 0))
            if left <= 0:
                m["phase"] = "eval"
                j["phase"] = "m2r_eval"
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_push_done")
            m["left"] = left - 1
            j["left"] = int(m["left"])
            v = float(self.rec["m2r_push_v"])
            cath_mode = str(self._v3_cfg.get("cath_mode") or "follow")
            if self._v3_slow_push and cath_mode == "hold":
                v_c = 0.0
            else:
                v_c = self._cath_follow(
                    st, v, float(j.get("approach_expo",
                                       self.j2p["expo_target"])))
            return self._j2_action(st, v, 0.0, v_c, "m2r_push",
                                   {"m2r_push_left": int(m["left"])})

        # eval
        return self._m2r_eval(st, js)

    # ------------------------------------------------------------------
    def _m2r_make_cath_plan(self) -> None:
        mode = str(self._v3_cfg.get("cath_mode") or "")
        if mode not in ("retract", "advance"):
            return
        if self._v3_cath_plan is not None or float(self._v3_cath_done) > 0.0:
            return
        delta = abs(float(self._v3_cfg.get("cath_delta_mm", 0.0)))
        v = float(self._v3_cfg.get("cath_v",
                                   -1.0 if mode == "retract" else 1.0))
        steps = max(1, int(math.ceil(
            delta / max(abs(v) * self.step_dt, 1e-9))))
        self._v3_cath_plan = {"kind": mode, "v": v, "left": steps,
                              "planned_mm": delta}
        self._ev({"event": "v3_cath_plan_begin", "kind": mode, "v": v,
                  "steps": steps, "planned_mm": delta,
                  "junction": None if self.j2 is None else self.j2.get("name")})

    def _m2r_eval(self, st: Dict, js: Dict) -> Dict:
        j = self.j2
        m = self._m2
        a = m.get("anchor") or {}
        c = m.get("cand") or {}
        dep = _finite_or_none(js.get("depth"))
        dT = _finite_or_none(js.get("d_target"))
        dS = _finite_or_none(js.get("d_sib"))
        s_w = _finite_or_none(js.get("s_w"))
        d_depth = (float(dep) - float(a["depth"])
                   if dep is not None and a.get("depth") is not None else None)
        d_s = (float(s_w) - float(a["s_w"])
               if s_w is not None and a.get("s_w") is not None else None)
        d_t = (float(dT) - float(a["d_target"])
               if dT is not None and a.get("d_target") is not None else None)
        d_sib = (float(dS) - float(a["d_sib"])
                 if dS is not None and a.get("d_sib") is not None else None)
        es = self._cur_entry or {}
        complete = bool(es.get("observation_complete", False))
        safe = bool(st.get("safety_ok"))
        cap, cap_name, cap_why = self._competitor_captured(es)
        m["evaluated"] = int(m.get("evaluated", 0)) + 1
        n_entry = int(self._entry_frames.get(str(j["name"]), 0))
        need = int(self.rec["enter_steps"])
        # D37 判定优先级：安全 → 观测完整 → 竞争支捕获 → 进入 → 趋近
        if not safe:
            verdict = "unsafe"
        elif not complete:
            verdict = "incomplete"
        elif cap:
            verdict = "competitor"
        else:
            n_entry = self._entry_confirm(st, js)
            if n_entry >= need:
                verdict = "enter"
            elif (d_depth is not None
                  and float(d_depth) >= float(self.rec["m2r_accept_depth_mm"])
                  and (d_t is None or float(d_t) <= 0.05)
                  and self._m2r_accept_extra(st, js, m)):
                verdict = "approach"
            elif d_s is not None and float(d_s) >= float(
                    self.rec["m2r_accept_arc_mm"]):
                verdict = "transport_only"
            else:
                verdict = "reject"
        c["verdict"] = verdict
        c["eval_step"] = int(self._step_idx)
        c["d_depth_mm"] = d_depth
        c["d_arc_mm"] = d_s
        c["d_target_mm"] = d_t
        c["d_sib_mm"] = d_sib
        c["phase_at_eval_rad"] = float(
            self._base_phase_rad - m["ref_phase"])
        c["eval_depth"] = dep
        c["eval_d_target"] = dT
        c["eval_d_sib"] = dS
        m["last"] = {"verdict": verdict, "d_depth": d_depth, "d_s": d_s,
                     "d_target": d_t, "d_sib": d_sib,
                     "candidate": int(m["i"])}
        self._ev({"event": "m2r_candidate_eval", "junction": j["name"],
                  "candidate": int(m["i"]),
                  "theta_deg": (None if m["i"] < 0 else float(
                      m["cands"][int(m["i"])]["theta_deg"])),
                  "candidate_status": c.get("status"),
                  "clipped": bool(c.get("clipped")),
                  "planned_delta_rad": c.get("planned_delta"),
                  "planned_target_phase_rad": c.get(
                      "planned_target_phase_rad"),
                  "phase_at_begin_rad": c.get("phase_at_begin_rad"),
                  "phase_at_eval_rad": c.get("phase_at_eval_rad"),
                  "phase_complete": bool(
                      not c.get("clipped")
                      and c.get("status") not in ("interrupted",)),
                  "base_phase_cmd_rad": float(self._base_phase_cmd),
                  "base_phase_actual_rad": float(self._base_phase_rad),
                  "candidate_actual_roll_rad": c.get(
                      "candidate_actual_roll_rad"),
                  "candidate_commanded_roll_rad": c.get(
                      "candidate_roll_cmd_rad"),
                  "phase_source": c.get("phase_source"),
                  "s_w": s_w, "depth": dep, "d_target": dT, "d_sib": dS,
                  "d_depth": d_depth, "d_s": d_s, "d_d_target": d_t,
                  "d_d_sib": d_sib, "verdict": verdict,
                  "safe": safe, "observation_complete": complete,
                  "competitor_captured": bool(cap),
                  "competitor": cap_name, "competitor_why": cap_why,
                  "entry_frames": int(n_entry),
                  "roll_rad": float(m.get("roll_rad", 0.0)),
                  "roll_cum_search_rad": float(m.get("roll_rad", 0.0)),
                  "post_roll_err": m.get("post_roll_err"),
                  "g_local": m.get("g_local"),
                  "attempted": int(m.get("attempted", 0)),
                  "evaluated": int(m.get("evaluated", 0)),
                  "accepted": int(m.get("accepted", 0)),
                  "clipped_count": int(m.get("clipped", 0)),
                  "interrupted": int(m.get("interrupted", 0)),
                  "noop": int(m.get("skipped_noop", 0)),
                  "rec_cum": dict(self._rec_cum)})
        if verdict == "enter":
            m["accepted"] = int(m.get("accepted", 0)) + 1
            m["accepted_candidate"] = int(m["i"])
            self._m2 = None
            return self._j2_success(st, js)
        if verdict == "competitor":
            m["resume"] = True
            return self._m2r_enter_release(
                st, js, "m2r_candidate_competitor")
        if verdict == "unsafe":
            return self._stop_j2(st, js, f"m2r_safety_not_ok:{j['name']}")
        if verdict == "incomplete":
            return self._stop_j2(
                st, js, f"m2r_observation_incomplete:{j['name']}")
        if verdict == "approach":
            m["accepted"] = int(m.get("accepted", 0)) + 1
            m["accepted_candidate"] = int(m["i"])
            if (self._v3_slow_push
                    and abs(float(c.get("theta_deg") or 0.0)) <= 1e-9
                    and int(m.get("slow_push_used", 0)) < int(
                        self.rec.get("v3_slow_push_budget_steps", 24))):
                cycle = int(self.rec.get("v3_slow_push_cycle_steps", 3))
                m["slow_push_used"] = int(m.get("slow_push_used", 0)) + cycle
                m["phase"] = "push"
                m["left"] = cycle
                m["anchor"] = self._m2r_anchor(st, js)
                m["post_roll_pending"] = False
                self._m2r_make_cath_plan()
                j["phase"] = "m2r_push"
                j["left"] = cycle
                self._ev({"event": "m2r_slow_push_continue",
                          "junction": j["name"],
                          "candidate": int(m["i"]),
                          "used_steps": int(m["slow_push_used"]),
                          "budget_steps": int(self.rec.get(
                              "v3_slow_push_budget_steps", 24)),
                          "depth": dep, "d_depth": d_depth,
                          "cath_plan": None if self._v3_cath_plan is None
                          else dict(self._v3_cath_plan)})
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_slow_push")
            if (bool(self.rec.get("v3_retain_m2_after_accept", True))
                    and not self._v3_compat_v2):
                m["phase"] = "approach_accepted"
                m["resume"] = False
            else:
                self._m2 = None
            j["phase"] = "approach2"
            j["left"] = int(self.rec["approach2_steps"])
            j["reapproach"] = int(j.get("reapproach", 0)) + 1
            j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                           "s_w": s_w, "xtip_w": js.get("xtip_w"),
                           "sib_depth": js.get("sib_depth")}
            self._ev({"event": "m2r_candidate_accepted",
                      "junction": j["name"],
                      "candidate": int(m["i"]),
                      "theta_deg": c.get("theta_deg"),
                      "d_depth": d_depth, "d_s": d_s,
                      "m2_retained": self._m2 is not None})
            return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_accept")
        if verdict == "transport_only":
            m["transport_only"] = int(m.get("transport_only", 0)) + 1
        nxt = self._m2r_prepare_roll(st, js, advance=True)
        if nxt is not None:
            return self._j2_action(st, 0.0, 0.0, 0.0,
                                   "m2r_next_candidate")
        m["phase"] = "exhausted"
        hook = self._m2r_exhausted(st, js)
        if hook is not None:
            return hook
        why = ("m2r_roll_budget_exhausted" if m.get("budget_exhausted")
               else "m2r_search_exhausted")
        return self._stop_j2(st, js, f"{why}:{j['name']}")

    def _m2r_accept_extra(self, st: Dict, js: Dict, m: Dict) -> bool:
        return True

    def _m2r_exhausted(self, st: Dict, js: Dict) -> Optional[Dict]:
        return None

    def _m2r_support_step(self, st: Dict, js: Optional[Dict] = None) -> Dict:
        if js is None:
            js = self._j2_state(st, self.j2["name"])
        return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_support_unknown")

    # ------------------------------------------------------------------
    def _after_release(self, j: Dict, tdep, js: Dict, s_w: float) -> None:
        if self._m2 is not None and self._m2.get("resume"):
            self._m2["resume"] = False
            c0 = self._m2.get("cand") or {}
            retry_same = bool(c0.get("status") == "interrupted")
            self._ev({"event": "m2r_resume_after_release",
                      "junction": j.get("name"),
                      "retry_same_candidate": retry_same,
                      "candidate": int(self._m2.get("i", -1)),
                      "target_depth": tdep, "s_w": s_w})
            c = self._m2r_prepare_roll(
                getattr(self, "_last_st_for_m2", None) or {}, js,
                advance=not retry_same)
            if c is not None:
                return
            self._m2["phase"] = "exhausted"
            j["phase"] = "m2r_exhausted"
            return
        super()._after_release(j, tdep, js, s_w)

    def _next_attempt(self, st: Dict, js: Dict, why: str) -> Dict:
        if self._m2 is None:
            self._m2 = self._m2r_new(st, js)
            c = self._m2r_prepare_roll(st, js, advance=False)
        else:
            c = self._m2r_prepare_roll(st, js, advance=True)
        if c is not None:
            return self._j2_action(st, 0.0, 0.0, 0.0,
                                   "m2r_start_candidate")
        self._m2["phase"] = "exhausted"
        hook = self._m2r_exhausted(st, js)
        if hook is not None:
            return hook
        why2 = ("m2r_roll_budget_exhausted"
                if self._m2.get("budget_exhausted")
                else "m2r_search_exhausted")
        return self._stop_j2(st, js, f"{why2}:{self.j2['name']}")

    def _j2_step(self, st: Dict) -> Dict:
        self._last_st_for_m2 = st
        if self.j2 is not None and str(
                self.j2.get("phase", "")).startswith("m2r_"):
            return self._m2r_step(st)
        return super()._j2_step(st)


class M2RGeometry(M2RController):
    """M2-R-geometry：绝对相位候选按目标前瞻点/距离优势排序与接受。"""

    MODE = "M2R_GEOMETRY"

    def _m2r_candidates(self, st: Dict, js: Dict) -> list:
        cands = super()._m2r_candidates(st, js)
        err = self._target_dir_error(st, js.get("name") or (
            self.j2["name"] if self.j2 else ""))
        if err is None:
            return cands
        pred = float(np.clip(math.degrees(-float(err)), -90.0, 90.0))
        return sorted(cands, key=lambda c: (
            abs(float(c["theta_deg"]) - pred), float(c["theta_deg"])))

    def _m2r_accept_extra(self, st: Dict, js: Dict, m: Dict) -> bool:
        """D32：目标/竞争支距离优势按**变化方向**判定。

        d_target / d_sib 是尖端到目标支/竞争支中心线的距离；优势定义为
        `d_sib - d_target`（越大表示越靠近目标支）。接受条件：
        - 优势不得比候选开始时变差超过 lead；
        - 目标支距离不得变差超过 lead；
        - 目标前瞻点距离必须真实减小（0° 纯推进候选也必须有 d_look0）。
        """
        dT = _finite_or_none(js.get("d_target"))
        dS = _finite_or_none(js.get("d_sib"))
        a = m.get("anchor") or {}
        dT0 = _finite_or_none(a.get("d_target"))
        dS0 = _finite_or_none(a.get("d_sib"))
        if dT is None or dS is None or dT0 is None or dS0 is None:
            return False
        lead = float(self.rec["m2r_geom_adv_lead_mm"])
        adv0 = float(dS0) - float(dT0)
        adv1 = float(dS) - float(dT)
        if adv1 < adv0 - lead:
            return False
        if float(dT) - float(dT0) > lead:
            return False
        look1 = self._target_lookahead(
            m["junction"], js.get("depth"),
            float(self.rec["m2r_lookahead_mm"]))
        d0 = a.get("d_look0")
        if look1 is None or d0 is None or st.get("tip_w") is None:
            return False
        try:
            d1 = float(np.linalg.norm(
                np.asarray(st["tip_w"], float) - np.asarray(look1, float)))
            return bool(float(d1) <= float(d0)
                        - float(self.rec["m2r_geom_lead_mm"]))
        except Exception:
            return False


class M2RSupport(M2RController):
    """M2-R-support：完整候选失败后，有限、可验证的轴向支撑调整。"""

    MODE = "M2R_SUPPORT"

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self._m2r_support_i = 0

    def _m2r_exhausted(self, st: Dict, js: Dict) -> Optional[Dict]:
        targets = list(self.rec["m2r_support_targets"])
        while int(self._m2r_support_i) < len(targets):
            plan = dict(targets[int(self._m2r_support_i)])
            self._m2r_support_i = int(self._m2r_support_i) + 1
            expo = _finite_or_none(js.get("expo"))
            if expo is None:
                self._ev({"event": "m2r_support_unavailable",
                          "junction": self.j2["name"],
                          "reason": "exposure_missing"})
                continue
            self._m3 = {
                "plan": plan, "i": int(self._m2r_support_i) - 1,
                "left": int(plan["steps"]), "expo0": float(expo),
                "target_expo": float(expo) + float(plan["delta_expo_mm"]),
                "achieved": None, "verified": False,
                # D36：支撑认证所需的真实状态（全部为已有观测量）
                "xtip_w0": _finite_or_none(js.get("xtip_w")),
                "xtip_c0": _finite_or_none(js.get("xtip_c")),
                "tip_w0": (None if st.get("tip_w") is None
                           else np.asarray(st["tip_w"], float).copy()),
                "tip_c0": (None if st.get("tip_c") is None
                           else np.asarray(st["tip_c"], float).copy()),
                "s_c0": _finite_or_none(st.get("s_c")),
                "chord0": _finite_or_none(st.get("spatial")),
                "expo_target_delta": float(plan["delta_expo_mm"]),
            }
            self._ev({"event": "m2r_support_begin",
                      "junction": self.j2["name"],
                      "support": int(self._m3["i"]),
                      "kind": plan.get("kind"),
                      "v_c": float(plan["v_c"]),
                      "steps": int(plan["steps"]),
                      "expo_before_mm": float(expo),
                      "expo_target_mm": float(self._m3["target_expo"])})
            self.j2["phase"] = "m2r_support"
            return self._m2r_support_step(st, js)
        return None

    def _m2r_support_step(self, st: Dict, js: Optional[Dict] = None) -> Dict:
        if js is None:
            js = self._j2_state(st, self.j2["name"])
        j = self.j2
        m = self._m3
        if m is None:
            return self._j2_action(st, 0.0, 0.0, 0.0,
                                   "m2r_support_done")
        left = int(m.get("left", 0))
        if left <= 0:
            expo1 = _finite_or_none(js.get("expo"))
            expo0 = float(m["expo0"])
            target = float(m["target_expo"]) - expo0
            achieved = (None if expo1 is None else float(expo1) - expo0)
            target_err = (None if achieved is None
                          else float(achieved) - float(target))
            xtip_w1 = _finite_or_none(js.get("xtip_w"))
            xtip_c1 = _finite_or_none(js.get("xtip_c"))
            tip_c1 = (None if st.get("tip_c") is None
                      else np.asarray(st["tip_c"], float).copy())
            s_c1 = _finite_or_none(st.get("s_c"))
            chord1 = _finite_or_none(st.get("spatial"))
            v_c = float(m["plan"]["v_c"])
            d_cath = (None if (xtip_c1 is None or m.get("xtip_c0") is None)
                      else float(xtip_c1) - float(m["xtip_c0"]))
            d_wire = (None if (xtip_w1 is None or m.get("xtip_w0") is None)
                      else float(xtip_w1) - float(m["xtip_w0"]))
            d_s_c = (None if (s_c1 is None or m.get("s_c0") is None)
                     else float(s_c1) - float(m["s_c0"]))
            d_chord = (None if (chord1 is None or m.get("chord0") is None)
                       else float(chord1) - float(m["chord0"]))
            d_tip_c = None
            if tip_c1 is not None and m.get("tip_c0") is not None:
                d_tip_c = float(np.linalg.norm(
                    tip_c1 - np.asarray(m["tip_c0"], float)))
            min_ach = float(self.rec["m2r_support_min_achieved_mm"])
            tol = float(self.rec["m2r_support_target_tol_mm"])
            dir_min = float(self.rec["m2r_support_min_direction_mm"])
            cath_min = float(self.rec["m2r_support_cath_min_mm"])
            chord_min = float(self.rec["m2r_support_chord_min_mm"])

            def _sgn(x):
                return 0.0 if x is None or abs(float(x)) < 1e-9 else math.copysign(
                    1.0, float(x))

            direction_ok = bool(achieved is not None
                                and _sgn(achieved) == _sgn(target)
                                and abs(float(achieved)) >= min_ach)
            error_ok = bool(target_err is not None
                            and abs(float(target_err)) <= tol)
            cath_ok = bool(d_cath is not None
                           and _sgn(d_cath) == _sgn(v_c)
                           and abs(float(d_cath)) >= cath_min)
            sc_ok = bool(d_s_c is not None
                         and _sgn(d_s_c) == _sgn(v_c)
                         and abs(float(d_s_c)) >= 0.5 * cath_min)
            chord_ok = bool(d_chord is not None
                            and _sgn(d_chord) == _sgn(target)
                            and abs(float(d_chord)) >= chord_min)
            tip_ok = bool(d_tip_c is not None and d_tip_c >= 0.5 * cath_min)
            ok = bool(direction_ok and error_ok and cath_ok and sc_ok
                      and chord_ok and tip_ok)
            m["achieved"] = achieved
            m["verified"] = ok
            self._ev({"event": "m2r_support_end",
                      "junction": j["name"], "support": int(m["i"]),
                      "kind": m["plan"].get("kind"),
                      "expo_before_mm": expo0,
                      "expo_after_mm": expo1,
                      "achieved_mm": achieved, "target_mm": target,
                      "target_error_mm": target_err,
                      "direction_ok": direction_ok, "error_ok": error_ok,
                      "cath_axial_mm": d_cath, "cath_ok": cath_ok,
                      "catheter_arc_delta_mm": d_s_c, "catheter_arc_ok": sc_ok,
                      "free_chord_before_mm": m.get("chord0"),
                      "free_chord_after_mm": chord1,
                      "free_chord_delta_mm": d_chord, "chord_ok": chord_ok,
                      "catheter_tip_displacement_mm": d_tip_c,
                      "tip_ok": tip_ok, "wire_material_mm": d_wire,
                      "verified": ok,
                      "checks": {"direction": direction_ok,
                                 "target_error": error_ok,
                                 "cath_axial": cath_ok,
                                 "cath_arc": sc_ok,
                                 "free_chord": chord_ok,
                                 "tip_motion": tip_ok}})
            self._m3 = None
            if not ok:
                # D36：方向相反/误差过大/几何无响应均不得认证为已达成
                hook = self._m2r_exhausted(st, js)
                if hook is not None:
                    return hook
                return self._stop_j2(
                    st, js, f"m2r_support_unverified:{j['name']}")
            # 支撑后以缩小的绝对相位候选重启 M2-R
            self._m2 = self._m2r_new(st, js)
            phases = [float(x) for x in self.rec["m2r_support_phases_deg"]]
            self._m2["cands"] = [
                {"theta_deg": p, "target_phase_rad": math.radians(p)}
                for p in phases]
            c = self._m2r_prepare_roll(st, js, advance=False)
            if c is not None:
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_support_retry")
            hook = self._m2r_exhausted(st, js)
            if hook is not None:
                return hook
            return self._stop_j2(st, js,
                                 f"m2r_support_exhausted:{j['name']}")
        m["left"] = left - 1
        j["left"] = int(m["left"])
        return self._j2_action(
            st, 0.0, 0.0, float(m["plan"]["v_c"]), "m2r_support",
            {"m2r_support": int(m["i"]), "m2r_support_left": int(m["left"])})


def make_controller_class(mode: str):
    m = str(mode).upper()
    if m in ("M1",):
        return ResearchController
    if m in ("M2", "M2R", "M2R_FLIP", "M2_R", "M2_R_FLIP"):
        return M2RController
    if m in ("M3", "M2R_SUPPORT", "M2_R_SUPPORT"):
        return M2RSupport
    if m in ("M2R_GEOMETRY", "M2_R_GEOMETRY"):
        return M2RGeometry
    raise SystemExit(f"未知研究模式: {mode}")
