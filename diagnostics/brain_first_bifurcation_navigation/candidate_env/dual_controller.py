"""Round 4：双器械（导丝 + 微导管）低复杂度规则控制器。

设计边界（与任务书一致）：
- 全程只输出每台器械的 (基端进给速度, 基端滚转角速度)，不修改任何物理状态；
- 导丝决策复用 Round 3 已修正的 `RuleController`（推进窗口/材料锚点/ds 语义不变），
  但把它的“单导丝回撤恢复”关闭（`max_recoveries=0`），改为双器械干预协议；
- 导管只做“适度跟进”：按材料伸出量（xtip_w - xtip_c）维持 5–10 mm 的目标，
  并受当前管腔安全裕量、空间尖端距离与最小裸露段约束；导管不滚转；
- 受阻后的干预严格分阶段：观察 → 有限导管跟进 → 保持 → 导丝试探推进 → 评估；
  若仍失败且存在明确方向调整依据，才执行一次有限导丝局部滚转并单独评价；
- 不允许在同一恢复动作里同时改变导管平移、导丝平移和滚转（便于因果解释）。

本模块不读写 SOFA，只依赖调用方提供的测量值。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional

import numpy as np

from controller import RuleController


@dataclass
class DualConfig:
    # ---------------- 正常跟进（运行前冻结） ----------------
    exposure_target_mm: float = 8.0        # 材料裸露段目标（5–10 mm 区间的中点）
    exposure_deadband_mm: float = 1.0
    min_exposed_mm: float = 2.0            # 材料裸露段下限（低于此值导管停止）
    min_spatial_exposed_mm: float = 0.75   # 两尖端空间距离硬下限（只作安全停）
    cath_follow_gain: float = 2.0          # 1/s：按材料伸出量误差跟随导丝指令速度
    v_cath_max: float = 12.0               # 导管正常跟进速度上限 mm/s
    cath_radius_mm: float = 0.25           # 导管外半径（冻结 0.50 mm 外径）
    cath_clearance_margin_mm: float = 0.10  # 管腔半径需 >= 导管半径 + 该裕量
    cath_lookahead_mm: float = 3.0
    hold_catheter: bool = False            # True：正常阶段保持导管基端不动（分叉进入阶段）

    # ---------------- 受阻干预（有限预算） ----------------
    max_interventions: int = 2
    observe_steps: int = 2                  # A：停止导丝进给，有限观察
    cath_intervention_v: float = 4.0        # B：一次有限导管跟进
    cath_intervention_advance_mm: float = 4.0
    cath_intervention_target_exposure_mm: float = 3.0
    hold_steps: int = 2                     # C：保持两器械基端输入
    trial_steps: int = 3                    # D：与历史受阻窗口可比较的试探推进
    trial_v: float = 3.0                    # 3 步 * 0.132 s * 3 mm/s = 1.188 mm 材料
    min_gain_mm: float = 0.05               # 试探推进的弧长增量下限
    # ---------------- 有限局部方向调整（与子分支引导区分） ----------------
    local_roll_step_rad: float = 0.25
    local_roll_steps: int = 2
    local_roll_budget_rad: float = 0.50
    local_roll_angle_min_deg: float = 45.0  # 明确方向调整依据：尖端切向与局部路径夹角


class DualRuleController:
    """导丝先行、导管适度跟进 + 分阶段受阻干预。"""

    def __init__(self, wire_ctrl: RuleController, tracker_w, tracker_c,
                 cfg: Optional[DualConfig] = None, ref_length: float = 1e9,
                 step_dt: float = 0.132):
        self.wire = wire_ctrl
        self.tw = tracker_w
        self.tc = tracker_c
        self.cfg = cfg or DualConfig()
        self.ref_length = float(ref_length)
        self.step_dt = float(step_dt)
        # 干预状态
        self.stage: Optional[str] = None
        self.stage_left = 0
        self.intervention_index = 0
        self.cur: Optional[Dict] = None
        self.interventions: List[Dict] = []
        self.cath_events: List[Dict] = []
        self.local_roll_used = 0.0
        self.stop_reason: Optional[str] = None
        # 累计指令量（导丝/导管分开、按阶段分开）
        self.cmd_roll_wire = 0.0
        self.cmd_roll_cath = 0.0
        self.cmd_roll_by_stage: Dict[str, float] = {}
        self.cmd_trans_wire = 0.0
        self.cmd_trans_cath = 0.0
        # 测量记忆（两器械各自）
        self._last_s_w: Optional[float] = None
        self._last_s_c: Optional[float] = None
        self._last_xtip_w: Optional[float] = None
        self._last_xtip_c: Optional[float] = None
        self._ds_w = 0.0
        self._ds_c = 0.0
        self.d_xw = 0.0
        self.d_xc = 0.0
        self._cath_follow_remaining_mm = 0.0
        self._cath_follow_blocked = 0
        # Round 5：阶段结束状态必须在**该阶段最后一条动作真实执行之后**记录，
        # 不能在发出该动作的决策时刻提前写入。
        self._pending_end: Optional[str] = None

    # ------------------------------------------------------------------
    @staticmethod
    def _unit(v):
        n = float(np.linalg.norm(v))
        if n < 1e-12:
            return None
        return np.asarray(v, float) / n

    def _count(self, stage: str, omega_w: float, omega_c: float,
               v_w: float, v_c: float) -> None:
        dt = self.step_dt
        self.cmd_roll_wire += abs(float(omega_w)) * dt
        self.cmd_roll_cath += abs(float(omega_c)) * dt
        self.cmd_roll_by_stage[stage] = (self.cmd_roll_by_stage.get(stage, 0.0)
                                         + abs(float(omega_w)) * dt
                                         + abs(float(omega_c)) * dt)
        self.cmd_trans_wire += abs(float(v_w)) * dt
        self.cmd_trans_cath += abs(float(v_c)) * dt

    # ------------------------------------------------------------------
    def _cath_gate(self, xtip_w: float, xtip_c: float, s_c: float,
                   clearance: Dict, vessel_clearance_at,
                   spatial_dist: Optional[float], target_exposure: float,
                   v_max: float, v_wire_cmd: float = 0.0):
        """导管能否继续跟进；返回 (v_cmd, 原因字典)。

        跟随律（简单比例律）：v_c = v_wire_cmd + kp·(材料伸出量 - 目标)，
        再受 v_max、最小裸露段与安全门限制。这样导管能在导丝持续前进时
        稳定维持在目标裸露段，而不是只在误差超限时才动。
        """
        cfg = self.cfg
        e = float(xtip_w - xtip_c)
        info = {"exposure_material_mm": e, "allowed": False, "reason": "",
                "target_exposure_mm": float(target_exposure),
                "v_max_mm_s": float(v_max)}
        if e <= target_exposure + cfg.exposure_deadband_mm:
            info["reason"] = "exposure_at_target"
            return 0.0, info
        if spatial_dist is not None and spatial_dist < cfg.min_spatial_exposed_mm:
            info["reason"] = "spatial_distance_below_min"
            info["spatial_distance_mm"] = float(spatial_dist)
            return 0.0, info
        if not bool(clearance.get("ok", False)):
            info["reason"] = "current_safety_not_ok"
            return 0.0, info
        need = float(cfg.cath_radius_mm) + cfg.cath_clearance_margin_mm
        look = float(vessel_clearance_at(s_c, cfg.cath_lookahead_mm))
        info["vessel_clearance_ahead_mm"] = look
        info["vessel_clearance_required_mm"] = need
        if look < need:
            info["reason"] = "vessel_clearance_below_required"
            return 0.0, info
        room = float(xtip_w - cfg.min_exposed_mm - xtip_c)
        if room <= 1e-9:
            info["reason"] = "min_exposed_limit"
            return 0.0, info
        v_cmd = float(v_wire_cmd) + float(cfg.cath_follow_gain) * (
            e - float(target_exposure))
        v = min(max(0.0, v_cmd), float(v_max), room / max(self.step_dt, 1e-9))
        info.update({"allowed": v > 0.0, "reason": "follow" if v > 0.0 else "no_forward_cmd",
                     "v_proportional_mm_s": v_cmd,
                     "v_limit_room_mm_s": float(room / max(self.step_dt, 1e-9))})
        return float(v), info

    # ------------------------------------------------------------------
    def _start_intervention(self, ctx: Dict, wire_log: Dict) -> None:
        cfg = self.cfg
        self.intervention_index += 1
        self.cur = {
            "intervention_index": int(self.intervention_index),
            "trigger_step": int(ctx["step"]),
            "trigger_arc_mm": float(ctx["s_w"]),
            "trigger_xtip_w_mm": float(ctx["xtip_w"]),
            "trigger_xtip_c_mm": float(ctx["xtip_c"]),
            "trigger_exposure_mm": float(ctx["xtip_w"] - ctx["xtip_c"]),
            "trigger_spatial_mm": ctx.get("spatial_dist"),
            "trigger_tip_angle_deg": ctx.get("tip_angle_deg"),
            "trigger_clearance": dict(ctx.get("clearance") or {}),
            "wire_log_at_trigger": dict(wire_log or {}),
            "stages": [],
            "cath_advance_cmd_mm": 0.0,
            "wire_trial_material_mm": None,
            "wire_trial_gain_mm": None,
            "wire_trial_efficiency": None,
            "roll_used_rad": 0.0,
            "roll_angle_before_deg": None,
            "roll_angle_after_deg": None,
            "ok": None,
        }
        self.interventions.append(self.cur)
        self._enter_stage("observe", {"s_w": ctx["s_w"], "xtip_w": ctx["xtip_w"],
                                      "xtip_c": ctx["xtip_c"]})
        self.stage_left = int(cfg.observe_steps)

    def _enter_stage(self, stage: str, state: Dict) -> None:
        self.stage = stage
        if self.cur is not None:
            self.cur["stages"].append({"stage": stage, "state": dict(state)})

    # ------------------------------------------------------------------
    def step(self, *, step: int, tip_w, tan_w, tip_c, tan_c, sample_prox,
             clearance: Dict, xtip_w: float, xtip_c: float,
             spatial_dist: Optional[float], vessel_clearance_at,
             tip_angle_deg: Optional[float]) -> Dict:
        """返回 action (2,2)、log、干预事件；停止时 action=None。"""
        cfg = self.cfg
        s_w = float(self.tw.project_continuous(np.asarray(tip_w, float))["arc_mm"])
        s_c = float(self.tc.project_continuous(np.asarray(tip_c, float))["arc_mm"])
        self._ds_w = 0.0 if self._last_s_w is None else float(s_w - self._last_s_w)
        self._ds_c = 0.0 if self._last_s_c is None else float(s_c - self._last_s_c)
        self.d_xw = 0.0 if self._last_xtip_w is None else float(xtip_w - self._last_xtip_w)
        self.d_xc = 0.0 if self._last_xtip_c is None else float(xtip_c - self._last_xtip_c)
        self._last_s_w, self._last_s_c = s_w, s_c
        self._last_xtip_w, self._last_xtip_c = float(xtip_w), float(xtip_c)

        # 先结算“上一条动作是上一阶段最后一条动作”的阶段结束状态（真实执行后）
        if self._pending_end is not None:
            self._finalize_pending_end({
                "step": int(step), "s_w": s_w, "s_c": s_c,
                "xtip_w": float(xtip_w), "xtip_c": float(xtip_c),
                "exposure": float(xtip_w - xtip_c),
                "spatial": spatial_dist, "tip_angle_deg": tip_angle_deg,
                "clearance": dict(clearance or {})})

        log = {
            "stage_dual": self.stage or "normal",
            "intervention_index": int(self.intervention_index),
            "s_wire_mm": s_w, "s_cath_mm": s_c,
            "ds_wire_mm": self._ds_w, "ds_cath_mm": self._ds_c,
            "d_xtip_wire_mm": self.d_xw, "d_xtip_cath_mm": self.d_xc,
            "exposure_material_mm": float(xtip_w - xtip_c),
            "tip_spatial_distance_mm": spatial_dist,
            "tip_angle_vs_path_deg": tip_angle_deg,
            "clearance": dict(clearance or {}),
            "cmd_roll_wire_rad": float(self.cmd_roll_wire),
            "cmd_roll_cath_rad": float(self.cmd_roll_cath),
            "cmd_roll_by_stage_rad": dict(self.cmd_roll_by_stage),
            "local_roll_used_rad": float(self.local_roll_used),
        }
        if self.stop_reason is not None:
            log["mode"] = "stopped"
            return {"action": None, "log": log, "stop": self.stop_reason}

        # ---------------- 正常双器械跟进 ----------------
        if self.stage is None:
            out = self.wire.step(tip_w, tan_w, sample_prox, None,
                                 clearance=clearance, material_mm=xtip_w)
            if out.get("action") is None:
                if out.get("stop") == "stalled_no_recovery_budget":
                    self._start_intervention({
                        "step": step, "s_w": s_w, "xtip_w": xtip_w, "xtip_c": xtip_c,
                        "spatial_dist": spatial_dist,
                        "tip_angle_deg": tip_angle_deg, "clearance": clearance,
                    }, out.get("log") or {})
                    return self._stage_action(step, s_w, s_c, tip_w, tan_w, tip_c,
                                              xtip_w, xtip_c, spatial_dist,
                                              vessel_clearance_at, clearance, log,
                                              tip_angle_deg, sample_prox)
                self.stop_reason = out.get("stop", "controller_stopped")
                log["mode"] = "stopped"
                return {"action": None, "log": log, "stop": self.stop_reason}

            a_w = np.asarray(out["action"], float).reshape(-1)
            # 标定滚转（零平移）期间导管保持不动，避免与导丝标定混在一起
            if str(out.get("log", {}).get("mode")) == "roll_probe":
                v_c, gate = 0.0, {"allowed": False, "reason": "wire_roll_probe"}
            elif cfg.hold_catheter:
                v_c, gate = 0.0, {"allowed": False, "reason": "catheter_held"}
            else:
                v_c, gate = self._cath_gate(xtip_w, xtip_c, s_c, clearance,
                                            vessel_clearance_at, spatial_dist,
                                            cfg.exposure_target_mm,
                                            cfg.v_cath_max, float(a_w[0]))
            action = np.array([[a_w[0], a_w[1]], [float(v_c), 0.0]], float)
            tag = ("probe" if str(out.get("log", {}).get("mode")) == "roll_probe"
                   else "follow")
            self._count(tag, a_w[1], 0.0, a_w[0], v_c)
            log.update({
                "mode": "dual_follow",
                "wire_log": out.get("log") or {},
                "v_cmd_wire": float(a_w[0]), "omega_cmd_wire": float(a_w[1]),
                "v_cmd_cath": float(v_c), "omega_cmd_cath": 0.0,
                "cath_gate": gate,
            })
            return {"action": action, "log": log}

        return self._stage_action(step, s_w, s_c, tip_w, tan_w, tip_c, xtip_w,
                                  xtip_c, spatial_dist, vessel_clearance_at,
                                  clearance, log, tip_angle_deg, sample_prox)

    # ------------------------------------------------------------------
    def _stage_action(self, step, s_w, s_c, tip_w, tan_w, tip_c, xtip_w, xtip_c,
                      spatial_dist, vessel_clearance_at, clearance, log,
                      tip_angle_deg, sample_prox) -> Dict:
        cfg = self.cfg
        stage = self.stage
        v_w, o_w, v_c, o_c = 0.0, 0.0, 0.0, 0.0
        state = {"step": int(step), "s_w": s_w, "s_c": s_c,
                 "xtip_w": xtip_w, "xtip_c": xtip_c,
                 "exposure": float(xtip_w - xtip_c),
                 "spatial": spatial_dist, "tip_angle_deg": tip_angle_deg,
                 "clearance": dict(clearance or {})}

        if stage == "observe":
            self.stage_left -= 1
            if self.stage_left <= 0:
                self._pending_end = "observe"
        elif stage == "cath_follow":
            v_c, gate = self._cath_gate(xtip_w, xtip_c, s_c, clearance,
                                        vessel_clearance_at, spatial_dist,
                                        cfg.cath_intervention_target_exposure_mm,
                                        cfg.cath_intervention_v, 0.0)
            self.cur["cath_gate"] = gate
            if v_c <= 0.0:
                self._cath_follow_blocked += 1
                if self._cath_follow_blocked >= 2:
                    self.cur["cath_blocked"] = True
                    self.cur["cath_blocked_reason"] = gate.get("reason")
                    self._pending_end = "cath_follow"
            else:
                self._cath_follow_remaining_mm -= float(v_c) * self.step_dt
                self.cur["cath_advance_cmd_mm"] += float(v_c) * self.step_dt
                if self._cath_follow_remaining_mm <= 1e-6:
                    self._pending_end = "cath_follow"
        elif stage == "hold":
            self.stage_left -= 1
            if self.stage_left <= 0:
                self._pending_end = "hold"
        elif stage == "trial":
            v_w = float(cfg.trial_v)
            self.stage_left -= 1
            if self.stage_left <= 0:
                self._pending_end = "trial"
        elif stage == "evaluate":
            return self._evaluate(step, s_w, xtip_w, tip_w, tan_w,
                                  tip_angle_deg, log, state, sample_prox)
        elif stage == "roll":
            plan = self.cur.get("roll_plan") or {}
            o_w = float(plan.get("omega", 0.0))
            self.stage_left -= 1
            if self.stage_left <= 0:
                self._pending_end = "roll"
        elif stage == "trial2":
            v_w = float(cfg.trial_v)
            self.stage_left -= 1
            if self.stage_left <= 0:
                self._pending_end = "trial2"
        elif stage == "evaluate2":
            return self._evaluate2(step, s_w, xtip_w, xtip_c, tip_angle_deg,
                                   log, state)
        else:  # pragma: no cover
            self.stop_reason = f"unknown_stage:{stage}"
            return {"action": None, "log": log, "stop": self.stop_reason}

        action = np.array([[v_w, o_w], [v_c, o_c]], float)
        self._count(stage, o_w, o_c, v_w, v_c)
        log.update({"mode": f"dual_{stage}", "v_cmd_wire": v_w,
                    "omega_cmd_wire": o_w, "v_cmd_cath": v_c, "omega_cmd_cath": o_c})
        if self.cur is not None:
            log["intervention"] = self._snapshot_intervention(state)
        return {"action": action, "log": log}

    def _snapshot_intervention(self, state: Dict) -> Dict:
        out = {k: v for k, v in self.cur.items()
               if k not in ("stages", "trial_anchor", "trial2_anchor", "roll_anchor",
                            "roll_plan")}
        out["stage"] = self.stage
        out["state"] = dict(state)
        return out

    def _finalize_pending_end(self, state: Dict) -> None:
        """上一阶段最后一条动作已真实执行：用当前测量状态写阶段结束值并进入下一阶段。"""
        cfg = self.cfg
        st = self._pending_end
        self._pending_end = None
        if st is None or self.cur is None:
            return
        self.cur[f"after_{st}"] = dict(state)
        if st == "observe":
            self._enter_stage("cath_follow", state)
            self._cath_follow_remaining_mm = float(cfg.cath_intervention_advance_mm)
            self._cath_follow_blocked = 0
        elif st == "cath_follow":
            self._enter_stage("hold", state)
            self.stage_left = int(cfg.hold_steps)
        elif st == "hold":
            self._enter_stage("trial", state)
            self.cur["trial_anchor"] = dict(state)
            self.stage_left = int(cfg.trial_steps)
        elif st == "trial":
            self._enter_stage("evaluate", state)
            self.stage_left = 0
        elif st == "roll":
            self._enter_stage("trial2", state)
            self.cur["trial2_anchor"] = dict(state)
            self.stage_left = int(cfg.trial_steps)
        elif st == "trial2":
            self._enter_stage("evaluate2", state)
            self.stage_left = 0

    # ------------------------------------------------------------------
    @staticmethod
    def _trial_gain(anchor: Dict, s_w: float, xtip_w: float):
        gain = float(s_w - float(anchor["s_w"]))
        material = float(xtip_w - float(anchor["xtip_w"]))
        eff = (gain / material) if abs(material) > 1e-12 else None
        return gain, material, eff

    def _evaluate(self, step, s_w, xtip_w, tip_w, tan_w, tip_angle_deg,
                  log, state, sample_prox):
        cfg = self.cfg
        anchor = self.cur["trial_anchor"]
        gain, material, eff = self._trial_gain(anchor, s_w, xtip_w)
        self.cur["wire_trial_material_mm"] = material
        self.cur["wire_trial_gain_mm"] = gain
        self.cur["wire_trial_efficiency"] = eff
        self.cur["after_evaluate"] = dict(state)
        if gain >= cfg.min_gain_mm:
            return self._finish_intervention(True, step, s_w, log, state)
        # ---- 失败：只有存在明确方向调整依据才允许一次有限局部滚转 ----
        basis = (tip_angle_deg is not None
                 and float(tip_angle_deg) >= cfg.local_roll_angle_min_deg)
        budget_left = cfg.local_roll_budget_rad - self.local_roll_used
        if basis and budget_left >= cfg.local_roll_step_rad - 1e-9:
            plan = self._plan_local_roll(tip_w, tan_w, s_w, sample_prox)
            if plan is not None:
                self.cur["roll_plan"] = plan
                self.cur["roll_basis_deg"] = float(tip_angle_deg)
                self.cur["roll_angle_before_deg"] = float(tip_angle_deg)
                self.cur["roll_desired_tangent"] = plan["desired"].tolist()
                self.local_roll_used += abs(plan["step_rad"]) * cfg.local_roll_steps
                self.cur["roll_used_rad"] = float(self.local_roll_used)
                self._enter_stage("roll", state)
                self.stage_left = int(cfg.local_roll_steps)
                # 本步为滚转准备步（零输入），滚转从下一步开始，避免同一动作混合平移
                self._count("roll_setup", 0.0, 0.0, 0.0, 0.0)
                log.update({"mode": "dual_roll_ready", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                            "omega_cmd_cath": 0.0})
                log["intervention"] = self._snapshot_intervention(state)
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                        "log": log}
        return self._finish_intervention(False, step, s_w, log, state)

    def _evaluate2(self, step, s_w, xtip_w, xtip_c, tip_angle_deg, log, state):
        cfg = self.cfg
        anchor = self.cur["trial2_anchor"]
        gain, material, eff = self._trial_gain(anchor, s_w, xtip_w)
        self.cur["wire_trial2_material_mm"] = material
        self.cur["wire_trial2_gain_mm"] = gain
        self.cur["wire_trial2_efficiency"] = eff
        self.cur["roll_angle_after_deg"] = tip_angle_deg
        self.cur["after_evaluate2"] = dict(state)
        return self._finish_intervention(gain >= cfg.min_gain_mm, step, s_w,
                                         log, state)

    def _finish_intervention(self, ok: bool, step, s_w, log, state):
        self.cur["ok"] = bool(ok)
        self.cur["end_step"] = int(step)
        self.cur["end_arc_mm"] = float(s_w)
        self.cur["end_state"] = dict(state)
        self.stage = None
        self.stage_left = 0
        if ok:
            self.wire.reset_stall_state()
            log.update({"mode": "dual_settle_after_recovery", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                        "omega_cmd_cath": 0.0})
            log["intervention"] = self._snapshot_intervention(state)
            self.cur = None
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                    "log": log}
        self.stop_reason = "stalled_after_dual_intervention"
        log.update({"mode": "stopped", "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0,
                    "v_cmd_cath": 0.0, "omega_cmd_cath": 0.0})
        log["intervention"] = self._snapshot_intervention(state)
        return {"action": None, "log": log, "stop": self.stop_reason}

    def _plan_local_roll(self, tip_w, tan_w, s_w, sample_prox):
        """按尖端横向方向与局部路径切向的差生成一次有限滚转（与分支引导无关）。"""
        try:
            axis, bend = self.wire.tip_geometry(tip_w, tan_w, sample_prox)
        except Exception:
            return None
        if axis is None or bend is None:
            return None
        s_des = min(float(s_w) + 3.0, self.ref_length)
        desired = np.asarray(self.tw.at(s_des)["tangent"], float)
        roll = self.wire.roll_command(np.asarray(axis, float),
                                      np.asarray(bend, float), desired)
        omega = float(roll.get("omega", 0.0)) * float(self.wire.roll_sign)
        if abs(omega) < 1e-9:
            return None
        step_rad = float(np.clip(omega * self.step_dt,
                                 -self.cfg.local_roll_step_rad,
                                 self.cfg.local_roll_step_rad))
        return {"omega": step_rad / self.step_dt, "step_rad": step_rad,
                "roll_error_rad": roll.get("roll_error_rad"),
                "reason": roll.get("reason"), "desired": desired,
                "axis": np.asarray(axis, float), "bend": np.asarray(bend, float)}
