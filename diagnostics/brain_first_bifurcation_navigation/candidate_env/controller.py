"""R1/R2 低复杂度闭环规则控制器（不启动 SAC、不做参数扫描）。

设计目标（与任务书一致）：
- 普通区域有限连续推进；
- 远端进度不足时暂停观察实际运动（弹性前窜），不假设零输入立即静止；
- 接近真实分叉前提前降速；
- 用尖端真实切向与参考路径方向差驱动有限基端滚转，滚转后用小步推进验证响应；
- 受阻时最多一轮“停止 → 回撤 → 重对齐 → 重新推进”，全程留证；
- 禁止任何直接修改尖端位置/速度/姿态的虚拟引导。

所有决策只读取：
- 真实材料坐标 + BeamInterpolation 复算的尖端位置/切向（sim.instrument_tips()）；
- 参考路径的局部弧长投影（PathTracker）；
- 目标分支的真实中心线（BranchSet）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

try:
    from reference_path import ContinuousBranch
except ImportError:  # 作为包导入时
    from .reference_path import ContinuousBranch


@dataclass
class ControllerConfig:
    dt: float = 1.0 / 7.5
    v_advance: float = 10.0       # mm/s
    v_advance_max: float = 14.0   # 转移率过低时的有限提速上限
    v_slow: float = 5.0
    v_creep: float = 2.5
    v_recover: float = 3.0
    v_retract: float = -3.0
    omega_max: float = 3.14
    roll_deadband_rad: float = 0.20
    roll_max_rad_per_step: float = 0.40
    lateral_deadband_mm: float = 0.40
    heading_deadband_deg: float = 15.0
    slow_zone_mm: float = 10.0
    creep_zone_mm: float = 3.0
    lookahead_mm: float = 3.0
    progress_min_mm: float = 0.05
    stall_window: int = 2
    seek_zone_mm: float = 6.0    # 距分叉多少 mm 内允许主动滚转对准目标分支
    # ---------------- 普通区域有限方向调整（Round 4 最小修正） ----------------
    # 不再“距分叉 >2 mm 完全禁止方向调整”，但也不再无上限滚转：
    # 只在横向漂移明显超出 J 头结构偏移时，允许有限次数的局部对准。
    normal_roll_budget_rad: float = 1.2   # 整个普通区域累计滚转预算
    normal_roll_max_streak: int = 2       # 单次连续对准最多步数
    normal_roll_min_gap_steps: int = 4    # 两次对准之间的最小间隔步数

    # ---------------- 分叉阶段（运行前固定，禁止运行中改参） ----------------
    bif_seek_zone_mm: float = 6.0     # 距 J <= 此值进入分叉搜索区
    bif_blend_mm: float = 5.0         # J-blend → J：期望方向由父分支过渡到目标分支
    bif_entry_arc_mm: float = 0.6     # 目标分支“入口方向”取 J 后该弧长处切向
    bif_roll_zone_mm: float = 2.0     # 只有距 J <= 此值才允许滚转（分支方向才有几何意义）
    bif_roll_step_rad: float = 0.25   # 单次有限基端滚转
    bif_roll_deadband_rad: float = 0.12
    bif_roll_budget_rad: float = 4.5  # 整个分叉阶段累计滚转预算（上一轮 3.57 rad 到达最优）
    bif_pure_roll_max: int = 24       # 整个分叉阶段纯滚转步上限
    bif_burst_max: int = 4            # 单个滚转 burst 的连续纯滚转步上限
    bif_overshoot_deg: float = 4.0    # 实际夹角相对 burst 最优值的恶化阈值（判定越滚越差）
    bif_improve_deg: float = 1.0      # burst 有效改善阈值
    bif_worsen_deg: float = 2.0       # burst 明显恶化阈值（反向）
    bif_no_improve_max: int = 2       # 连续无改善上限（→ 反向一次 → 停止滚转）
    bif_advance_after_burst: int = 2  # 每个 burst 后强制推进步数（用推进验证响应）
    bif_stop_roll_deg: float = 40.0   # 实际夹角 <= 此值：局部最优，停止滚转改推进
    bif_bad_deg: float = 75.0         # 推进中实际夹角超过此值：允许重新滚转
    v_seek: float = 4.0               # 分叉前 4-6 mm 的推进速度
    v_near_j: float = 2.5             # 距 J 1-4 mm
    v_entry: float = 2.0              # 距 J <1 mm 及进入阶段
    # ---------------- 受阻恢复（只统计真正完成的推进动作） ----------------
    max_recoveries: int = 1           # 本运行允许的有限恢复次数
    recovery_retract_steps: int = 2
    recovery_observe_steps: int = 2   # 回撤后纯观察（零输入）步数
    recovery_trial_steps: int = 3     # 观察后的试探推进步数
    recovery_trial_v: float = 3.0
    recovery_min_gain_mm: float = 0.05  # 试探推进的弧长增量下限（否则判定受阻未恢复）
    # ---------------- 目标分支进入判据（运行前固定） ----------------
    entry_lateral_max_mm: float = 0.65
    entry_other_margin_mm: float = 0.10
    entry_arc_min_mm: float = 2.0
    entry_hold_steps: int = 3
    entry_progress_min_mm: float = 0.05
    entry_travel_dot_min: float = 0.5


class RuleController:
    def __init__(self, tracker, target_line, other_line, s_junction: float,
                 wire_rest_length: float, cfg: ControllerConfig = ControllerConfig()):
        self.tracker = tracker
        self.target = target_line
        self.other = other_line
        self.s_j = float(s_junction)
        self.wire_len = float(wire_rest_length)
        self.cfg = cfg
        self.s_hist: List[float] = []
        self.retry_used = False
        self.retract_left = 0
        self.observe_left = 0
        self.stall_count = 0
        self.recover_until_s: Optional[float] = None
        self.recover_steps = 0
        self.mode = "advance"
        self.last_roll_sign = 0.0
        self.roll_events: List[Dict] = []
        self.stall_events: List[Dict] = []
        self._last_ds = 0.0
        # 基端滚转方向标定：先用一次有限滚转实测“指令符号 -> 尖端弯曲方向旋转”
        self.roll_sign = 1.0
        self.probe_done = False
        self.probe_pending = False
        self.probe_state: Optional[Dict] = None
        self.probe_arc_mm = 8.0
        self.probe_events: List[Dict] = []
        # 推进受阻检测：只统计“指令为推进”的连续步
        self._last_v_cmd: Optional[float] = None
        self.adv_anchor_s: Optional[float] = None
        self.adv_steps = 0
        self.align_steps = 0

        # ---------------- 分叉阶段状态（累计量不在推进后清零） ----------------
        self.target_branch = ContinuousBranch(target_line)
        self.other_branch = ContinuousBranch(other_line)
        self.bif_active = False
        self.bif_roll_total = 0.0        # 累计基端滚转（rad，带符号，单调累加）
        self.bif_roll_abs = 0.0          # 累计基端滚转绝对值（预算依据）
        self.bif_pure_roll_total = 0     # 累计纯滚转步数
        self.bif_burst: Optional[Dict] = None
        self.bif_advance_left = 0
        self.bif_no_improve = 0
        self.bif_flipped = False
        self.bif_roll_disabled = False
        self.bif_sign = 0.0
        self.bif_events: List[Dict] = []
        self.bif_last_eval: Optional[Dict] = None
        self._pending_roll: Optional[Dict] = None
        self.bif_advance_steps = 0

        # ---------------- Round 3：指标与恢复状态（修正 ds/受阻/恢复） ----------------
        self._prev_call_arc: Optional[float] = None   # 上一次调用时的弧长（用于 ds）
        self._last_xtip: Optional[float] = None
        self.roll_cmd_total = 0.0                     # 全部实际指令滚转（|ω|·dt 累加）
        # Round 4：按阶段分开累计（全轨迹 / 控制器接管后 / 标定 / 分叉 / 干预）
        self.roll_cmd_by_tag: Dict[str, float] = {}
        self.pre_takeover_roll_rad = 0.0              # 接管前（回放/外部）累计滚转
        self.recovery_stage: Optional[str] = None     # retract/observe/trial/evaluate
        self.recovery_left = 0
        self.recovery_count = 0
        self.post_retract_arc: Optional[float] = None
        self.post_retract_xtip: Optional[float] = None
        self.recovery_events: List[Dict] = []
        self._adv_run_active = False
        self._adv_anchor_xtip: Optional[float] = None
        self._call_arc = 0.0
        # 普通区域有限方向调整状态
        self.normal_roll_used = 0.0
        self.normal_roll_streak = 0
        self.normal_roll_cooldown = 0
        self.normal_roll_events: List[Dict] = []

    # ------------------------------------------------------------------
    def adopt_replay_state(self, s_hist, probe_done: bool = True,
                           roll_sign: float = 1.0,
                           arc_now: Optional[float] = None) -> None:
        """冷启动回放切换到控制器时，继承回放阶段已完成的标定状态。

        回放的是一段真实动作序列，其中已包含 8 mm 处的有限滚转标定；
        这里只继承 `probe_done/roll_sign` 与最近弧长历史，不继承任何物理状态。
        """
        self.s_hist = list(s_hist[-6:])
        self.probe_done = bool(probe_done)
        self.probe_pending = False
        self.probe_state = None
        self.roll_sign = float(roll_sign)
        # 首次调用 ds=0（上一条动作属于回放，不计入本控制器的推进窗口）
        self._prev_call_arc = None if arc_now is None else float(arc_now)

    # ------------------------------------------------------------------
    def _count_roll(self, omega: float, tag: str = "other") -> None:
        self.roll_cmd_total += abs(float(omega)) * float(self.cfg.dt)
        self.roll_cmd_by_tag[tag] = (self.roll_cmd_by_tag.get(tag, 0.0)
                                     + abs(float(omega)) * float(self.cfg.dt))

    def note_measurement(self, s: float, material_mm: Optional[float] = None) -> None:
        """外部干预阶段（双器械专用）：只同步测量状态，不做决策。

        - `ds` 的“上一条动作增量”语义保持连续；
        - 撤销受阻窗口的推进记账（干预动作不计入单导丝推进窗口）。
        """
        self._prev_call_arc = float(s)
        self._call_arc = float(s)
        if material_mm is not None:
            self._last_xtip = float(material_mm)
        self.s_hist.append(float(s))
        if len(self.s_hist) > 6:
            self.s_hist.pop(0)
        self._last_v_cmd = None
        self._adv_run_active = False
        self.adv_steps = 0

    def reset_stall_state(self) -> None:
        """双器械干预成功后清除受阻计数与推进窗口，避免立刻二次触发。"""
        self.stall_count = 0
        self.adv_steps = 0
        self.adv_anchor_s = None
        self._adv_run_active = False
        self._last_v_cmd = None
        self._prev_call_arc = None
        self.mode = "advance"

    def _recovery_step(self, s: float, lateral: float, heading_err: float,
                       log: Dict) -> Dict:
        """有限恢复：回撤（零滚转）→ 纯观察（零输入）→ 试探推进；三者不混合。"""
        cfg = self.cfg
        st = self.recovery_stage
        if st == "retract":
            self.recovery_left -= 1
            v, omega, mode = float(cfg.v_retract), 0.0, "recovery_retract"
            if self.recovery_left <= 0:
                self.recovery_stage = "observe"
                self.recovery_left = int(cfg.recovery_observe_steps)
                self.post_retract_arc = None   # 下一次调用测到的才是回撤后真实状态
                self.post_retract_xtip = None
            action = np.array([[v, 0.0]])
        elif st == "observe":
            self.recovery_left -= 1
            v, omega, mode = 0.0, 0.0, "recovery_observe"
            if self.recovery_left <= 0:
                self.recovery_stage = "trial"
                self.recovery_left = int(cfg.recovery_trial_steps)
            action = np.array([[0.0, 0.0]])
        elif st == "trial":
            self.recovery_left -= 1
            v, omega, mode = float(cfg.recovery_trial_v), 0.0, "recovery_trial"
            if self.recovery_left <= 0:
                self.recovery_stage = "evaluate"
            action = np.array([[v, 0.0]])
        else:  # pragma: no cover - 防御
            self.recovery_stage = None
            v, omega, mode = 0.0, 0.0, "advance"
            action = np.array([[0.0, 0.0]])
        self.mode = mode
        self._last_v_cmd = float(v)
        log.update({
            "mode": mode,
            "v_cmd": float(v),
            "omega_cmd": 0.0,
            "recovery_stage": self.recovery_stage,
            "recovery_left": int(self.recovery_left),
            "post_retract_arc_mm": self.post_retract_arc,
            "arc_mm": float(s),
            "lateral_mm": float(lateral),
            "heading_err_deg": float(heading_err),
        })
        return {"action": action, "log": log}

    def _recovery_evaluate(self, s: float, log: Dict) -> Optional[Dict]:
        """试探推进结束后的真实响应评估。成功返回 None（继续推进），失败返回停止。"""
        cfg = self.cfg
        anchor = self.post_retract_arc if self.post_retract_arc is not None else s
        gain = float(s - anchor)
        material = (None if (self._last_xtip is None or self.post_retract_xtip is None)
                    else float(self._last_xtip - self.post_retract_xtip))
        ok = gain >= cfg.recovery_min_gain_mm
        self.recovery_events.append({
            "stage": "evaluate",
            "recovery_index": int(self.recovery_count),
            "arc_before_retract_mm": None,
            "arc_after_retract_mm": float(anchor),
            "arc_after_trial_mm": float(s),
            "trial_arc_gain_mm": float(gain),
            "trial_material_mm": material,
            "trial_steps": int(cfg.recovery_trial_steps),
            "trial_v_mm_s": float(cfg.recovery_trial_v),
            "ok": bool(ok),
        })
        self.recovery_stage = None
        self.post_retract_arc = None
        self.post_retract_xtip = None
        self._last_v_cmd = None      # 不把试探推进并入后续受阻窗口
        self.adv_anchor_s = None
        self.adv_steps = 0
        if not ok:
            self.mode = "stopped"
            log.update({"mode": "stopped", "stop_after_recovery": True,
                        "v_cmd": 0.0, "omega_cmd": 0.0,
                        "recovery_trial_gain_mm": float(gain),
                        "recovery_trial_material_mm": material})
            return {"action": None, "log": log, "stop": "stalled_after_recovery"}
        self.stall_count = 0
        log.update({"recovery_trial_gain_mm": float(gain),
                    "recovery_trial_material_mm": material,
                    "recovery_ok": True})
        return None

    # ------------------------------------------------------------------
    @staticmethod
    def _unit(v):
        n = float(np.linalg.norm(v))
        if n < 1e-12:
            return None
        return np.asarray(v, float) / n

    def tip_geometry(self, tip_pos: np.ndarray, tip_tan: np.ndarray,
                     sample_prox, dist_back_mm: float = 4.0):
        """返回 (近端轴方向, 尖端横向偏离方向)。

        - 近端轴：用尖端后方 8 mm 与 5 mm 两点的真实材料坐标采样，反映导丝直段轴；
        - 尖端横向方向：尖端相对近端轴的垂直偏移方向（J 头弯曲平面的横向分量）。
          这是滚转真正能改变的量；不能用“尖端切向 vs 路径切向”的夹角，因为
          J-tip 静止时尖端切向本来就与轴成 ~72°。
        """
        try:
            p2, _, _, _, _ = sample_prox(max(0.0, self.wire_len - 8.0))
            p1, _, _, _, _ = sample_prox(max(0.0, self.wire_len - 5.0))
        except Exception:
            return None, None
        axis = self._unit(np.asarray(p1, float) - np.asarray(p2, float))
        if axis is None:
            return None, None
        off = np.asarray(tip_pos, float) - np.asarray(p1, float)
        off_perp = off - float(np.dot(off, axis)) * axis
        if float(np.linalg.norm(off_perp)) < 0.10:
            return axis, None
        return axis, self._unit(off_perp)

    def roll_command(self, axis: np.ndarray, tip_dir: np.ndarray,
                     desired: np.ndarray) -> Dict:
        """让尖端横向方向绕近端轴旋转到期望方向所需的有限滚转命令。"""
        if axis is None or tip_dir is None:
            return {"omega": 0.0, "roll_error_rad": None, "reason": "no_lateral_direction"}
        des = np.asarray(desired, float)
        des_perp = des - float(np.dot(des, axis)) * axis
        if float(np.linalg.norm(des_perp)) < 0.10:
            return {"omega": 0.0, "roll_error_rad": None, "reason": "straight_ahead"}
        des_u = self._unit(des_perp)
        cross = np.cross(tip_dir, des_u)
        err = math.atan2(float(np.dot(cross, axis)),
                         float(np.clip(np.dot(tip_dir, des_u), -1, 1)))
        if abs(err) < self.cfg.roll_deadband_rad:
            return {"omega": 0.0, "roll_error_rad": float(err), "reason": "deadband"}
        step = float(np.clip(err, -self.cfg.roll_max_rad_per_step, self.cfg.roll_max_rad_per_step))
        omega = float(np.clip(step / self.cfg.dt, -self.cfg.omega_max, self.cfg.omega_max))
        return {"omega": omega, "roll_error_rad": float(err),
                "reason": "align", "roll_step_rad": step}

    # ------------------------------------------------------------------
    def step(self, tip_pos: np.ndarray, tip_tan: np.ndarray, sample_prox,
             arc_prev: Optional[float] = None, clearance: Optional[Dict] = None,
             material_mm: Optional[float] = None) -> Dict:
        """一次控制决策 + 推进窗口记账（包装 `_step_impl`）。"""
        out = self._step_impl(tip_pos, tip_tan, sample_prox, arc_prev=arc_prev,
                              clearance=clearance, material_mm=material_mm)
        act = out.get("action")
        if act is not None:
            v = float(np.asarray(act, float).reshape(-1)[0])
            in_recovery = (self.recovery_stage is not None
                           or bool(out.get("log", {}).get("stop_after_recovery")))
            if v > 0 and not in_recovery:
                if not self._adv_run_active:
                    self._adv_run_active = True
                    self.adv_anchor_s = float(self._call_arc)
                    self._adv_anchor_xtip = self._last_xtip
                    self.adv_steps = 0
            else:
                self._adv_run_active = False
                self.adv_steps = 0
        return out

    def _step_impl(self, tip_pos: np.ndarray, tip_tan: np.ndarray, sample_prox,
                   arc_prev: Optional[float] = None, clearance: Optional[Dict] = None,
                   material_mm: Optional[float] = None) -> Dict:
        """一次控制决策。

        `arc_prev` 语义：**上一次决策之后、上一条动作执行之前**测得的弧长。
        为 None 时控制器用自身记忆（上一次调用时的弧长）计算，等价且更稳健：
        `ds = s_now - s_prev_call` 就是上一条动作造成的真实弧长增量。
        """
        cfg = self.cfg
        if material_mm is not None:
            self._last_xtip = float(material_mm)
        proj = self.tracker.project_continuous(tip_pos)
        s = proj["arc_mm"]
        lateral = proj["lateral_mm"]
        if arc_prev is not None:
            ds = s - float(arc_prev)
            self._prev_call_arc = s
        elif self._prev_call_arc is None:
            ds = 0.0
            self._prev_call_arc = s
        else:
            ds = s - self._prev_call_arc
            self._prev_call_arc = s
        self._last_ds = ds
        self._call_arc = float(s)
        self.s_hist.append(s)
        if len(self.s_hist) > 6:
            self.s_hist.pop(0)

        ahead = self.tracker.at(min(s + cfg.lookahead_mm, self.tracker.line.length))
        desired = np.asarray(ahead["tangent"], float)
        heading_err = math.degrees(math.acos(float(np.clip(np.dot(tip_tan, desired), -1, 1))))
        dist_to_j = self.s_j - s
        desired_for_roll = desired

        axis, bend = self.tip_geometry(tip_pos, tip_tan, sample_prox)
        roll = self.roll_command(axis, bend, desired_for_roll)

        log = {
            "mode": self.mode,
            "arc_mm": s,
            "ds_mm": ds,
            "lateral_mm": lateral,
            "heading_err_deg": heading_err,
            "desired_tangent": np.asarray(desired_for_roll, float).tolist(),
            "path_tangent_ahead": np.asarray(desired, float).tolist(),
            "tip_tangent": np.asarray(tip_tan, float).tolist(),
            "bend_dir": None if bend is None else np.asarray(bend, float).tolist(),
            "roll_error_rad": roll.get("roll_error_rad"),
            "roll_step_rad": roll.get("roll_step_rad"),
            "dist_to_junction_mm": float(dist_to_j),
            "recovery_stage": self.recovery_stage,
            "recovery_count": int(self.recovery_count),
            "stall_count": int(self.stall_count),
        }

        # ---------------- 滚转方向标定（一次性，有限） ----------------
        if self.probe_pending and self.probe_state is not None:
            measured = None
            if axis is not None and bend is not None:
                b0 = np.asarray(self.probe_state["bend"], float)
                ax = self._unit(np.asarray(self.probe_state["axis"], float) + axis)
                if ax is not None:
                    ang = math.atan2(float(np.dot(np.cross(b0, bend), ax)),
                                     float(np.clip(np.dot(b0, bend), -1, 1)))
                    measured = ang
                    if abs(ang) > 0.05:
                        self.roll_sign = 1.0 if ang > 0 else -1.0
            self.probe_events.append({
                "arc_mm": s,
                "commanded_omega": self.probe_state["omega"],
                "measured_bend_rotation_rad": measured,
                "roll_sign": self.roll_sign,
            })
            self.probe_done = True
            self.probe_pending = False
            self.probe_state = None
        elif not self.probe_done and s >= self.probe_arc_mm:
            omega_probe = 2.0
            self.probe_pending = True
            self.probe_state = {
                "omega": omega_probe,
                "axis": None if axis is None else np.asarray(axis, float).tolist(),
                "bend": None if bend is None else np.asarray(bend, float).tolist(),
                "arc_mm": s,
            }
            self.mode = "roll_probe"
            log["mode"] = self.mode
            log["v_cmd"] = 0.0
            log["omega_cmd"] = omega_probe
            self._last_v_cmd = 0.0
            self._count_roll(omega_probe, "probe")
            return {"action": np.array([[0.0, omega_probe]]), "log": log}

        roll["omega"] = float(roll.get("omega", 0.0)) * self.roll_sign

        # ---------------- 有限恢复：回撤 → 观察 → 试探推进（不混合） ----------------
        if self.recovery_stage == "observe" and self.post_retract_arc is None:
            # 回撤动作已全部执行完，此时测到的才是真实回撤后状态
            self.post_retract_arc = float(s)
            self.post_retract_xtip = (float(self._last_xtip)
                                      if self._last_xtip is not None else None)
        if self.recovery_stage == "evaluate":
            stopped = self._recovery_evaluate(s, log)
            if stopped is not None:
                return stopped
        elif self.recovery_stage is not None:
            return self._recovery_step(s, lateral, heading_err, log)

        # ---------------- 暂停观察（非恢复阶段） ----------------
        if self.observe_left > 0:
            self.observe_left -= 1
            self.mode = "observe"
            log["mode"] = self.mode
            log["v_cmd"] = 0.0
            log["omega_cmd"] = 0.0
            self._last_v_cmd = 0.0
            return {"action": np.array([[0.0, 0.0]]), "log": log}

        # ---------------- 受阻判定：只统计真正完成的推进动作 ----------------
        # `_adv_run_active` 由包装器在“上一条动作是推进且不在恢复阶段”时维护，
        # `adv_anchor_s` 是该推进序列第一条动作执行前的弧长。
        if self._adv_run_active and self._last_v_cmd is not None and self._last_v_cmd > 0:
            self.adv_steps += 1
            if self.adv_steps >= cfg.stall_window:
                window_ds = s - self.adv_anchor_s
                material_ds = None
                if self._last_xtip is not None and self._adv_anchor_xtip is not None:
                    material_ds = float(self._last_xtip - self._adv_anchor_xtip)
                if window_ds < cfg.progress_min_mm:
                    self.stall_count += 1
                    ev = {
                        "arc_mm": float(s),
                        "window_ds_mm": float(window_ds),
                        "window_material_mm": material_ds,
                        "adv_steps": int(self.adv_steps),
                        "v_cmd_prev": float(self._last_v_cmd),
                        "lateral_mm": float(lateral),
                        "heading_err_deg": float(heading_err),
                        "stall_count": int(self.stall_count),
                        "recovery_count": int(self.recovery_count),
                    }
                    self.stall_events.append(ev)
                    self._adv_run_active = False
                    self.adv_anchor_s = None
                    self.adv_steps = 0
                    if self.recovery_count >= cfg.max_recoveries:
                        log["mode"] = "stopped"
                        log["stall_unrecovered"] = True
                        log["v_cmd"] = 0.0
                        log["omega_cmd"] = 0.0
                        self.mode = "stopped"
                        self._last_v_cmd = 0.0
                        return {"action": None, "log": log,
                                "stop": "stalled_no_recovery_budget"}
                    self.recovery_count += 1
                    self.recovery_stage = "retract"
                    self.recovery_left = int(cfg.recovery_retract_steps)
                    self.post_retract_arc = None
                    self.recovery_events.append({
                        "stage": "start",
                        "trigger_arc_mm": float(s),
                        "trigger_window_ds_mm": float(window_ds),
                        "trigger_window_material_mm": material_ds,
                        "recovery_index": int(self.recovery_count),
                    })
                    return self._recovery_step(s, lateral, heading_err, log)
                # 有进展：窗口前移，受阻计数清零（独立受阻事件结束）
                self.adv_anchor_s = s
                self._adv_anchor_xtip = self._last_xtip
                self.adv_steps = 0
                self.stall_count = 0
        else:
            self.adv_steps = 0

        # ---------------- 分叉搜索区：专用控制器（实际响应验收）----------------
        if dist_to_j <= cfg.bif_seek_zone_mm:
            return self._bifurcation_step(tip_pos, tip_tan, sample_prox, desired, s,
                                          lateral, dist_to_j, log, clearance)

        # ---------------- 正常推进 ----------------
        if dist_to_j > cfg.slow_zone_mm:
            # 远段普通区域：有限连续推进；若近 4 步真实弧长转移不足则有限提速
            v = cfg.v_advance
            if len(self.s_hist) >= 5:
                recent = (self.s_hist[-1] - self.s_hist[-5]) / 4.0
                if recent < 0.50:
                    v = cfg.v_advance_max
            mode = "advance"
        elif dist_to_j > cfg.creep_zone_mm:
            v = cfg.v_slow
            mode = "slow"
        else:
            v = cfg.v_creep
            mode = "creep"

        omega = 0.0
        # 只在“分叉搜索区”或“横向漂移明显超出 J 头结构偏移”时滚转。
        # 普通直/缓弯段不做持续滚转，避免把 J 头压在壁上反复扭转。
        # Round 4：普通区域的对准改为**有限预算**（预算/连续步数/冷却间隔），
        # 与分叉区的分支引导滚转分开记账。
        roll_err = roll.get("roll_error_rad")
        in_seek = -cfg.seek_zone_mm <= dist_to_j <= cfg.seek_zone_mm
        need_align = in_seek or (
            roll_err is not None and abs(roll_err) > 0.35
            and lateral > cfg.lateral_deadband_mm + 1.2
        )
        if need_align and roll["omega"] != 0.0 and self.probe_done:
            if in_seek:
                omega = roll["omega"]
                self._count_roll(omega, "normal")
            else:
                step_rad = abs(float(roll["omega"])) * float(cfg.dt)
                budget_left = cfg.normal_roll_budget_rad - self.normal_roll_used
                allowed = (self.normal_roll_cooldown <= 0
                           and self.normal_roll_streak < cfg.normal_roll_max_streak
                           and budget_left >= step_rad - 1e-9)
                if allowed:
                    omega = roll["omega"]
                    self.normal_roll_used += step_rad
                    self.normal_roll_streak += 1
                    self._count_roll(omega, "normal")
                    self.normal_roll_events.append({
                        "step_arc_mm": float(s), "omega": float(omega),
                        "roll_error_rad": float(roll_err or 0.0),
                        "lateral_mm": float(lateral),
                        "streak": int(self.normal_roll_streak),
                        "used_rad": float(self.normal_roll_used)})
                    if self.normal_roll_streak >= cfg.normal_roll_max_streak:
                        self.normal_roll_streak = 0
                        self.normal_roll_cooldown = int(cfg.normal_roll_min_gap_steps)
                else:
                    self.normal_roll_streak = 0
                    if self.normal_roll_cooldown > 0:
                        self.normal_roll_cooldown -= 1
            # 普通区域不做纯滚转（只有分叉搜索区允许），避免原地无限扭转。
            if omega != 0.0:
                self.roll_events.append({
                    "arc_mm": s, "dist_to_junction_mm": float(dist_to_j),
                    "omega": float(omega), "roll_error_rad": roll["roll_error_rad"],
                    "lateral_mm": lateral, "heading_err_deg": heading_err,
                    "v_cmd": float(v)})
        else:
            if self.normal_roll_cooldown > 0:
                self.normal_roll_cooldown -= 1
            if not need_align:
                self.normal_roll_streak = 0
        self.mode = mode
        log["mode"] = mode
        log["v_cmd"] = v
        log["omega_cmd"] = omega
        log["dist_to_junction_mm"] = float(dist_to_j)
        if v > 0:
            self.align_steps = 0
        self._last_v_cmd = float(v)
        return {"action": np.array([[v, omega]]), "log": log}

    # ------------------------------------------------------------------
    @staticmethod
    def _smoothstep(x: float) -> float:
        x = float(np.clip(x, 0.0, 1.0))
        return x * x * (3.0 - 2.0 * x)

    def _finish_burst(self, b: Dict, ang_end: float, reason: str) -> None:
        """burst 结束后做实际响应验收：改善 / 无响应 / 恶化 → 决定后续滚转方向。"""
        cfg = self.cfg
        improved = b["best"] <= b["ang_start"] - cfg.bif_improve_deg
        worsened = ang_end >= b["ang_start"] + cfg.bif_worsen_deg
        action = None
        if improved:
            self.bif_no_improve = 0
        else:
            self.bif_no_improve += 1
            if worsened and not self.bif_flipped:
                # 实际方向持续恶化：不允许继续同方向，立即有限反向一次
                self.bif_flipped = True
                self.bif_sign = -float(b["sign"])
                self.bif_no_improve = 0
                action = "reverse_after_worsen"
            elif self.bif_no_improve >= cfg.bif_no_improve_max:
                if not self.bif_flipped:
                    self.bif_flipped = True
                    self.bif_sign = -float(b["sign"])
                    self.bif_no_improve = 0
                    action = "reverse_after_no_improve"
                else:
                    self.bif_roll_disabled = True
                    action = "stop_roll"
        self.bif_events.append({
            "arc_mm": float(b.get("arc_end", float("nan"))),
            "dist_to_junction_mm": float(b.get("dist_end", float("nan"))),
            "burst_rolls": int(b["n"]),
            "burst_rolled_rad": float(b["rolled"]),
            "ang_start_deg": float(b["ang_start"]),
            "ang_best_deg": float(b["best"]),
            "ang_end_deg": float(ang_end),
            "burst_sign": float(b["sign"]),
            "end_reason": reason,
            "improved": bool(improved),
            "worsened": bool(worsened),
            "action": action,
            "roll_total_rad": float(self.bif_roll_total),
            "roll_abs_total_rad": float(self.bif_roll_abs),
            "pure_roll_total": int(self.bif_pure_roll_total),
            "roll_disabled": bool(self.bif_roll_disabled),
            "advance_mm_in_burst": float(b.get("advance_mm", 0.0)),
        })
        self.bif_last_eval = dict(self.bif_events[-1])
        self.bif_burst = None
        self.bif_advance_left = cfg.bif_advance_after_burst

    def _bifurcation_step(self, tip_pos, tip_tan, sample_prox, path_dir, s, lateral,
                          dist_to_j, log, clearance) -> Dict:
        """分叉搜索区控制：位置相关统一目标 + 有限滚转 + 实际响应验收。

        关键约束（Round 3）：
        - 滚转候选、实际响应评价、推进决策使用**同一个**位置相关局部目标
          `desired = normalize((1-w)·父分支前视切向 + w·目标分支入口切向)`；
        - 只有距 J <= `bif_roll_zone_mm`（默认 2 mm）才允许滚转，61–64 mm 弯曲区
          优先沿参考路径推进，禁止为降低子分支夹角而长期原地滚转；
        - 代理滚转角只用于产生候选方向；是否继续由实测夹角（同一 desired）决定；
        - 累计滚转预算、纯滚转步数、连续无改善次数都有上限，推进不清零。
        """
        cfg = self.cfg
        self.bif_active = True

        # ---- 1) 位置相关统一目标（父分支 → 目标分支）----
        w = 0.0
        if dist_to_j < cfg.bif_blend_mm:
            x = (cfg.bif_blend_mm - max(dist_to_j, 0.0)) / max(cfg.bif_blend_mm, 1e-9)
            w = self._smoothstep(x)
        tgt_entry = self.target_branch.tangent_at(cfg.bif_entry_arc_mm)
        desired = self._unit((1.0 - w) * np.asarray(path_dir, float) + w * tgt_entry)
        if desired is None:
            desired = np.asarray(path_dir, float)

        # ---- 2) 实测方向误差：与同一 desired 比较（不再单独用固定入口切向）----
        proj = self.target_branch.project(tip_pos)
        local_tan = np.asarray(proj.tangent, float)
        ang = math.degrees(math.acos(float(np.clip(np.dot(tip_tan, desired), -1, 1))))
        ang_target155 = math.degrees(math.acos(
            float(np.clip(np.dot(tip_tan, local_tan), -1, 1))))

        axis, bend = self.tip_geometry(tip_pos, tip_tan, sample_prox)
        proxy = self.roll_command(axis, bend, desired)
        proxy_omega = float(proxy.get("omega", 0.0))
        proxy_sign = 0.0
        if proxy_omega > 0:
            proxy_sign = 1.0
        elif proxy_omega < 0:
            proxy_sign = -1.0

        # ---- 3) 上一有限滚转的实际响应验收（burst 级，使用同一 ang）----
        if self._pending_roll is not None:
            b = self.bif_burst
            if b is not None:
                b["best"] = min(float(b["best"]), ang)
                b["arc_end"] = float(s)
                b["dist_end"] = float(dist_to_j)
                b["advance_mm"] = float(s - b.get("arc_start", s))
                reason = None
                if ang > b["best"] + cfg.bif_overshoot_deg:
                    reason = "overshoot"
                elif b["n"] >= cfg.bif_burst_max:
                    reason = "burst_max"
                elif ang <= cfg.bif_stop_roll_deg:
                    reason = "local_optimum"
                if reason is not None:
                    self._finish_burst(b, ang, reason)
            self._pending_roll = None

        # ---- 4) 决策 ----
        budget_left = cfg.bif_roll_budget_rad - self.bif_roll_abs
        roll_zone = bool(dist_to_j <= cfg.bif_roll_zone_mm)
        can_roll = (
            roll_zone
            and not self.bif_roll_disabled
            and budget_left >= cfg.bif_roll_step_rad - 1e-9
            and self.bif_pure_roll_total < cfg.bif_pure_roll_max
            and dist_to_j > -0.5
            and abs(proxy_omega) > 1e-9
        )
        if not roll_zone:
            decision = "advance_path_first"
        elif self.bif_advance_left > 0:
            decision = "advance_after_burst"
        elif ang <= cfg.bif_stop_roll_deg:
            decision = "advance_local_optimum"
        elif can_roll:
            decision = "roll"
        elif ang > cfg.bif_bad_deg:
            decision = "advance_unsteered"
        else:
            decision = "advance_no_budget"

        if dist_to_j > 4.0:
            v_base = cfg.v_seek
        elif dist_to_j > 1.0:
            v_base = cfg.v_near_j
        else:
            v_base = cfg.v_entry

        omega = 0.0
        if decision == "roll":
            sign = self.bif_sign if self.bif_sign != 0.0 else proxy_sign
            if sign == 0.0:
                sign = 1.0
            self.bif_sign = float(sign)
            step_rad = cfg.bif_roll_step_rad * float(sign)
            omega = float(np.clip(step_rad / cfg.dt, -cfg.omega_max, cfg.omega_max))
            self._count_roll(omega, "bifurcation")
            self.bif_roll_total += step_rad
            self.bif_roll_abs += abs(step_rad)
            self.bif_pure_roll_total += 1
            if self.bif_burst is None:
                self.bif_burst = {"ang_start": float(ang), "best": float(ang), "n": 0,
                                  "sign": float(sign), "rolled": 0.0,
                                  "arc_start": float(s), "dist_start": float(dist_to_j),
                                  "arc_end": float(s), "dist_end": float(dist_to_j),
                                  "advance_mm": 0.0}
            self.bif_burst["n"] += 1
            self.bif_burst["rolled"] += abs(step_rad)
            self._pending_roll = {"sign": float(sign), "ang_before": float(ang),
                                  "arc": float(s), "omega": omega}
            v = 0.0
            mode = "bif_roll"
            self.bif_advance_left = 0
        else:
            v = float(v_base)
            mode = {
                "advance_path_first": "bif_advance_path",
                "advance_after_burst": "bif_advance",
                "advance_local_optimum": "entry_advance",
                "advance_unsteered": "bif_follow",
                "advance_no_budget": "bif_follow",
            }[decision]
            if self.bif_advance_left > 0:
                self.bif_advance_left -= 1
            self.bif_advance_steps += 1

        self.mode = mode
        self._last_v_cmd = float(v)
        log.update({
            "mode": mode,
            "v_cmd": v,
            "omega_cmd": omega,
            "bif_decision": decision,
            "bif_roll_zone": bool(roll_zone),
            "target_arc_continuous_mm": float(proj.arc_mm),
            "target_lateral_continuous_mm": float(proj.lateral_mm),
            "target_tangent_continuous": np.asarray(local_tan, float).tolist(),
            "target_angle_deg": float(ang),              # 与 desired 一致（用于决策）
            "target155_angle_deg": float(ang_target155),  # 仅诊断
            "blend_weight": float(w),
            "desired_tangent": np.asarray(desired, float).tolist(),
            "proxy_roll_error_rad": proxy.get("roll_error_rad"),
            "proxy_sign": float(proxy_sign),
            "roll_total_rad": float(self.bif_roll_total),
            "roll_abs_total_rad": float(self.bif_roll_abs),
            "roll_cmd_total_rad": float(self.roll_cmd_total),
            "pure_roll_total": int(self.bif_pure_roll_total),
            "pure_roll_streak": int(self.bif_burst["n"] if self.bif_burst else 0),
            "no_improve": int(self.bif_no_improve),
            "roll_disabled": bool(self.bif_roll_disabled),
            "advance_left": int(self.bif_advance_left),
            "clearance": dict(clearance or {}),
        })
        return {"action": np.array([[v, omega]]), "log": log}

    # ------------------------------------------------------------------
    def target_entry_status(self, tip_pos: np.ndarray,
                            tip_tan: Optional[np.ndarray] = None) -> Dict:
        """目标/对照分支的连续投影归属与沿分支的真实空间进度。"""
        pt = self.target_branch.project(tip_pos)
        po = self.other_branch.project(tip_pos)
        out = {
            "target_arc_mm": float(pt.arc_mm),
            "target_lateral_mm": float(pt.lateral_mm),
            "target_point": np.asarray(pt.point, float).tolist(),
            "target_tangent": np.asarray(pt.tangent, float).tolist(),
            "target_radius_mm": float(pt.radius_mm),
            "other_arc_mm": float(po.arc_mm),
            "other_lateral_mm": float(po.lateral_mm),
            "other_tangent": np.asarray(po.tangent, float).tolist(),
            "margin_mm": float(po.lateral_mm - pt.lateral_mm),
            "nearest_branch": "target" if pt.lateral_mm <= po.lateral_mm else "other",
            "target_entry_dir": np.asarray(
                self.target_branch.tangent_at(self.cfg.bif_entry_arc_mm), float).tolist(),
        }
        if tip_tan is not None:
            tt = np.asarray(tip_tan, float)
            out["tip_target_dot"] = float(np.clip(np.dot(tt, pt.tangent), -1, 1))
            out["tip_target_angle_deg"] = float(np.degrees(np.arccos(
                np.clip(np.dot(tt, pt.tangent), -1, 1))))
        return out

    @staticmethod
    def _nearest(line, p):
        d = np.linalg.norm(line.points - np.asarray(p, float)[None, :], axis=1)
        i = int(np.argmin(d))
        return i, float(d[i])
