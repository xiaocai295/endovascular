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
             arc_prev: Optional[float]) -> Dict:
        cfg = self.cfg
        proj = self.tracker.project(tip_pos)
        s = proj["arc_mm"]
        lateral = proj["lateral_mm"]
        ds = (s - arc_prev) if arc_prev is not None else 0.0
        self._last_ds = ds
        self.s_hist.append(s)
        if len(self.s_hist) > 6:
            self.s_hist.pop(0)

        target_lat = np.asarray(proj["tangent"], float)
        ahead = self.tracker.at(min(s + cfg.lookahead_mm, self.tracker.line.length))
        desired = np.asarray(ahead["tangent"], float)
        heading_err = math.degrees(math.acos(float(np.clip(np.dot(tip_tan, desired), -1, 1))))
        dist_to_j = self.s_j - s
        # 分叉搜索区：期望方向直接取目标分支入口方向（提前预对准）
        desired_for_roll = desired
        if -cfg.seek_zone_mm <= dist_to_j <= cfg.seek_zone_mm:
            desired_for_roll = np.asarray(self.target.tangents[0], float)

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
            return {"action": np.array([[0.0, omega_probe]]), "log": log}

        roll["omega"] = float(roll.get("omega", 0.0)) * self.roll_sign


        # ---------------- 回撤恢复 ----------------
        if self.retract_left > 0:
            self.retract_left -= 1
            self.mode = "retract"
            log["mode"] = self.mode
            log["v_cmd"] = cfg.v_retract
            log["omega_cmd"] = 0.0
            if self.retract_left == 0:
                self.recover_until_s = s
                self.recover_steps = 0
                self.mode = "recover"
            self._last_v_cmd = float(cfg.v_retract)
            return {"action": np.array([[cfg.v_retract, 0.0]]), "log": log}

        if self.recover_until_s is not None:
            self.recover_steps += 1
            if s - self.recover_until_s < 0.4 and self.recover_steps <= 4:
                self.mode = "recover"
                log["mode"] = self.mode
                log["v_cmd"] = cfg.v_recover
                log["omega_cmd"] = roll["omega"]
                self._last_v_cmd = float(cfg.v_recover)
                return {"action": np.array([[cfg.v_recover, roll["omega"]]]), "log": log}
            self.recover_until_s = None
            self.mode = "advance"

        # ---------------- 暂停观察 ----------------
        if self.observe_left > 0:
            self.observe_left -= 1
            self.mode = "observe"
            log["mode"] = self.mode
            log["v_cmd"] = 0.0
            log["omega_cmd"] = 0.0
            self._last_v_cmd = 0.0
            return {"action": np.array([[0.0, 0.0]]), "log": log}

        # ---------------- 受阻判定（只统计连续推进步）----------------
        if self._last_v_cmd is not None and self._last_v_cmd > 0:
            if self.adv_anchor_s is None:
                self.adv_anchor_s = s - ds
            self.adv_steps += 1
            if self.adv_steps >= cfg.stall_window:
                window_ds = s - self.adv_anchor_s
                if window_ds < cfg.progress_min_mm:
                    self.stall_count += 1
                    self.stall_events.append({
                        "arc_mm": s, "window_ds_mm": float(window_ds),
                        "adv_steps": int(self.adv_steps), "mode": self.mode,
                        "lateral_mm": lateral, "heading_err_deg": heading_err,
                        "stall_count": int(self.stall_count)})
                    self.adv_anchor_s = None
                    self.adv_steps = 0
                    if self.stall_count == 1:
                        # 第一轮：暂停观察一步（不假设零输入立即静止）
                        self.mode = "observe"
                        self.observe_left = 1
                        log["mode"] = "observe"
                        log["stall"] = True
                        log["v_cmd"] = 0.0
                        log["omega_cmd"] = 0.0
                        self._last_v_cmd = 0.0
                        return {"action": np.array([[0.0, 0.0]]), "log": log,
                                "stall_trigger": "observe"}
                    if self.stall_count == 2 and not self.retry_used:
                        # 唯一一轮：停止 -> 回撤 2 步 -> 重对齐恢复推进
                        self.retry_used = True
                        self.retract_left = 1  # 本步已回撤 1 步，再回撤 1 步
                        self.mode = "retract"
                        log["mode"] = "retract"
                        log["stall"] = True
                        log["v_cmd"] = cfg.v_retract
                        log["omega_cmd"] = 0.0
                        self._last_v_cmd = float(cfg.v_retract)
                        return {"action": np.array([[cfg.v_retract, 0.0]]), "log": log,
                                "stall_trigger": "retract"}
                    log["mode"] = "stopped"
                    log["stall_unrecovered"] = True
                    log["v_cmd"] = 0.0
                    log["omega_cmd"] = 0.0
                    self._last_v_cmd = 0.0
                    return {"action": np.array([[0.0, 0.0]]), "log": log, "stop": "stalled"}
                # 有进展：窗口前进（滑动窗口）
                self.adv_anchor_s = s
                self.adv_steps = 0
        else:
            self.adv_anchor_s = None
            self.adv_steps = 0

        # ---------------- 正常推进 / 分叉对准 ----------------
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
        roll_err = roll.get("roll_error_rad")
        in_seek = -cfg.seek_zone_mm <= dist_to_j <= cfg.seek_zone_mm
        need_align = in_seek or (
            roll_err is not None and abs(roll_err) > 0.35
            and lateral > cfg.lateral_deadband_mm + 1.2
        )
        if need_align and roll["omega"] != 0.0 and self.probe_done:
            omega = roll["omega"]
            # 分叉选择时先做纯滚转步，再推进：避免同时扭转+顶壁造成假响应。
            # 最多连续 4 个纯滚转步；超过后回到“只推进”，避免原地无限滚转。
            if in_seek and abs(roll_err or 0.0) > 0.25 and self.align_steps < 4:
                v = 0.0
                mode = "roll_align"
                self.align_steps += 1
            self.roll_events.append({
                "arc_mm": s, "dist_to_junction_mm": float(dist_to_j),
                "omega": float(omega), "roll_error_rad": roll["roll_error_rad"],
                "lateral_mm": lateral, "heading_err_deg": heading_err,
                "v_cmd": float(v)})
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
    def target_entry_status(self, tip_pos: np.ndarray) -> Dict:
        """目标分支归属与沿目标分支的真实空间进度。"""
        i_t, d_t = self._nearest(self.target, tip_pos)
        i_o, d_o = self._nearest(self.other, tip_pos)
        s_t = float(self.target.s[i_t])
        tan_t = self.target.tangents[i_t]
        return {
            "target_lateral_mm": float(d_t),
            "target_arc_mm": s_t,
            "other_lateral_mm": float(d_o),
            "nearest_branch": "target" if d_t <= d_o else "other",
            "target_tangent": np.asarray(tan_t, float).tolist(),
        }

    @staticmethod
    def _nearest(line, p):
        d = np.linalg.norm(line.points - np.asarray(p, float)[None, :], axis=1)
        i = int(np.argmin(d))
        return i, float(d[i])
