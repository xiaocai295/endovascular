"""JX 控制器：分叉耦合控制的确定性修复（不改物理、不改安全层、不改器械）。

相对 `controller_mp.MPController` 只改四个**控制层**环节，全部有 A2 原始记录证据：

1. 纯滚转预算生命周期
   A2 step124–127 连续 4 步 `pre_align_roll`（配置上限 2），原因是 runner 的
   `if arc_now > last_arc + 0.02: pure_roll_used = 0` 被“纯滚转引起的被动远端推进”
   反复清零。本类改为**按分叉、按事件**累计的预算，只由“本分叉进入事件结束”重置，
   不因被动弧长推进或正向速度指令清零；每步滚转后重新评估误差，误差变大即中止本段。

2. 滚转方向/增益局部标定
   冷启动探针在 8 mm 处测得 −0.013 rad（未标定），随后 `roll_sign` 一直取默认 +1。
   A2 证据：4 步 +2.0 rad/s 使 `roll_error` 0.78→2.64 rad（越转越偏）。本类用
   “双向局部探针 + 误差响应率”给出 `unexecuted / valid / uncertain` 三态，
   uncertain 时不允许继续纯滚转；同时显式记录累计指令滚转角、基端实际旋转量
   和远端弯曲方向变化（后者由 runner 记录）。

3. 双器械材料伸出与回撤约束
   A2 证据：`jr_backout` 以 −2.5 mm/s 连续回撤 24 步（材料 −7.9 mm），
   `exposure` 由 +4.67 降到 −6.80 mm，自由段观测失效（`free_segment.valid=False`），
   而 b155 局部深度从 2.57 增到 5.47 mm —— 尖端没有退出错误支。
   本类在回撤时保持 `exposure >= min_exposure_mm`：需要更深回撤时让导管同速回撤
   （协同回撤），不再单器械无界回撤。

4. 恢复状态机
   区分 `backout / unhook / rearm / failed`，退出判据改用“两条出口支的局部深度都 <0.5 mm”
   而不是参考路径弧长（弧长在真实误入时饱和）；回撤无远端响应时先做有限“解钩滚转”，
   再决定是否继续；同一分叉的累计尝试与步数在整段运行内单调累计，不因短暂距离改善归零。

本类不读取/写入 DOF，不搬尖端，不关闭碰撞，不放宽任何安全判据。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import numpy as np

from controller_mp import MPController
from controller_v4 import LRConfig
from branch_entry import EntryLimits


def _unit(v) -> Optional[np.ndarray]:
    a = np.asarray(v, float).reshape(3)
    n = float(np.linalg.norm(a))
    return a / n if n > 1e-12 else None


def signed_angle(b0, b1, axis) -> float:
    """b0→b1 绕 axis 的有符号转角（三者近似垂直时有效）。"""
    a = _unit(axis)
    u0 = _unit(b0)
    u1 = _unit(b1)
    if a is None or u0 is None or u1 is None:
        return float("nan")
    u0 = _unit(u0 - float(np.dot(u0, a)) * a)
    u1 = _unit(u1 - float(np.dot(u1, a)) * a)
    if u0 is None or u1 is None:
        return float("nan")
    c = float(np.dot(np.cross(u0, u1), a))
    s = float(np.clip(np.dot(u0, u1), -1.0, 1.0))
    return float(math.atan2(c, s))


class RollCalibrator:
    """局部旋转传递估计：双向探针 + 误差响应率。

    - `err_resp`：Δroll_error / Δ(指令滚转角)，直接决定“滚哪一边能减小误差”；
    - `bend_gain`：远端弯曲方向绕近端轴的实际转角 / 指令滚转角（传递是否有效）；
    - 只有 |err_resp| 与 |bend_gain| 都超过阈值、且正向/反向样本符号一致时才 valid。
    """

    def __init__(self, min_bend_rad: float = 0.05, min_gain: float = 0.10,
                 min_resp: float = 0.20):
        self.min_bend_rad = float(min_bend_rad)
        self.min_gain = float(min_gain)
        self.min_resp = float(min_resp)
        self.samples: List[Dict] = []
        self.status = "unexecuted"
        self.sign = 0.0          # +1 / -1 / 0（未知）
        self.err_resp = None
        self.bend_gain = None
        self.drift_per_step = None
        self.reason = "no_sample"

    # ------------------------------------------------------------------
    def add(self, w_cmd: float, dt: float, theta_bend: float,
            err0: Optional[float], err1: Optional[float]) -> None:
        if w_cmd == 0.0 or not np.isfinite(w_cmd):
            return
        drot = float(w_cmd) * float(dt)
        if abs(drot) < 1e-9:
            return
        s = {"w_cmd": float(w_cmd), "dt": float(dt), "drot_rad": drot,
             "theta_bend_rad": None if not np.isfinite(theta_bend) else float(theta_bend),
             "err0": err0, "err1": err1}
        if np.isfinite(theta_bend):
            s["bend_gain_step"] = float(theta_bend) / drot
        if err0 is not None and err1 is not None:
            s["err_resp_step"] = float(err1 - err0) / drot
        self.samples.append(s)

    def evaluate(self) -> None:
        if not self.samples:
            self.status, self.reason = "unexecuted", "no_sample"
            return
        # ---- 优先：双向差分（抵消“被动漂移”，只保留滚转传递）----
        s1 = self.samples[-1]
        s0 = self.samples[-2] if len(self.samples) >= 2 else None
        if (s0 is not None and s1.get("theta_bend_rad") is not None
                and s0.get("theta_bend_rad") is not None
                and np.isfinite(s1["theta_bend_rad"]) and np.isfinite(s0["theta_bend_rad"])
                and s1["w_cmd"] * s0["w_cmd"] < 0.0):
            dw = float(s1["w_cmd"] - s0["w_cmd"])
            dtheta = float(s1["theta_bend_rad"] - s0["theta_bend_rad"])
            self.drift_per_step = float(0.5 * (s1["theta_bend_rad"] + s0["theta_bend_rad"]))
            if abs(dw) > 1e-9:
                g = dtheta / (dw * float(s1["dt"]))
                self.bend_gain = float(g)
                if abs(dtheta) < self.min_bend_rad:
                    self.status = "uncertain"
                    self.reason = "differential_below_threshold"
                    return
                if abs(g) < self.min_gain:
                    self.status = "uncertain"
                    self.reason = "differential_gain_too_low"
                    return
                self.status = "valid"
                self.reason = "bidirectional_differential"
                self.sign = 1.0 if g > 0 else -1.0
                return
        gains = [s["bend_gain_step"] for s in self.samples
                 if s.get("bend_gain_step") is not None]
        resps = [s["err_resp_step"] for s in self.samples
                 if s.get("err_resp_step") is not None]
        bends = [abs(s["theta_bend_rad"]) for s in self.samples
                 if s.get("theta_bend_rad") is not None]
        if len(gains) < 2 or len(resps) < 2:
            self.status = "uncertain"
            self.reason = "insufficient_samples"
            return
        if max(bends) < self.min_bend_rad:
            self.status = "uncertain"
            self.reason = "bend_rotation_below_threshold"
            self.bend_gain = float(np.mean(gains))
            return
        g = float(np.mean(gains))
        r = float(np.mean(resps))
        self.bend_gain, self.err_resp = g, r
        # 正向与反向样本的符号必须一致（排除单侧噪声/几何变化主导）
        consistent = all((x > 0) == (g > 0) for x in gains) and \
                     all((x > 0) == (r > 0) for x in resps)
        if not consistent:
            self.status = "uncertain"
            self.reason = "sign_inconsistent"
            return
        if abs(g) < self.min_gain:
            self.status = "uncertain"
            self.reason = "transfer_gain_too_low"
            return
        if abs(r) < self.min_resp:
            self.status = "uncertain"
            self.reason = "err_response_too_low"
            return
        self.status = "valid"
        self.reason = "consistent_bidirectional"
        # 误差随 +w 增大 → 正确方向是 −w
        self.sign = -1.0 if r > 0 else 1.0

    def summary(self) -> Dict:
        return {"status": self.status, "sign": float(self.sign),
                "err_resp": self.err_resp, "bend_gain": self.bend_gain,
                "reason": self.reason, "n_samples": len(self.samples),
                "samples": self.samples[-8:]}


class JXController(MPController):
    # ---- 分叉前对准与恢复的显式参数（全部有限） ----
    ALIGN_FROM_MM = 4.5         # 距分叉 4.5 mm 起允许局部对准
    ALIGN_TO_MM = 1.0           # 距分叉 1.0 mm 内不再纯滚转（避免在岔口内旋转）
    ALIGN_ERR_RAD = 0.35        # 目标出口方向误差门限
    ALIGN_MAX_STEPS = 5         # 每次对准事件最多纯滚转步数（含 2 步双向探针）
    ALIGN_BUDGET_PER_J = 8      # 每个分叉整个运行的纯滚转步数上限（单调累计）
    BACKOUT_KEEP_EXPO_MM = 3.0  # 回撤时保持的材料伸出下限
    BACKOUT_MAX_STEPS = 12      # 单次回撤步数
    UNHOOK_STEPS = 2            # 解钩滚转步数
    MAX_RECOVERY_ATTEMPTS = 2   # 同一分叉累计恢复尝试上限

    def __init__(self, ref, junctions, goal_mm, entry_monitors: Dict[str, "object"],
                 limits: Optional[EntryLimits] = None, **kw):
        super().__init__(ref, junctions, goal_mm, entry_monitors=entry_monitors,
                         limits=limits, **kw)
        self.cal = RollCalibrator()
        self._prev_axis = None
        self._prev_bend = None
        self._prev_err: Optional[float] = None
        self._prev_w = 0.0
        self._prev_step_bend_ready = False
        # 每分叉滚转预算（单调累计；只在“本分叉进入确认”时重置）
        self.roll_steps_used: Dict[str, int] = {}
        self.align: Optional[Dict] = None
        self.align_events: List[Dict] = []
        # 每分叉恢复累计
        self.jr_attempts: Dict[str, int] = {}
        self.jr_events_jx: List[Dict] = []
        self.jr_total_steps: Dict[str, int] = {}
        self.roll_cmd_total_rad = 0.0
        self.calib_events: List[Dict] = []
        # 基线的“分叉前纯滚转”由本类的双向标定 + 有限对准取代（只改控制层）
        self.cfg.pure_roll_err_rad = 1.0e9
        self.cfg.pure_roll_max_steps = 0

    # ------------------------------------------------------------------
    def _budget_left(self, name: str) -> int:
        return int(self.ALIGN_BUDGET_PER_J - self.roll_steps_used.get(name, 0))

    def _note_roll(self, name: str, n: int = 1) -> None:
        self.roll_steps_used[name] = self.roll_steps_used.get(name, 0) + int(n)

    def _observe_roll(self, st: Dict) -> None:
        """用上一步指令与实际远端弯曲方向变化更新标定器（只读观测）。"""
        axis = st.get("axis")
        bend = st.get("bend")
        w = self._prev_w
        if w != 0.0 and axis is not None and bend is not None \
                and self._prev_bend is not None and self._prev_axis is not None:
            th = signed_angle(self._prev_bend, bend, axis)
            self.cal.add(w, self.step_dt, th, self._prev_err, st.get("_err"))
            self.cal.evaluate()
            if self.cal.status == "valid" and not any(
                    e.get("status") == "valid" for e in self.calib_events):
                self.calib_events.append({"event": "calibrated",
                                          "step": int(self._step_idx),
                                          "summary": self.cal.summary()})
            elif self.cal.status == "uncertain" and self.cal.reason in (
                    "sign_inconsistent", "bend_rotation_below_threshold",
                    "transfer_gain_too_low", "err_response_too_low") and not any(
                    e.get("status") == "uncertain" for e in self.calib_events):
                self.calib_events.append({"event": "calibration_uncertain",
                                          "step": int(self._step_idx),
                                          "summary": self.cal.summary()})
        self._prev_axis = None if axis is None else np.asarray(axis, float)
        self._prev_bend = None if bend is None else np.asarray(bend, float)
        self._prev_err = st.get("_err")
        self._prev_w = 0.0

    # ------------------------------------------------------------------
    def _align_gate(self, st: Dict, axis, bend) -> Optional[Tuple[str, float, float]]:
        if self.jr is not None or self.script or self.ego is not None or self.recovering:
            return None
        if self.stop_reason is not None or not bool(st.get("safety_ok", False)):
            return None
        nj = self.next_junction(float(st["s_w"]))
        if nj is None:
            return None
        name, arc = nj
        d = float(arc) - float(st["s_w"])
        if not (self.ALIGN_TO_MM <= d <= self.ALIGN_FROM_MM):
            return None
        # 用“目标出口方向”而不是分叉前的混合方向评价钩头朝向
        des_exit = self.chord_dir(float(arc), self.cfg.prealign_arc_mm)
        err_exit = self.roll_error(axis, bend, des_exit)
        if err_exit is None or abs(float(err_exit)) < self.ALIGN_ERR_RAD:
            return None
        if self._budget_left(name) <= 0:
            return None
        if self.align is None or self.align.get("junction") != name:
            self.align = {"junction": name, "phase": "probe", "used": 0,
                          "probe_n": 0,
                          "best": abs(float(err_exit)), "sign": 0.0,
                          "errs": [], "start_step": int(self._step_idx) + 1}
            self.align_events.append({"event": "align_start", "junction": name,
                                      "step": int(self._step_idx) + 1,
                                      "err_exit": float(err_exit), "dist_mm": d,
                                      "desired_exit": np.asarray(des_exit, float).tolist()})
        return name, d, float(err_exit)

    def _align_action(self, st: Dict, axis, bend) -> Optional[Dict]:
        gate = self._align_gate(st, axis, bend)
        if gate is None:
            return None
        name, d, err = gate
        al = self.align
        if al["used"] >= self.ALIGN_MAX_STEPS or self._budget_left(name) <= 0:
            if al["phase"] != "done":
                al["phase"] = "done"
                self.align_events.append({"event": "align_budget_end",
                                          "junction": name,
                                          "step": int(self._step_idx) + 1,
                                          "used": int(al["used"]),
                                          "budget_left": int(self._budget_left(name))})
            return None
        # ---- 阶段 A：双向探针（+2.0 一步，−2.0 一步；净指令转角为 0）----
        if al["phase"] == "probe":
            w = 2.0 if int(al["probe_n"]) == 0 else -2.0
            tag = "probe_pos" if int(al["probe_n"]) == 0 else "probe_neg"
            al["probe_n"] = int(al["probe_n"]) + 1
            al["used"] += 1
            if al["probe_n"] >= 2:
                al["phase"] = "roll"
            self._note_roll(name, 1)
            self.roll_cmd_total_rad += 2.0 * self.step_dt
            self._prev_w = w
            self._prev_err = err
            log = {"mode": f"jx_align_{tag}", "v_cmd_wire": 0.0,
                   "omega_cmd_wire": float(w), "v_cmd_cath": 0.0,
                   "jx_align": {"junction": name, "phase": tag,
                                "used": int(al["used"]),
                                "budget_left": int(self._budget_left(name)),
                                "calib": self.cal.summary()}}
            return {"action": np.array([[0.0, float(w)], [0.0, 0.0]], float), "log": log}
        # ---- 阶段 B：只有标定有效才继续纯滚转；每步用误差是否下降做验收 ----
        if self.cal.status != "valid" or self.cal.sign == 0.0:
            al["phase"] = "done"
            self.align_events.append({"event": "align_skipped_uncertain",
                                      "junction": name, "step": int(self._step_idx) + 1,
                                      "calib": self.cal.summary()})
            return None
        if self.roll_sign != self.cal.sign:
            # 一次、有依据的方向赋值：同时用于本类对准与基线跟踪滚转
            self.roll_sign = float(self.cal.sign)
            self.calib_events.append({"event": "roll_sign_applied",
                                      "step": int(self._step_idx) + 1,
                                      "sign": float(self.cal.sign),
                                      "calib": self.cal.summary()})
        if al["errs"] and abs(float(err)) > al["best"] + 0.15:
            al["phase"] = "done"
            self.align_events.append({"event": "align_abort_no_improvement",
                                      "junction": name, "step": int(self._step_idx) + 1,
                                      "best": float(al["best"]), "err": float(err)})
            return None
        al["errs"].append(float(err))
        al["best"] = min(float(al["best"]), abs(float(err)))
        w = float(self.cal.sign) * (2.0 if err > 0 else -2.0)
        al["used"] += 1
        if al["used"] >= self.ALIGN_MAX_STEPS:
            al["phase"] = "done"
        self._note_roll(name, 1)
        self.roll_cmd_total_rad += 2.0 * self.step_dt
        self._prev_w = w
        self._prev_err = err
        log = {"mode": "jx_align_roll", "v_cmd_wire": 0.0,
               "omega_cmd_wire": float(w), "v_cmd_cath": 0.0,
               "jx_align": {"junction": name, "phase": "roll",
                            "used": int(al["used"]),
                            "budget_left": int(self._budget_left(name)),
                            "best_err": float(al["best"]),
                            "calib": self.cal.summary()}}
        return {"action": np.array([[0.0, float(w)], [0.0, 0.0]], float), "log": log}

    # ------------------------------------------------------------------
    def step(self, st: Dict) -> Dict:
        s_w = float(st["s_w"])
        lateral = float(st["lateral_w"])
        desired, _ = self.desired_dir(s_w)
        err = self.roll_error(st.get("axis"), st.get("bend"), desired)
        st["_err"] = err
        self._observe_roll(st)
        if self.stop_reason is None:
            out = self._align_action(st, st.get("axis"), st.get("bend"))
            if out is not None:
                return out
        return super().step(st)

    # ------------------------------------------------------------------
    def _branch_depths(self) -> Dict[str, float]:
        es = self._cur_entry or {}
        dep = {}
        target = es.get("target")
        if target is not None and es.get("depth_target_mm") is not None:
            dep[target] = float(es["depth_target_mm"])
        for n, v in (es.get("competitors") or {}).items():
            if v.get("depth_mm") is not None:
                dep[n] = float(v["depth_mm"])
        return dep

    def _outside_all_outlets(self) -> bool:
        dep = self._branch_depths()
        if not dep:
            return False
        return all(d < 0.55 for d in dep.values())

    def _jr_step(self, st, err, desired, log) -> Dict:
        cfg = self.cfg
        jr = self.jr
        name = jr["name"]
        s_w = float(st["s_w"])
        expo = float(st["xtip_w"]) - float(st["xtip_c"])
        self.jr_total_steps[name] = self.jr_total_steps.get(name, 0) + 1
        dep = self._branch_depths()

        if jr["phase"] == "backout":
            exited = self._outside_all_outlets()
            if exited:
                jr["phase"] = "settle"
                jr["left"] = 1
                self.jr_events_jx.append({
                    "event": "exit_confirmed", "junction": name,
                    "step": int(self._step_idx), "depths": dep,
                    "exposure_mm": expo, "backout_used": int(jr["used"]),
                    "total_steps": int(self.jr_total_steps[name])})
                log.update({"mode": "jx_backout_exit", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                            "jx": {"depths": dep, "exposure_mm": expo}})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
            if jr["used"] >= self.BACKOUT_MAX_STEPS:
                # 回撤预算用尽仍无退出证据：有限解钩滚转（不无限回撤）
                jr["phase"] = "unhook"
                jr["left"] = self.UNHOOK_STEPS
                self.jr_events_jx.append({
                    "event": "backout_no_exit", "junction": name,
                    "step": int(self._step_idx), "depths": dep,
                    "exposure_mm": expo, "backout_used": int(jr["used"])})
                log.update({"mode": "jx_backout_no_exit", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                            "jx": {"depths": dep, "exposure_mm": expo}})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
            jr["used"] += 1
            v_w = -2.0
            # 伸出量约束：低于 keep 时导管同速回撤，保持自由段与观测有效
            v_c = float(v_w) if expo <= self.BACKOUT_KEEP_EXPO_MM + 0.20 else 0.0
            self._account("jx_backout", 0.0, v_w, v_c)
            log.update({"mode": f"jx_backout[{name}]", "v_cmd_wire": float(v_w),
                        "omega_cmd_wire": 0.0, "v_cmd_cath": float(v_c),
                        "jx": {"depths": dep, "exposure_mm": expo,
                               "coordinated": bool(v_c != 0.0)}})
            return {"action": np.array([[v_w, 0.0], [v_c, 0.0]], float), "log": log}

        if jr["phase"] == "unhook":
            if jr["left"] <= 0:
                # 解钩后给一次短回撤窗口，再失败即收口
                if jr.get("unhook_rounds", 0) >= 1:
                    self.stop_reason = f"junction_recovery_failed:{name}"
                    self.jr_events_jx.append({
                        "event": "recovery_failed", "junction": name,
                        "step": int(self._step_idx), "depths": dep,
                        "exposure_mm": expo})
                    log.update({"mode": "stopped_recovery_failed",
                                "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0,
                                "v_cmd_cath": 0.0})
                    return {"action": None, "log": log, "stop": self.stop_reason}
                jr["unhook_rounds"] = int(jr.get("unhook_rounds", 0)) + 1
                jr["phase"] = "backout"
                jr["used"] = max(0, self.BACKOUT_MAX_STEPS - 4)
                log.update({"mode": "jx_unhook_retry", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
            jr["left"] -= 1
            if self.cal.status != "valid":
                # 标定无效时不做无依据的方向翻转载荷，只记录并继续有限回撤
                self.jr_events_jx.append({"event": "unhook_skipped_uncertain",
                                          "junction": name,
                                          "step": int(self._step_idx)})
                log.update({"mode": f"jx_unhook_skip[{name}]", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
            w = float(self.cal.sign) * 1.5
            self._prev_w = w
            self._prev_err = err
            self._note_roll(name, 1)
            self._account("jx_unhook", w, 0.0, 0.0)
            log.update({"mode": f"jx_unhook[{name}]", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": float(w), "v_cmd_cath": 0.0,
                        "jx": {"depths": dep, "exposure_mm": expo,
                               "calib": self.cal.summary()}})
            return {"action": np.array([[0.0, float(w)], [0.0, 0.0]], float), "log": log}

        if jr["phase"] == "settle":
            self.jr_events_jx.append({
                "event": "rearmed", "junction": name, "step": int(self._step_idx),
                "attempts": int(self.jr_attempts.get(name, 0)),
                "depths": dep, "exposure_mm": expo})
            self.jr = None
            self._push_anchor_s = None
            self._push_steps = 0
            self.align = None
            log.update({"mode": "jx_settle", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
        return super()._jr_step(st, err, desired, log)

    # ------------------------------------------------------------------
    def _start_jr(self, jc, s_w, lateral, att) -> None:
        name = jc["name"]
        n = int(self.jr_attempts.get(name, 0)) + 1
        self.jr_attempts[name] = n
        self.jr_events_jx.append({"event": "start", "junction": name,
                                  "attempt": n, "step": int(self._step_idx),
                                  "s_w": float(s_w), "lateral_mm": float(lateral),
                                  "exposure_mm": None})
        super()._start_jr(jc, s_w, lateral, att)
        self.jr["used"] = 0
        self.jr["unhook_rounds"] = 0
        self.align = None
        if n > self.MAX_RECOVERY_ATTEMPTS:
            self.stop_reason = f"junction_recovery_failed:{name}_attempts"
