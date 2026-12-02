"""JX runner：冻结物理 + 冻结前缀 + 受控局部实验 / 改进控制器验证。

复用 `runner_mp.MPNav` 的全部物理、安全、记录与任务加载；只重写 `navigate()`：

- `--jx-mode script`：先用**未修改**的 `MPController` 逐步执行到 `--prefix-steps`
  （与 A2 的 0..123 逐位相同，smoke 已核验），再切换到**脚本动作**，逐步记录
  请求动作 / 实际执行动作 / 双器械真实尖端 / 材料插入 / 分支局部深度 / 滚转响应；
- `--jx-mode controller`：从 step 0 起使用 `JXController`（分叉专用逻辑只在
  距分叉 3.6 mm 内生效），按 G2 判据（b156 确认进入 + ≥2 mm 持续局部深度）收口。

安全纪律：只输出两台器械的 (基端进给速度, 基端滚转角速度)；不写 DOF、不搬尖端、
不关碰撞、不放宽判据；`sim._safety_stopped` 一旦为真立即停止并保留证据。
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_MP = _HERE.parent / "multi_path_long_range_validation_v1"
if str(_MP) not in sys.path:
    sys.path.insert(0, str(_MP))

import runner_mp as R  # noqa: E402  （导入即设置线程环境、sys.path、VesselSafetyV4 替换）
from controller_jx import JXController, _unit  # noqa: E402

DURATION = R.DURATION


# ------------------------------------------------------------------------- 脚本协议
E1_PHASES = [
    # 名称, 步数, 导丝 v, 导丝 w, 导管 v
    ("hold_zero", 4, 0.0, 0.0, 0.0),
    ("roll_pos", 2, 0.0, 2.0, 0.0),
    ("roll_neg", 2, 0.0, -2.0, 0.0),
    ("roll_pos2", 2, 0.0, 2.0, 0.0),
    ("push_low", 3, 1.4, 0.0, 0.0),
    ("settle", 1, 0.0, 0.0, 0.0),
]
E2_PHASES = [
    # 距 J1 约 1.8 mm 的同一物理状态：只比较“导管支撑 / 无支撑 + 低速推进”
    ("cath_fwd_support", 3, 0.0, 0.0, 3.0),
    ("hold_a", 1, 0.0, 0.0, 0.0),
    ("wire_push_support", 3, 0.7, 0.0, 0.0),
    ("cath_ret_release", 3, 0.0, 0.0, -2.5),
    ("hold_b", 1, 0.0, 0.0, 0.0),
    ("wire_push_free", 3, 0.7, 0.0, 0.0),
    ("hold_c", 1, 0.0, 0.0, 0.0),
    ("wire_push_probe", 1, 0.4, 0.0, 0.0),
]
STATIC_PROTOCOLS = {"e1": E1_PHASES, "e2": E2_PHASES}


def _fmt_action(a):
    return [float(x) for x in np.asarray(a, float).reshape(-1)]


class JXNav(R.MPNav):
    # ------------------------------------------------------------------
    def __init__(self, args):
        super().__init__(args)
        self.jx_mode = str(getattr(args, "jx_mode", "script"))
        self.prefix_steps = int(getattr(args, "prefix_steps", 124))
        self.protocol = str(getattr(args, "protocol", "none"))
        self.g2_depth_mm = float(getattr(args, "g2_depth", 2.0))
        self.script_seq = STATIC_PROTOCOLS.get(self.protocol)
        self.script_state = {"phase_idx": 0, "phase_step": 0, "rounds": 0,
                             "sign": 0.0, "err0": None, "err_pos": None,
                             "err_neg": None, "calib_note": None}
        self.phase_log = []
        self.script_done = False
        self.g2 = {"junction": "J1", "target": None, "depth_min": float(self.g2_depth_mm),
                   "confirmed_step": None, "max_depth_mm": 0.0, "verified": False,
                   "hold_count": 0, "lost_after_confirm": 0, "events": []}
        if self.jx_mode == "controller":
            self.ctrl = JXController(self.ref, self.junctions, self.goal,
                                     entry_monitors=self.entry_monitors,
                                     limits=self.entry_limits, roll_sign=1.0,
                                     cfg=self.cfg, step_dt=args.step_dt,
                                     junction_checks=self.jchecks)
        self.jx_tip_len = float(self.profiles[0].length - self.profiles[0].straight_length)
        (self.outdir / "jx_meta.json").write_text(json.dumps({
            "jx_mode": self.jx_mode, "prefix_steps": self.prefix_steps,
            "protocol": self.protocol, "g2_depth_mm": self.g2_depth_mm,
            "phases": None if self.script_seq is None else [
                {"name": p[0], "n": p[1], "v_w": p[2], "w_w": p[3], "v_c": p[4]}
                for p in self.script_seq],
            "tip_length_mm": self.jx_tip_len,
            "argv": sys.argv,
        }, ensure_ascii=False, indent=1), encoding="utf-8")

    # ------------------------------------------------------------------ 观测
    def _jx_block(self, st, tips) -> dict:
        L = float(self.profiles[0].length)
        dofs = self._dofs()
        kin = self.sim._kinematics

        def sp(dev, back):
            p, t, _, _, _ = kin.sample(dev, L - float(back), dofs)
            return np.asarray(p, float), np.asarray(t, float)

        p0, t0 = sp(0, 0.0)
        pj, _ = sp(0, self.jx_tip_len)
        p5, _ = sp(0, 5.0)
        p8, _ = sp(0, 8.0)
        axis = _unit(p5 - p8)
        # 与 controller_v4.tip_geometry 完全同口径的 8/5 mm 弯曲方向
        bend = None
        if axis is not None:
            off = p0 - p5
            bend = _unit(off - float(np.dot(off, axis)) * axis)
        hook = p0 - pj
        hook_len = float(np.linalg.norm(hook))
        hook_u = _unit(hook)
        out = {"hook_chord_mm": hook_len, "tip_turn_vs_axis_deg": None,
               "hook_perp": None, "hook_angle_vs_desired_rad": None,
               "axis": None if axis is None else axis.tolist(),
               "bend": None if bend is None else bend.tolist(),
               "wire_tip_to_cath_axis_mm": None,
               "tip_pair_distance_mm": None, "entry": {}}
        if axis is not None and hook_u is not None:
            out["tip_turn_vs_axis_deg"] = float(np.degrees(np.arccos(
                np.clip(float(np.dot(hook_u, axis)), -1.0, 1.0))))
            hp = _unit(hook_u - float(np.dot(hook_u, axis)) * axis)
            if hp is not None:
                out["hook_perp"] = hp.tolist()
                des, _w = self.ctrl.desired_dir(float(st["s_w"]))
                des_u = _unit(np.asarray(des, float))
                if des_u is not None:
                    dp = _unit(des_u - float(np.dot(des_u, axis)) * axis)
                    if dp is not None:
                        out["hook_angle_vs_desired_rad"] = float(np.arctan2(
                            float(np.dot(np.cross(hp, dp), axis)),
                            float(np.clip(np.dot(hp, dp), -1.0, 1.0))))
        # 导丝尖端到导管中心线的最近距离（判断是否已进入导管内）
        try:
            backs = np.linspace(0.0, 8.0, 17)
            dmin = float("inf")
            for b in backs:
                pc, _ = sp(1, float(b))
                dmin = min(dmin, float(np.linalg.norm(p0 - pc)))
            out["wire_tip_to_cath_axis_mm"] = dmin
        except Exception as exc:
            out["wire_tip_to_cath_axis_error"] = f"{type(exc).__name__}: {exc}"
        try:
            tc = np.asarray(tips[1]["tip_pos_mm"], float)
            out["tip_pair_distance_mm"] = float(np.linalg.norm(p0 - tc))
        except Exception:
            pass
        # 分叉局部深度（只读投影，不改变监控器状态）
        for name, mon in self.entry_monitors.items():
            pr = {}
            for b, g in mon.grp.items():
                q = g.project(p0)
                pr[b] = {"d_mm": float(q["d_mm"]), "depth_mm": float(q["depth_mm"]),
                         "inside": bool(q["inside_corridor"]),
                         "radius_mm": None if not np.isfinite(q["radius_mm"])
                         else float(q["radius_mm"])}
            out["entry"][name] = {"state": mon.state, "proj": pr}
        return out

    def _record(self, step, mode, tips, proj, ctrl, action=None, step_wall=None):
        rec = super()._record(step, mode, tips, proj, ctrl, action, step_wall)
        try:
            st = {"s_w": rec["arc_mm"]}
            rec["jx"] = self._jx_block(st, tips)
        except Exception as exc:
            rec["jx"] = {"error": f"{type(exc).__name__}: {exc}"}
        return rec

    # ------------------------------------------------------------------ 脚本动作
    def _static_action(self):
        seq = self.script_seq
        ss = self.script_state
        if ss["phase_idx"] >= len(seq):
            return None, None
        name, n, vw, ww, vc = seq[ss["phase_idx"]]
        ss["phase_step"] += 1
        if ss["phase_step"] >= n:
            ss["phase_idx"] += 1
            ss["phase_step"] = 0
        return name, np.array([[vw, ww], [vc, 0.0]], float)

    def _e3e4_action(self, st, jx):
        """E3（局部标定 + 目标支进入）/ E4（真实误入后的协同回撤）状态机。"""
        ss = self.script_state
        stt = int(ss.get("state", 0))
        dep = {b: v["depth_mm"] for b, v in
               (jx.get("entry", {}).get("J1", {}).get("proj", {}) or {}).items()}
        err = (st.get("_err") if st is not None else None)
        if err is None:
            err = (st.get("controller") or {}).get("roll_error_rad")

        def nxt(state):
            ss["state"] = int(state)
            ss["state_step"] = 0

        if stt == 0:      # 正向探针 1 步
            nxt(1)
            ss["err0"] = err
            return "calib_pos", np.array([[0.0, 2.0], [0.0, 0.0]], float)
        if stt == 1:      # 反向探针 2 步
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            if ss.get("err_pos") is None:
                ss["err_pos"] = err
            if ss["state_step"] >= 2:
                ss["err_neg"] = err
                nxt(2)
            return "calib_neg", np.array([[0.0, -2.0], [0.0, 0.0]], float)
        if stt == 2:      # 依据双向响应决定符号
            e0, ep, en = ss.get("err0"), ss.get("err_pos"), ss.get("err_neg")
            sign = 0.0
            note = {"err0": e0, "err_pos": ep, "err_neg": en}
            if None not in (e0, ep, en):
                r_pos = (ep - e0) / (2.0 * DURATION)
                r_neg = (en - ep) / (-2.0 * DURATION * 2.0)
                note.update({"resp_pos": r_pos, "resp_neg": r_neg})
                if r_pos * r_neg > 0 and abs(r_pos) > 0.25 and abs(r_neg) > 0.25:
                    sign = -1.0 if r_pos > 0 else 1.0
                    note["status"] = "valid"
                else:
                    note["status"] = "uncertain"
            else:
                note["status"] = "no_measurement"
            ss["sign"] = float(sign)
            ss["calib_note"] = note
            self.phase_log.append({"phase": "calib_decision", "note": note,
                                   "step": int(getattr(self, "_cur_step", -1))})
            nxt(3)
            return "calib_decide", np.array([[0.0, 0.0], [0.0, 0.0]], float)
        if stt == 3:      # 标定方向对准 2 步
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            w = float(ss["sign"]) * (2.0 if (err or 0.0) > 0 else -2.0)
            if ss["state_step"] >= 2:
                nxt(4)
            return "align_roll", np.array([[0.0, w], [0.0, 0.0]], float)
        if stt == 4:      # 稳定 1 步
            nxt(5)
            return "settle_a", np.array([[0.0, 0.0], [0.0, 0.0]], float)
        if stt == 5:      # 推进 3 步
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            if ss["state_step"] >= 3:
                nxt(6)
            return "push_a", np.array([[1.2, 0.0], [0.0, 0.0]], float)
        if stt == 6:      # 判读：目标支 / 竞争支 / 都不明确
            d155 = dep.get("b155", 0.0)
            d156 = dep.get("b156", 0.0)
            self.phase_log.append({"phase": "check_a", "d_b155": d155,
                                   "d_b156": d156, "step": int(getattr(self, "_cur_step", -1)),
                                   "state": jx.get("entry", {}).get("J1", {}).get("state")})
            if d155 >= 0.5 and d155 > d156:
                nxt(7)
                return "enter_competitor", np.array([[0.0, 0.0], [0.0, 0.0]], float)
            if d156 >= 0.5 and d156 > d155:
                nxt(10)
                return "enter_target", np.array([[0.0, 0.0], [0.0, 0.0]], float)
            ss["rounds"] = int(ss.get("rounds", 0)) + 1
            if ss["rounds"] >= 2:
                nxt(9)
                return "no_entry", np.array([[0.0, 0.0], [0.0, 0.0]], float)
            nxt(8)
            return "push_retry", np.array([[1.2, 0.0], [0.0, 0.0]], float)
        if stt == 8:      # 补推 2 步后回到判读
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            if ss["state_step"] >= 2:
                nxt(6)
            return "push_b", np.array([[1.2, 0.0], [0.0, 0.0]], float)
        if stt == 7:      # 协同回撤 8 步（导丝与导管同速）
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            if ss["state_step"] >= 8:
                nxt(11)
            return "coord_backout", np.array([[-2.0, 0.0], [-2.0, 0.0]], float)
        if stt == 11:     # 回撤后判读是否真正退出两条出口支
            d155 = dep.get("b155", 0.0)
            d156 = dep.get("b156", 0.0)
            self.phase_log.append({"phase": "check_exit", "d_b155": d155,
                                   "d_b156": d156, "step": int(getattr(self, "_cur_step", -1))})
            if max(d155, d156) < 0.55:
                nxt(12)
                return "exit_confirmed", np.array([[0.0, 0.0], [0.0, 0.0]], float)
            nxt(13)
            return "exit_not_confirmed", np.array([[0.0, 0.0], [0.0, 0.0]], float)
        if stt == 13:     # 有限解钩滚转 2 步
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            w = float(ss["sign"] if ss["sign"] != 0 else -1.0) * 1.5
            if ss["state_step"] >= 2:
                nxt(14)
            return "unhook", np.array([[0.0, w], [0.0, 0.0]], float)
        if stt == 14:     # 再回撤 4 步
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            if ss["state_step"] >= 4:
                nxt(12)
            return "backout2", np.array([[-2.0, 0.0], [-2.0, 0.0]], float)
        if stt == 12:     # 保持 2 步收口
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            if ss["state_step"] >= 2:
                nxt(15)
            return "hold_done", np.array([[0.0, 0.0], [0.0, 0.0]], float)
        if stt == 10:     # 目标支内保持 2 步
            ss["state_step"] = int(ss.get("state_step", 0)) + 1
            if ss["state_step"] >= 2:
                nxt(15)
            return "hold_target", np.array([[0.0, 0.0], [0.0, 0.0]], float)
        return None, None

    # ------------------------------------------------------------------ G2
    def _g2_update(self, step, st, jx) -> bool:
        mon = self.entry_monitors.get(self.g2["junction"])
        if mon is None:
            return False
        self.g2["target"] = mon.target
        pr = (jx.get("entry", {}).get(self.g2["junction"], {}) or {}).get("proj", {})
        depth = float((pr.get(mon.target) or {}).get("depth_mm", 0.0))
        self.g2["max_depth_mm"] = max(float(self.g2["max_depth_mm"]), depth)
        if mon.state == "entered_target":
            if self.g2["confirmed_step"] is None:
                self.g2["confirmed_step"] = int(step)
                self.g2["events"].append({"event": "entry_confirmed", "step": int(step),
                                          "depth_mm": depth})
            if depth >= float(self.g2_depth_mm):
                self.g2["hold_count"] += 1
                if self.g2["hold_count"] >= 2:
                    self.g2["verified"] = True
                    self.g2["events"].append({"event": "entry_verified", "step": int(step),
                                              "depth_mm": depth})
                    return True
            else:
                self.g2["hold_count"] = 0
        else:
            if self.g2["confirmed_step"] is not None and not self.g2["verified"]:
                self.g2["lost_after_confirm"] += 1
                self.g2["events"].append({"event": "entry_lost", "step": int(step),
                                          "depth_mm": depth, "state": mon.state})
            self.g2["hold_count"] = 0
        return False

    # ------------------------------------------------------------------ 主循环
    def navigate(self):
        self.phase = "nav"
        tips = self._tips_pair()
        proj = self._projections(tips)
        self._record(-1, "initial", tips, proj, None)
        self._record(len(self.records) - 1, "switch_nav", tips, proj, None)
        self.checkpoints["initial"] = {"step": -1, "arc_mm": float(proj[0]["arc_mm"]),
                                       "cath_arc_mm": float(proj[1]["arc_mm"])}
        step = int(self.records[-1]["step"]) + 1
        pure_roll_used = 0
        last_arc = float(proj[0]["arc_mm"])
        print(f"[nav] 冷启动 arc={proj[0]['arc_mm']:.3f} carc={proj[1]['arc_mm']:.3f} "
              f"mode={self.jx_mode} prefix={self.prefix_steps} protocol={self.protocol}",
              flush=True)
        while step < self.max_nav_steps:
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                break
            if time.time() - self.t_start > self.max_wall_min * 60.0:
                self.stop_reason = "wall_budget"
                break
            tips = self._tips_pair()
            self._cur_step = int(step)
            p_w = np.asarray(tips[0]["tip_pos_mm"], float)
            t_w = np.asarray(tips[0]["tip_tangent"], float)
            p_c = np.asarray(tips[1]["tip_pos_mm"], float)
            t_c = np.asarray(tips[1]["tip_tangent"], float)
            proj = self._projections(tips)
            xtip_w = float(np.asarray(self.sim._inserted_lengths, float)[0])
            xtip_c = float(np.asarray(self.sim._inserted_lengths, float)[1])
            spatial = tips[0].get("tip_spatial_distance_mm")
            axis, bend = self.ctrl.tip_geometry(
                self._sample_point, p_w, float(self.profiles[0].length))
            safety_info = self._last_safety()
            attribution = self._attribution(p_w)["distances_mm"]
            s_des = min(float(proj[0]["arc_mm"]) + self.cfg.look_mm, self.ref.length)
            path_tan = np.asarray(self.tracker_w.at(s_des)["tangent"], float)
            tip_angle = float(np.degrees(np.arccos(np.clip(
                np.dot(t_w, path_tan), -1, 1))))
            st = {
                "s_w": float(proj[0]["arc_mm"]),
                "lateral_w": float(proj[0]["lateral_mm"]),
                "s_c": float(proj[1]["arc_mm"]),
                "tip_w": p_w, "tan_w": t_w, "tip_c": p_c, "tan_c": t_c,
                "xtip_w": xtip_w, "xtip_c": xtip_c, "spatial": spatial,
                "axis": axis, "bend": bend,
                "safety_ok": bool(safety_info.get("ok", False)),
                "clearance": self._clearance(),
                "vessel_clearance_at": self.vessel_clearance_at,
                "tip_angle_deg": tip_angle,
                "probe_done": True,
                "pure_roll_budget": pure_roll_used,
                "attribution": attribution,
            }
            _des, _ = self.ctrl.desired_dir(float(st["s_w"]))
            st["_err"] = self.ctrl.roll_error(axis, bend, _des)
            requested = None
            script_phase = None
            # ---- 冷启动滚转方向标定（与冻结基线逐位一致）----
            if not self.probe_done:
                if self.probe_pending and self.probe_state is not None:
                    b0 = self.probe_state.get("bend")
                    ax0 = self.probe_state.get("axis")
                    if (b0 is not None and bend is not None and ax0 is not None
                            and axis is not None):
                        axm = np.asarray(ax0, float) + np.asarray(axis, float)
                        n = float(np.linalg.norm(axm))
                        if n > 1e-9:
                            axm /= n
                            ang = float(np.arctan2(
                                float(np.dot(np.cross(np.asarray(b0, float),
                                                      np.asarray(bend, float)), axm)),
                                float(np.clip(np.dot(np.asarray(b0, float),
                                                     np.asarray(bend, float)), -1, 1))))
                            if abs(ang) > 0.05:
                                self.ctrl.roll_sign = 1.0 if ang > 0 else -1.0
                            self.probe_result = {"measured_rotation_rad": ang,
                                                 "roll_sign": self.ctrl.roll_sign,
                                                 "arc_mm": float(st["s_w"])}
                    self.probe_done = True
                    self.probe_pending = False
                    print(f"[probe] roll_sign={self.ctrl.roll_sign:+.0f} "
                          f"meas={self.probe_result}", flush=True)
                    self.ctrl.script = []
                    self.ctrl._push_anchor_s = None
                    self.ctrl._push_steps = 0
                elif float(st["s_w"]) >= float(self.args.probe_arc_mm):
                    self.probe_pending = True
                    self.probe_state = {
                        "axis": None if axis is None else list(map(float, axis)),
                        "bend": None if bend is None else list(map(float, bend))}
                    action = np.array([[0.0, 2.0], [0.0, 0.0]], float)
                    t_step = time.time()
                    self.sim.step(action, DURATION)
                    wall = time.time() - t_step
                    self.timing["step_wall_s"].append(wall)
                    self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
                    self._flush_safety()
                    tips = self._tips_pair()
                    proj = self._projections(tips)
                    self._record(step, "roll_probe", tips, proj,
                                 {"mode": "roll_probe", "omega_cmd_wire": 2.0},
                                 action=action, step_wall=wall)
                    print(f"[probe] step={step} arc={proj[0]['arc_mm']:.2f} 纯滚转标定",
                          flush=True)
                    step += 1
                    continue
            # ---- 动作选择：脚本 / 控制器 ----
            if self.jx_mode == "script" and step >= self.prefix_steps:
                jx_now = self._jx_block(st, tips)
                if self.protocol in ("e1", "e2"):
                    script_phase, requested = self._static_action()
                elif self.protocol == "e3e4":
                    script_phase, requested = self._e3e4_action(st, jx_now)
                if requested is None:
                    self.script_done = True
                    out = {"action": None, "log": {"mode": "script_done"}}
                else:
                    out = {"action": requested,
                           "log": {"mode": f"script:{script_phase}"}}
            else:
                out = self.ctrl.step(st)
            log = out["log"]
            log["tip_angle_vs_path_deg"] = tip_angle
            log["goal_distance_mm"] = float(np.linalg.norm(p_w - self.goal))
            if log.get("roll_error_rad") is None:
                log["roll_error_rad"] = st.get("_err")
            if out.get("action") is None:
                self._record(step, "stopped", tips, proj, log, None, 0.0)
                self.stop_reason = out.get("stop", "script_done"
                                           if self.script_done else "stopped")
                break
            action = np.asarray(out["action"], float).reshape(2, 2)
            a_exec = action.copy()
            t_step = time.time()
            self.sim.step(a_exec, DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            self._flush_safety()
            tips = self._tips_pair()
            proj = self._projections(tips)
            arc_now = float(proj[0]["arc_mm"])
            rec = self._record(step, log.get("mode", "nav"), tips, proj, log,
                               action=a_exec, step_wall=wall)
            # 请求动作 vs 实际执行动作（sim 会在“顺序约束”时原地清零一个分量）
            exe = None
            try:
                exe = np.asarray(self.sim._cur_action, float).reshape(-1).tolist()
            except Exception:
                exe = None
            rec["jx"]["requested_action"] = _fmt_action(action)
            rec["jx"]["executed_action_last_substep"] = exe
            if exe is not None:
                rec["jx"]["action_modified_by_sim"] = bool(
                    np.max(np.abs(np.asarray(exe, float)
                                  - np.asarray(action, float).reshape(-1))) > 1e-9)
            rec["jx"]["script_phase"] = script_phase
            if self.jx_mode == "script" and step >= self.prefix_steps:
                self.ctrl._update_entry(st)
            if self.jx_mode == "controller":
                if self._g2_update(step, st, rec["jx"]):
                    self.arrived = True
                    self.stop_reason = "g2_entry_verified"
                    self.checkpoints["final"] = {
                        "step": int(step), "arc_mm": float(arc_now),
                        "goal_distance_mm": float(rec["goal_distance_mm"]),
                        "frame": self._snapshot_frame()}
                    print(f"[g2] verified step={step} depth={self.g2['max_depth_mm']:.3f}",
                          flush=True)
                    break
            self._dump_progress(step)
            if log.get("mode") == "pre_align_roll":
                pure_roll_used += 1
            elif float(action[0, 0]) > 0:
                pure_roll_used = 0
            if arc_now > last_arc + 0.02:
                pure_roll_used = 0
            last_arc = max(last_arc, arc_now)
            for ca in self.checkpoint_arcs:
                key = f"arc_{ca:.1f}mm"
                if key not in self.checkpoints and arc_now >= ca:
                    self.checkpoints[key] = {"step": int(step), "arc_mm": float(arc_now),
                                             "goal_distance_mm": rec["goal_distance_mm"],
                                             "frame": self._snapshot_frame()}
                    print(f"[checkpoint] {key} step={step} arc={arc_now:.3f} "
                          f"goal_dist={rec['goal_distance_mm']:.3f}", flush=True)
            goal_dist = rec["goal_distance_mm"]
            print(f"[nav {step:03d}] {log.get('mode', '?'):<26s} "
                  f"arc={arc_now:7.3f} lat={rec['lateral_mm']:5.2f} "
                  f"carc={proj[1]['arc_mm']:7.3f} "
                  f"v={log.get('v_cmd_wire')} w={log.get('omega_cmd_wire')} "
                  f"xw={xtip_w:7.2f} xc={xtip_c:7.2f} "
                  f"gd={goal_dist:6.3f} wall={wall:5.1f}s", flush=True)
            if (step + 1) % 5 == 0:
                self._log_health("nav", step)
            if self._arrival_ok(rec) and self.jx_mode != "controller":
                self.arrived = True
                self.arrival = {
                    "step": int(step), "arc_mm": float(arc_now),
                    "goal_distance_mm": float(goal_dist),
                    "lateral_mm": float(rec["lateral_mm"]),
                    "branch": rec["branch"],
                    "topology_evidence": self._topology_evidence(rec),
                    "criteria": self.task["arrival"]}
                self.stop_reason = "goal_reached"
                break
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                break
            if self.ctrl.stop_reason is not None:
                self.stop_reason = self.ctrl.stop_reason
                break
            if self.script_done:
                self.stop_reason = "script_done"
                break
            step += 1
        if self.stop_reason is None:
            self.stop_reason = "max_nav_steps"
        return

    # ------------------------------------------------------------------
    def _write_jx_summary(self):
        """脚本/控制器模式的结论摘要（只读已落盘记录）。"""
        recs = [r for r in self.records if r["step"] >= 0
                and (r["step"] >= self.prefix_steps or self.jx_mode == "controller")]
        if self.jx_mode == "controller":
            recs = [r for r in self.records if r["step"] >= 0]
        phases = []
        cur = None
        for r in recs:
            ph = ((r.get("jx") or {}).get("script_phase") or r["mode"])
            if cur is None or cur["name"] != ph:
                cur = {"name": ph, "step0": int(r["step"]), "step1": int(r["step"]),
                       "n": 0, "arc0": float(r["arc_mm"]), "arc1": float(r["arc_mm"]),
                       "expo0": float(r["exposure_material_mm"]),
                       "expo1": float(r["exposure_material_mm"]),
                       "depths": [], "tips": []}
                phases.append(cur)
            cur["step1"] = int(r["step"])
            cur["n"] += 1
            cur["arc1"] = float(r["arc_mm"])
            cur["expo1"] = float(r["exposure_material_mm"])
            pr = ((r.get("jx") or {}).get("entry", {}).get("J1", {}) or {}).get("proj", {})
            cur["depths"].append({b: (v or {}).get("depth_mm") for b, v in pr.items()})
            cur["tips"].append(r["tip_pos_mm"])
        for p in phases:
            p["d_arc_mm"] = p["arc1"] - p["arc0"]
            p["d_expo_mm"] = p["expo1"] - p["expo0"]
            if p["tips"]:
                a = np.asarray(p["tips"][0], float)
                b = np.asarray(p["tips"][-1], float)
                p["tip_move_mm"] = float(np.linalg.norm(b - a))
            p.pop("tips", None)
        out = {
            "jx_mode": self.jx_mode, "protocol": self.protocol,
            "prefix_steps": self.prefix_steps,
            "stop_reason": self.stop_reason,
            "n_env_steps": len(recs),
            "n_substeps": len(self.safety_trace),
            "phases": phases,
            "phase_events": self.phase_log,
            "g2": self.g2,
            "align_events": getattr(self.ctrl, "align_events", []),
            "calib_events": getattr(self.ctrl, "calib_events", []),
            "calib_summary": (self.ctrl.cal.summary()
                              if hasattr(self.ctrl, "cal") else None),
            "jr_events": getattr(self.ctrl, "jr_events_jx", []),
            "roll_steps_used": getattr(self.ctrl, "roll_steps_used", None),
            "jr_attempts": getattr(self.ctrl, "jr_attempts", None),
            "final": recs[-1] if recs else None,
        }
        (self.outdir / "jx_summary.json").write_text(
            json.dumps(R._jsonable(out), ensure_ascii=False, indent=1), encoding="utf-8")

    def run(self):
        self.t_start = time.time()
        self.preflight()
        self._log_health("start", -1)
        self.navigate()
        self.timing["run_s"] = time.time() - self.t_start
        self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
        self._finalize()
        try:
            self._write_jx_summary()
        except Exception as exc:
            print(f"[jx] summary 写入失败: {type(exc).__name__}: {exc}", flush=True)


# ------------------------------------------------------------------------- 入口
def main(argv=None):
    ap = R.argparse.ArgumentParser()
    ap.add_argument("--task", required=True)
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--tip", default="B")
    ap.add_argument("--device-profile", default="simplified_research_v1")
    ap.add_argument("--physics-profile", default="simplified_sphere_line_v1")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--step-dt", type=float, default=DURATION)
    ap.add_argument("--track-window-mm", type=float, default=6.0)
    ap.add_argument("--probe-arc-mm", type=float, default=8.0)
    ap.add_argument("--max-nav-steps", type=int, default=None)
    ap.add_argument("--max-wall-min", type=float, default=None)
    ap.add_argument("--carina-roll", type=int, default=None)
    ap.add_argument("--carina-v", type=float, default=None)
    ap.add_argument("--creep-v", type=float, default=None)
    ap.add_argument("--v-open", type=float, default=None)
    ap.add_argument("--v-open-max-s", type=float, default=None)
    ap.add_argument("--v-open-kappa", type=float, default=None)
    ap.add_argument("--endgame-from", type=float, default=None)
    ap.add_argument("--endgame-exposure-min", type=float, default=None)
    ap.add_argument("--endgame-cath-max-v", type=float, default=None)
    ap.add_argument("--ego-push-v", type=float, default=None)
    ap.add_argument("--ego-push-v-hi", type=float, default=None)
    ap.add_argument("--ego-max-cycles", type=int, default=None)
    ap.add_argument("--no-entry-guard", action="store_true")
    ap.add_argument("--enter-depth-mm", type=float, default=0.50)
    ap.add_argument("--enter-steps", type=int, default=3)
    ap.add_argument("--max-jr-starts", type=int, default=6)
    ap.add_argument("--max-jr-steps", type=int, default=160)
    ap.add_argument("--no-progress-window", type=int, default=80)
    ap.add_argument("--no-progress-gain", type=float, default=0.50)
    ap.add_argument("--no-progress-min-events", type=int, default=2)
    ap.add_argument("--jx-mode", default="script", choices=["script", "controller"])
    ap.add_argument("--prefix-steps", type=int, default=124)
    ap.add_argument("--protocol", default="none", choices=["none", "e1", "e2", "e3e4"])
    ap.add_argument("--g2-depth", type=float, default=2.0)
    args = ap.parse_args(argv)
    nav = JXNav(args)
    nav.run()


if __name__ == "__main__":
    main()
