"""分叉前准备协议（Practical v1）：在**尖端仍自由**的位置建立钩头朝向，再慢速穿过分叉。

设计依据（全部来自本项目真实记录，见 analysis/ 与 REPORT）：
1. `C_branch_75` 成功运行 step 315–319：连续 5 步纯滚转使 roll_error 每步下降 0.27 rad
   （≈ 指令 2.0 rad/s × 0.132 s），即“尖端自由时基端滚转可传递”；
2. `g2_controller` step 111–112 在距 J1 4.49 mm 处做 ±1 步滚转，实测 |Δ钩头|<0.02 rad
   —— 彼时尖端已探入 b155 口部（深度 0.90 mm）并被嵴锁住，滚转不可传递；
3. `e1_coupling` 零输入 4 步被动推进 1.64 mm → 分叉口附近存在被动释放，
   因此必须在**距分叉足够远**、路径较直的位置完成朝向建立；
4. branch_137 的 J1 处参考路径进入 b156 只需 15.9°（b156 是几何延续），
   竞争支 b155 与出口方向成 90.7°：失败不是“转不过去”，而是钩头被侧支口钩住。

协议（每个分叉一次，全部有限预算）：
  settle(1 步零输入) → probe_p(+ω, n 步) → probe_n(−ω, n 步)
  → 由双向差分估计 g = Δerr/Δ(基端滚转角)，|g| 足够则判定有效
  → align(闭环把 roll_error 压到 tol 以内，≤align_max 步)
  → creep(慢速推进，每步继续按 err 做小量滚转修正，直到越过分叉 +after_mm)
失败/不确定时显式记录 roll_ineffective，不做无依据的方向翻转。

本类**不修改** controller_v4 / controller_mp 的任何一行，只覆盖 step() 的分叉前窗口；
物理、安全层、导管门控、恢复层、末段协议全部沿用。
"""
from __future__ import annotations

import json
import os
from typing import Dict, List, Optional

import numpy as np

from controller_v4 import LongRangeController
from controller_mp import MPController


class PracticalController(MPController):
    def __init__(self, ref, junctions, goal_mm, entry_monitors: Dict = None,
                 limits=None, prac_mode: str = "prep", prep_mm: float = 8.0,
                 prep_settle: int = 1, probe_omega: float = 2.4,
                 probe_steps: int = 2, align_tol: float = 0.22,
                 align_max: int = 8, creep_v: float = 2.0,
                 creep_after_mm: float = 2.5, align_gain: float = 0.8,
                 actuator: str = "wire", cath_exposure_mm: float = 3.0,
                 deadband: float = 0.20, err_pause: float = 0.90,
                 pause_max: int = 3, omega_max: float = 1.5,
                 g_min: float = 0.15, probe_arc_mm: float = 8.0,
                 creep_far_mm: float = 1.5, creep_v_mid: float = 1.2,
                 creep_v_near: float = 0.7, prac_max_steps: int = 90,
                 servo: str = "roll_error", score_target: float = 0.35,
                 score_deadband: float = 0.08, cf_cath_steps: int = 10,
                 cf_push_steps: int = 26, cf_push_v: float = 0.9,
                 cf_release_steps: int = 8, cf_retract_steps: int = 6, **kw):
        super().__init__(ref, junctions, goal_mm,
                         entry_monitors=entry_monitors or {}, limits=limits, **kw)
        self.prac_on = str(prac_mode) != "off"
        self.prep_mm = float(prep_mm)
        self.prep_settle = int(prep_settle)
        self.probe_omega = float(probe_omega)
        self.probe_steps = int(probe_steps)
        self.align_tol = float(align_tol)
        self.align_max = int(align_max)
        self.creep_v = float(creep_v)
        self.creep_after_mm = float(creep_after_mm)
        self.align_gain = float(align_gain)
        self.actuator = str(actuator)
        self.cath_exposure_mm = float(cath_exposure_mm)
        self.deadband = float(deadband)
        self.err_pause = float(err_pause)
        self.pause_max = int(pause_max)
        self.omega_max = float(omega_max)
        self.g_min = float(g_min)
        self.creep_far_mm = float(creep_far_mm)
        self.creep_v_mid = float(creep_v_mid)
        self.creep_v_near = float(creep_v_near)
        self.prac_max_steps = int(prac_max_steps)
        self.servo = str(servo)
        self.score_target = float(score_target)
        self.score_deadband = float(score_deadband)
        self.cf_cath_steps = int(cf_cath_steps)
        self.cf_push_steps = int(cf_push_steps)
        self.cf_push_v = float(cf_push_v)
        self.cf_release_steps = int(cf_release_steps)
        self.cf_retract_steps = int(cf_retract_steps)
        # 期望方向提前过渡（只影响本控制器读取的 desired_dir）
        self.cfg.prealign_mm = max(float(self.cfg.prealign_mm), self.prep_mm - 2.0)
        self.probe_arc_mm = float(probe_arc_mm)

        self.prac: Optional[Dict] = None
        self.prac_done: Dict[str, int] = {}
        self.prac_log: List[Dict] = []
        self.prac_events: List[Dict] = []
        # 初始滚转相位（真实记录，用于事后对照）
        self.init_rotation = None
        # 事件即时落盘（进程被杀也不丢）
        self._trace_fh = None
        od = os.environ.get("PRAC_OUTDIR")
        if od:
            try:
                os.makedirs(od, exist_ok=True)
                self._trace_fh = open(os.path.join(od, "prac_trace.jsonl"), "a",
                                      encoding="utf-8")
            except Exception:
                self._trace_fh = None

    def _dump(self, ev: Dict) -> None:
        if self._trace_fh is None:
            return
        try:
            self._trace_fh.write(json.dumps(ev, ensure_ascii=False, default=float) + "\n")
            self._trace_fh.flush()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # 观测
    # ------------------------------------------------------------------
    def _ref_point(self, s_w: float):
        s = np.asarray(self.ref.s, float)
        i = int(np.clip(np.searchsorted(s, float(s_w)), 0, len(s) - 1))
        return np.asarray(self.ref.points[i], float), np.asarray(self.ref.tangents[i], float)

    def _target_side(self, arc: float, tan) -> Optional[np.ndarray]:
        """目标支一侧的单位方向（与当前切线垂直的分量）。"""
        try:
            out = np.asarray(self.chord_dir(arc, float(self.cfg.prealign_arc_mm)), float)
        except Exception:
            return None
        t = np.asarray(tan, float)
        v = out - float(np.dot(out, t)) * t
        n = float(np.linalg.norm(v))
        if n < 0.25:      # 与切线几乎平行 → 没有可用的“目标侧”
            return None
        return v / n

    def _lat_score(self, st: Dict, arc: float) -> Optional[float]:
        p_ref, tan = self._ref_point(float(st["s_w"]))
        side = self._target_side(arc, tan)
        if side is None:
            return None
        vec = np.asarray(st["tip_w"], float) - p_ref
        return float(np.dot(vec, side))

    # ------------------------------------------------------------------
    # 协议
    # ------------------------------------------------------------------
    def _should_start(self, s_w: float) -> Optional[str]:
        nj = self.next_junction(s_w)
        if nj is None:
            return None
        name, arc = nj
        if s_w >= arc - 0.2:
            return None
        if (arc - s_w) > self.prep_mm:
            return None
        if self.prac_done.get(name, 0) >= 2:   # 每个分叉最多 2 次协议（含被恢复中断后的 1 次重来）
            return None
        return name

    def _begin(self, name: str, arc: float, s_w: float, st: Dict) -> None:
        n = self.prac_done.get(name, 0) + 1
        self.prac_done[name] = n
        self.prac = {"name": name, "arc": float(arc),
                     "g": None, "p": 0.0, "n": 0.0, "sgn": 0.0, "eff": False,
                     "aligned": 0, "pauses": 0, "bad": 0, "start_s": float(s_w),
                     "run": int(n), "score0": self._lat_score(st, float(arc)),
                     "phase": ("cath" if self.servo == "cathfirst" else "settle"),
                     "left": (self.cf_cath_steps if self.servo == "cathfirst"
                              else self.prep_settle)}
        self.prac_events.append({"event": "begin", "junction": name, "arc": float(arc),
                                 "s_w": float(s_w), "run": int(n),
                                 "score0": self.prac["score0"],
                                 "init_rotation": self.init_rotation})
        self._dump(self.prac_events[-1])
        self.events.append({"event": f"prac_begin[{name}]", "s_w": float(s_w),
                            "run": int(n)})

    def _end(self, ok: bool, tag: str, s_w: float) -> None:
        p = self.prac
        if p is None:
            return
        self.prac_events.append({"event": "end", "junction": p["name"], "ok": bool(ok),
                                 "tag": tag, "s_w": float(s_w), "g": p["g"],
                                 "eff": bool(p["eff"]), "aligned": p["aligned"],
                                 "pauses": p["pauses"]})
        self._dump(self.prac_events[-1])
        self.events.append({"event": f"prac_end[{p['name']}]", "ok": bool(ok),
                            "tag": tag, "s_w": float(s_w)})
        self.prac = None
        self._push_anchor_s = None
        self._push_steps = 0

    def _make(self, v_w: float, w_w: float, v_c: float) -> np.ndarray:
        w_c = 0.0
        if self.actuator == "both":
            w_c = w_w
        return np.array([[float(v_w), float(w_w)], [float(v_c), float(w_c)]], float)

    def _cf_step(self, st: Dict, s_w: float, log: Dict) -> Optional[Dict]:
        """导管先行（catheter-first）模式：导丝缩回导管内，由导管把方向带过支口。

        依据：p1/p2 实测基端滚转（导丝 5%、导管+导丝 3.6%）在 J1 前 5–7 mm 均不可传递，
        旋转执行器在本任务中不可用；因此改为“用位置而不是朝向”选支：
        导丝伸出量压到 ≤2.2 mm（自由段短、尖端方向由导管尖端决定），
        导管先走到分叉前 2 mm 并把尖端方向带进目标支，导丝再跟随通过。
        全程只下发 (基端进给) 与有限的导管进给，不写 DOF、不关碰撞。
        """
        p = self.prac
        e = float(st["xtip_w"] - st["xtip_c"])
        carc = float(st["s_c"])
        log["prac"] = {"junction": p["name"], "phase": p["phase"],
                       "left": int(p["left"]), "exposure": e,
                       "carc": carc, "arc": p["arc"]}
        log["roll_error_rad"] = None

        def emit(v_w, v_c, tag):
            self._account(f"cf_{tag}", 0.0, float(v_w), float(v_c))
            log["mode"] = f"cf[{p['name']}]:{tag}"
            log["v_cmd_wire"] = float(v_w)
            log["omega_cmd_wire"] = 0.0
            log["v_cmd_cath"] = float(v_c)
            if v_w <= 0:
                self._push_anchor_s = None
                self._push_steps = 0
            return {"action": np.array([[float(v_w), 0.0], [float(v_c), 0.0]], float),
                    "log": log}

        if p["phase"] == "cath":
            p["left"] -= 1
            # 导丝保持不动，导管前推：既缩短自由伸出，又把尖端方向带过支口
            if e <= 2.2 or carc >= p["arc"] - 2.0 or p["left"] <= 0:
                p["phase"] = "push"
                p["left"] = self.cf_push_steps
                self.prac_events.append({"event": "cf_cath_done", "junction": p["name"],
                                         "s_w": s_w, "cath_arc_mm": carc,
                                         "target_arc_mm": p["arc"] - 2.0})
                self._dump(self.prac_events[-1])
                return emit(0.0, 0.0, "cath_done")
            return emit(0.0, 2.0, "cath_fwd")
        if p["phase"] == "push":
            p["left"] -= 1
            if s_w >= p["arc"] + 1.5 or p["left"] <= 0:
                p["phase"] = "release"
                p["left"] = self.cf_release_steps
                self.prac_events.append({"event": "cf_push_done", "junction": p["name"],
                                         "s_w": s_w, "cath_arc_mm": carc})
                self._dump(self.prac_events[-1])
                return emit(0.0, 0.0, "push_done")
            return emit(self.cf_push_v, self.cf_push_v, "push_pair")
        # release：导管保持，导丝单独推进恢复伸出量
        p["left"] -= 1
        if p["left"] <= 0 or e >= 5.0:
            self._end(True, "cf_released", s_w)
            return None
        return emit(1.4, 0.0, "release")

    def _prac_step(self, st: Dict) -> Optional[Dict]:
        """返回 None 表示本轮交由父类正常控制。"""
        s_w = float(st["s_w"])
        # 既有恢复/末段协议优先：挂起本协议（记录中断，允许 1 次重来）
        if self.jr is not None or self.script or self.ego is not None:
            if self.prac is not None:
                self._end(False, "preempted", s_w)
            return None
        if self.prac is None:
            name = self._should_start(s_w)
            if name is None:
                return None
            arc = float([a for n, a in self.junctions if n == name][0])
            self._begin(name, arc, s_w, st)
        p = self.prac
        p["steps"] = int(p.get("steps", 0)) + 1
        if p["steps"] > self.prac_max_steps:
            self._end(False, "step_budget", s_w)
            return None
        if self.servo == "cathfirst":
            return self._cf_step(st, s_w, {"s_w": s_w, "lateral_mm": float(st["lateral_w"])})
        # 入口监控：已进竞争支 → 交回父类的错误支恢复
        es = self._cur_entry or {}
        if es.get("junction") == p["name"] and es.get("state") == "entered_competitor":
            self._end(False, "entered_competitor", s_w)
            return None
        # 成功越过
        if s_w >= p["arc"] + self.creep_after_mm:
            self._end(True, "passed", s_w)
            return None

        axis = st.get("axis")
        bend = st.get("bend")
        desired, _ = self.desired_dir(s_w)
        err = self.roll_error(axis, bend, desired)
        score = self._lat_score(st, p["arc"])
        log = {"s_w": s_w, "lateral_mm": float(st["lateral_w"]),
               "roll_error_rad": err, "desired_tangent": np.asarray(desired, float).tolist(),
               "prac": {"junction": p["name"], "phase": p["phase"],
                        "left": int(p["left"]), "g": p["g"], "sgn": p["sgn"],
                        "eff": bool(p["eff"]), "score": score,
                        "aligned": p["aligned"], "pauses": p["pauses"],
                        "arc": p["arc"]}}

        def _emit(v_w, w_w, v_c, tag):
            self._account(f"prac_{tag}", float(w_w), float(v_w), float(v_c))
            log["mode"] = f"prac[{p['name']}]:{tag}"
            log["v_cmd_wire"] = float(v_w)
            log["omega_cmd_wire"] = float(w_w)
            log["v_cmd_cath"] = float(v_c)
            if v_w <= 0:
                self._push_anchor_s = None
                self._push_steps = 0
            return {"action": self._make(v_w, w_w, v_c), "log": log}

        def _cath(v_w):
            v_c, gate = self._cath_gate(st["xtip_w"], st["xtip_c"], st["s_c"],
                                        bool(st.get("safety_ok")),
                                        st["vessel_clearance_at"], st.get("spatial"),
                                        self.cath_exposure_mm, self.cfg.v_cath_max, v_w)
            log["cath_gate"] = gate
            return float(v_c)

        # ---------------- settle ----------------
        if p["phase"] == "settle":
            p["left"] -= 1
            if p["left"] <= 0:
                p["phase"] = "probe_p"
                p["left"] = self.probe_steps
            return _emit(0.0, 0.0, 0.0, "settle")

        # ---------------- probe + ----------------
        if p["phase"] == "probe_p":
            p["left"] -= 1
            if p["left"] <= 0:
                p["phase"] = "measure_p"
                p["left"] = 1
            return _emit(0.0, self.probe_omega, 0.0, "probe_pos")

        # ---------------- measure after + probes（观测已包含全部 + 步） ----------------
        if p["phase"] == "measure_p":
            p["left"] -= 1
            p["p"] = float("nan") if err is None else float(err)
            p["p_score"] = score
            p["phase"] = "probe_n"
            p["left"] = self.probe_steps
            return _emit(0.0, 0.0, 0.0, "measure_pos")

        # ---------------- probe − ----------------
        if p["phase"] == "probe_n":
            p["left"] -= 1
            if p["left"] <= 0:
                p["phase"] = "measure_n"
                p["left"] = 1
            return _emit(0.0, -self.probe_omega, 0.0, "probe_neg")

        # ---------------- measure after − probes ----------------
        if p["phase"] == "measure_n":
            p["left"] -= 1
            p["n"] = float("nan") if err is None else float(err)
            p["n_score"] = score
            d_err = float(p["p"] - p["n"])
            if not np.isfinite(d_err):
                d_err = 0.0
            span = self.probe_omega * self.probe_steps * self.step_dt
            g = d_err / span if span > 1e-9 else 0.0
            d_score = (None if (score is None or p.get("p_score") is None)
                       else float(score - p["p_score"]))
            p["g"] = float(g)
            p["d_score"] = d_score
            # 符号：+ω 使 err 下降（g<0）→ 继续 +ω 可对准
            if abs(g) >= self.g_min:
                p["sgn"] = -1.0 if g > 0 else 1.0
                p["eff"] = True
                p["src"] = "roll_error"
            elif d_score is not None and abs(d_score) >= 0.04:
                p["sgn"] = 1.0 if d_score > 0 else -1.0
                p["eff"] = True
                p["src"] = "lateral_score"
                p["g"] = float(self.g_min) * (-1.0 if p["sgn"] > 0 else 1.0)
            else:
                p["sgn"] = 0.0
                p["eff"] = False
                p["src"] = "ineffective"
            self.prac_events.append({
                "event": "calibration", "junction": p["name"], "s_w": s_w,
                "err_pos": p["p"], "err_neg": p["n"], "d_err": d_err,
                "g": p["g"], "sgn": p["sgn"], "eff": bool(p["eff"]),
                "src": p["src"], "d_score": d_score})
            self._dump(self.prac_events[-1])
            p["phase"] = "align" if p["eff"] else "creep"
            p["left"] = self.align_max
            return _emit(0.0, 0.0, 0.0, "measure_neg")

        # ---------------- align ----------------
        if p["phase"] == "align":
            p["left"] -= 1
            if self.servo == "lateral":
                # 横向位置伺服：把“目标侧横向分”压到 score_target
                tgt = self.score_target
                w = 0.0
                if score is None or p["sgn"] == 0.0:
                    pass
                elif score < tgt - self.score_deadband:
                    w = p["sgn"] * self.omega_max * 0.8
                    p["score_bad"] = 0
                elif score > tgt + self.score_deadband:
                    w = -p["sgn"] * self.omega_max * 0.8
                    p["score_bad"] = 0
                else:
                    p["score_bad"] = int(p.get("score_bad", 0)) + 1
                if p.get("score_bad", 0) >= 3 or p["left"] <= 0:
                    p["phase"] = "creep"
                    self.prac_events.append({
                        "event": "lateral_servo_end", "junction": p["name"],
                        "s_w": s_w, "score": score, "target": tgt,
                        "steps_used": int(self.align_max - max(p["left"], 0))})
                    self._dump(self.prac_events[-1])
                    return _emit(0.0, 0.0, 0.0, "lateral_done")
                return _emit(0.0, w, 0.0, "lateral")
            if err is None or abs(err) <= self.align_tol or p["left"] <= 0 or not p["eff"]:
                p["aligned"] = 1 if (err is not None and abs(err) <= self.align_tol) else 0
                p["err_after_align"] = err
                p["phase"] = "creep"
                self.prac_events.append({
                    "event": "align_end", "junction": p["name"], "s_w": s_w,
                    "err": err, "steps_used": int(self.align_max - max(p["left"], 0)),
                    "converged": bool(p["aligned"])})
                self._dump(self.prac_events[-1])
                return _emit(0.0, 0.0, 0.0, "align_done")
            w = float(np.clip(-self.align_gain * float(err)
                              / (float(p["g"]) * self.step_dt),
                              -self.omega_max, self.omega_max))
            return _emit(0.0, w, 0.0, "align")

        # ---------------- creep ----------------
        d_j = float(p["arc"] - s_w)
        if d_j > self.creep_far_mm:
            v = self.creep_v
        elif d_j > 1.5:
            v = min(self.creep_v, self.creep_v_mid)
        else:
            v = min(self.creep_v, self.creep_v_near)
        w = 0.0
        if p["eff"] and err is not None:
            if abs(err) > self.err_pause and p["pauses"] < self.pause_max:
                p["pauses"] += 1
                p["bad"] = 0
                self.prac_events.append({"event": "pause_realign", "junction": p["name"],
                                         "s_w": s_w, "err": float(err),
                                         "pause": int(p["pauses"])})
                self._dump(self.prac_events[-1])
                w = float(np.clip(-self.align_gain * float(err)
                                  / (float(p["g"]) * self.step_dt),
                                  -self.omega_max, self.omega_max))
                return _emit(0.0, w, _cath(0.0), "pause_realign")
            if abs(err) > self.deadband:
                w = float(np.clip(-self.align_gain * float(err)
                                  / (float(p["g"]) * self.step_dt),
                                  -self.omega_max, self.omega_max))
                p["bad"] = 0
            else:
                p["bad"] += 1
                if p["bad"] >= 6:      # 已稳定对准：不再持续滚转
                    p["bad"] = 6
        return _emit(v, w, _cath(v), "creep")

    # ------------------------------------------------------------------
    def step(self, st: Dict) -> Dict:
        self._step_idx += 1
        self._cur_entry = self._update_entry(st)
        in_recovery = bool(self.jr is not None or self.script
                           or self.ego is not None or self.recovering)
        reason = self.budget.update_progress(self._step_idx, float(st["s_w"]),
                                             in_recovery=in_recovery)
        if reason and self.stop_reason is None:
            self.stop_reason = reason
        if self.prac_on:
            out = self._prac_step(st)
            if out is not None:
                if self.stop_reason is not None and out.get("action") is not None:
                    out["action"] = None
                    out["stop"] = self.stop_reason
                    out.setdefault("log", {})["mode"] = "stopped_budget"
                return out
        out = LongRangeController.step(self, st)
        if self.stop_reason is not None and out.get("action") is not None:
            out["action"] = None
            out["stop"] = self.stop_reason
            log = out.setdefault("log", {})
            log["mode"] = "stopped_budget"
            log["stop_reason"] = self.stop_reason
        return out
