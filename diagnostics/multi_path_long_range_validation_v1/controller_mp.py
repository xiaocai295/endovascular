"""多路径实验专用控制器：在**不改 controller_v4** 的前提下修正分叉归属与重试预算。

继承 `controller_v4.LongRangeController`，只覆盖四个点：

1. `step()`：每步用 `JunctionEntryMonitor` 计算连续投影进入状态；维护
   `RetryBudget`（同分叉累计尝试/步数、窗口无净推进）；一旦预算触发，
   立即返回 `action=None` 并给出明确 stop_reason。
2. `_wrong_branch()`：只有**连续 3 步**满足“竞争支走廊内且局部深度 ≥0.5 mm”才触发回撤；
   不再使用 `d_sibling + margin < d_target` 这种单帧距离差。
3. `_start_jr()`：登记本分叉的累计尝试次数，超过上限直接置停止原因。
4. `_jr_step()`：回撤退出条件去掉 `d_target + 0.2 < d_sibling`（共享端点处会提前退出）；
   评估阶段只有“已确认持续进入目标支”才算恢复成功，否则 attempt++ 并受累计预算约束。

物理、安全层、速度/滚转/导管逻辑、末段协议全部继承，未改一行。
"""
from __future__ import annotations

from typing import Dict, List, Optional

import numpy as np

from controller_v4 import LongRangeController
from branch_entry import EntryLimits, JunctionEntryMonitor, RetryBudget


class MPController(LongRangeController):
    def __init__(self, ref, junctions, goal_mm, entry_monitors: Dict[str, JunctionEntryMonitor],
                 limits: Optional[EntryLimits] = None, **kw):
        super().__init__(ref, junctions, goal_mm, **kw)
        self.mons = dict(entry_monitors or {})
        self.lim = limits or EntryLimits()
        self.budget = RetryBudget(self.lim)
        self._step_idx = -1
        self._cur_entry: Optional[Dict] = None
        self.entry_log: List[Dict] = []
        self._jc_by_name = {jc["name"]: jc for jc in self.junction_checks}
        self.entry_confirmed: List[str] = []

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
        out = super().step(st)
        if self.stop_reason is not None and out.get("action") is not None:
            out["action"] = None
            out["stop"] = self.stop_reason
            log = out.setdefault("log", {})
            log["mode"] = "stopped_budget"
            log["stop_reason"] = self.stop_reason
        return out

    def _update_entry(self, st: Dict) -> Optional[Dict]:
        s_w = float(st["s_w"])
        best = None
        for name, mon in self.mons.items():
            near = abs(s_w - mon.arc) <= 12.0
            active = mon.state in ("entered_target", "entered_competitor")
            if not (near or active):
                continue
            es = mon.update(self._step_idx, st["tip_w"], s_w)
            if best is None or abs(s_w - mon.arc) < abs(s_w - self.mons[best["junction"]].arc):
                best = es
        if best is not None:
            self.entry_log.append(best)
            if len(self.entry_log) > 2000:
                self.entry_log = self.entry_log[-2000:]
            if best["state"] == "entered_target" and best["junction"] not in self.entry_confirmed:
                self.entry_confirmed.append(best["junction"])
                self.budget.on_entry_confirmed(best["junction"])
                self.events.append({"event": "entry_confirmed",
                                    "junction": best["junction"],
                                    "step": int(self._step_idx),
                                    "s_w": float(s_w),
                                    "depth_target_mm": best["depth_target_mm"]})
        return best

    # ------------------------------------------------------------------
    def _wrong_branch(self, s_w, att, lateral) -> Optional[Dict]:
        es = self._cur_entry
        if not es or es.get("state") != "entered_competitor":
            return None
        jc = self._jc_by_name.get(es.get("junction"))
        if jc is None:
            return None
        return jc

    def _start_jr(self, jc, s_w, lateral, att) -> None:
        ok = self.budget.on_jr_start(jc["name"], self._step_idx)
        super()._start_jr(jc, s_w, lateral, att)
        if not ok:
            self.stop_reason = self.budget.stop_reason

    def _on_stall(self, st, s_w, gain, log) -> None:
        self.budget.on_recovery_event(self._step_idx)
        super()._on_stall(st, s_w, gain, log)

    # ------------------------------------------------------------------
    def _jr_step(self, st, err, desired, log) -> Dict:
        cfg = self.cfg
        jr = self.jr
        name = jr["name"]
        if not self.budget.on_jr_step(name, self._step_idx):
            self.stop_reason = self.budget.stop_reason
            log.update({"mode": "stopped_budget", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
            return {"action": None, "log": log, "stop": self.stop_reason}
        s_w = float(st["s_w"])
        att = st.get("attribution") or {}
        dt = att.get(jr["target"])
        ds = att.get(jr["sibling"])
        if jr["phase"] == "backout":
            # 去掉 d_target + 0.2 < d_sibling 的提前退出（共享端点处会误判）
            if (s_w <= jr["arc"] - cfg.jr_backout_target_mm) or jr["left"] <= 0:
                jr["phase"] = "roll"
                jr["left"] = int(cfg.jr_roll_steps[min(jr["attempt"],
                                                       len(cfg.jr_roll_steps) - 1)])
                jr["roll_sign"] = 0.0 if jr["attempt"] == 0 else (
                    1.0 if jr["attempt"] % 2 == 1 else -1.0)
                self._account("jr_transition", 0.0, 0.0, 0.0)
                log.update({"mode": "jr_backout_done", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                            "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
            jr["left"] -= 1
            self._account("jr_backout", 0.0, -2.5, 0.0)
            log.update({"mode": f"jr_backout[{name}]", "v_cmd_wire": -2.5,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                        "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
            return {"action": np.array([[-2.5, 0.0], [0.0, 0.0]], float), "log": log}
        if jr["phase"] == "roll":
            jr["left"] -= 1
            w = 0.0
            if jr["roll_sign"] != 0.0:
                w = jr["roll_sign"] * cfg.pure_roll_omega * self.roll_sign
            if jr["left"] <= 0:
                jr["phase"] = "push"
                jr["left"] = int(cfg.jr_push_steps)
                jr["anchor"] = float(s_w)
            self._account("jr_roll", float(w), 0.0, 0.0)
            log.update({"mode": f"jr_roll[{name}#{jr['attempt']}]", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": float(w), "v_cmd_cath": 0.0,
                        "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
            return {"action": np.array([[0.0, float(w)], [0.0, 0.0]], float), "log": log}
        if jr["phase"] == "push":
            jr["left"] -= 1
            v = float(cfg.jr_push_v)
            w = 0.0
            if err is not None and abs(err) > cfg.roll_deadband_rad:
                step_rad = float(np.clip(err * cfg.roll_gain,
                                         -cfg.roll_step_max_rad, cfg.roll_step_max_rad))
                w = float(np.clip(step_rad / self.step_dt,
                                  -cfg.roll_omega_max, cfg.roll_omega_max)) * self.roll_sign
            v_c, gate = self._cath_gate(st["xtip_w"], st["xtip_c"], st["s_c"],
                                        bool(st.get("safety_ok")),
                                        st["vessel_clearance_at"], st.get("spatial"),
                                        self.cath_target(s_w), cfg.v_cath_max, v)
            self._account("jr_push", w, v, v_c)
            if jr["left"] <= 0:
                jr["phase"] = "eval"
            log.update({"mode": f"jr_push[{name}#{jr['attempt']}]", "v_cmd_wire": v,
                        "omega_cmd_wire": float(w), "v_cmd_cath": float(v_c),
                        "cath_gate": gate,
                        "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
            return {"action": np.array([[v, float(w)], [float(v_c), 0.0]], float),
                    "log": log}
        # ---------------- eval：只有“持续进入目标支”才算成功 ----------------
        gain = float(s_w - (jr["anchor"] if jr["anchor"] is not None else s_w))
        es = self._cur_entry or {}
        confirmed = (es.get("junction") == name and es.get("state") == "entered_target")
        self.jr_events.append({"event": "eval", "junction": name,
                               "attempt": int(jr["attempt"]), "s_w": float(s_w),
                               "gain_mm": gain, "d_target": dt, "d_sibling": ds,
                               "entry_state": es.get("state"),
                               "depth_target_mm": es.get("depth_target_mm"),
                               "confirmed": bool(confirmed),
                               "cum_starts": int(self.budget.starts.get(name, 0)),
                               "cum_steps": int(self.budget.steps.get(name, 0))})
        if confirmed:
            self.events.append({"event": "junction_entered", "junction": name,
                                "attempts": int(jr["attempt"]) + 1, "s_w": float(s_w)})
            self.jr = None
            self._push_anchor_s = None
            self._push_steps = 0
            log.update({"mode": "jr_confirmed_settle", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
        jr["attempt"] += 1
        if jr["attempt"] >= cfg.jr_max_attempts:
            self.stop_reason = f"junction_entry_failed:{name}"
            log.update({"mode": "stopped", "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0,
                        "v_cmd_cath": 0.0})
            return {"action": None, "log": log, "stop": self.stop_reason}
        jr["phase"] = "backout"
        jr["left"] = int(cfg.jr_backout_max_steps)
        log.update({"mode": f"jr_retry[{name}#{jr['attempt']}]", "v_cmd_wire": 0.0,
                    "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0,
                    "jr": {k: jr[k] for k in ("name", "attempt", "phase")}})
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
