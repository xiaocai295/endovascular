"""TAL 统一分叉恢复控制器 v2（强制隔离历史专用恢复 + 统一归属判据）。

相对 v1 的强约束（v2 计划书 §3.1/§3.3/§5）：
1. **构造即隔离**：`j2={"names": (), "plan": "off"}` 与 `jx={}` 以**赋值**方式传入
   （v1 用 setdefault，被 runner 的 `j2=dict(J2_CFG)` 覆盖，历史 J2/J3 机器实际未关闭）。
   构造后立即硬断言 `j2_names == ()`、`plan == "off"`，任一不成立直接 raise。
2. `_j2_start()` 被覆盖为抛错：任何历史 J2/J3 入口一旦被调用即视为验收失败。
3. `_j2_step()` 不再调用 `super()`：即使 self.j2 存在也只走本类状态机。
4. 错误分支恢复入口 `_wrong_branch/_start_jr/_jr_step` 全部禁用并计数（交本类处理）。
5. 归属判定统一走 `branch_state.JunctionStateEvaluator`（不使用投影深度单独判归属）。
6. 进入/退出都是**窗口全检**：窗口内每一帧都要满足状态与安全，且要求连续环境步。
7. 每步记录 action_owner / controller_class / active_junction / fsm_state /
   fsm_substate / trigger_reason / action_reason / legacy_recovery_active。

控制来源枚举：
  NORMAL_NAV / TAL_SUPPORT / TAL_RELEASE / TAL_ROLL / TAL_PROBE / TAL_CONFIRM /
  SAFETY_GUARD / LEGACY_RECOVERY(仅记录，不允许实际接管)
"""
from __future__ import annotations

import json
import math
import os
from typing import Dict, List, Optional

import numpy as np

from controller_v3 import V3Controller
from branch_state import (APPROACH, COMPETITOR, JUNCTION_UNKNOWN,
                          OBSERVATION_INVALID, OUTSIDE_LOCAL_REGION, TARGET,
                          JunctionStateEvaluator)

OWNER_NORMAL = "NORMAL_NAV"
OWNER_SUPPORT = "TAL_SUPPORT"
OWNER_RELEASE = "TAL_RELEASE"
OWNER_ROLL = "TAL_ROLL"
OWNER_PROBE = "TAL_PROBE"
OWNER_CONFIRM = "TAL_CONFIRM"
OWNER_SAFETY = "SAFETY_GUARD"

TAL_DEFAULTS: Dict[str, object] = {
    # 相位
    "psi": 1.32,
    "omega": 2.5,
    "push_v": 0.9,
    "push_steps": 5,
    "confirm_v": 0.55,
    # 回撤（双上限）
    "release_v": -2.5,
    "release_steps_max": 8,
    "release_material_max_mm": 2.5,
    "release_exit_frames": 3,
    "release_depth_max_mm": 0.55,
    # 确认
    "confirm_frames": 4,
    "confirm_adv_mm": 0.20,
    "confirm_depth_mm": 1.0,
    # 触发
    "jam_win": 4,
    "jam_feed_mm": 0.22,
    "jam_gain_mm": 0.10,
    "jam_depth_mm": 0.15,
    "jam_min_depth_mm": 0.25,
    "jam_pre_mm": 0.80,
    "div_frames": 3,
    "div_cos": 0.0,
    "comp_frames": 2,
    # 预算（次数为**硬上限**，不得多执行一次）
    "phase_max": 3,
    "max_steps": 100,
    # 支撑启发式（明确标记为候选，不作为已验证模型）
    "k2_mm_per_rad": 3.0,
    "expo_min": 2.5,
    "expo_max": 8.0,
    "support_enable": False,
}


class TALController(V3Controller):
    def __init__(self, *args, tal: Optional[Dict] = None, **kw):
        # ---- 强制隔离历史 J2/J3 专用恢复（赋值，不是 setdefault）----
        kw["j2"] = {"names": (), "plan": "off"}
        kw["jx"] = {}
        super().__init__(*args, **kw)
        assert getattr(self, "j2_names", None) == (), f"legacy j2_names={self.j2_names}"
        assert str(self.j2p.get("plan")) == "off", f"legacy j2 plan={self.j2p.get('plan')}"
        for n, c in getattr(self, "jx_cfg", {}).items():
            assert tuple(c.get("names") or ()) == (), f"jx[{n}].names 未关闭"

        cfg = dict(TAL_DEFAULTS)
        for k, v in (tal or {}).items():
            if v is not None:
                cfg[k] = v
        self.tal_cfg = cfg
        self.tal: Optional[Dict] = None
        self.tal_done: Dict[str, Dict] = {}
        self.tal_hists: Dict[str, List[Dict]] = {}
        self.tal_events: List[Dict] = []
        self.legacy_calls = {"j2_start": 0, "j2_step": 0, "jr_start": 0,
                             "jr_step": 0, "wrong_branch": 0, "stall": 0}
        self._owner_log: List[Dict] = []
        self._tal_fh = None
        od = os.environ.get("TAL_OUTDIR")
        if od:
            try:
                self._tal_fh = open(os.path.join(od, "tal_trace.jsonl"), "a",
                                    encoding="utf-8")
            except Exception:
                self._tal_fh = None
        # 归属评价器：每个分叉一个（六状态、含证据原因）
        self.ev: Dict[str, JunctionStateEvaluator] = {}
        for name, mon in self.mons.items():
            self.ev[name] = JunctionStateEvaluator(
                {"name": name, "arc": mon.arc, "target": mon.target,
                 "competitors": list(mon.competitors)},
                mon.grp, {"tol_mm": float(cfg.get("enter_tol", 0.10))})

    # ------------------------------------------------------------------ 记录
    def _emit(self, ev: Dict) -> None:
        self.tal_events.append(ev)
        if self._tal_fh is not None:
            try:
                self._tal_fh.write(json.dumps(ev, ensure_ascii=False,
                                              default=float) + "\n")
                self._tal_fh.flush()
            except Exception:
                pass

    def _near(self, s_w: float) -> Optional[str]:
        best, bd = None, 1e9
        for name, ev in self.ev.items():
            if name in self.tal_done:
                continue
            if ev.arc - float(self.tal_cfg["jam_pre_mm"]) - 5.0 <= s_w <= ev.arc + 3.5:
                d = abs(s_w - ev.arc)
                if d < bd:
                    best, bd = name, d
        return best

    def _eval(self, st: Dict, name: str) -> Dict:
        u = None
        if len(self._j2_tip) >= 3:
            d = np.asarray(self._j2_tip[-1], float) - np.asarray(self._j2_tip[-3], float)
            n = float(np.linalg.norm(d))
            if n > 1e-6:
                u = d / n
        js = self.ev[name].evaluate(st["tip_w"], float(st["s_w"]),
                                    bool(st.get("safety_ok")), u_tip=u,
                                    step=int(self._step_idx))
        js["safety_ok"] = bool(st.get("safety_ok"))
        js["x_w"] = float(st["xtip_w"])
        js["x_c"] = float(st["xtip_c"])
        js["expo"] = float(st["xtip_w"]) - float(st["xtip_c"])
        js["tip"] = np.asarray(st["tip_w"], float).tolist()
        return js

    def _hist(self, name: str, js: Dict) -> List[Dict]:
        h = self.tal_hists.setdefault(name, [])
        h.append(js)
        if len(h) > 40:
            self.tal_hists[name] = h[-40:]
        return self.tal_hists[name]

    # ------------------------------------------------------------------ 触发
    def _trigger(self, st: Dict, js: Dict, h: List[Dict]) -> Optional[str]:
        c = self.tal_cfg
        name = js["junction"]
        if js["state"] == OBSERVATION_INVALID:
            return None
        # 1) 真实进入竞争支：连续 comp_frames 帧 COMPETITOR
        ncf = int(c["comp_frames"])
        if (len(h) >= ncf and all(x["state"] == COMPETITOR for x in h[-ncf:])):
            return "competitor_entry"
        # 2) 受阻：材料在进给、弧长与目标支深度都不动（限定分叉邻域）
        w = int(c["jam_win"])
        if len(h) >= w + 1:
            h0, cur = h[-(w + 1)], h[-1]
            in_zone = (self.ev[name].arc - float(c["jam_pre_mm"]) <= cur["s_w"]
                       <= self.ev[name].arc + 3.5)
            dep_ok = (cur["depth_target"] is not None
                      and (cur["depth_target"] >= float(c["jam_min_depth_mm"])
                           or cur["s_w"] >= self.ev[name].arc - float(c["jam_pre_mm"])))
            if (in_zone and dep_ok
                    and cur["x_w"] - h0["x_w"] >= float(c["jam_feed_mm"])
                    and cur["s_w"] - h0["s_w"] <= float(c["jam_gain_mm"])
                    and (cur["depth_target"] is None or h0["depth_target"] is None
                         or cur["depth_target"] - h0["depth_target"]
                         <= float(c["jam_depth_mm"]))):
                return "jam"
        # 3) 方向持续偏离（未进入任何支腔）
        nf = int(c["div_frames"])
        if len(h) >= nf:
            tail = h[-nf:]
            cs = [x.get("c_theta") for x in tail]
            near = (self.ev[name].arc - 1.0 <= js["s_w"] <= self.ev[name].arc + 3.5)
            if (near and all(x["state"] != COMPETITOR for x in tail)
                    and all(x["state"] != OBSERVATION_INVALID for x in tail)
                    and all(c is not None for c in cs)
                    and all(float(c) <= float(c["div_cos"]) for c in cs)
                    and (tail[-1]["x_w"] - tail[0]["x_w"]) >= 0.15
                    and (tail[-1]["depth_target"] or 0.0) < 0.60):
                return "direction_divergence"
        return None

    # ------------------------------------------------------------------ 状态机
    def _begin(self, st: Dict, js: Dict, reason: str) -> None:
        name = js["junction"]
        if self.prac is not None:
            self._end(False, f"tal_takeover:{reason}", float(st["s_w"]))
        mono = self.mons[name]
        g = mono.grp.get(mono.target)
        theta = R_T = expo_tgt = None
        if g is not None:
            P = np.asarray(g.P, float); s = np.asarray(g.s, float)
            k = int(np.clip(np.searchsorted(s, 2.0), 1, len(P) - 1))
            wt = P[k] - P[0]; n = float(np.linalg.norm(wt))
            if n > 1e-9:
                wt /= n
                _p, t0 = self._ref_point(max(0.0, float(mono.arc) - 2.0))
                t0 = np.asarray(t0, float); t0 /= max(float(np.linalg.norm(t0)), 1e-9)
                theta = float(np.arccos(np.clip(float(np.dot(t0, wt)), -1.0, 1.0)))
            if g.R is not None and len(g.R) >= k + 1:
                R_T = float(np.min(np.asarray(g.R, float)[:k + 1]))
            if theta is not None and R_T is not None:
                expo_tgt = float(np.clip(R_T + float(self.tal_cfg["k2_mm_per_rad"]) * theta,
                                         float(self.tal_cfg["expo_min"]),
                                         float(self.tal_cfg["expo_max"])))
        self.tal = {"name": name, "arc": float(mono.arc), "reason": reason,
                    "phase": "s1_release", "steps": 0, "trial": 1,
                    "support_tried": False, "roll_cmd": 0.0,
                    "anchor": {"depth": js["depth_target"], "d_target": js["d_target"],
                               "d_comp": js["d_comp_min"], "s_w": js["s_w"],
                               "x_w": js["x_w"]},
                    "release_from_x": float(st["xtip_w"]),
                    "release_from_s": float(st["s_w"]),
                    "phase_hist": [], "theta_rad": theta, "R_T": R_T,
                    "expo_target": expo_tgt,
                    "t_enter_comp": (int(self._step_idx)
                                     if reason == "competitor_entry" else None),
                    "t_exit_comp": None, "t_enter_target": None}
        self._emit({"event": "tal_begin", "junction": name, "reason": reason,
                    "step": int(self._step_idx), "s_w": js["s_w"],
                    "state": js["state"], "depth_target": js["depth_target"],
                    "d_target": js["d_target"], "d_comp": js["d_comp_min"],
                    "expo": js["expo"], "theta_deg": (None if theta is None
                                                      else math.degrees(theta)),
                    "R_T": R_T, "expo_target": expo_tgt,
                    "cfg": {k: self.tal_cfg[k] for k in
                            ("psi", "push_v", "release_steps_max",
                             "release_material_max_mm", "phase_max")}})
        self.events.append({"event": f"tal_begin[{name}]", "reason": reason,
                            "s_w": js["s_w"]})

    def _act(self, st: Dict, v_w: float, w_w: float, v_c: float, owner: str,
             substate: str, extra: Optional[Dict] = None) -> Dict:
        tal = self.tal
        self._account(f"tal_{substate}", float(w_w), float(v_w), float(v_c))
        tal["steps"] = int(tal["steps"]) + 1
        if int(tal["steps"]) > int(self.tal_cfg["max_steps"]):
            return self._fail("step_budget")
        log = {"s_w": float(st["s_w"]), "lateral_mm": float(st["lateral_w"]),
               "v_cmd_wire": float(v_w), "omega_cmd_wire": float(w_w),
               "v_cmd_cath": float(v_c),
               "mode": f"tal[{tal['name']}:{tal['phase']}]:{substate}",
               "owner": owner, "controller_class": type(self).__name__,
               "active_junction": tal["name"], "fsm_state": tal["phase"],
               "fsm_substate": substate, "trigger_reason": tal["reason"],
               "action_reason": f"{tal['phase']}/{substate}",
               "legacy_recovery_active": False}
        if extra:
            log.update(extra)
        return {"action": np.array([[float(v_w), float(w_w)],
                                    [float(v_c), 0.0]], float), "log": log}

    def _fail(self, why: str) -> Dict:
        name = self.tal["name"]
        self.tal_done[name] = {"ok": False, "why": why,
                               "trials": int(self.tal["trial"]),
                               "t_enter_comp": self.tal["t_enter_comp"],
                               "t_exit_comp": self.tal["t_exit_comp"]}
        self._emit({"event": "tal_failed", "junction": name, "why": why,
                    "step": int(self._step_idx),
                    "t_enter_comp": self.tal["t_enter_comp"],
                    "t_exit_comp": self.tal["t_exit_comp"],
                    "trials": int(self.tal["trial"]),
                    "max_depth": max([x["depth_target"] or 0.0
                                      for x in self.tal_hists.get(name, [])] or [0.0])})
        self.stop_reason = f"tal_failed:{name}:{why}"
        self.tal = None
        return {"action": None,
                "log": {"mode": "stopped_tal_failed", "stop_reason": self.stop_reason,
                        "owner": OWNER_SAFETY, "controller_class": type(self).__name__,
                        "active_junction": name, "fsm_state": "FAILED",
                        "fsm_substate": why, "legacy_recovery_active": False}}

    def _confirm(self, st: Dict, js: Dict, h: List[Dict]) -> Dict:
        """唯一确认接口：窗口全检 + 深度增长 + 竞争支未进 + 前序顺序。"""
        c = self.tal_cfg
        name = js["junction"]
        need = int(c["confirm_frames"])
        win = JunctionStateEvaluator.window_all(h, TARGET, need, require_safety=True)
        if not win.get("ok"):
            return {"ok": False, "why": win.get("why")}
        adv = JunctionStateEvaluator.advance(h, need, "depth_target")
        if adv is None or adv < float(c["confirm_adv_mm"]):
            return {"ok": False, "why": "insufficient_advance",
                    "adv": adv}
        if js["depth_target"] is None or js["depth_target"] < float(c["confirm_depth_mm"]):
            return {"ok": False, "why": "depth_below_confirm"}
        # 前序分叉必须已在该 step 之前通过
        for other, done in self.tal_done.items():
            if other == name:
                continue
            if float(self.ev[other].arc) < float(self.ev[name].arc) and not done.get("ok"):
                return {"ok": False, "why": f"prior_junction_not_passed:{other}"}
        return {"ok": True, "adv": adv, "window": win.get("window")}

    def _succeed(self, st: Dict, js: Dict, how: str) -> Dict:
        name = js["junction"]
        if self.tal["t_enter_comp"] is not None and self.tal["t_enter_target"] is None:
            self.tal["t_enter_target"] = int(self._step_idx)
        chain = {"t_enter_competitor": self.tal["t_enter_comp"],
                 "t_exit_competitor": self.tal["t_exit_comp"],
                 "t_enter_target": self.tal["t_enter_target"],
                 "t_recovery_confirmed": int(self._step_idx)}
        ordered = True
        if chain["t_enter_competitor"] is not None:
            ordered = (chain["t_enter_competitor"] < (chain["t_exit_competitor"] or 1 << 30)
                       < (chain["t_enter_target"] or 1 << 30)
                       <= chain["t_recovery_confirmed"])
        self.tal_done[name] = {"ok": True, "how": how, "chain": chain,
                               "ordered": ordered, "trials": int(self.tal["trial"]),
                               "depth": js["depth_target"], "roll_cmd": self.tal["roll_cmd"]}
        self._emit({"event": "tal_success", "junction": name, "how": how,
                    "step": int(self._step_idx), "depth": js["depth_target"],
                    "d_target": js["d_target"], "d_comp": js["d_comp_min"],
                    "trials": int(self.tal["trial"]),
                    "roll_cmd": self.tal["roll_cmd"], "chain": chain,
                    "ordered": ordered, "expo": js["expo"]})
        self.tal = None
        self.tal_hists[name] = []
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                "log": {"mode": "tal_restore", "owner": OWNER_NORMAL,
                        "controller_class": type(self).__name__,
                        "active_junction": name, "fsm_state": "S0",
                        "fsm_substate": "restore", "trigger_reason": how,
                        "legacy_recovery_active": False,
                        "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0}}

    # ------------------------------------------------------------------ 单步
    def _tal_step(self, st: Dict) -> Dict:
        tal = self.tal
        c = self.tal_cfg
        name = tal["name"]
        js = self._eval(st, name)
        h = self._hist(name, js)
        tal["phase_hist"].append(tal["phase"])
        if not bool(st.get("safety_ok")):
            self._emit({"event": "tal_safety_block", "junction": name,
                        "step": int(self._step_idx), "s_w": js["s_w"]})
            return self._fail("safety_blocked")

        # ---- S1：有限协同回撤（材料+步数双上限）----
        if tal["phase"] == "s1_release":
            used_x = abs(float(st["xtip_w"]) - float(tal["release_from_x"]))
            exited = JunctionStateEvaluator.window_all(
                h, TARGET, 1, require_safety=False).get("ok", False) is False and \
                (len(h) >= int(c["release_exit_frames"])
                 and all(x["state"] != COMPETITOR for x in h[-int(c["release_exit_frames"]):])
                 and all((x["depth_target"] or 0.0) < float(c["release_depth_max_mm"])
                         for x in h[-int(c["release_exit_frames"]):])
                 and all((x["d_comp_min"] is None)
                         or (x["d_comp_min"] > (x["radius_target"] or 0.0)
                             + float(c["enter_tol"]))
                         for x in h[-int(c["release_exit_frames"]):]))
            material_done = used_x >= float(c["release_material_max_mm"])
            steps_done = int(tal.get("rel_steps", 0)) >= int(c["release_steps_max"])
            if tal["reason"] == "competitor_entry" and exited:
                tal["t_exit_comp"] = int(self._step_idx)
                self._emit({"event": "competitor_exited", "junction": name,
                            "step": int(self._step_idx), "s_w": js["s_w"],
                            "depth_target": js["depth_target"],
                            "d_target": js["d_target"], "d_comp": js["d_comp_min"],
                            "used_material_mm": round(used_x, 3),
                            "window": [x["step"] for x in h[-3:]]})
                tal["phase"] = "s2_roll"
                tal["roll_left"] = int(math.ceil(float(c["psi"])
                                                 / max(float(c["omega"]) * self.step_dt, 1e-9)))
                return self._act(st, 0.0, 0.0, 0.0, OWNER_RELEASE, "release_exit")
            if material_done or steps_done:
                self._emit({"event": "release_budget_end", "junction": name,
                            "reason": tal["reason"], "used_material_mm": round(used_x, 3),
                            "rel_steps": int(tal.get("rel_steps", 0)),
                            "exited": bool(exited), "s_w": js["s_w"],
                            "state": js["state"]})
                if tal["reason"] == "competitor_entry":
                    # 未能真实退出竞争支：不得进入"重新进入目标支"认证
                    return self._fail("competitor_exit_timeout")
                tal["phase"] = "s2_roll"
                tal["roll_left"] = int(math.ceil(float(c["psi"])
                                                 / max(float(c["omega"]) * self.step_dt, 1e-9)))
                return self._act(st, 0.0, 0.0, 0.0, OWNER_RELEASE, "release_end")
            tal["rel_steps"] = int(tal.get("rel_steps", 0)) + 1
            v_w = float(c["release_v"])
            v_c = v_w if js["expo"] <= 3.2 else 0.0   # 禁止导丝缩进导管
            return self._act(st, v_w, 0.0, v_c, OWNER_RELEASE, "retract")

        # ---- S2a：相位量子滚转 ----
        if tal["phase"] == "s2_roll":
            tal["roll_left"] = int(tal.get("roll_left", 0)) - 1
            w = float(c["omega"]) * self.roll_sign
            tal["roll_cmd"] += abs(w) * self.step_dt
            if int(tal["roll_left"]) <= 0:
                tal["phase"] = "s2_push"
                tal["push_left"] = int(c["push_steps"])
                tal["anchor"] = {"depth": js["depth_target"], "s_w": js["s_w"],
                                 "x_w": js["x_w"], "d_target": js["d_target"]}
            return self._act(st, 0.0, w, 0.0, OWNER_ROLL, "roll")

        # ---- S2b：低速试探推进 ----
        if tal["phase"] == "s2_push":
            tal["push_left"] = int(tal.get("push_left", 0)) - 1
            if int(tal["push_left"]) <= 0:
                tal["phase"] = "s2_eval"
            return self._act(st, float(c["push_v"]), 0.0, 0.0, OWNER_PROBE, "push")

        # ---- S2c：响应评价（唯一决策点）----
        if tal["phase"] == "s2_eval":
            chk = self._confirm(st, js, h)
            a = tal.get("anchor") or {}
            d_dep = (None if (js["depth_target"] is None or a.get("depth") is None)
                     else float(js["depth_target"]) - float(a["depth"]))
            self._emit({"event": "tal_eval", "junction": name,
                        "step": int(self._step_idx), "trial": int(tal["trial"]),
                        "state": js["state"], "depth_target": js["depth_target"],
                        "d_depth": d_dep, "d_target": js["d_target"],
                        "d_comp": js["d_comp_min"], "c_theta": js.get("c_theta"),
                        "expo": js["expo"], "confirm": chk,
                        "roll_cmd": tal["roll_cmd"],
                        "aux_release": tal["reason"]})
            if chk.get("ok"):
                return self._succeed(st, js, "confirm_after_trial")
            # 本次 trial 无效：trial 从 1 起，phase_max 为**硬上限**
            if int(tal["trial"]) >= int(c["phase_max"]):
                return self._fail("phase_budget")
            tal["trial"] = int(tal["trial"]) + 1
            tal["phase"] = "s2_roll"
            tal["roll_left"] = int(math.ceil(float(c["psi"])
                                             / max(float(c["omega"]) * self.step_dt, 1e-9)))
            return self._act(st, 0.0, 0.0, 0.0, OWNER_ROLL, "next_phase")

        return self._fail(f"unknown_phase:{tal['phase']}")

    # ------------------------------------------------------------------ 入口
    def _prac_step(self, st: Dict) -> Optional[Dict]:
        self._j2_tip.append(np.asarray(st["tip_w"], float).copy())
        if len(self._j2_tip) > 5:
            self._j2_tip = self._j2_tip[-5:]
        if self.tal is not None:
            out = self._tal_step(st)
            return out
        s_w = float(st["s_w"])
        nm = self._near(s_w)
        if nm is not None:
            js = self._eval(st, nm)
            h = self._hist(nm, js)
            trg = self._trigger(st, js, h)
            if trg is not None:
                self._begin(st, js, trg)
                return self._tal_step(st)
        out = super()._prac_step(st)
        if isinstance(out, dict):
            log = out.setdefault("log", {})
            log.setdefault("owner", OWNER_NORMAL)
            log.setdefault("controller_class", type(self).__name__)
            log.setdefault("active_junction", nm)
            log.setdefault("fsm_state", "S0")
            log.setdefault("fsm_substate", log.get("mode"))
            log.setdefault("trigger_reason", None)
            log.setdefault("action_reason", log.get("mode"))
            log.setdefault("legacy_recovery_active", False)
        return out

    # ------------------------------------------------------------------ 硬隔离
    def _j2_start(self, name, st, reason):     # pragma: no cover - 运行期断言
        self.legacy_calls["j2_start"] += 1
        self._emit({"event": "legacy_blocked", "what": "j2_start",
                    "junction": name, "reason": reason,
                    "step": int(self._step_idx)})
        raise RuntimeError("legacy _j2_start 被调用：历史 J2/J3 恢复未隔离")

    def _j2_step(self, st):                    # pragma: no cover
        self.legacy_calls["j2_step"] += 1
        self._emit({"event": "legacy_blocked", "what": "j2_step",
                    "step": int(self._step_idx)})
        return {"action": None, "log": {"mode": "stopped_legacy_blocked",
                                        "stop_reason": "legacy_j2_step_blocked",
                                        "owner": OWNER_SAFETY}}

    def _wrong_branch(self, s_w, att, lateral):
        self.legacy_calls["wrong_branch"] += 1
        return None

    def _start_jr(self, jc, s_w, lateral, att):
        self.legacy_calls["jr_start"] += 1
        self._emit({"event": "legacy_blocked", "what": "start_jr",
                    "junction": (jc or {}).get("name"), "s_w": s_w,
                    "step": int(self._step_idx)})
        return

    def _jr_step(self, st, err, desired, log):
        self.legacy_calls["jr_step"] += 1
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                "log": {"mode": "legacy_jr_blocked", "owner": OWNER_SAFETY}}

    def _on_stall(self, st, s_w, gain, log):
        self.legacy_calls["stall"] += 1
        return super()._on_stall(st, s_w, gain, log)

    def dump_tal(self, outdir) -> None:
        try:
            from pathlib import Path
            (Path(outdir) / "tal_events.json").write_text(
                json.dumps(self.tal_events, ensure_ascii=False, indent=1,
                           default=float), encoding="utf-8")
        except Exception:
            pass
