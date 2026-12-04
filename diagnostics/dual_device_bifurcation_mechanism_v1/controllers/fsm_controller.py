"""统一分叉状态机（TAL 第三方向执行机制）：S0 正常 / S1 有限协同回撤与支撑调整 / S2 局部重对齐。

与历史控制器的根本差别（任务 §6.5）：
- **没有任何按分叉身份的控制分支**：不读 `name == "J2"`，不查固定路径 ID，
  不使用"已知成功动作序列"。所有动作参数与触发都由当前可观测几何/状态决定；
- 三分叉共用同一个 `trigger()`、同一个 `confirm()`、同一个动作阶梯；
- 支撑目标由**几何公式**给出：`l_e* = clip(R_T + K2 * theta_branch, 2.5, 8.0)`
  （R_T 目标支局部半径 mm，theta_branch 目标支偏折角 rad，K2 为唯一全局系数）；
- 恢复动作阶梯固定：协同回撤 → 相位量子滚转 → 低速试探推进 → 支撑调整 →
  再次滚转/推进（有限次）→ 停止。每一步都有显式预算。

S0 与既有准备协议（`PracticalController._prac_step`）完全共用，因此正常导航段
的动作序列与历史成功前缀一致（可逐位比较）。

不写 DOF、不改物理、不改安全层、不改参考路径与到达判据；只输出
(导丝进给, 导丝滚转, 导管进给) 三类基端速度。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional

import numpy as np

from mech_controller import MechController, _unit

FSM_DEFAULTS: Dict[str, float] = {
    # 相位与推进（全局常量，不分分叉）
    "psi": 1.32,              # 单次相位量子 (rad)
    "omega": 2.5,             # 滚转角速度 (rad/s)
    "push_v": 0.9,            # 试探推进速度 (mm/s)
    "push_steps": 5,
    "enter_v": 0.55,          # 确认推进速度 (mm/s)
    # 回撤
    "release_v": -2.5,
    "release_steps": 8,
    "release_retreat_mm": 0.55,
    "release_depth": 0.55,
    "keep_expo": 3.2,
    # 支撑（几何公式）
    "k2_mm_per_rad": 3.0,
    "expo_min": 2.5,
    "expo_max": 8.0,
    "cath_retract_v": 4.0,
    "cath_steps": 8,
    # 触发
    "jam_win": 4,
    "jam_feed": 0.22,
    "jam_gain": 0.10,
    "jam_depth": 0.15,
    "jam_min_depth": 0.25,
    "jam_pre_mm": 0.80,
    "comp_depth": 0.55,
    "div_frames": 3,
    "div_cos": 0.0,
    # 确认（唯一入口）
    "enter_depth": 1.0,
    "enter_steps": 4,       # 连续 4 帧（3 个间隔）才能达到 0.20 mm 的持续推进
    "enter_tol": 0.10,
    "enter_lead": 0.15,
    "adv_mm": 0.20,
    # 预算
    "phase_max": 3,
    "max_steps": 100,
}


class FSMController(MechController):
    def __init__(self, *args, fsm: Optional[Dict] = None, **kw):
        kw.setdefault("j2", {"names": ()})
        kw.setdefault("jx", {})
        super().__init__(*args, plan=None, **kw)
        cfg = dict(FSM_DEFAULTS)
        for k, v in (fsm or {}).items():
            if v is not None:
                cfg[k] = v
        self.fsm_cfg = cfg
        self.fsm: Optional[Dict] = None
        self.fsm_done: Dict[str, Dict] = {}
        self.fsm_hist: List[Dict] = []
        self.fsm_events: List[Dict] = []

    # ---------------- 观测 ----------------
    def _near_junction(self, s_w: float) -> Optional[str]:
        best, bd = None, 1e9
        # 监测窗口前扩到 6 mm：受阻可能发生在支口之前（历史 p2 在 arc-2 mm 处空推 43 步）。
        # 但 jam 触发本身仍要求 l_T>=0.25 或距分叉<=0.8 mm，因此窗口扩大不会造成远处误触发。
        pad = 6.0
        fwd = 3.5
        for name, mon in self.mons.items():
            if name in self.fsm_done:
                continue
            if mon.arc - pad <= s_w <= mon.arc + fwd:
                d = abs(s_w - mon.arc)
                if d < bd:
                    best, bd = name, d
        return best

    def _branch_features(self, name: str) -> Dict:
        mon = self.mons[name]
        g = mon.grp.get(mon.target)
        out = {"theta_rad": None, "R_T": None, "expo_target": None,
               "target": mon.target, "competitors": list(mon.competitors),
               "arc": float(mon.arc)}
        if g is None:
            return out
        P = np.asarray(g.P, float)
        s = np.asarray(g.s, float)
        k = int(np.clip(np.searchsorted(s, 2.0), 1, len(P) - 1))
        wt = P[k] - P[0]
        n = float(np.linalg.norm(wt))
        if n > 1e-9:
            wt /= n
            _p, t0 = self._ref_point(max(0.0, float(mon.arc) - 2.0))
            t0 = np.asarray(t0, float)
            t0 /= max(float(np.linalg.norm(t0)), 1e-9)
            out["theta_rad"] = float(np.arccos(np.clip(np.dot(t0, wt), -1.0, 1.0)))
        if g.R is not None and len(g.R) >= k + 1:
            out["R_T"] = float(np.min(np.asarray(g.R, float)[:k + 1]))
        if out["theta_rad"] is not None and out["R_T"] is not None:
            le = (out["R_T"]
                  + float(self.fsm_cfg["k2_mm_per_rad"]) * out["theta_rad"])
            out["expo_target"] = float(np.clip(le, float(self.fsm_cfg["expo_min"]),
                                               float(self.fsm_cfg["expo_max"])))
        return out

    def _hist_push(self, st: Dict, name: str) -> None:
        js = self._j2_state(st, name)
        self.fsm_hist.append({"s_w": float(js["s_w"]), "x_w": float(js["xtip_w"]),
                              "l_T": js.get("depth"), "d_T": js.get("d_target"),
                              "c_theta": (None if (self._j2_motion()[0] is None
                                                   or _unit(js.get("axis")) is None)
                                          else float(np.dot(self._j2_motion()[0],
                                                            _unit(js.get("axis")))))})
        if len(self.fsm_hist) > 14:
            self.fsm_hist = self.fsm_hist[-14:]

    # ---------------- 触发（唯一入口） ----------------
    def _trigger(self, st: Dict, name: str) -> Optional[str]:
        cfg = self.fsm_cfg
        h = self.fsm_hist
        w = int(cfg["jam_win"])
        mon = self.mons[name]
        es = self._cur_entry or {}
        comps = (es.get("competitors") or {}) if es.get("junction") == name else {}
        d_t = self._j2_state(st, name).get("d_target")
        # 1) 真实进入竞争支：必须同时满足
        #    (a) 在竞争支走廊内，(b) 沿支深度 >= comp_depth，
        #    (c) 竞争支距离显著小于目标支距离（d_C < d_T - 0.10）。
        #    仅用深度会在共享交汇点误判：目标支与竞争支在分叉点重叠，尖端刚过支口时
        #    两者的投影深度都可以 >0.55（真实运行 step 138 因此误触发 J1）。
        for _n, v in comps.items():
            v = v or {}
            dc = v.get("d_mm")
            dep = v.get("depth_mm")
            if (bool(v.get("inside")) and dc is not None and dep is not None
                    and float(dep) >= float(cfg["comp_depth"])
                    and d_t is not None and float(dc) < float(d_t) - 0.10):
                return "competitor_entry"
        # 2) 受阻：材料在进给、弧长与目标支深度都不动
        #    必须限制在分叉邻域内：`depth_mm` 是最近点投影，远处支段经过附近时会给出
        #    虚假深度（实测 D2_goal step 147 在 arc 72.67 处 l_T 读到 5.92 mm，而 J2
        #    在 78.53），因此不能用"深度大"代替"在分叉处"。
        if len(h) >= w + 1:
            h0, cur = h[-(w + 1)], h[-1]
            pre = (float(mon.arc) - float(cfg["jam_pre_mm"]) <= cur["s_w"]
                   <= float(mon.arc) + 0.2)
            if not (float(mon.arc) - float(cfg["jam_pre_mm"]) <= cur["s_w"]
                    <= float(mon.arc) + 3.5):
                return None
            dep_ok = (pre or (cur["l_T"] is not None
                              and cur["l_T"] >= float(cfg["jam_min_depth"])))
            if (dep_ok and cur["x_w"] - h0["x_w"] >= float(cfg["jam_feed"])
                    and cur["s_w"] - h0["s_w"] <= float(cfg["jam_gain"])
                    and (cur["l_T"] is None or h0["l_T"] is None
                         or cur["l_T"] - h0["l_T"] <= float(cfg["jam_depth"]))):
                return "jam"
        # 3) 方向持续偏离（运动但不朝目标支走）。若已进入某个竞争支腔，
        #    应判为 competitor_entry（上一分支），不能降级成"方向偏离"。
        any_comp_inside = any(bool((v or {}).get("inside")) for v in comps.values())
        nf = int(cfg["div_frames"])
        near = (float(mon.arc) - 1.0 <= float(st["s_w"]) <= float(mon.arc) + 3.5)
        if len(h) >= nf and not any_comp_inside and near:
            tail = h[-nf:]
            cs = [x["c_theta"] for x in tail]
            if (all(c is not None for c in cs)
                    and all(float(c) <= float(cfg["div_cos"]) for c in cs)
                    and (tail[-1]["x_w"] - tail[0]["x_w"]) >= 0.15
                    and (tail[-1]["l_T"] or 0.0) < 0.60):
                return "divergence"
        return None

    # ---------------- 状态机 ----------------
    def _fsm_begin(self, st: Dict, name: str, reason: str) -> None:
        if self.prac is not None:
            self._end(False, f"fsm_takeover:{reason}", float(st["s_w"]))
        js = self._j2_state(st, name)
        feat = self._branch_features(name)
        self.j2 = {"name": name, "arc": feat["arc"], "plan": "fsm", "phase": "release",
                   "left": int(self.fsm_cfg["release_steps"]), "steps": 0, "trial": 0,
                   "roll_cmd": 0.0, "g": None, "eff": False, "cal_sgn": 0.0,
                   "jam_s": float(js["s_w"]), "jam_depth": js.get("depth"),
                   "s0": float(js["s_w"]), "max_depth": float(js.get("depth") or 0.0),
                   "entry_ok": 0, "deep_retry": False, "why": reason,
                   "release_from": float(js["s_w"]), "anchor": None, "probe": False,
                   "support_tried": False, "phase_hist": [], "feat": feat}
        self.fsm = self.j2
        self._mev({"event": "fsm_begin", "junction": name, "reason": reason,
                   "snapshot": self._snap(st, name, "fsm_start"), "features": feat,
                   "cfg": {k: self.fsm_cfg[k] for k in
                           ("psi", "push_v", "k2_mm_per_rad", "phase_max")}})

    def _abort(self, why: str) -> Dict:
        name = self.fsm["name"]
        self.fsm_done[name] = {"ok": False, "why": why,
                               "max_depth": float(self.fsm["max_depth"]),
                               "trials": int(self.fsm["trial"])}
        self._mev({"event": "fsm_failed", "junction": name, "why": why,
                   "max_depth": float(self.fsm["max_depth"]),
                   "trials": int(self.fsm["trial"]),
                   "steps": int(self.fsm["steps"])})
        self.stop_reason = f"fsm_failed:{name}:{why}"
        self.fsm = None
        self.j2 = None
        return {"action": None,
                "log": {"mode": "stopped_fsm_failed", "stop_reason": self.stop_reason}}

    def _succeed(self, st: Dict, js: Dict, how: str) -> Dict:
        name = self.fsm["name"]
        self.fsm_done[name] = {"ok": True, "how": how,
                               "depth": js.get("depth"),
                               "trials": int(self.fsm["trial"]),
                               "roll_cmd": float(self.fsm["roll_cmd"]),
                               "steps": int(self.fsm["steps"])}
        self._mev({"event": "fsm_success", "junction": name, "how": how,
                   "s_w": js.get("s_w"), "depth": js.get("depth"),
                   "d_target": js.get("d_target"), "d_sib": js.get("d_sib"),
                   "trials": int(self.fsm["trial"]),
                   "roll_cmd": float(self.fsm["roll_cmd"]),
                   "expo": js.get("expo")})
        self.fsm = None
        self.j2 = None
        self.fsm_hist = []
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                "log": {"mode": "fsm_restore", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0}}

    def _confirm(self, st: Dict, js: Dict) -> bool:
        """唯一确认接口：走廊 + 安全 + 深度 + 领先 + 竞争支未进 + 持续推进 + 顺序。"""
        cfg = self.fsm_cfg
        name = self.fsm["name"]
        dep, dT, dS = js.get("depth"), js.get("d_target"), js.get("d_sib")
        rad = js.get("radius")
        if dep is None or dT is None or rad is None:
            return False
        if not bool(st.get("safety_ok")):
            return False
        if float(dT) > float(rad) + float(cfg["enter_tol"]):
            return False
        if float(dep) < float(self.fsm_cfg["enter_depth"]):
            return False
        if dS is not None and (float(dS) - float(dT)) < float(cfg["enter_lead"]):
            return False
        es = self._cur_entry or {}
        if es.get("junction") != name:
            return False
        # 不使用 es["state"]：继承的 JunctionEntryMonitor 在共享交汇点会把目标支本身
        # 的邻域判成竞争支（b155 与 b156 在 J1 的走廊重叠），导致永久 entered_competitor。
        # 竞争支归属一律用"距离 + 深度"相对判据（下面的 veto）。
        for _n, v in (es.get("competitors") or {}).items():
            d = v.get("depth_mm")
            dc = v.get("d_mm")
            if d is None or dc is None:
                return False        # 信息缺失 → fail-safe（视为已进入）
            # 只有"在竞争支走廊内 + 深度达标 + 确实离竞争支更近"才否决。
            # 共享交汇点附近两支走廊重叠，深度大但距离更远不算进入竞争支
            # （真实运行 J1 step 153：b155 depth=1.01 mm 但 d=5.27 mm >> d_T=0.80 mm）。
            if (bool(v.get("inside")) and float(d) >= float(cfg["comp_depth"])
                    and float(dc) < float(dT) - 0.10):
                return False
        h = self.fsm.get("adv_hist") or []
        if len(h) >= int(cfg["enter_steps"]):
            w = h[-int(cfg["enter_steps"]):]
            if w[-1][1] - w[0][1] < float(cfg["adv_mm"]):
                return False
        else:
            return False
        return True

    def _fsm_step(self, st: Dict) -> Dict:
        f = self.fsm
        cfg = self.fsm_cfg
        name = f["name"]
        js = self._j2_state(st, name)
        dep, dT, dS, expo = js.get("depth"), js.get("d_target"), js.get("d_sib"), js.get("expo")
        if dep is not None and dep > f["max_depth"]:
            f["max_depth"] = float(dep)
        ah = f.get("adv_hist")
        if ah is None:
            ah = f["adv_hist"] = []
        ah.append((float(js["s_w"]), float(dep or 0.0)))
        if len(ah) > 8:
            f["adv_hist"] = ah[-8:]
        f["phase_hist"].append(f["phase"])
        if f["phase_hist"] and len(f["phase_hist"]) > 200:
            f["phase_hist"] = f["phase_hist"][-200:]
        # 显式步数预算：超出即显式失败（不依赖 _j2_action 的外层预算）
        if int(f["steps"]) > int(cfg["max_steps"]):
            return self._abort("step_budget")

        # ---- S1：有限协同回撤 ----
        if f["phase"] == "release":
            moved = float(f["release_from"]) - float(js["s_w"])
            dep_out = (dep is not None and dep <= float(cfg["release_depth"]))
            comp_ok = True
            es = self._cur_entry or {}
            if es.get("junction") == name:
                d_t_r = js.get("d_target")
                for _n, v in (es.get("competitors") or {}).items():
                    d = v.get("depth_mm")
                    dc = v.get("d_mm")
                    if d is None or dc is None:
                        comp_ok = False
                    elif (bool(v.get("inside")) and float(d) >= float(cfg["comp_depth"])
                          and d_t_r is not None and float(dc) < float(d_t_r) - 0.10):
                        comp_ok = False
            full_exit = bool(dep_out and comp_ok
                             and float(js["s_w"]) <= float(f["arc"]) + 0.15)
            if full_exit or f["left"] <= 0:
                rstate = ("exit_confirmed" if full_exit else
                          "partial_release" if (moved >= float(cfg["release_retreat_mm"])
                                               or dep_out) else "release_timeout")
                self._mev({"event": "fsm_release_done", "junction": name,
                           "trial": int(f["trial"]), "state": rstate,
                           "moved_mm": moved, "depth": dep, "sib_ok": comp_ok,
                           "s_w": js["s_w"]})
                f["phase"] = "roll"
                f["left"] = int(math.ceil(float(cfg["psi"])
                                          / max(float(cfg["omega"]) * self.step_dt, 1e-9)))
                return self._j2_action(st, 0.0, 0.0, 0.0, "release_done")
            f["left"] -= 1
            v_w = float(cfg["release_v"])
            v_c = v_w if expo <= float(cfg["keep_expo"]) else 0.0
            return self._j2_action(st, v_w, 0.0, v_c, "release")

        # ---- S2a：相位量子滚转（尖端已卸载） ----
        if f["phase"] == "roll":
            f["left"] -= 1
            w = float(cfg["omega"]) * self.roll_sign
            f["roll_cmd"] += abs(w) * self.step_dt
            if f["left"] <= 0:
                f["phase"] = "push"
                f["left"] = int(cfg["push_steps"])
                f["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                               "s_w": js["s_w"]}
            return self._j2_action(st, 0.0, w, 0.0, "roll")

        # ---- S2b：低速试探推进 ----
        if f["phase"] == "push":
            f["left"] -= 1
            if f["left"] <= 0:
                f["phase"] = "eval"
                f["left"] = 1
            return self._j2_action(st, float(cfg["push_v"]), 0.0, 0.0, "push")

        # ---- S2c：响应评价（决定下一步） ----
        if f["phase"] == "eval":
            a = f.get("anchor") or {}
            d_dep = (float(dep) - float(a["depth"])) if (dep is not None
                                                        and a.get("depth") is not None) else None
            u, adv = self._j2_motion()
            axis = _unit(js.get("axis"))
            cth = (None if (u is None or axis is None) else float(np.dot(u, axis)))
            self._mev({"event": "fsm_trial_eval", "junction": name,
                       "trial": int(f["trial"]), "phase_tried": f.get("last_action"),
                       "s_w": js["s_w"], "depth": dep, "d_depth": d_dep,
                       "d_target": dT, "d_sib": dS, "inside": js.get("inside"),
                       "expo": expo, "c_theta": cth, "support_tried": f["support_tried"],
                       "max_depth": float(f["max_depth"])})
            if self._confirm(st, js):
                return self._succeed(st, js, "confirm")
            if d_dep is not None and d_dep >= float(cfg["adv_mm"]):
                f["phase"] = "confirm"
                f["left"] = 6
                return self._j2_action(st, float(cfg["enter_v"]), 0.0, 0.0, "eval_confirm")
            # 支撑调整（仅一次，几何公式给出目标露出量）
            if not f["support_tried"] and f["feat"].get("expo_target") is not None:
                tgt = float(f["feat"]["expo_target"])
                if expo is not None and expo < tgt - 0.2:
                    f["support_tried"] = True
                    f["phase"] = "support"
                    f["left"] = int(cfg["cath_steps"])
                    f["last_action"] = "support"
                    self._mev({"event": "fsm_support_begin", "junction": name,
                               "expo": expo, "expo_target": tgt,
                               "R_T": f["feat"]["R_T"],
                               "theta_deg": (None if f["feat"]["theta_rad"] is None
                                             else math.degrees(f["feat"]["theta_rad"]))})
                    return self._j2_action(st, 0.0, 0.0, 0.0, "support_begin")
            f["trial"] += 1
            if int(f["trial"]) > int(cfg["phase_max"]):
                return self._abort("phase_budget")
            f["phase"] = "release"
            f["left"] = int(cfg["release_steps"])
            f["release_from"] = float(js["s_w"])
            f["last_action"] = f"roll{f['trial']}"
            return self._j2_action(st, 0.0, 0.0, 0.0, "eval_next")

        # ---- S1b：支撑调整（导管后置到几何目标露出量） ----
        if f["phase"] == "support":
            tgt = float(f["feat"]["expo_target"])
            if expo is None or expo >= tgt - 0.15 or f["left"] <= 0:
                self._mev({"event": "fsm_support_done", "junction": name,
                           "expo": expo, "expo_target": tgt, "s_w": js["s_w"]})
                f["phase"] = "push"
                f["left"] = int(cfg["push_steps"])
                return self._j2_action(st, 0.0, 0.0, 0.0, "support_done")
            f["left"] -= 1
            v_c = -abs(float(cfg["cath_retract_v"])) if bool(st.get("safety_ok")) else 0.0
            return self._j2_action(st, 0.0, 0.0, v_c, "support")

        # ---- 确认推进 ----
        if f["phase"] == "confirm":
            f["left"] -= 1
            if self._confirm(st, js):
                return self._succeed(st, js, "confirm_push")
            if f["left"] <= 0:
                f["trial"] += 1
                if int(f["trial"]) > int(cfg["phase_max"]):
                    return self._abort("confirm_timeout")
                f["phase"] = "release"
                f["left"] = int(cfg["release_steps"])
                f["release_from"] = float(js["s_w"])
                return self._j2_action(st, 0.0, 0.0, 0.0, "confirm_timeout")
            return self._j2_action(st, float(cfg["enter_v"]), 0.0, 0.0, "confirm")

        return self._j2_action(st, 0.0, 0.0, 0.0, f"unknown:{f['phase']}")

    # ---------------- 入口 ----------------
    def _push_tip(self, st: Dict) -> None:
        self._j2_tip.append(np.asarray(st["tip_w"], float).copy())
        if len(self._j2_tip) > 5:
            self._j2_tip = self._j2_tip[-5:]

    def _prac_step(self, st: Dict) -> Optional[Dict]:
        if self.fsm is not None:
            self._push_tip(st)
            return self._fsm_step(st)
        nm = self._near_junction(float(st["s_w"]))
        if nm is not None:
            self._hist_push(st, nm)
            trg = self._trigger(st, nm)
            if trg is not None:
                self._fsm_begin(st, nm, trg)
                self._push_tip(st)
                return self._fsm_step(st)
        return super()._prac_step(st)
