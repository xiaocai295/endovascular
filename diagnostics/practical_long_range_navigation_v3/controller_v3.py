"""Practical v2：p2 成功前段 + J2 局部受阻恢复/分支引导（只在目标分叉邻域接管）。

设计依据（全部来自 v1 的真实记录，见 REPORT 与 p2 的 run_nav.json）：

1. p2 在 J2 的失效是**材料在进给、尖端零推进**：
   step 190–232 共 43 步，导丝材料 +3.97 mm、导管材料 +4.08 mm，`arc_w` 只在
   79.19±0.05 mm 徘徊；分叉前准备协议的 creep 没有“实际响应”检查，因此一路推到
   90 步预算耗尽。本类在接管后加 4 步滚动窗口的受阻判据（材料输入 vs 真实尖端推进
   vs 目标支进入深度），命中即中断，不再空耗。
2. p2 卡住时尖端在 b153 口部 0.8–0.95 mm、`d_target≈0.95`（b153 半径 0.66–0.79），
   尖端切向与支轴夹角 170° —— J 头在分叉嵴上折回，继续推只会加深折叠。
   因此恢复必须先**卸载**（有限协同回撤）再换相位重推，而不是原地加力。
3. p1 的 `jr_backout` 把导丝单独回撤 24 步（−7.9 mm），导管未动，露出量变成 −6.0 mm，
   导丝尖端缩进导管内，之后 24 步完全无效。本类的回撤一律**协同**（保持露出量），
   并把“回撤是否真的退出”与“回撤超时”分开处理。
4. 滚转传递是位置依赖的（J1 前 3.6%，J2 前 60.7%，回撤到 arc 77.4 时接近 100%），
   所以相位搜索必须在**尖端自由**（已退出支口）时下发滚转，再低速重推。

只输出两台器械的 (基端进给 mm/s, 基端滚转角速度 rad/s)；不读写 DOF、不改物理、
不改安全层、不改参考路径与到达判据。
"""
from __future__ import annotations

import json
import os
from typing import Dict, List, Optional

import numpy as np

from controller_practical import PracticalController


def _unit(v) -> Optional[np.ndarray]:
    a = np.asarray(v, float)
    n = float(np.linalg.norm(a))
    if n < 1e-12:
        return None
    return a / n


J2_DEFAULTS: Dict[str, object] = {
    # ---- 接管位置 ----
    "names": ("J2", "J3"),     # 局部恢复模块适用的分叉（J1 仍保持原样）
    "jam_pre_mm": 0.0,         # >0 时允许在分叉前该距离内、尚未入支就判受阻
    "eval_tol_mm": 0.10,       # trial_eval 走廊容差（J2 保持 0.10 = D 行为）
    "cfm_tol_mm": 0.0,         # 进入确认走廊容差（J2 保持 0.0 = 严格）
    "require_sustained": False,  # 确认时是否要求连续净推进
    "entry_sustained_mm": 0.30,
    "entry_lead_mm": 0.15,
    "release_require_all_outlets": False,
    "release_half_roll_on_partial": False,
    "enter_timeout_push": False,
    "enter_budget_refresh": 0,
    "deep_enter_depth": 0.0,
    "deep_enter_lead_mm": 0.30,
    "deep_enter_align_deg": 45.0,
    "plan": "phase",           # phase | long | ratchet | off
    "handover": "jam",         # jam（等受阻再接管，前缀与 p2 逐位一致）| pre（提前接管）
    "act_s": 77.4,             # pre 模式的接管弧长
    "pre_enter_depth": 0.0,    # >0 时接近阶段提前转入 enter（默认关闭，保持 p2 前缀）
    # ---- 受阻判据（4 步窗口）----
    "jam_win": 4,
    "jam_feed_mm": 0.22,       # 窗口内材料进给下限
    "jam_gain_mm": 0.10,       # 窗口内真实尖端弧长推进上限
    "jam_depth_mm": 0.15,      # 窗口内目标支进入深度增量上限
    "jam_min_depth": 0.45,     # 只有已经到支口才判受阻
    # ---- 释放（协同回撤）----
    "release_v": -2.5,
    "release_depth": 0.55,     # 目标支局部深度回落到此值以下即认为卸载
    "release_retreat_mm": 0.55,
    "release_steps": 8,
    "keep_expo": 3.2,          # 露出量低于此值时导管同步回撤，避免导丝缩进导管
    # ---- 相位搜索 ----
    "roll_omega": 2.5,
    "roll_rad": 1.31,          # 每次试验累计的基端滚转增量（≈75°）
    "roll_max": 6,
    "push_v": 1.0,
    "push_steps": 5,
    "probe_steps": 3,          # trial 0（不滚转）的试探步数
    "dither_w": 0.0,           # ratchet 方案用：推时叠加的滚转抖动幅值
    # ---- 进入确认 ----
    "enter_v": 0.55,
    "enter_dither_w": 0.30,
    "enter_dither_every": 2,
    "enter_depth": 2.0,
    "enter_steps": 3,
    "enter_budget": 24,
    # ---- 导管露出量 ----
    "expo_target": 2.5,        # approach 阶段沿用 p2（PRAC_CATH_EXPO=2.5）
    "long_expo": 6.0,          # long 方案：把导管后置，给导丝更长自由段
    "cath_retract_v": -1.8,
    "cath_retract_steps": 12,
    # ---- 预算 ----
    "max_steps": 132,
    "deep_retry_steps": 26,
}


class V3Controller(PracticalController):
    def __init__(self, *args, j2: Optional[Dict] = None, jx: Optional[Dict] = None,
                 **kw):
        super().__init__(*args, **kw)
        jx = dict(jx or {})
        # `j2=` 是 `jx["J2"]` 的等价入口。历史实现只在签名里保留该形参、
        # 函数体从未读取，导致 `j2={"names": ()}` 静默无效。这里显式合并；
        # 同一 key 被两处赋不同值时直接报错，避免再次静默覆盖。
        if j2:
            merged = dict(jx.get("J2") or {})
            for k, v in j2.items():
                if (k in merged and merged[k] is not None and v is not None
                        and merged[k] != v):
                    raise ValueError(
                        f"j2 与 jx['J2'] 对 {k!r} 给出冲突值: "
                        f"{merged[k]!r} vs {v!r}")
                merged[k] = v
            jx["J2"] = merged
        base = dict(J2_DEFAULTS)
        for k, v in (jx.get("J2") or {}).items():
            if v is not None:
                base[k] = v
        p = dict(base)
        self.jx_cfg: Dict[str, Dict] = {"J2": p}
        for name in p["names"]:
            cfg = dict(base)
            for k, v in (jx.get(name) or {}).items():
                if v is not None:
                    cfg[k] = v
            cfg["names"] = tuple(p["names"])
            self.jx_cfg[name] = cfg
        self.j2p = p
        self.j2_names = tuple(p["names"])
        self.j2: Optional[Dict] = None
        self.j2_done: Dict[str, bool] = {n: False for n in p["names"]}
        self.j2_events: List[Dict] = []
        self._j2_hist: List[Dict] = []
        self._j2_tip: List[np.ndarray] = []
        self.j2_trace_fh = None
        self._outdir = None
        self._stop_path = None
        od = os.environ.get("PRAC_OUTDIR")
        if od:
            self._outdir = od
            self._stop_path = os.path.join(od, "STOP")
            try:
                os.makedirs(od, exist_ok=True)
                self.j2_trace_fh = open(os.path.join(od, "j2_trace.jsonl"), "a",
                                        encoding="utf-8")
            except Exception:
                self.j2_trace_fh = None

    # ------------------------------------------------------------------
    def request_interrupt(self) -> None:
        """由 runner 的信号处理器置位；在下一个控制步内干净停止（不抛异常穿透 SOFA）。"""
        self.interrupt_requested = True

    def step(self, st: Dict) -> Dict:
        # SOFA 会覆盖 SIGINT 处理器，因此停止必须通过“置位 / STOP 文件”在控制步内完成，
        # 不能在 SOFA C++ 调用途中抛异常（实测会触发 SOFA 致命回溯并丢失归档）。
        interrupted = bool(getattr(self, "interrupt_requested", False))
        if not interrupted and self._stop_path:
            try:
                interrupted = os.path.exists(self._stop_path)
            except Exception:
                interrupted = False
        if interrupted:
            self.stop_reason = "interrupted"
            return {"action": None,
                    "log": {"mode": "stopped_interrupted",
                            "stop_reason": "interrupted"},
                    "stop": "interrupted"}
        return super().step(st)

    # ------------------------------------------------------------------
    def _dump(self, ev: Dict) -> None:
        if self.j2_trace_fh is None:
            return
        try:
            self.j2_trace_fh.write(json.dumps(ev, ensure_ascii=False, default=float) + "\n")
            self.j2_trace_fh.flush()
        except Exception:
            pass

    def _ev(self, ev: Dict) -> None:
        self.j2_events.append(ev)
        self._dump(ev)

    # ------------------------------------------------------------------
    # 观测辅助
    # ------------------------------------------------------------------
    def _j2_geom(self, name: str):
        mon = self.mons.get(name)
        if mon is None:
            return None
        return mon.grp.get(mon.target)

    def _j2_state(self, st: Dict, name: str) -> Dict:
        """本步 J2 相关真实量（全部只读观测）。"""
        es = self._cur_entry or {}
        out = {"s_w": float(st["s_w"]), "xtip_w": float(st["xtip_w"]),
               "xtip_c": float(st["xtip_c"]),
               "expo": float(st["xtip_w"]) - float(st["xtip_c"]),
               "depth": None, "d_target": None, "d_sib": None,
               "inside": False, "radius": None, "axis": None,
               "state": es.get("state")}
        if es.get("junction") == name:
            out["depth"] = es.get("depth_target_mm")
            out["d_target"] = es.get("d_target_mm")
            out["inside"] = bool(es.get("target_inside"))
            comps = es.get("competitors") or {}
            first = (self.mons[name].competitors or [None])[0]
            if first is not None and first in comps:
                out["d_sib"] = comps[first].get("d_mm")
        g = self._j2_geom(name)
        if g is not None:
            pr = g.project(st["tip_w"])
            out["radius"] = pr["radius_mm"]
            out["axis"] = pr["tangent"]
            if out["depth"] is None:
                out["depth"] = pr["depth_mm"]
                out["d_target"] = pr["d_mm"]
                out["inside"] = bool(pr["inside_corridor"])
        return out

    def _j2_motion(self):
        """最近 3 步真实尖端位移（方向/大小），用于判断是否在朝目标支走。"""
        if len(self._j2_tip) < 3:
            return None, 0.0
        d = self._j2_tip[-1] - self._j2_tip[-3]
        n = float(np.linalg.norm(d))
        return (_unit(d), n)

    def _j2_name_at(self, s_w: float, pad: float = 1.5, fwd: float = 3.5
                    ) -> Optional[str]:
        for name, arc in self.junctions:
            if name in self.j2_names and not self.j2_done.get(name):
                if (arc - pad) <= float(s_w) <= (arc + fwd):
                    return name
        return None

    def _jam_now(self, name: str) -> bool:
        # 使用**该分叉自己的**阈值（J2 与 J3 的受阻定义不同）
        cfg = self.jx_cfg.get(name, self.j2p) if hasattr(self, "jx_cfg") else self.j2p
        h = self._j2_hist
        w = int(cfg["jam_win"])
        if len(h) < w + 1:
            return False
        h0, cur = h[-(w + 1)], h[-1]
        if cur["depth"] is None or h0["depth"] is None:
            return False
        pre_mm = float(cfg.get("jam_pre_mm") or 0.0)
        arc = None
        for n, a in self.junctions:
            if n == name:
                arc = float(a)
                break
        pre_ok = bool(pre_mm > 0.0 and arc is not None
                      and float(cur["s_w"]) >= arc - pre_mm)
        dep_ok = bool(cur["depth"] >= float(cfg["jam_min_depth"])) or pre_ok
        return bool(
            dep_ok
            and (cur["xtip_w"] - h0["xtip_w"]) >= float(cfg["jam_feed_mm"])
            and (cur["s_w"] - h0["s_w"]) <= float(cfg["jam_gain_mm"])
            and (cur["depth"] - h0["depth"]) <= float(cfg["jam_depth_mm"]))

    # ------------------------------------------------------------------
    def _j2_start(self, name: str, st: Dict, reason: str) -> None:
        # 每个分叉使用自己的参数与独立历史（不继承上一分叉的增益/计数）
        if name in self.jx_cfg:
            self.j2p = self.jx_cfg[name]
        s_w = float(st["s_w"])
        arc = float([a for n, a in self.junctions if n == name][0])
        if self.prac is not None:
            self._end(False, f"j2_takeover:{reason}", s_w)
        # 沿用准备协议实测的滚转增益（若存在），使期望方向语义连续
        g = None
        eff = False
        cal_sgn = 0.0
        for e in reversed([x for x in self.prac_events if x.get("junction") == name]):
            if e.get("event") == "calibration":
                g = e.get("g")
                eff = bool(e.get("eff"))
                cal_sgn = float(e.get("sgn") or 0.0)
                break
        stt = self._j2_state(st, name)
        phase = "hold" if reason in ("takeover", "jam") else "approach"
        if str(self.j2p["plan"]) == "long" and reason != "prep_end":
            phase = "cath_retract"
        approach_expo = (float(self.j2p["long_expo"])
                         if str(self.j2p["plan"]) == "long"
                         else float(self.j2p["expo_target"]))
        self.j2 = {"name": name, "arc": arc, "plan": str(self.j2p["plan"]),
                   "approach_expo": approach_expo,
                   "phase": phase,
                   "left": (1 if phase == "hold" else
                            int(self.j2p["cath_retract_steps"]) if phase == "cath_retract"
                            else 0),
                   "steps": 0, "trial": 0, "roll_cmd": 0.0,
                   "g": g, "eff": eff, "cal_sgn": cal_sgn,
                   "jam_s": s_w, "jam_depth": stt.get("depth"),
                   "s0": s_w, "max_depth": float(stt.get("depth") or 0.0),
                   "entry_ok": 0, "deep_retry": False, "why": reason,
                   "release_from": None, "anchor": None, "probe": False}
        self._ev({"event": "j2_begin", "junction": name, "reason": reason,
                  "s_w": s_w, "arc": arc, "depth": stt.get("depth"),
                  "d_target": stt.get("d_target"), "d_sib": stt.get("d_sib"),
                  "expo": stt.get("expo"), "g": g, "eff": eff,
                  "plan": self.j2["plan"], "phase": phase})
        self.events.append({"event": f"j2_begin[{name}]", "reason": reason,
                            "s_w": s_w})

    # ------------------------------------------------------------------
    def _j2_action(self, st: Dict, v_w: float, w_w: float, v_c: float,
                   tag: str, extra: Optional[Dict] = None) -> Dict:
        j = self.j2
        js = self._j2_state(st, j["name"])
        self._account(f"j2_{tag}", float(w_w), float(v_w), float(v_c))
        if v_w <= 0:
            self._push_anchor_s = None
            self._push_steps = 0
        j["steps"] = int(j["steps"]) + 1
        log = {"s_w": float(st["s_w"]), "lateral_mm": float(st["lateral_w"]),
               "v_cmd_wire": float(v_w), "omega_cmd_wire": float(w_w),
               "v_cmd_cath": float(v_c),
               "mode": f"j2[{j['name']}:{j['plan']}]:{tag}",
               "j2": {"phase": j["phase"], "trial": int(j["trial"]),
                      "left": int(j["left"]), "steps": int(j["steps"]),
                      "depth": js.get("depth"), "d_target": js.get("d_target"),
                      "d_sib": js.get("d_sib"), "inside": js.get("inside"),
                      "radius": js.get("radius"), "expo": js.get("expo"),
                      "roll_cmd": float(j["roll_cmd"])}}
        if extra:
            log["j2"].update(extra)
        if j["steps"] > int(self.j2p["max_steps"]):
            self.stop_reason = f"j2_search_exhausted:{j['name']}"
            self._ev({"event": "j2_exhausted", "junction": j["name"],
                      "s_w": float(st["s_w"]), "steps": int(j["steps"]),
                      "max_depth": float(j["max_depth"]),
                      "jam_depth": j["jam_depth"]})
            log["mode"] = "stopped_j2_exhausted"
            log["stop_reason"] = self.stop_reason
            return {"action": None, "log": log, "stop": self.stop_reason}
        return {"action": np.array([[float(v_w), float(w_w)],
                                    [float(v_c), 0.0]], float), "log": log}

    def _corridor_ok(self, st: Dict, js: Dict, dT, tol: float) -> bool:
        """统一走廊口径：d <= R + tol；tol>0 时必须同时通过安全层。"""
        rad = js.get("radius")
        if dT is None or rad is None:
            return False
        if float(dT) > float(rad) + float(tol):
            return False
        dep = js.get("depth")
        if dep is None or float(dep) <= 0.05:
            return False
        if float(tol) > 0.0 and not bool(st.get("safety_ok")):
            return False
        return True

    def _cfm_ok(self, st: Dict, js: Dict, dT) -> bool:
        tol = float(self.j2p.get("cfm_tol_mm") or 0.0)
        if tol <= 0.0:
            return bool(js.get("inside"))
        return self._corridor_ok(st, js, dT, tol)

    def _entry_sustained(self, j: Dict) -> bool:
        h = j.get("adv_hist") or []
        need = int(self.j2p.get("enter_steps", 3))
        if len(h) < need:
            return False
        w = h[-need:]
        return bool(w[-1][1] - w[0][1] >= float(
            self.j2p.get("entry_sustained_mm", 0.30)))

    def _sib_depth_ok(self, js: Dict) -> bool:
        """竞争支是否都已真正退出（按真实支口深度，不看目标支投影）。"""
        if self.j2 is None:
            return True
        mon = self.mons.get(self.j2["name"])
        if mon is None:
            return True
        es = self._cur_entry or {}
        if es.get("junction") != self.j2["name"]:
            return True
        for _n, v in (es.get("competitors") or {}).items():
            d = v.get("depth_mm")
            if d is not None and float(d) >= 0.55:
                return False
        return True

    def _deep_entry_ok(self, st: Dict, js: Dict, j: Dict) -> bool:
        """第二确认口径：深度明显超过分叉过渡区 + 安全通过 + 明显领先竞争支
        + 尖端真实运动方向与目标支轴一致。不放大走廊半径。"""
        dd = float(self.j2p.get("deep_enter_depth") or 0.0)
        if dd <= 0.0:
            return False
        dep, dT, dS = js.get("depth"), js.get("d_target"), js.get("d_sib")
        if dep is None or dT is None or dS is None or float(dep) < dd:
            return False
        if not bool(st.get("safety_ok")):
            return False
        if float(dS) - float(dT) < float(self.j2p.get("deep_enter_lead_mm", 0.30)):
            return False
        u, _ = self._j2_motion()
        axis = _unit(js.get("axis"))
        if u is None or axis is None:
            return False
        ang = float(np.degrees(np.arccos(
            float(np.clip(np.dot(u, axis), -1.0, 1.0)))))
        return bool(ang <= float(self.j2p.get("deep_enter_align_deg", 45.0)))

    def _cath_follow(self, st: Dict, v_w: float, expo: float) -> float:
        v_c, _gate = self._cath_gate(
            st["xtip_w"], st["xtip_c"], st["s_c"], bool(st.get("safety_ok")),
            st["vessel_clearance_at"], st.get("spatial"),
            float(expo), self.cfg.v_cath_max, v_w)
        return float(v_c)

    def _clearance_ahead(self, st: Dict) -> float:
        try:
            return float(st["vessel_clearance_at"](st["s_c"],
                                                   self.cfg.cath_lookahead_mm))
        except Exception:
            return float("nan")

    def _j2_success(self, st: Dict, js: Dict) -> Dict:
        j = self.j2
        self._ev({"event": "j2_success", "junction": j["name"],
                  "s_w": js["s_w"], "depth": js.get("depth"),
                  "d_target": js.get("d_target"), "d_sib": js.get("d_sib"),
                  "trials": int(j["trial"]), "roll_cmd": float(j["roll_cmd"]),
                  "jam_depth": j["jam_depth"],
                  "max_depth": float(j["max_depth"]),
                  "expo": js.get("expo")})
        self.events.append({"event": f"j2_success[{j['name']}]",
                            "s_w": js["s_w"], "depth": js.get("depth")})
        self.j2_done[j["name"]] = True
        self.j2 = None
        v_c = self._cath_follow(st, 0.0, float(self.j2p["expo_target"]))
        return {"action": np.array([[0.0, 0.0], [float(v_c), 0.0]], float),
                "log": {"s_w": float(st["s_w"]), "mode": "j2_restore",
                        "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0,
                        "v_cmd_cath": float(v_c),
                        "j2": {"phase": "restore", "trials": int(j["trial"]),
                               "depth": js.get("depth")}}}

    def _j2_give_up(self, st: Dict, js: Dict, why: str) -> Dict:
        j = self.j2
        self.stop_reason = f"j2_search_exhausted:{j['name']}"
        self._ev({"event": "j2_exhausted", "junction": j["name"], "why": why,
                  "s_w": js["s_w"], "trials": int(j["trial"]),
                  "max_depth": float(j["max_depth"]),
                  "jam_depth": j["jam_depth"]})
        self.j2 = None
        return {"action": None,
                "log": {"mode": "stopped_j2_exhausted",
                        "stop_reason": self.stop_reason},
                "stop": self.stop_reason}

    # ------------------------------------------------------------------
    def _prac_step(self, st: Dict) -> Optional[Dict]:
        # 每步登记真实量（只读，不改变任何动作）
        try:
            nm = self._j2_name_at(float(st["s_w"]), pad=6.0, fwd=3.5)
            if nm is None and self.j2 is not None:
                nm = self.j2["name"]
            if nm is not None:
                js = self._j2_state(st, nm)
                self._j2_hist.append({"s_w": js["s_w"], "xtip_w": js["xtip_w"],
                                      "xtip_c": js["xtip_c"],
                                      "depth": js["depth"],
                                      "d_target": js["d_target"],
                                      "d_sib": js["d_sib"]})
                if len(self._j2_hist) > 12:
                    self._j2_hist = self._j2_hist[-12:]
            self._j2_tip.append(np.asarray(st["tip_w"], float).copy())
            if len(self._j2_tip) > 5:
                self._j2_tip = self._j2_tip[-5:]
        except Exception:
            pass
        # J2 机器优先（被父类恢复层抢占时挂起，保留状态）
        if self.j2 is not None:
            if self.jr is not None or self.script or self.ego is not None:
                return None
            return self._j2_step(st)
        if self.j2p["plan"] != "off":
            nm = self._j2_name_at(float(st["s_w"]))
            if nm is not None:
                pre = (str(self.j2p["handover"]) == "pre"
                       and float(st["s_w"]) >= float(self.j2p["act_s"]))
                if pre or self._jam_now(nm):
                    self._j2_start(nm, st, "pre" if pre else "takeover")
                    return self._j2_step(st)
        out = super()._prac_step(st)
        if (out is None and self.prac is None and self.jr is None
                and not self.script and self.ego is None and not self.recovering):
            nm = self._j2_name_at(float(st["s_w"]), pad=1.0, fwd=2.0)
            if nm is not None:
                self._j2_start(nm, st, "prep_end")
                return self._j2_step(st)
        return out

    # ------------------------------------------------------------------
    def _j2_step(self, st: Dict) -> Dict:
        j = self.j2
        p = self.j2p
        js = self._j2_state(st, j["name"])
        dep, dT, dS = js.get("depth"), js.get("d_target"), js.get("d_sib")
        expo = js.get("expo")
        if dep is not None and dep > j["max_depth"]:
            j["max_depth"] = float(dep)
        ah = j.get("adv_hist")
        if ah is None:
            ah = j["adv_hist"] = []
        ah.append((float(js["s_w"]), float(dep or 0.0)))
        if len(ah) > 8:
            j["adv_hist"] = ah[-8:]
        phase = j["phase"]

        # ---------------- 导管后置（long 方案） ----------------
        if phase == "cath_retract":
            if expo >= float(p["long_expo"]) - 0.2 or j["left"] <= 0:
                self._ev({"event": "cath_retracted", "junction": j["name"],
                          "expo": expo, "s_w": js["s_w"]})
                j["phase"] = "approach"
                j["left"] = 0
                return self._j2_action(st, 0.0, 0.0, 0.0, "cath_done")
            j["left"] -= 1
            ok = bool(st.get("safety_ok")) and self._clearance_ahead(st) >= (
                self.cfg.cath_radius_mm + self.cfg.cath_clearance_margin_mm)
            v_c = float(p["cath_retract_v"]) if ok else 0.0
            return self._j2_action(st, 0.0, 0.0, v_c, "cath_retract")

        # ---------------- 接近（沿用 p2 creep 语义） ----------------
        if phase == "approach":
            d_j = float(j["arc"]) - float(js["s_w"])
            v = 2.0 if d_j > 1.5 else 0.7
            w = 0.0
            if j.get("eff") and j.get("g") and abs(float(j["g"])) > 1e-6:
                desired, _ = self.desired_dir(float(js["s_w"]))
                err = self.roll_error(st.get("axis"), st.get("bend"), desired)
                if err is not None and abs(err) > 0.20:
                    w = float(np.clip(-0.8 * float(err) / (abs(float(j["g"]))
                                                           * self.step_dt),
                                      -1.5, 1.5))
            v_c = self._cath_follow(st, v, float(j.get("approach_expo",
                                                       p["expo_target"])))
            if (dep is not None and dep >= float(p["enter_depth"])
                    and self._cfm_ok(st, js, dT)):
                j["entry_ok"] = int(j["entry_ok"]) + 1
            else:
                j["entry_ok"] = 0
            if int(j["entry_ok"]) >= int(p["enter_steps"]):
                return self._j2_success(st, js)
            if (float(p["pre_enter_depth"]) > 0 and dep is not None
                    and dep >= float(p["pre_enter_depth"]) and js.get("inside")):
                j["phase"] = "enter"
                j["entry_ok"] = 0
                j["left"] = int(p["enter_budget"])
                self._ev({"event": "mouth_entered", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT,
                          "d_sib": dS, "expo": expo})
            if self._jam_now(j["name"]):
                j["phase"] = "hold"
                j["left"] = 1
                self._ev({"event": "jam_detected", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT,
                          "d_sib": dS, "expo": expo})
            elif (dS is not None and dT is not None and dS < dT - 0.10
                  and float(js["s_w"]) > float(j["arc"]) - 0.2):
                j["phase"] = "hold"
                j["left"] = 1
                self._ev({"event": "competitor_drift", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT,
                          "d_sib": dS})
            return self._j2_action(st, v, w, v_c, "approach")

        # ---------------- 空载（卸载屈曲） ----------------
        if phase == "hold":
            j["left"] -= 1
            if j["left"] <= 0:
                j["phase"] = "push"
                j["probe"] = True
                j["left"] = int(p["probe_steps"])
                j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                               "s_w": js["s_w"], "xtip_w": js["xtip_w"]}
            return self._j2_action(st, 0.0, 0.0, 0.0, "hold")

        # ---------------- 协同回撤（卸载 J 头折叠） ----------------
        if phase == "release":
            moved = (float(j["release_from"]) - float(js["s_w"])
                     if j.get("release_from") is not None else 0.0)
            dep_out = (dep is not None and dep <= float(p["release_depth"]))
            sib_ok = (self._sib_depth_ok(js)
                      if bool(p.get("release_require_all_outlets")) else True)
            full_exit = bool(dep_out and sib_ok
                             and float(js["s_w"]) <= float(j["arc"]) + 0.15)
            done = (full_exit or moved >= float(p["release_retreat_mm"])
                    or j["left"] <= 0)
            if done:
                if j["trial"] > 0:
                    j["phase"] = "roll"
                    j["left"] = int(np.ceil(float(p["roll_rad"])
                                            / max(float(p["roll_omega"])
                                                  * self.step_dt, 1e-9)))
                else:
                    j["phase"] = "push"
                    j["left"] = int(p["probe_steps"])
                j["probe"] = bool(j["trial"] == 0)
                j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                               "s_w": js["s_w"], "xtip_w": js["xtip_w"]}
                if full_exit:
                    rstate = "exit_confirmed"
                elif moved >= float(p["release_retreat_mm"]) or dep_out:
                    rstate = "partial_release"
                elif abs(moved) < 0.05 and j["left"] <= 0:
                    rstate = "release_no_response"
                else:
                    rstate = "release_timeout"
                j["release_state"] = rstate
                j["half_roll"] = bool(p.get("release_half_roll_on_partial")
                                      and rstate in ("partial_release",
                                                     "release_timeout",
                                                     "release_no_response"))
                if rstate == "release_no_response":
                    j["no_resp"] = int(j.get("no_resp", 0)) + 1
                self._ev({"event": "release_done", "junction": j["name"],
                          "trial": int(j["trial"]), "s_w": js["s_w"],
                          "depth": dep, "moved_mm": moved, "expo": expo,
                          "release_state": rstate, "sib_ok": sib_ok,
                          "no_resp": int(j.get("no_resp", 0))})
                return self._j2_action(st, 0.0, 0.0, 0.0, "release_done")
            j["left"] -= 1
            v_w = float(p["release_v"])
            v_c = v_w if expo <= float(p["keep_expo"]) else 0.0
            return self._j2_action(st, v_w, 0.0, v_c, "release")

        # ---------------- 滚转（尖端已退出支口，传递率高） ----------------
        if phase == "roll":
            j["left"] -= 1
            g = 0.5 if j.get("half_roll") else 1.0
            w = float(p["roll_omega"]) * self.roll_sign * g
            j["roll_cmd"] += abs(w) * self.step_dt
            if j["left"] <= 0:
                j["phase"] = "push"
                j["left"] = int(p["push_steps"])
                j["probe"] = False
            return self._j2_action(st, 0.0, w, 0.0, "roll",
                                   {"roll_trial": int(j["trial"]),
                                    "roll_total_rad": float(j["roll_cmd"])})

        # ---------------- 低速重推 ----------------
        if phase == "push":
            j["left"] -= 1
            v = float(p["push_v"])
            w = 0.0
            if float(p["dither_w"]) > 0.0:
                w = float(p["dither_w"]) * (1.0 if (j["steps"] // 2) % 2 == 0
                                            else -1.0) * self.roll_sign
            if j["probe"] is False and j.get("anchor") is not None and dep is not None:
                if (dep - float(j["anchor"]["depth"] or 0.0)) < 0.03 and j["left"] <= 2:
                    j["left"] = 0
            if j["left"] <= 0:
                j["phase"] = "eval"
                j["left"] = 1
            return self._j2_action(st, v, w, 0.0,
                                   "probe_push" if j["probe"] else "push")

        # ---------------- 评估 ----------------
        if phase == "eval":
            a = j["anchor"] or {}
            d_dep = (dep - float(a["depth"])) if (dep is not None
                                                 and a.get("depth") is not None) else None
            d_t = (dT - float(a["d_target"])) if (dT is not None
                                                  and a.get("d_target") is not None) else None
            d_s = (dS - float(a["d_sib"])) if (dS is not None
                                               and a.get("d_sib") is not None) else None
            rad = js.get("radius")
            inside_hit = self._corridor_ok(
                st, js, dT, float(p.get("eval_tol_mm", 0.10)))
            if bool(p.get("require_sustained")) and not self._entry_sustained(j):
                inside_hit = False
            feed = float(js["xtip_w"]) - float(a.get("xtip_w") or js["xtip_w"])
            u, adv = self._j2_motion()
            axis = _unit(js.get("axis"))
            align = None
            if u is not None and axis is not None:
                align = float(np.degrees(np.arccos(
                    float(np.clip(np.dot(u, axis), -1.0, 1.0)))))
            verdict = "reject"
            if dep is not None:
                if dep >= float(p["enter_depth"]) and inside_hit:
                    verdict = "enter"
                elif d_dep is not None and d_dep >= 0.45 and inside_hit:
                    verdict = "enter"
                elif (d_dep is not None and d_dep >= 0.20
                      and d_t is not None and d_t < 0.0):
                    verdict = "push_more"
                elif (d_s is not None and d_t is not None
                      and d_s < d_t - 0.05 and d_s < -0.05):
                    verdict = "competitor"
            self._ev({"event": "trial_eval", "junction": j["name"],
                      "trial": int(j["trial"]), "probe": bool(j.get("probe")),
                      "s_w": js["s_w"], "depth": dep, "d_depth": d_dep,
                      "d_target": dT, "d_sib": dS, "d_d_target": d_t,
                      "d_d_sib": d_s, "inside": inside_hit, "feed_mm": feed,
                      "tip_adv_mm": adv, "motion_align_deg": align,
                      "roll_cmd": float(j["roll_cmd"]), "verdict": verdict,
                      "max_depth": float(j["max_depth"])})
            if verdict == "enter":
                j["phase"] = "enter"
                j["entry_ok"] = 0
                j["left"] = int(p["enter_budget"])
                return self._j2_action(st, 0.0, 0.0, 0.0, "eval_enter")
            if verdict == "push_more" and not j.get("pushed_more"):
                j["pushed_more"] = True
                j["phase"] = "push"
                j["left"] = max(2, int(p["push_steps"]) // 2)
                j["probe"] = False
                j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                               "s_w": js["s_w"], "xtip_w": js["xtip_w"]}
                return self._j2_action(st, 0.0, 0.0, 0.0, "eval_push_more")
            j["trial"] += 1
            j["pushed_more"] = False
            if j["trial"] > int(p["roll_max"]):
                if not j["deep_retry"] and int(p["deep_retry_steps"]) > 0:
                    j["deep_retry"] = True
                    j["phase"] = "deep_retract"
                    j["left"] = int(p["deep_retry_steps"])
                    j["release_from"] = float(js["s_w"])
                    self._ev({"event": "deep_retry_begin", "junction": j["name"],
                              "s_w": js["s_w"], "depth": dep,
                              "best_depth": float(j["max_depth"])})
                    return self._j2_action(st, 0.0, 0.0, 0.0, "deep_begin")
                return self._j2_give_up(st, js, "trial_budget")
            j["phase"] = "release"
            j["left"] = int(p["release_steps"])
            j["release_from"] = float(js["s_w"])
            return self._j2_action(st, 0.0, 0.0, 0.0, "eval_next")

        # ---------------- 深度回退 → 重新接近（最后一次有限重试） ----------------
        if phase == "deep_retract":
            j["left"] -= 1
            done = (float(js["s_w"]) <= float(j["arc"]) - 0.80 or j["left"] <= 0)
            if done:
                j["phase"] = "approach2"
                j["left"] = 0
                self._ev({"event": "deep_retract_done", "junction": j["name"],
                          "s_w": js["s_w"], "expo": expo})
                return self._j2_action(st, 0.0, 0.0, 0.0, "deep_done")
            v_w = -3.0
            v_c = v_w if expo <= float(p["keep_expo"]) else 0.0
            return self._j2_action(st, v_w, 0.0, v_c, "deep_retract")

        if phase == "approach2":
            d_j = float(j["arc"]) - float(js["s_w"])
            v = 2.0 if d_j > 1.5 else 0.7
            v_c = self._cath_follow(st, v, float(j.get("approach_expo",
                                                       p["expo_target"])))
            if (dep is not None and dep >= float(p["enter_depth"])
                    and self._cfm_ok(st, js, dT)):
                j["entry_ok"] = int(j["entry_ok"]) + 1
            else:
                j["entry_ok"] = 0
            if int(j["entry_ok"]) >= int(p["enter_steps"]):
                return self._j2_success(st, js)
            if self._jam_now(j["name"]):
                j["phase"] = "hold"
                j["left"] = 1
                self._ev({"event": "jam_detected_2", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT})
            return self._j2_action(st, v, 0.0, v_c, "approach2")

        # ---------------- 进入确认 ----------------
        if phase == "enter":
            j["left"] -= 1
            ok = (dep is not None and dep >= float(p["enter_depth"])
                  and self._cfm_ok(st, js, dT)
                  and js.get("state") != "entered_competitor"
                  and (not bool(p.get("require_sustained"))
                       or self._entry_sustained(j)))
            j["entry_ok"] = int(j["entry_ok"]) + 1 if ok else 0
            if (int(j["entry_ok"]) >= int(p["enter_steps"])
                    or self._deep_entry_ok(st, js, j)):
                return self._j2_success(st, js)
            if j["left"] <= 0:
                self._ev({"event": "enter_timeout", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep,
                          "best_depth": float(j["max_depth"])})
                if bool(p.get("enter_timeout_push")):
                    j["enter_refresh"] = int(j.get("enter_refresh", 0)) + 1
                    if j["enter_refresh"] <= int(p.get("enter_budget_refresh", 0)):
                        j["left"] = int(p["enter_budget"])
                        j["entry_ok"] = 0
                        self._ev({"event": "enter_refresh", "junction": j["name"],
                                  "refresh": int(j["enter_refresh"]),
                                  "s_w": js["s_w"], "depth": dep})
                        return self._j2_action(st, 0.0, 0.0, 0.0, "enter_refresh")
                j["trial"] += 1
                if j["trial"] > int(p["roll_max"]):
                    return self._j2_give_up(st, js, "enter_timeout")
                j["phase"] = "release"
                j["left"] = int(p["release_steps"])
                j["release_from"] = float(js["s_w"])
                return self._j2_action(st, 0.0, 0.0, 0.0, "enter_timeout")
            w = 0.0
            if (j["steps"] % max(int(p["enter_dither_every"]), 1)) == 0:
                w = float(p["enter_dither_w"]) * (
                    1.0 if (j["steps"] // 2) % 2 == 0 else -1.0) * self.roll_sign
            v_c = 0.0
            if expo is not None and expo < 2.0:
                v_c = self._cath_follow(st, 0.0, 2.0)
            return self._j2_action(st, float(p["enter_v"]), w, v_c, "enter")

        return self._j2_action(st, 0.0, 0.0, 0.0, f"unknown:{phase}")

    # ------------------------------------------------------------------
    # 协同回撤版 jr：修 p1 的“导丝缩进导管”缺陷 + 真实退出判据
    # ------------------------------------------------------------------
    def _branch_depths(self) -> Dict[str, float]:
        es = self._cur_entry or {}
        dep: Dict[str, float] = {}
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
        dep = self._branch_depths()
        att = st.get("attribution") or {}
        dt = att.get(jr["target"])
        ds = att.get(jr["sibling"])
        if jr["phase"] == "backout":
            used = int(jr.get("used", 0))
            exited = (self._outside_all_outlets()
                      and s_w <= float(jr["arc"]) + 0.05)
            if exited:
                jr["phase"] = "settle"
                jr["left"] = 1
                self.jr_events.append({"event": "exit_confirmed", "junction": name,
                                       "s_w": s_w, "depths": dep,
                                       "expo": expo, "backout_used": used})
                log.update({"mode": "jr_exit_confirmed", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                        "log": log}
            if used >= int(cfg.jr_backout_max_steps):
                jr["phase"] = "push"
                jr["left"] = int(cfg.jr_push_steps)
                jr["anchor"] = float(s_w)
                self.jr_events.append({"event": "backout_timeout", "junction": name,
                                       "s_w": s_w, "depths": dep, "expo": expo,
                                       "backout_used": used})
                log.update({"mode": "jr_backout_timeout", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                        "log": log}
            jr["used"] = used + 1
            v_w = -2.0
            v_c = v_w if expo <= 2.2 else 0.0   # 保持露出量，禁止导丝缩进导管
            self._account("jr_backout", 0.0, v_w, v_c)
            log.update({"mode": f"jr_backout[{name}]", "v_cmd_wire": float(v_w),
                        "omega_cmd_wire": 0.0, "v_cmd_cath": float(v_c),
                        "jr": {"name": name, "attempt": int(jr["attempt"]),
                               "phase": "backout", "used": int(jr["used"]),
                               "expo": float(expo), "depths": dep}})
            return {"action": np.array([[v_w, 0.0], [v_c, 0.0]], float), "log": log}
        if jr["phase"] == "settle":
            jr["left"] -= 1
            if jr["left"] <= 0:
                self.jr_events.append({"event": "rearmed", "junction": name,
                                       "s_w": s_w, "depths": dep, "expo": expo,
                                       "attempts": int(jr["attempt"]) + 1})
                self.jr = None
                self._push_anchor_s = None
                self._push_steps = 0
                log.update({"mode": "jr_settle", "v_cmd_wire": 0.0,
                            "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
                return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                        "log": log}
            log.update({"mode": "jr_settle_hold", "v_cmd_wire": 0.0,
                        "omega_cmd_wire": 0.0, "v_cmd_cath": 0.0})
            return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float), "log": log}
        return super()._jr_step(st, err, desired, log)
