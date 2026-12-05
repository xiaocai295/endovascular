"""TAL 分叉恢复控制器 v3.3（v3.2 + 目标分支接近段的早期偏离识别）。

研究定位：**基于路径先验的目标分支引导与偏离恢复方法**（硕士中期既定内容）。
v3.3 只新增模块 2（在线偏离状态识别）的观测层，不改变任何动作策略：

- 在**未完成分叉**的接近窗口 `[arc − guide_lookahead_mm, arc − 0.2]` 内，
  监测相对参考路径的横向偏差 `lateral_w`；
- `lateral < guide_lateral_min_mm` 连续 ≥ `guide_deficit_frames` 帧
  → 发出 `approach_deviation`（每分叉一次），供条件恢复使用；
- 首次满足 `lateral ≥ guide_lateral_min_mm` → 发出 `approach_ok`（每分叉一次）；
- 纯观测：不改动作、不改判据、不改变 TAL/PRAC 行为，`guide_enable=False`
  时与 v3.2 逐位一致。

依据（`analysis/j3_approach_compare_v32.json`）：B2 在 J3 前 lateral≈0.48
（D2_goal 成功时为 0.66），是两者唯一的稳定构型差异；B2 于 s=97.79 真实
进入 b85（depth 0.718）。该阈值仅用于**识别**，不用于降低归属/退出标准。

以下为 v3.2 的记账/顺序修复与 v3.1 的 cath_support、v3 的 R1–R9，全部保留。

相对 v3.1 只修四类工程缺陷（用户 P0 要求），不改动作、阈值、判据、物理与安全：

F1 分段回撤计数
   - `seg_done` 独立记录**已完成段数**（v3.1 用 `seg` 既当段号又当预算，
     `adjust_end` 后未重置 `rel_steps`，导致 `exit_steps_max` 跨段累积）；
   - `rel_steps`（段内回撤步）与 `seg_x0`（段起始材料）在**每段开始**统一重置，
     `seg_continue` 与 `adjust_end` 两条路径行为一致；
   - 新增 `rel_steps_total`（累计回撤步），`exit_steps_max` 只统计回撤步，
     不再把调整步计入。

F2/F3 动作预算与材料位移统计
   - 主预算改用**实际材料位移** `cum_material_mm = xtip_w0 − xtip_w`（物理量），
     指令积分只作为 `cum_cmd_mm` 参考并列输出；
   - `seg_material_mm` 同样用实际位移；末步裁剪按实际剩余量计算，
     避免"指令到位、材料未动"被当作预算已用。

F4 退出认证调用顺序
   - 每个 S1_EXIT 环境步**先**做退出认证（窗口只含 `step > t_enter_comp` 的
     连续帧，不会混入进入前的 APPROACH/TARGET 帧），**再**处理段末评价、
     构型调整、预算与回撤；
   - v3.1 只在回撤步认证，段末零动作评价步会先触发调整/失败，存在
     "已满足退出却先 fail" 的顺序缺陷。

以下 R1–R9（v3 的修复）与 v3.1 的 `cath_support` 行为完全保留。

R1 分支归属：改用 `branch_state_v3.JunctionStateEvaluatorV3`（归一化优势方向修正、
   缺失观测 fail-safe、绝对/归一化证据冲突→UNKNOWN）。
R2 竞争支身份锁定：进入错误支时锁定 `C*`，退出阶段**始终**用 `C*` 自己的
   depth/d/R/inside 判断，不再用"最近竞争支"或目标支半径替代。
R3 退出证据：`window_exit` 连续窗口 + 父支/交汇邻域 + 无其他竞争支 + 安全，
   OUTSIDE_LOCAL_REGION / UNKNOWN / INVALID 均不得充当退出证据。
R4 四事件链：`competitor_entered < competitor_exited < target_reentered <= recovery_confirmed`，
   任一缺失或乱序 → 不得 `ok=True`；`tal_success` 带 `kind` 区分局部恢复与错误分支恢复。
R5 拓扑顺序：`junction_progress` 独立维护（正常导航与恢复导航共用），前序分叉未
   COMPLETED 时禁止认证；恢复成功后只设**冷却窗口**，真实再次误入仍会重新触发。
R6 历史恢复隔离：`kw["j2"]={}`、`kw["jx"]={"J2":{"names":(),"plan":"off"}}`（唯一有效入口）
   + 三重断言；`_j2_start/_j2_step/_wrong_branch/_start_jr/_jr_step/_on_stall` 全部禁用；
   运行结束重新归档 `legacy_calls` 并与动作日志交叉核对。
R7 单步单次观测：每个环境步只向历史窗口追加一次（触发步不再重复追加）。
R8 两类 S1：`s1_unload`（普通受阻，继承 v2 已验证的 8 步/2.5 mm）与
   `s1_exit`（真实错误支，分段回撤 + 每段重新评价 + 累计负向材料硬上限）。
R9 预算：滚转量子数、累计滚转角、累计负向进给、环境步数全部硬上限，末步裁剪速度。
"""
from __future__ import annotations

import json
import math
import os
from typing import Dict, List, Optional

import numpy as np

from controller_v3 import V3Controller
from branch_state_v3 import (APPROACH, COMPETITOR, JUNCTION_UNKNOWN,
                             OBSERVATION_INVALID, OUTSIDE_LOCAL_REGION, TARGET,
                             JunctionStateEvaluatorV3)

OWNER_NORMAL = "NORMAL_NAV"
OWNER_SUPPORT = "TAL_SUPPORT"
OWNER_RELEASE = "TAL_RELEASE"
OWNER_ROLL = "TAL_ROLL"
OWNER_PROBE = "TAL_PROBE"
OWNER_CONFIRM = "TAL_CONFIRM"
OWNER_SAFETY = "SAFETY_GUARD"
OWNER_LEGACY = "LEGACY_RECOVERY"

PROG_NOT_VISITED = "NOT_VISITED"
PROG_APPROACHING = "APPROACHING"
PROG_TARGET_CONFIRMED = "TARGET_CONFIRMED"
PROG_COMPETITOR_CONFIRMED = "COMPETITOR_CONFIRMED"
PROG_RECOVERING = "RECOVERING"
PROG_EXITED = "EXITED"
PROG_COMPLETED = "COMPLETED"

TAL_V3_DEFAULTS: Dict[str, object] = {
    # ---- S2 相位量子（继承 v2 已验证值）----
    "psi": 1.32,
    "omega": 2.5,
    "push_v": 0.9,
    "push_steps": 5,
    "confirm_v": 0.55,
    "confirm_push_steps": 3,
    "confirm_push_max": 2,
    # ---- S1_UNLOAD（普通受阻；与 v2 完全一致）----
    "release_v": -2.5,
    "release_steps_max": 8,
    "release_material_max_mm": 2.5,
    "keep_expo": 3.2,
    # ---- S1_EXIT（真实错误支；分段 + 重新评价）----
    "exit_seg_material_mm": 2.5,
    "exit_seg_steps_max": 12,
    "exit_segments_max": 4,
    "exit_material_max_mm": 10.0,
    "exit_steps_max": 48,
    "exit_depth_max_mm": 0.55,
    "exit_frames": 3,
    "exit_response_mm": 0.15,
    "exit_adjust_max": 2,
    "exit_reentry_max": 1,
    # ---- v3.1 单因素：退出无响应时的构型调整方式 ----
    # roll        = v3 行为（纯滚转一个相位量子）
    # cath_support= 短促导管前进来缩短自由段，使随后的回撤传递到尖端；
    #               但**只在**深度无响应时使用，且不改安全/物理/判据。
    "exit_adjust_mode": "roll",
    "cath_support_v": 4.0,
    "cath_support_steps": 3,
    "cath_support_max_mm": 1.8,
    # ---- 确认（唯一接口）----
    "confirm_frames": 4,
    "confirm_adv_mm": 0.20,
    "confirm_depth_mm": 1.0,
    # ---- 触发 ----
    "jam_win": 4,
    "jam_feed_mm": 0.22,
    "jam_gain_mm": 0.10,
    "jam_depth_mm": 0.15,
    "jam_min_depth_mm": 0.25,
    "jam_pre_mm": 0.80,
    "div_frames": 3,
    "div_cos": 0.0,
    "comp_frames": 2,
    "err_enter_depth_mm": 0.55,   # 错误支接管的持续确认深度下限（任务 A 用 2.0）
    # ---- 预算 ----
    "phase_max": 3,
    "max_steps": 140,
    "cooldown_steps": 40,
    # ---- 通用受阻（非分叉，替代 legacy L1/L2）----
    "stall_unload_steps": 4,
    "stall_hold_steps": 1,
    "stall_realign_steps": 6,
    "stall_push_steps": 4,
    "stall_push_v": 2.5,
    "stall_ok_gain_mm": 0.08,
    "stall_support_steps": 3,
    "stall_support_v": 4.0,
    "stall_episodes_max": 4,
    # ---- 支撑启发式（未验证，默认关闭）----
    "k2_mm_per_rad": 3.0,
    "expo_min": 2.5,
    "expo_max": 8.0,
    "support_enable": False,
    # ---- v3.3：目标分支接近段早期偏离识别（纯观测，不改动作）----
    "guide_enable": True,
    "guide_lateral_min_mm": 0.55,
    "guide_lookahead_mm": 4.0,
    "guide_deficit_frames": 3,
    # 过冲识别：lateral 每步增量超过该值视为接近段过冲（J3 入口实测 B2 0.11/步）
    "guide_lateral_rate_mm": 0.08,
    # 执行层最小改动（默认关闭）：分叉近区禁用 pause_realign（v=0 纯滚转）
    # 依据：B2 在 J3 前 pause_realign 3 步使 lateral 0.54→0.78，随后冲入 b85；
    # D2_goal 无该阶段，lateral 稳定 0.71。关闭后仅在 d_j ≤ near 时生效。
    "guide_pause_guard": False,
    "guide_no_pause_near_mm": 1.5,
}


class TALControllerV33(V3Controller):
    def __init__(self, *args, tal: Optional[Dict] = None, **kw):
        # ---- 唯一有效的历史恢复关闭入口（V3Controller 只读 jx["J2"]）----
        kw["j2"] = {}
        kw["jx"] = {"J2": {"names": (), "plan": "off"}}
        super().__init__(*args, **kw)
        assert getattr(self, "j2_names", None) == (), f"legacy j2_names={self.j2_names}"
        assert str(self.j2p.get("plan")) == "off", f"legacy j2 plan={self.j2p.get('plan')}"
        for n, c in getattr(self, "jx_cfg", {}).items():
            assert tuple(c.get("names") or ()) == (), f"jx[{n}].names 未关闭"

        cfg = dict(TAL_V3_DEFAULTS)
        for k, v in (tal or {}).items():
            if v is not None:
                cfg[k] = v
        self.tal_cfg = cfg

        self.tal: Optional[Dict] = None
        self.stall_ep: Optional[Dict] = None
        self.done: Dict[str, Dict] = {}
        self.episodes: List[Dict] = []
        self.tal_events: List[Dict] = []
        self.hists: Dict[str, List[Dict]] = {n: [] for n, _ in self.junctions}
        self.obs_steps: Dict[str, int] = {}
        self.progress: Dict[str, str] = {n: PROG_NOT_VISITED for n, _ in self.junctions}
        self.progress_events: List[Dict] = []
        self.cooldown: Dict[str, int] = {}
        self.legacy_calls = {"j2_start": 0, "j2_step": 0, "jr_start": 0,
                             "jr_step": 0, "wrong_branch": 0, "stall": 0,
                             "script": 0, "ego": 0}
        self.owner_counts: Dict[str, int] = {}
        self.stall_log: List[Dict] = []
        self._tip_hist: List[np.ndarray] = []
        self.replay_obs: List[Dict] = []
        self._guide: Dict[str, Dict] = {}
        self.handoff: Optional[Dict] = None
        self._tal_fh = None
        od = os.environ.get("TAL_OUTDIR")
        if od:
            try:
                self._tal_fh = open(os.path.join(od, "tal_trace.jsonl"), "a",
                                    encoding="utf-8")
            except Exception:
                self._tal_fh = None
        # 分叉评价器（含父支几何，用于退出证据）
        self.ev: Dict[str, JunctionStateEvaluatorV3] = {}
        for name, mon in self.mons.items():
            jc = (self._jc_by_name or {}).get(name) or {}
            junc = {"name": name, "arc": float(mon.arc), "target": mon.target,
                    "competitors": list(mon.competitors),
                    "incoming": jc.get("incoming")}
            self.ev[name] = JunctionStateEvaluatorV3(
                junc, mon.grp, {"tol_mm": float(cfg.get("enter_tol", 0.10))})
        self._order = [n for n, _ in sorted(self.junctions, key=lambda x: float(x[1]))]
        # v3.3：保存 pause_realign 的原始阈值，供分叉近区守卫临时覆盖
        self._err_pause_base = float(getattr(self, "err_pause", 0.0))

    # ------------------------------------------------------------------ 记录
    def _emit(self, ev: Dict) -> None:
        ev = dict(ev)
        ev.setdefault("step", int(getattr(self, "_step_idx", -1)))
        self.tal_events.append(ev)
        if self._tal_fh is not None:
            try:
                self._tal_fh.write(json.dumps(ev, ensure_ascii=False,
                                              default=float) + "\n")
                self._tal_fh.flush()
            except Exception:
                pass

    def _count_owner(self, owner: str) -> None:
        self.owner_counts[owner] = self.owner_counts.get(owner, 0) + 1

    # ------------------------------------------------------------------ 观测
    def _tip_dir(self):
        if len(self._tip_hist) < 3:
            return None
        d = np.asarray(self._tip_hist[-1], float) - np.asarray(self._tip_hist[-3], float)
        n = float(np.linalg.norm(d))
        return None if n <= 1e-6 else d / n

    def _eval(self, st: Dict, name: str) -> Dict:
        js = self.ev[name].evaluate(st["tip_w"], float(st["s_w"]),
                                    bool(st.get("safety_ok")), u_tip=self._tip_dir(),
                                    step=int(self._step_idx))
        js["safety_ok"] = bool(st.get("safety_ok"))
        js["x_w"] = float(st["xtip_w"])
        js["x_c"] = float(st["xtip_c"])
        js["expo"] = float(st["xtip_w"]) - float(st["xtip_c"])
        js["tip"] = np.asarray(st["tip_w"], float).tolist()
        js["parent"] = self.ev[name].parent_membership(st["tip_w"], float(st["s_w"]))
        return js

    def _hist(self, name: str, js: Dict) -> List[Dict]:
        """每个环境步只追加一次（同 step 覆盖而不是追加）。"""
        h = self.hists.setdefault(name, [])
        if h and int(h[-1].get("step") or -1) == int(js.get("step") or -2):
            h[-1] = js
        else:
            h.append(js)
        if len(h) > 60:
            self.hists[name] = h[-60:]
        return self.hists[name]

    def _near(self, s_w: float) -> Optional[str]:
        best, bd = None, 1e9
        for name, arc in self.junctions:
            if not (float(arc) - float(self.tal_cfg["jam_pre_mm"]) - 5.0 <= s_w
                    <= float(arc) + 3.5):
                continue
            d = abs(s_w - float(arc))
            if d < bd:
                best, bd = name, d
        return best

    # ------------------------------------------------------------------ 拓扑
    def _set_progress(self, name: str, state: str, why: str) -> None:
        cur = self.progress.get(name, PROG_NOT_VISITED)
        if cur == state:
            return
        self.progress[name] = state
        self.progress_events.append({"event": "progress", "junction": name,
                                     "from": cur, "to": state,
                                     "step": int(self._step_idx), "why": why})

    def _update_progress(self, st: Dict) -> None:
        """正常导航与恢复导航共用的分叉拓扑通过记录。"""
        es = self._cur_entry or {}
        name = es.get("junction")
        if not name or name not in self.progress:
            return
        arc = float(self.ev[name].arc)
        s_w = float(st["s_w"])
        safe = bool(st.get("safety_ok"))
        if s_w < arc - 6.0 and self.progress[name] == PROG_NOT_VISITED:
            self._set_progress(name, PROG_APPROACHING, "approach")
            return
        depth = es.get("depth_target_mm")
        if es.get("state") == "entered_target" and depth is not None and safe:
            if self.progress[name] in (PROG_NOT_VISITED, PROG_APPROACHING):
                self._set_progress(name, PROG_TARGET_CONFIRMED, "monitor_entered_target")
            if float(depth) >= 1.0 and (s_w >= arc + 1.0 or float(depth) >= 2.0):
                if self.progress[name] != PROG_COMPLETED:
                    self._set_progress(name, PROG_COMPLETED, "monitor_depth_and_arc")
        if es.get("state") == "entered_competitor":
            if self.progress[name] in (PROG_NOT_VISITED, PROG_APPROACHING):
                self._set_progress(name, PROG_APPROACHING, "comp_seen_early")
            if self.progress[name] != PROG_RECOVERING:
                self._set_progress(name, PROG_COMPETITOR_CONFIRMED,
                                   "monitor_entered_competitor")

    def _prior_ok(self, name: str) -> Optional[str]:
        for other in self._order:
            if other == name:
                break
            if self.progress.get(other) != PROG_COMPLETED:
                return other
        return None

    # ------------------------------------------------------------------ 触发
    def _trigger(self, st: Dict, js: Dict, h: List[Dict]) -> Optional[str]:
        c = self.tal_cfg
        name = js["junction"]
        if js["state"] == OBSERVATION_INVALID:
            return None
        ncf = int(c["comp_frames"])
        if len(h) >= ncf and all(x["state"] == COMPETITOR for x in h[-ncf:]):
            cid = h[-1].get("competitor_id")
            cv = (h[-1].get("competitors") or {}).get(cid) or {}
            if float(cv.get("depth_mm") or 0.0) >= float(c["err_enter_depth_mm"]):
                return "competitor_entry"
        done = self.done.get(name) or {}
        cooling = int(self._step_idx) < int(self.cooldown.get(name, -1))
        if cooling or done.get("ok"):
            # 冷却/已完成只抑制"受阻/偏离"类触发；真实再次误入仍可触发（上面已判）
            return None
        # 受阻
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
        # 方向偏离
        nf = int(c["div_frames"])
        if len(h) >= nf:
            tail = h[-nf:]
            cs = [x.get("c_theta") for x in tail]
            near = (self.ev[name].arc - 1.0 <= js["s_w"] <= self.ev[name].arc + 3.5)
            if (near and all(x["state"] != COMPETITOR for x in tail)
                    and all(x["state"] != OBSERVATION_INVALID for x in tail)
                    and all(cv is not None for cv in cs)
                    and all(float(cv) <= float(c["div_cos"]) for cv in cs)
                    and (tail[-1]["x_w"] - tail[0]["x_w"]) >= 0.15
                    and (tail[-1]["depth_target"] or 0.0) < 0.60):
                return "direction_divergence"
        return None

    # ------------------------------------------------------------------ 开启
    def _tal_begin(self, st: Dict, js: Dict, reason: str,
               t_enter_comp: Optional[int] = None) -> None:
        name = js["junction"]
        if self.prac is not None:
            self._end(False, f"tal_takeover:{reason}", float(st["s_w"]))
        if self.stall_ep is not None:
            self._emit({"event": "stall_superseded_by_junction", "junction": name,
                        "reason": reason})
            self.stall_ep = None
        cid = js.get("competitor_id")
        cv = (js.get("competitors") or {}).get(cid) if cid else None
        if reason == "competitor_entry" and cv is not None:
            cid = cid
        else:
            cid = None
            cv = None
        if t_enter_comp is None and reason == "competitor_entry":
            t_enter_comp = int(self._step_idx)
        self.tal = {
            "name": name, "arc": float(self.ev[name].arc), "reason": reason,
            "phase": ("s1_exit" if reason == "competitor_entry" else "s1_unload"),
            "steps": 0, "trial": 1,
            "c_star": cid,
            "c_lock": (None if cv is None else
                       {"depth_mm": float(cv["depth_mm"]), "d_mm": float(cv["d_mm"]),
                        "radius_mm": float(cv["radius_mm"]),
                        "inside": bool(cv["inside"]), "s_w": float(js["s_w"]),
                        "step": int(self._step_idx)}),
            "t_enter_comp": t_enter_comp, "t_exit_comp": None,
            "t_enter_target": None, "t_confirm": None,
            "release_from_x": float(st["xtip_w"]), "rel_steps": 0,
            "cum_retract_mm": 0.0, "seg": 0,
            # ---- v3.2 记账字段（实际材料位移 / 段计数 / 累计回撤步）----
            "exit_x0": None, "seg_x0": None, "seg_done": 0,
            "rel_steps_total": 0, "cum_material_mm": 0.0,
            "seg_anchor_depth": (None if cv is None else float(cv["depth_mm"])),
            "adjust_left": int(self.tal_cfg["exit_adjust_max"]),
            "exit_hist": [], "reentries": 0,
            "roll_cmd": 0.0, "roll_dir": 1.0, "phase_hist": [],
            "anchor": {"depth": js["depth_target"], "d_target": js["d_target"],
                       "d_comp": js["d_comp_min"], "s_w": js["s_w"], "x_w": js["x_w"]},
            "handoff": bool(self.handoff),
        }
        self._set_progress(name, PROG_RECOVERING, f"tal_begin:{reason}")
        self._emit({"event": "tal_begin", "junction": name, "reason": reason,
                    "state": js["state"], "s_w": js["s_w"],
                    "depth_target": js["depth_target"], "d_target": js["d_target"],
                    "d_comp": js["d_comp_min"], "competitor_id": cid,
                    "c_lock": self.tal["c_lock"], "expo": js["expo"],
                    "t_enter_comp": t_enter_comp,
                    "phase": self.tal["phase"],
                    "cfg": {k: self.tal_cfg[k] for k in
                            ("psi", "push_v", "release_steps_max",
                             "release_material_max_mm", "exit_segments_max",
                             "exit_material_max_mm", "phase_max")}})
        self.episodes.append({"event": "begin", "junction": name, "reason": reason,
                              "step": int(self._step_idx),
                              "t_enter_comp": t_enter_comp,
                              "c_star": cid})

    def begin_from_handoff(self, st: Dict, js: Dict, reason: str,
                           t_enter_comp: int,
                           history: Optional[List[Dict]] = None) -> None:
        """供 runner 在历史前缀回放后交接（交接条件由同一评价器判定）。"""
        self.handoff = {"step": int(self._step_idx), "reason": reason,
                        "t_enter_comp": int(t_enter_comp)}
        if history:
            self.hists[js["junction"]] = list(history)[-60:]
        self._tal_begin(st, js, reason, t_enter_comp=int(t_enter_comp))
        self._emit({"event": "tal_recovery_begin", "junction": js["junction"],
                    "step": int(self._step_idx), "t_enter_comp": int(t_enter_comp),
                    "c_star": self.tal["c_star"]})

    # ------------------------------------------------------------------ 动作
    def _act(self, st: Dict, v_w: float, w_w: float, v_c: float, owner: str,
             substate: str, extra: Optional[Dict] = None) -> Dict:
        tal = self.tal
        self._account(f"tal_{substate}", float(w_w), float(v_w), float(v_c))
        if tal is not None:
            tal["steps"] = int(tal["steps"]) + 1
            if int(tal["steps"]) > int(self.tal_cfg["max_steps"]):
                return self._fail("step_budget")
        # 只统计真正下发动作的控制权；预算耗尽返回 _fail（action=None）不计。
        self._count_owner(owner)
        if v_w < 0:
            if tal is not None:
                tal["cum_retract_mm"] = float(tal["cum_retract_mm"]) + abs(
                    float(v_w)) * float(self.step_dt)
        log = {"s_w": float(st["s_w"]), "lateral_mm": float(st["lateral_w"]),
               "v_cmd_wire": float(v_w), "omega_cmd_wire": float(w_w),
               "v_cmd_cath": float(v_c),
               "mode": (f"tal[{tal['name']}:{tal['phase']}]:{substate}"
                        if tal is not None else f"tal[stall]:{substate}"),
               "owner": owner, "controller_class": type(self).__name__,
               "active_junction": None if tal is None else tal["name"],
               "fsm_state": None if tal is None else tal["phase"],
               "fsm_substate": substate,
               "trigger_reason": None if tal is None else tal["reason"],
               "action_reason": (f"{tal['phase']}/{substate}" if tal is not None
                                 else f"stall/{substate}"),
               "legacy_recovery_active": False,
               "c_star": None if tal is None else tal.get("c_star"),
               "cum_retract_mm": None if tal is None else round(
                   float(tal["cum_retract_mm"]), 3)}
        if extra:
            log.update(extra)
        return {"action": np.array([[float(v_w), float(w_w)],
                                    [float(v_c), 0.0]], float), "log": log}

    # ------------------------------------------------------------------ 失败
    def _fail(self, why: str) -> Dict:
        tal = self.tal
        name = None if tal is None else tal["name"]
        if tal is not None:
            rec = {"ok": False, "why": why, "trials": int(tal["trial"]),
                   "reason": tal["reason"], "c_star": tal.get("c_star"),
                   "chain": {"t_enter_competitor": tal["t_enter_comp"],
                             "t_exit_competitor": tal["t_exit_comp"],
                             "t_enter_target": tal["t_enter_target"],
                             "t_recovery_confirmed": None},
                   "cum_retract_mm": float(tal["cum_retract_mm"])}
            self.done[name] = rec
            self.episodes.append({"event": "failed", "junction": name,
                                  "step": int(self._step_idx), **rec})
            self._emit({"event": "tal_failed", "junction": name, "why": why,
                        "reason": tal["reason"], "c_star": tal.get("c_star"),
                        "c_lock": tal.get("c_lock"),
                        "chain": rec["chain"],
                        "cum_retract_mm": round(float(tal["cum_retract_mm"]), 3),
                        "trials": int(tal["trial"])})
        self.stop_reason = f"tal_failed:{name}:{why}"
        self.tal = None
        return {"action": None,
                "log": {"mode": "stopped_tal_failed", "stop_reason": self.stop_reason,
                        "owner": OWNER_SAFETY, "controller_class": type(self).__name__,
                        "active_junction": name, "fsm_state": "FAILED",
                        "fsm_substate": why, "legacy_recovery_active": False}}

    # ------------------------------------------------------------------ 确认
    def _confirm(self, st: Dict, js: Dict, h: List[Dict]) -> Dict:
        c = self.tal_cfg
        name = js["junction"]
        need = int(c["confirm_frames"])
        win = JunctionStateEvaluatorV3.window_all(h, TARGET, need, require_safety=True)
        if not win.get("ok"):
            return {"ok": False, "why": win.get("why"),
                    "states": win.get("states")}
        adv = JunctionStateEvaluatorV3.advance(h, need, "depth_target")
        if adv is None or adv < float(c["confirm_adv_mm"]):
            return {"ok": False, "why": "insufficient_advance", "adv": adv}
        if js["depth_target"] is None or js["depth_target"] < float(c["confirm_depth_mm"]):
            return {"ok": False, "why": "depth_below_confirm"}
        prior = self._prior_ok(name)
        if prior is not None:
            return {"ok": False, "why": f"prior_junction_not_passed:{prior}"}
        # 错误分支恢复必须有真实退出证据
        if self.tal.get("t_enter_comp") is not None and self.tal.get("t_exit_comp") is None:
            return {"ok": False, "why": "competitor_exit_not_certified"}
        return {"ok": True, "adv": adv, "window": win.get("window")}

    def _succeed(self, st: Dict, js: Dict, how: str) -> Dict:
        tal = self.tal
        name = js["junction"]
        chain = {"t_enter_competitor": tal["t_enter_comp"],
                 "t_exit_competitor": tal["t_exit_comp"],
                 "t_enter_target": tal["t_enter_target"],
                 "t_recovery_confirmed": int(self._step_idx)}
        kind = ("wrong_branch_recovery" if chain["t_enter_competitor"] is not None
                else "local_recovery")
        if kind == "wrong_branch_recovery":
            ordered = (chain["t_enter_competitor"] is not None
                       and chain["t_exit_competitor"] is not None
                       and chain["t_enter_target"] is not None
                       and chain["t_enter_competitor"] < chain["t_exit_competitor"]
                       < chain["t_enter_target"] <= chain["t_recovery_confirmed"])
        else:
            ordered = (chain["t_enter_target"] is not None
                       and chain["t_enter_target"] <= chain["t_recovery_confirmed"])
        if not ordered:
            self._emit({"event": "tal_chain_not_ordered", "junction": name,
                        "chain": chain, "kind": kind})
            return self._fail("four_event_chain_not_ordered")
        rec = {"ok": True, "kind": kind, "how": how, "chain": chain,
               "ordered": True, "trials": int(tal["trial"]),
               "depth": js["depth_target"], "c_star": tal.get("c_star"),
               "c_lock": tal.get("c_lock"),
               "roll_cmd": tal["roll_cmd"],
               "cum_retract_mm": float(tal["cum_retract_mm"])}
        self.done[name] = rec
        self.episodes.append({"event": "success", "junction": name,
                              "step": int(self._step_idx), **rec})
        self._emit({"event": "tal_success", "junction": name, "kind": kind,
                    "how": how, "step": int(self._step_idx),
                    "depth": js["depth_target"], "d_target": js["d_target"],
                    "d_comp": js["d_comp_min"], "competitor_id": tal.get("c_star"),
                    "trials": int(tal["trial"]), "ordered": True,
                    "chain": chain, "roll_cmd": tal["roll_cmd"],
                    "cum_retract_mm": round(float(tal["cum_retract_mm"]), 3)})
        self.cooldown[name] = int(self._step_idx) + int(self.tal_cfg["cooldown_steps"])
        self._set_progress(name, PROG_EXITED, "tal_success")
        self.tal = None
        self.hists[name] = []
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                "log": {"mode": "tal_restore", "owner": OWNER_NORMAL,
                        "controller_class": type(self).__name__,
                        "active_junction": name, "fsm_state": "S0",
                        "fsm_substate": "restore", "trigger_reason": how,
                        "legacy_recovery_active": False,
                        "v_cmd_wire": 0.0, "omega_cmd_wire": 0.0,
                        "v_cmd_cath": 0.0, "t_enter_target": tal["t_enter_target"],
                        "t_exit_comp": tal["t_exit_comp"]}}

    # ------------------------------------------------------------------ 单步
    def _tal_step(self, st: Dict, js: Dict) -> Dict:
        tal = self.tal
        c = self.tal_cfg
        name = tal["name"]
        h = self.hists[name]
        tal["phase_hist"].append(tal["phase"])
        if not bool(st.get("safety_ok")):
            self._emit({"event": "tal_safety_block", "junction": name,
                        "s_w": js["s_w"]})
            return self._fail("safety_blocked")

        # 记录目标支首次真实进入（只在恢复动作阶段，保证链序）
        if (tal["phase"] in ("s2_roll", "s2_push", "s2_eval", "s2_cpush")
                and js["state"] == TARGET and tal["t_enter_target"] is None):
            tal["t_enter_target"] = int(self._step_idx)
            self._emit({"event": "target_reentered", "junction": name,
                        "step": int(self._step_idx), "depth": js["depth_target"],
                        "d_target": js["d_target"], "d_comp": js["d_comp_min"]})

        # 从普通 jam/偏离升级为真实错误支
        if (tal["reason"] in ("jam", "direction_divergence")
                and tal.get("c_star") is None):
            ncf = int(c["comp_frames"])
            if (len(h) >= ncf and all(x["state"] == COMPETITOR for x in h[-ncf:])
                    and js.get("competitor_id")):
                cid = js["competitor_id"]
                cv = js["competitors"][cid]
                tal.update({"reason": "competitor_entry_upgrade", "c_star": cid,
                            "c_lock": {"depth_mm": cv["depth_mm"],
                                       "d_mm": cv["d_mm"],
                                       "radius_mm": cv["radius_mm"],
                                       "inside": bool(cv["inside"]),
                                       "s_w": js["s_w"],
                                       "step": int(self._step_idx)},
                            "t_enter_comp": int(self._step_idx),
                            "phase": "s1_exit", "seg": 0,
                            "seg_anchor_depth": float(cv["depth_mm"]),
                            "exit_hist": [], "rel_steps": 0,
                            "cum_retract_mm": 0.0,
                            "release_from_x": float(st["xtip_w"])})
                self._emit({"event": "trigger_upgraded_to_competitor",
                            "junction": name, "step": int(self._step_idx),
                            "c_star": cid, "depth": cv["depth_mm"]})

        # ---- S1_UNLOAD（普通受阻；v2 已验证）----
        if tal["phase"] == "s1_unload":
            used_x = abs(float(st["xtip_w"]) - float(tal["release_from_x"]))
            material_done = used_x >= float(c["release_material_max_mm"])
            steps_done = int(tal.get("rel_steps", 0)) >= int(c["release_steps_max"])
            if material_done or steps_done:
                self._emit({"event": "release_budget_end", "junction": name,
                            "reason": tal["reason"],
                            "used_material_mm": round(used_x, 3),
                            "rel_steps": int(tal.get("rel_steps", 0)),
                            "phase": tal["phase"], "s_w": js["s_w"],
                            "state": js["state"]})
                tal["phase"] = "s2_roll"
                tal["roll_left"] = self._roll_steps()
                return self._act(st, 0.0, 0.0, 0.0, OWNER_RELEASE, "release_end")
            tal["rel_steps"] = int(tal.get("rel_steps", 0)) + 1
            v_w = float(c["release_v"])
            v_c = v_w if js["expo"] <= float(c["keep_expo"]) else 0.0
            return self._act(st, v_w, 0.0, v_c, OWNER_RELEASE, "retract")

        # ---- S1_EXIT（真实错误支；v3.2 记账与认证顺序修复）----
        if tal["phase"] in ("s1_exit", "s1_seg_eval", "s1_adjust"):
            cid = tal.get("c_star")
            cv = (js.get("competitors") or {}).get(cid) or {}
            if cv.get("missing") or cid is None:
                return self._fail("locked_competitor_missing")

            # ---- F2/F3：实际材料位移（物理量），不是指令积分 ----
            x_now = float(st["xtip_w"])
            if tal.get("exit_x0") is None:
                tal["exit_x0"] = x_now
            if tal.get("seg_x0") is None:
                tal["seg_x0"] = x_now
            tal["cum_material_mm"] = max(0.0, float(tal["exit_x0"]) - x_now)
            tal["seg_material"] = max(0.0, float(tal["seg_x0"]) - x_now)

            # ---- 观测入窗：只保留进入错误支之后的帧 ----
            if int(js.get("step") or -1) > int(tal.get("t_enter_comp") or 0):
                tal["exit_hist"].append(js)
                if len(tal["exit_hist"]) > 20:
                    tal["exit_hist"] = tal["exit_hist"][-20:]

            # ---- F4：① 退出认证优先（唯一接口）----
            ex = JunctionStateEvaluatorV3.window_exit(
                tal["exit_hist"], cid, int(c["exit_frames"]),
                depth_max_mm=float(c["exit_depth_max_mm"]),
                tol_mm=float(self.tal_cfg.get("enter_tol", 0.10)))
            if ex.get("ok"):
                tal["t_exit_comp"] = int(self._step_idx)
                self._emit({"event": "competitor_exited", "junction": name,
                            "step": int(self._step_idx), "c_star": cid,
                            "c_lock": tal.get("c_lock"),
                            "evidence": ex.get("evidence"),
                            "cum_material_mm": round(float(tal["cum_material_mm"]), 3),
                            "cum_cmd_mm": round(float(tal["cum_retract_mm"]), 3),
                            "s_w": js["s_w"], "depth_target": js["depth_target"],
                            "d_target": js["d_target"]})
                self._set_progress(name, PROG_EXITED, "competitor_exited")
                tal["phase"] = "s2_roll"
                tal["roll_left"] = self._roll_steps()
                return self._act(st, 0.0, 0.0, 0.0, OWNER_RELEASE, "exit_confirmed")

            # ---- ② 预算（实际材料为主；段数与回撤步独立计数）----
            if (float(tal["cum_material_mm"]) >= float(c["exit_material_max_mm"])
                    or int(tal.get("seg_done", 0)) >= int(c["exit_segments_max"])
                    or int(tal.get("rel_steps_total", 0)) >= int(c["exit_steps_max"])):
                self._emit({"event": "exit_budget_end", "junction": name,
                            "cum_material_mm": round(float(tal["cum_material_mm"]), 3),
                            "cum_cmd_mm": round(float(tal["cum_retract_mm"]), 3),
                            "segments_done": int(tal.get("seg_done", 0)),
                            "rel_steps_total": int(tal.get("rel_steps_total", 0)),
                            "depth_c": float(cv["depth_mm"]),
                            "d_c": float(cv["d_mm"]),
                            "state": js["state"]})
                return self._fail("competitor_exit_timeout")

            # ---- ③ 段末零动作评价 ----
            if tal["phase"] == "s1_seg_eval":
                a = float(tal.get("seg_anchor_depth") or 0.0)
                d_dep = a - float(cv["depth_mm"])
                self._emit({"event": "exit_seg_eval", "junction": name,
                            "seg": int(tal.get("seg_done", 0)),
                            "depth": float(cv["depth_mm"]),
                            "d_depth": d_dep, "d_c": float(cv["d_mm"]),
                            "R_c": float(cv["radius_mm"]),
                            "inside": bool(cv["inside"]),
                            "cum_material_mm": round(float(tal["cum_material_mm"]), 3),
                            "cum_cmd_mm": round(float(tal["cum_retract_mm"]), 3),
                            "state": js["state"]})
                if d_dep >= float(c["exit_response_mm"]):
                    # 情况 1：深度持续下降 → 继续下一有限段
                    pass
                elif int(tal.get("adjust_left", 0)) > 0:
                    # 情况 2：材料回撤但尖端/深度几乎无响应 → 有限构型调整后继续
                    tal["adjust_left"] = int(tal["adjust_left"]) - 1
                    mode = str(c.get("exit_adjust_mode", "roll"))
                    if mode == "cath_support":
                        tal["adjust_mode"] = "cath_support"
                        tal["adjust_left_steps"] = int(c["cath_support_steps"])
                        tal["support_used_mm"] = 0.0
                        tal.setdefault("support_total_mm", 0.0)
                        tal["phase"] = "s1_adjust"
                        v = self._cath_support_v()
                        self._emit({"event": "exit_no_response_adjust",
                                    "junction": name,
                                    "seg": int(tal.get("seg_done", 0)),
                                    "adjust_left": int(tal["adjust_left"]),
                                    "mode": "cath_support",
                                    "v_c": round(float(v), 3),
                                    "d_depth": d_dep})
                        return self._act(st, 0.0, 0.0, v,
                                         OWNER_SUPPORT, "adjust_cath_support")
                    tal["adjust_w"] = (float(c["omega"])
                                       * (1.0 if (tal["adjust_left"] % 2 == 0) else -1.0)
                                       * float(self.roll_sign))
                    tal["adjust_left_steps"] = self._roll_steps()
                    tal["phase"] = "s1_adjust"
                    self._emit({"event": "exit_no_response_adjust",
                                "junction": name,
                                "seg": int(tal.get("seg_done", 0)),
                                "adjust_left": int(tal["adjust_left"]),
                                "mode": "roll", "d_depth": d_dep})
                    return self._act(st, 0.0, float(tal["adjust_w"]), 0.0,
                                     OWNER_ROLL, "adjust_roll")
                else:
                    return self._fail("competitor_exit_no_response")
                # 该段有效 → 进入下一段（统一重置段内计数）
                tal["phase"] = "s1_exit"
                tal["seg_done"] = int(tal.get("seg_done", 0)) + 1
                tal["seg_anchor_depth"] = float(cv["depth_mm"])
                tal["seg_x0"] = x_now
                tal["seg_material"] = 0.0
                tal["rel_steps"] = 0
                return self._act(st, 0.0, 0.0, 0.0, OWNER_RELEASE, "seg_continue")

            # ---- ④ 有限构型调整 ----
            if tal["phase"] == "s1_adjust":
                left = int(tal.get("adjust_left_steps", 0)) - 1
                tal["adjust_left_steps"] = left
                if str(tal.get("adjust_mode")) == "cath_support":
                    # v3.1：短促导管前进（末步裁剪到全程上限），缩短自由段
                    if left <= 0:
                        tal["phase"] = "s1_exit"
                        tal["seg_done"] = int(tal.get("seg_done", 0)) + 1
                        tal["seg_anchor_depth"] = float(cv["depth_mm"])
                        tal["seg_x0"] = x_now
                        tal["seg_material"] = 0.0
                        tal["rel_steps"] = 0          # F1：与 seg_continue 一致
                        tal["co_retract"] = True
                        return self._act(st, 0.0, 0.0, 0.0, OWNER_SUPPORT,
                                         "adjust_end")
                    v = self._cath_support_v()
                    return self._act(st, 0.0, 0.0, v, OWNER_SUPPORT,
                                     "adjust_cath_support")
                w = float(tal.get("adjust_w", 0.0))
                tal["roll_cmd"] += abs(w) * float(self.step_dt)
                if left <= 0:
                    tal["phase"] = "s1_exit"
                    tal["seg_done"] = int(tal.get("seg_done", 0)) + 1
                    tal["seg_anchor_depth"] = float(cv["depth_mm"])
                    tal["seg_x0"] = x_now
                    tal["seg_material"] = 0.0
                    tal["rel_steps"] = 0          # F1
                    return self._act(st, 0.0, 0.0, 0.0, OWNER_ROLL, "adjust_end")
                return self._act(st, 0.0, w, 0.0, OWNER_ROLL, "adjust_roll")

            # ---- ⑤ 分段回撤（总预算与**单段**预算同时生效，末步按剩余量裁剪）----
            remain_total = float(c["exit_material_max_mm"]) - float(tal["cum_material_mm"])
            remain_seg = float(c["exit_seg_material_mm"]) - float(tal.get("seg_material", 0.0))
            if remain_total <= 1e-6:
                return self._fail("competitor_exit_timeout")
            if remain_seg <= 1e-6:
                # 单段预算已用尽：不再多发一个回撤动作，进入段末零动作评价
                tal["phase"] = "s1_seg_eval"
                return self._act(st, 0.0, 0.0, 0.0, OWNER_RELEASE, "seg_budget_end")
            remain = min(remain_total, remain_seg)
            v_w = float(c["release_v"])
            if abs(v_w) * float(self.step_dt) > remain:
                v_w = -remain / float(self.step_dt)
            if tal.get("co_retract"):
                # v3.1：已用导管前进缩短自由段 → 导管与导丝协同回撤
                v_c = v_w
            else:
                v_c = v_w if js["expo"] <= float(c["keep_expo"]) else 0.0
            tal["rel_steps"] = int(tal.get("rel_steps", 0)) + 1
            tal["rel_steps_total"] = int(tal.get("rel_steps_total", 0)) + 1
            if (float(tal["seg_material"]) >= float(c["exit_seg_material_mm"])
                    or int(tal["rel_steps"]) >= int(c["exit_seg_steps_max"])):
                tal["phase"] = "s1_seg_eval"
                return self._act(st, v_w, 0.0, v_c, OWNER_RELEASE, "retract_seg")
            return self._act(st, v_w, 0.0, v_c, OWNER_RELEASE, "retract")

        # ---- S2：相位量子滚转 ----
        if tal["phase"] == "s2_roll":
            tal["roll_left"] = int(tal.get("roll_left", 0)) - 1
            w = float(c["omega"]) * float(tal.get("roll_dir", 1.0)) * float(self.roll_sign)
            tal["roll_cmd"] += abs(w) * float(self.step_dt)
            if int(tal["roll_left"]) <= 0:
                tal["phase"] = "s2_push"
                tal["push_left"] = int(c["push_steps"])
                tal["anchor"] = {"depth": js["depth_target"], "s_w": js["s_w"],
                                 "x_w": js["x_w"], "d_target": js["d_target"]}
            return self._act(st, 0.0, w, 0.0, OWNER_ROLL, "roll")

        # ---- S2：低速试探推进 ----
        if tal["phase"] == "s2_push":
            tal["push_left"] = int(tal.get("push_left", 0)) - 1
            if int(tal["push_left"]) <= 0:
                tal["phase"] = "s2_eval"
                tal["obs_left"] = int(c["confirm_frames"]) + 2
            return self._act(st, float(c["push_v"]), 0.0, 0.0, OWNER_PROBE, "push")

        # ---- S2：归属正确但推进略不足 → 有限确认推进 ----
        if tal["phase"] == "s2_cpush":
            tal["cpush_left"] = int(tal.get("cpush_left", 0)) - 1
            if int(tal["cpush_left"]) <= 0:
                tal["phase"] = "s2_eval"
                tal["obs_left"] = int(c["confirm_frames"]) + 2
            return self._act(st, float(c["confirm_v"]), 0.0, 0.0, OWNER_CONFIRM,
                             "confirm_push")

        # ---- S2：唯一决策点 ----
        if tal["phase"] == "s2_eval":
            if tal.get("obs_left") is None:
                tal["obs_left"] = int(c["confirm_frames"]) + 2
            # 退出后再次进入竞争支 → 回到 S1_EXIT（同一 C*）
            cid = tal.get("c_star")
            if cid is not None and js["state"] == COMPETITOR:
                tal["reentries"] = int(tal.get("reentries", 0)) + 1
                self._emit({"event": "competitor_reentered", "junction": name,
                            "step": int(self._step_idx), "c_star": cid,
                            "depth": (js["competitors"].get(cid) or {}).get("depth_mm"),
                            "reentries": int(tal["reentries"])})
                if int(tal["reentries"]) > int(c["exit_reentry_max"]):
                    return self._fail("competitor_reentry_loop")
                tal["phase"] = "s1_exit"
                tal["seg"] = 0
                tal["rel_steps"] = 0
                tal["exit_hist"] = []
                tal["seg_anchor_depth"] = float(
                    (js["competitors"].get(cid) or {}).get("depth_mm") or 0.0)
                return self._act(st, 0.0, 0.0, 0.0, OWNER_RELEASE, "reentry_to_exit")
            chk = self._confirm(st, js, h)
            a = tal.get("anchor") or {}
            d_dep = (None if (js["depth_target"] is None or a.get("depth") is None)
                     else float(js["depth_target"]) - float(a["depth"]))
            self._emit({"event": "tal_eval", "junction": name,
                        "trial": int(tal["trial"]), "state": js["state"],
                        "depth_target": js["depth_target"], "d_depth": d_dep,
                        "d_target": js["d_target"], "d_comp": js["d_comp_min"],
                        "c_theta": js.get("c_theta"), "expo": js["expo"],
                        "confirm": chk, "roll_cmd": round(float(tal["roll_cmd"]), 3),
                        "reason": tal["reason"], "c_star": tal.get("c_star"),
                        "cum_retract_mm": round(float(tal["cum_retract_mm"]), 3)})
            if chk.get("ok"):
                return self._succeed(st, js, "confirm_after_trial")
            # 窗口尚不完整（推进段/回撤段刚结束）→ 有限观察步，不消耗相位预算
            if (chk.get("why") in ("window_too_short", "not_all_TARGET")
                    and int(tal.get("obs_left", 0)) > 0):
                tal["obs_left"] = int(tal["obs_left"]) - 1
                return self._act(st, 0.0, 0.0, 0.0, OWNER_CONFIRM, "confirm_observe")
            # 归属已成立但推进略不足 → 先短时确认推进，不立即再滚一个量子
            if (js["state"] == TARGET
                    and int(tal.get("cpush_used", 0)) < int(c["confirm_push_max"])
                    and chk.get("why") == "insufficient_advance"):
                tal["cpush_used"] = int(tal.get("cpush_used", 0)) + 1
                tal["cpush_left"] = int(c["confirm_push_steps"])
                tal["phase"] = "s2_cpush"
                return self._act(st, 0.0, 0.0, 0.0, OWNER_CONFIRM, "confirm_push_begin")
            if int(tal["trial"]) >= int(c["phase_max"]):
                return self._fail("phase_budget")
            tal["trial"] = int(tal["trial"]) + 1
            tal["phase"] = "s2_roll"
            tal["roll_left"] = self._roll_steps()
            return self._act(st, 0.0, 0.0, 0.0, OWNER_ROLL, "next_phase")

        return self._fail(f"unknown_phase:{tal['phase']}")

    def _roll_steps(self) -> int:
        return int(math.ceil(float(self.tal_cfg["psi"])
                             / max(float(self.tal_cfg["omega"]) * float(self.step_dt),
                                   1e-9)))

    def _cath_support_v(self) -> float:
        """v3.1：单步导管前进速度，按**全程**累计上限裁剪并记账。"""
        c = self.tal_cfg
        tal = self.tal
        total = float(tal.get("support_total_mm", 0.0))
        remain = max(float(c["cath_support_max_mm"]) - total, 0.0)
        v = min(float(c["cath_support_v"]), remain / float(self.step_dt))
        tal["support_used_mm"] = float(tal.get("support_used_mm", 0.0)) + \
            abs(v) * float(self.step_dt)
        tal["support_total_mm"] = total + abs(v) * float(self.step_dt)
        return float(v)

    # ------------------------------------------------------------------ 通用受阻
    def _on_stall(self, st: Dict, s_w: float, gain: float, log: Dict) -> None:
        """禁用 legacy L1–L4 脚本，改为 TAL 自有 S1_UNLOAD + S2_REALIGN。"""
        self.legacy_calls["stall"] += 1
        self._emit({"event": "legacy_blocked", "what": "on_stall_super",
                    "s_w": float(s_w), "gain_mm": float(gain)})
        if self.tal is not None or self.stall_ep is not None:
            return
        # 与 legacy L1 对齐：受阻恢复起点重置推进锚（否则恢复结束后下一推步会立刻重触发）
        self._push_anchor_s = None
        self._push_steps = 0
        self.stall_ep = {"level": 1, "phase": "unload", "left": int(
            self.tal_cfg["stall_unload_steps"]), "anchor_s": float(s_w),
            "steps": 0, "begin_step": int(self._step_idx)}
        self._emit({"event": "stall_unload_begin", "s_w": float(s_w),
                    "gain_mm": float(gain), "level": 1})
        log["stall_unload"] = True

    def _stall_roll(self, st: Dict) -> float:
        try:
            desired, _ = self.desired_dir(float(st["s_w"]))
            err = self.roll_error(st.get("axis"), st.get("bend"), desired)
        except Exception:
            return 0.0
        if err is None:
            return 0.0
        step_rad = float(np.clip(float(err) * 0.8, -0.30, 0.30))
        return float(np.clip(step_rad / float(self.step_dt), -1.5, 1.5)) * float(
            self.roll_sign)

    def _stall_step(self, st: Dict) -> Dict:
        ep = self.stall_ep
        c = self.tal_cfg
        # 与 legacy L1 脚本分支语义对齐：脚本内的非正进给步必须清空推进锚，
        # 否则恢复结束后父类会用"恢复前的旧锚"在 3 步内再次误判受阻
        # （实测：V3_B_bug 在 step 94 用 anchor=55.5188 误触发第二次受阻）。
        self._push_anchor_s = None
        self._push_steps = 0
        ep["steps"] = int(ep["steps"]) + 1
        # 若在受阻恢复中出现真实竞争支进入 → 升级为错误分支恢复
        nm = self._near(float(st["s_w"]))
        if nm is not None:
            js0 = self._eval(st, nm)
            h0 = self._hist(nm, js0)
            if (len(h0) >= int(c["comp_frames"])
                    and all(x["state"] == COMPETITOR for x in h0[-int(c["comp_frames"]):])
                    and js0.get("competitor_id")):
                self._emit({"event": "stall_upgraded_to_competitor",
                            "junction": nm, "step": int(self._step_idx)})
                self.stall_ep = None
                self._tal_begin(st, js0, "competitor_entry")
                return self._tal_step(st, js0)
        if ep["phase"] == "unload":
            ep["left"] = int(ep["left"]) - 1
            v = float(c["release_v"])
            # 与 legacy L1 完全一致：只回撤导丝材料，导管不动
            if int(ep["left"]) <= 0:
                ep["phase"] = "hold"
                ep["left"] = int(c["stall_hold_steps"])
            return self._act(st, v, 0.0, 0.0, OWNER_RELEASE, f"stall_unload_L{ep['level']}")
        if ep["phase"] == "hold":
            ep["left"] = int(ep["left"]) - 1
            if int(ep["left"]) <= 0:
                ep["phase"] = "realign"
                ep["left"] = int(c["stall_realign_steps"])
            return self._act(st, 0.0, 0.0, 0.0, OWNER_ROLL, "stall_hold")
        if ep["phase"] == "realign":
            ep["left"] = int(ep["left"]) - 1
            w = self._stall_roll(st)
            if int(ep["left"]) <= 0:
                ep["phase"] = "push"
                ep["left"] = int(c["stall_push_steps"])
            return self._act(st, 0.0, w, 0.0, OWNER_ROLL, "stall_realign")
        if ep["phase"] == "push":
            ep["left"] = int(ep["left"]) - 1
            v = float(c["stall_push_v"])
            vc, gate = self._cath_gate(st["xtip_w"], st["xtip_c"], st["s_c"],
                                       bool(st.get("safety_ok")),
                                       st["vessel_clearance_at"], st.get("spatial"),
                                       self.cath_target(float(st["s_w"])),
                                       self.cfg.v_cath_max, v)
            if int(ep["left"]) <= 0:
                ep["phase"] = "eval"
            return self._act(st, v, 0.0, vc, OWNER_PROBE, f"stall_push_L{ep['level']}",
                             {"cath_gate": gate})
        if ep["phase"] == "support":
            ep["left"] = int(ep["left"]) - 1
            if int(ep["left"]) <= 0:
                ep["phase"] = "push"
                ep["left"] = int(c["stall_push_steps"])
            return self._act(st, 0.0, 0.0, float(c["stall_support_v"]), OWNER_SUPPORT,
                             "stall_support")
        if ep["phase"] == "eval":
            gain = float(st["s_w"]) - float(ep["anchor_s"])
            ok_gain = bool(gain >= float(c["stall_ok_gain_mm"]))
            self._emit({"event": "stall_eval", "level": int(ep["level"]),
                        "gain_mm": gain, "steps": int(ep["steps"]),
                        "ok": ok_gain})
            self.stall_log.append({"arc": float(ep["anchor_s"]), "gain_mm": gain,
                                   "ok": ok_gain, "step": int(self._step_idx)})
            self.stall_ep = None
            if ok_gain:
                self.episodes.append({"event": "stall_ok", "level": int(ep["level"]),
                                      "gain_mm": gain,
                                      "step": int(self._step_idx)})
                return self._act(st, 0.0, 0.0, 0.0, OWNER_NORMAL, "stall_ok")
            # 无增益：与 legacy L1 一致，回到正常导航；但重复失败必须停止
            prev_fail = [x for x in self.stall_log[:-1] if not x["ok"]
                         and abs(float(x["arc"]) - float(ep["anchor_s"])) <= 2.0]
            if prev_fail:
                self.stop_reason = "repeated_stall_no_response"
                self._emit({"event": "stall_failed", "why": self.stop_reason,
                            "arc": float(ep["anchor_s"]), "gain_mm": gain,
                            "n_prev_fail_same_region": len(prev_fail)})
                return {"action": None,
                        "log": {"mode": "stopped_stall_no_response",
                                "owner": OWNER_SAFETY,
                                "stop_reason": self.stop_reason,
                                "legacy_recovery_active": False}}
            if len(self.stall_log) >= int(c["stall_episodes_max"]):
                self.stop_reason = "stall_episodes_exhausted"
                self._emit({"event": "stall_failed", "why": self.stop_reason,
                            "n_episodes": len(self.stall_log)})
                return {"action": None,
                        "log": {"mode": "stopped_stall_exhausted",
                                "owner": OWNER_SAFETY,
                                "stop_reason": self.stop_reason,
                                "legacy_recovery_active": False}}
            return self._act(st, 0.0, 0.0, 0.0, OWNER_NORMAL, "stall_resume")
        self.stall_ep = None
        return {"action": None, "log": {"mode": "stopped_stall_unknown",
                                        "owner": OWNER_SAFETY}}

    # ------------------------------------------------------------------ 入口
    def observe_replay(self, st: Dict, step: int) -> Dict:
        """历史前缀回放期：只更新观测、拓扑与评价（不下发动作）。"""
        self._step_idx = int(step)
        self._last_s_w = float(st["s_w"])
        self._last_lateral = float(st["lateral_w"])
        self._tip_hist.append(np.asarray(st["tip_w"], float).copy())
        if len(self._tip_hist) > 5:
            self._tip_hist = self._tip_hist[-5:]
        self._cur_entry = self._update_entry(st)
        self._update_progress(st)
        nm = self._near(float(st["s_w"]))
        js = None
        if nm is not None:
            js = self._eval(st, nm)
            self._hist(nm, js)
            self.replay_obs.append({k: js[k] for k in
                                    ("step", "junction", "state", "s_w",
                                     "d_target", "depth_target", "d_comp_min",
                                     "competitor_id", "reasons", "safety_ok")})
        return js or {}

    # ------------------------------------------------------------------ v3.3 引导观测
    def _guide_observe(self, st: Dict) -> None:
        """目标分支接近段的早期偏离识别（纯观测，不改动作）。

        只在**未完成分叉**的接近窗口 `[arc − look, arc − 0.2]` 内工作：
        - `lateral < lateral_min` 连续 ≥ deficit_frames 帧 → `approach_deviation`（一次）
        - 首次达到 `lateral ≥ lateral_min` → `approach_ok`（一次）
        依据：J3 前 B2 lateral≈0.48（进入 b85），D2_goal 0.66（进入 b137）。
        """
        c = self.tal_cfg
        if not bool(c.get("guide_enable", True)):
            return
        s_w = float(st["s_w"])
        lat = float(st["lateral_w"])
        look = float(c["guide_lookahead_mm"])
        tgt = None
        for name, arc in self.junctions:
            if self.progress.get(name) == PROG_COMPLETED:
                continue
            if float(arc) - look <= s_w <= float(arc) - 0.2:
                tgt = (name, float(arc))
                break
        if tgt is None:
            return
        name, arc = tgt
        g = self._guide.setdefault(name, {"deficit": 0, "reported": False,
                                          "ok": False, "last_lat": None,
                                          "overshoot": False})
        rate = None
        if g.get("last_lat") is not None:
            rate = lat - float(g["last_lat"])
        g["last_lat"] = lat
        if (rate is not None and rate > float(c["guide_lateral_rate_mm"])
                and not g["overshoot"]):
            g["overshoot"] = True
            self._emit({"event": "approach_overshoot", "junction": name,
                        "s_w": s_w, "lateral_mm": lat,
                        "lateral_rate_mm": round(float(rate), 4),
                        "rate_max_mm": float(c["guide_lateral_rate_mm"]),
                        "to_junction_mm": arc - s_w,
                        "source": "v33_guide_observe"})
        if lat < float(c["guide_lateral_min_mm"]):
            g["deficit"] = int(g["deficit"]) + 1
            if (int(g["deficit"]) >= int(c["guide_deficit_frames"])
                    and not g["reported"]):
                g["reported"] = True
                self._emit({"event": "approach_deviation", "junction": name,
                            "s_w": s_w, "lateral_mm": lat,
                            "lateral_min_mm": float(c["guide_lateral_min_mm"]),
                            "frames": int(g["deficit"]),
                            "to_junction_mm": arc - s_w,
                            "source": "v33_guide_observe"})
        else:
            g["deficit"] = 0
            if not g["ok"]:
                g["ok"] = True
                self._emit({"event": "approach_ok", "junction": name,
                            "s_w": s_w, "lateral_mm": lat,
                            "lateral_min_mm": float(c["guide_lateral_min_mm"]),
                            "to_junction_mm": arc - s_w,
                            "source": "v33_guide_observe"})

    def _prac_step(self, st: Dict) -> Optional[Dict]:
        self._last_s_w = float(st["s_w"])
        self._last_lateral = float(st["lateral_w"])
        self._tip_hist.append(np.asarray(st["tip_w"], float).copy())
        if len(self._tip_hist) > 5:
            self._tip_hist = self._tip_hist[-5:]
        self._update_progress(st)
        # ---- 已接管：单步单次观测 ----
        if self.tal is not None:
            js = self._eval(st, self.tal["name"])
            self._hist(self.tal["name"], js)
            return self._tal_step(st, js)
        # ---- 通用受阻恢复 ----
        if self.stall_ep is not None:
            return self._stall_step(st)
        s_w = float(st["s_w"])
        nm = self._near(s_w)
        if nm is not None:
            js = self._eval(st, nm)
            h = self._hist(nm, js)
            trg = self._trigger(st, js, h)
            if trg is not None:
                self._tal_begin(st, js, trg)
                return self._tal_step(st, js)
        self._guide_observe(st)
        # v3.3：分叉近区临时抑制 pause_realign（v=0 纯滚转；默认关闭）。
        # 抑制只在本函数调用期间生效，try/finally 保证正常返回、提前返回、
        # 异常以及 prac/arc 缺失时 err_pause 都恢复到初始阈值，避免 1e9
        # 永久污染对象参数（v3.2 等价行为）。
        suppress = False
        if bool(self.tal_cfg.get("guide_pause_guard", False)):
            p = getattr(self, "prac", None)
            if p is not None and p.get("arc") is not None:
                d_j = float(p["arc"]) - float(st["s_w"])
                near = float(self.tal_cfg["guide_no_pause_near_mm"])
                suppress = bool(0.0 <= d_j <= near)
        prev = self.err_pause
        self.err_pause = (1e9 if suppress else self._err_pause_base)
        try:
            out = super()._prac_step(st)
        finally:
            # 恢复调用前的合法阈值；若调用前已被历史缺陷写成 1e9，
            # 则回退到初始阈值（清理污染），不把 1e9 继续保留。
            self.err_pause = (prev if float(prev) < 1e8
                              else self._err_pause_base)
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
            if out.get("action") is not None:
                self._count_owner(log["owner"])
        return out

    def step(self, st: Dict) -> Dict:
        out = super().step(st)
        log = out.get("log")
        if isinstance(log, dict):
            # 已经由 _prac_step/_act 统计过的动作不得再计一次。
            already_counted = "owner" in log
            log.setdefault("owner", OWNER_NORMAL)
            log.setdefault("controller_class", type(self).__name__)
            log.setdefault("legacy_recovery_active", False)
            log.setdefault("active_junction", self._near(float(st["s_w"])))
            log.setdefault("fsm_state", "S0")
            log.setdefault("fsm_substate", log.get("mode"))
            log.setdefault("trigger_reason", None)
            log.setdefault("action_reason", log.get("mode"))
            mode = str(log.get("mode") or "")
            if mode.startswith(("recover_L", "jr_", "ego_")):
                log["owner"] = OWNER_LEGACY
                log["legacy_recovery_active"] = True
                self.legacy_calls["script"] = self.legacy_calls.get("script", 0) + 1
            if not already_counted:
                self._count_owner(log["owner"])
        return out

    # ------------------------------------------------------------------ 硬隔离
    def _j2_start(self, name, st, reason):     # pragma: no cover - 运行期断言
        self.legacy_calls["j2_start"] += 1
        self._emit({"event": "legacy_blocked", "what": "j2_start",
                    "junction": name, "reason": reason})
        raise RuntimeError("legacy _j2_start 被调用：历史 J2/J3 恢复未隔离")

    def _j2_step(self, st):                    # pragma: no cover
        self.legacy_calls["j2_step"] += 1
        self._emit({"event": "legacy_blocked", "what": "j2_step"})
        return {"action": None, "log": {"mode": "stopped_legacy_blocked",
                                        "stop_reason": "legacy_j2_step_blocked",
                                        "owner": OWNER_SAFETY}}

    def _wrong_branch(self, s_w, att, lateral):
        self.legacy_calls["wrong_branch"] += 1
        return None

    def _start_jr(self, jc, s_w, lateral, att):
        self.legacy_calls["jr_start"] += 1
        self._emit({"event": "legacy_blocked", "what": "start_jr",
                    "junction": (jc or {}).get("name"), "s_w": s_w})
        return

    def _jr_step(self, st, err, desired, log):
        self.legacy_calls["jr_step"] += 1
        return {"action": np.array([[0.0, 0.0], [0.0, 0.0]], float),
                "log": {"mode": "legacy_jr_blocked", "owner": OWNER_SAFETY}}

    # ------------------------------------------------------------------ 归档
    def dump_tal(self, outdir) -> None:
        from pathlib import Path
        od = Path(outdir)
        try:
            (od / "tal_events.json").write_text(
                json.dumps(self.tal_events, ensure_ascii=False, indent=1,
                           default=float), encoding="utf-8")
        except Exception:
            pass
        try:
            (od / "tal_episodes.json").write_text(
                json.dumps({"episodes": self.episodes, "done": self.done,
                            "progress": self.progress,
                            "progress_events": self.progress_events,
                            "cooldown": self.cooldown,
                            "handoff": self.handoff,
                            "tal_cfg": self.tal_cfg},
                           ensure_ascii=False, indent=1, default=float),
                encoding="utf-8")
        except Exception:
            pass
        try:
            eff = {k: int(self.legacy_calls.get(k, 0)) for k in
                   ("j2_start", "j2_step", "jr_start", "jr_step", "script", "ego")}
            (od / "control_ownership_final.json").write_text(
                json.dumps({"legacy_calls_final": self.legacy_calls,
                            "legacy_effective_final": eff,
                            "legacy_effective_total": int(sum(eff.values())),
                            "stall_log": self.stall_log,
                            "owner_counts_final": self.owner_counts,
                            "legacy_isolation": {
                                "j2_names": list(self.j2_names),
                                "j2_plan": str(self.j2p.get("plan")),
                                "jx_names": {n: list(c.get("names") or ())
                                             for n, c in self.jx_cfg.items()}},
                            "junction_progress_final": self.progress,
                            "replay_observations": len(self.replay_obs)},
                           ensure_ascii=False, indent=1, default=float),
                encoding="utf-8")
        except Exception:
            pass
        try:
            (od / "replay_branch_observations.jsonl").write_text(
                "\n".join(json.dumps(x, ensure_ascii=False, default=float)
                          for x in self.replay_obs), encoding="utf-8")
        except Exception:
            pass
