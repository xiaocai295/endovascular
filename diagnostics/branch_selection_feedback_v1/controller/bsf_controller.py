"""BSF 控制器：分岔前几何引导（G）+ 双器械实际运动反馈（F）。

继承冻结 C1（V5Controller），父类字面标识（RESEARCH_V5_INTERVENTION=C1）
完全保留；G/F 通过独立开关 BSF_MODULES 注入，关闭时与 C1 逐位一致：

- G：在首次进入任一出口之前（trial==0、capture==FALSE、无任何进入证据），
  用母支切向 t、各出口切向 d_i、分岔点 pJ、目标支分叉端半径 R 构造
  x = (p_w-pJ)·n_i/R 与窗口趋势、弯头/轴向侧分量；持续偏向竞争支且趋势
  无足够改善时，先做一次有界几何滚转（方向=把弯头转向目标侧 +n，量级
  ≤1.32 rad），完成后观察；每分岔首次接近最多一次，之后交回 C1。
- F：只对当前决策以前已完成、连续同相段的动作计算双器械窗口
  （正向进给/弧长净增量/尖端净位移/折线/最大偏移/导丝导管相对位移，
  η = Δs/Σmax(Δxtip,0)）；母支（深度≈0）持续低效或运动偏向竞争支时，
  先给有限观察机会，再路由一次已有许可的 PROBE 交给 C1 评估；
  连续两次干预无可复算改善 → 本分岔禁用 F，交回 C1。

所有动作经 C1 的 ActionPermission/ledger/_act 权限与安全链；一次决策只
推进一次控制器状态、只记账一次。不修改物理、任务、目标或安全判据。
"""
from __future__ import annotations

import json
import math
import os
from typing import Dict, List, Optional

import numpy as np

from v5_controller import V5Controller
from bsf_signals import (F_PHASE_PUSH, G_PHASE_PUSH, cath_support, f_classify,
                         f_window_metrics, g_eval, g_features, g_roll_direction,
                         mother_tangent)

BSF_DEFAULTS: Dict[str, object] = {
    # ---- G（分岔前几何引导）----
    "g_debounce_frames": 3,     # 连续帧去抖
    "g_trend_window": 5,        # 趋势窗口（已完成动作帧）
    "g_x_min": -0.30,           # x 低于此值视为偏向竞争支（R 归一化）
    "g_trend_max_dx": 0.10,     # 窗口内 Δx 超过此值视为有足够改善（不干预）
    "g_lead_min_mm": 0.5,       # 距分岔弧长下限（再近不干预）
    "g_lead_max_mm": 6.0,       # 距分岔弧长上限（再远不干预）
    "g_tip_lead_min_mm": 0.5,   # 尖端到分岔点空间距离下限
    "g_bend_side_min": -0.15,   # 弯头侧分量下限（bend·n）
    "g_axis_side_min": -0.15,   # 轴向侧分量下限（axis·n）
    "g_roll_rad_max": 1.32,     # 单次几何滚转量级上限（v3.1 验证量级）
    "g_roll_rad_min": 0.20,
    "g_roll_margin_rad": 0.15,
    "g_roll_omega": 2.50,       # 与 prealign_omega 一致
    "g_max_rounds": 2,          # 每分岔首次接近的 G 矫正次数上限（v1e）
    # ---- F（双器械实际运动反馈）----
    "f_window": 8,              # 窗口长度（已完成动作）
    "f_min_feed_mm": 0.30,      # 窗口正向进给下限（不足则窗口不可用）
    "f_eta_max": 0.12,          # η 低于此值且深度≈0 → 母支进给低效
    "f_bias_min_mm": 0.10,      # 窗口尖端净位移偏向竞争支下限（mm）
    "f_depth_max_mm": 0.15,     # 目标深度不高于此值才判母支状态
    "f_depth_gain_mm": 0.10,    # 窗口内目标深度净增下限（=目标内正常推进）
    "f_proj_jump_mm": 1.0,      # 投影跳变阈值（超过则窗口作废）
    "f_cath_cmd_min": 0.05,     # 导管窗口最低指令量（无指令不判故障）
    "f_observe_windows": 2,     # 连续低效窗口数（延迟响应的观察机会）
    "f_min_improve_mm": 0.05,   # 干预后可复算改善下限（低于则禁用 F）
    "f_max_interventions": 2,   # 每分岔 F 干预次数上限
}

# BSF_MODULES 环境变量（不改变父类 RESEARCH_V5_INTERVENTION=C1 语义）
BSF_MODULE_SETS = ("NONE", "G", "F", "GF", "E")


def _parse_modules() -> str:
    raw = str(os.environ.get("BSF_MODULES", "none")).upper()
    if raw not in BSF_MODULE_SETS:
        raise SystemExit(f"BSF_MODULES 非法: {raw!r}（可选 {BSF_MODULE_SETS}）")
    return raw


def _group_of(log: Dict) -> str:
    """把返回动作的日志映射到窗口相位组（F/G 共用口径）。

    注意：V5Controller.step 会把 log["v4"] 覆盖为摘要（无 phase 字段），
    因此相位从 mode 字符串解析：v4[Jx:PHASE]:tag。
    """
    log = log or {}
    mode = str(log.get("mode") or "")
    if mode.startswith("v4[") and "]:" in mode:
        ph = mode.split("]", 1)[0].split(":", 1)[-1]
        if ph in ("APPROACH", "REAPPROACH", "TARGET_TRANSITION", "PROBE"):
            return ph.lower()
    if mode.startswith("prac") and mode.endswith(":creep"):
        return "prac"
    return f"other:{mode[:20] or '?'}"


class BSFController(V5Controller):
    MODE = "BSF"

    def __init__(self, *args, **kw):
        self.bsf_modules = _parse_modules()
        self._g_on = self.bsf_modules in ("G", "GF", "E")
        self._f_on = self.bsf_modules in ("F", "GF", "E")
        self._e_ablate = self.bsf_modules == "E"  # 屏蔽导管响应及其派生特征
        self.cfg_bsf = dict(BSF_DEFAULTS)
        self._g_hist: List[Dict] = []
        self._f_entries: List[Dict] = []
        self._f_state: Dict[str, Dict] = {}
        self._bsf_events: List[Dict] = []
        super().__init__(*args, **kw)
        if self._v4_intervention != "C1":
            raise SystemExit("BSF 控制器要求 RESEARCH_V5_INTERVENTION=C1")

    # ------------------------------------------------------------------
    def _bsf_on(self) -> bool:
        return self._g_on or self._f_on

    # ------------------------------------------------------------------
    def step(self, st: Dict) -> Dict:
        out = super().step(st)
        if self._bsf_on():
            try:
                self._bsf_record(st, out)
            except Exception:
                pass
        return out

    def _bsf_record(self, st: Dict, out: Dict):
        """只读记录：把已完成动作与状态加入 G/F 窗口缓冲（不改任何动作）。"""
        cs = int(st.get("control_step", self._step_idx))
        act = out.get("action")
        log = out.get("log") or {}
        group = _group_of(log)
        entry = {"step": cs, "phase_group": group,
                 "s_w": float(st["s_w"]), "s_c": float(st.get("s_c", 0.0)),
                 "xtip_w": float(st["xtip_w"]), "xtip_c": float(st["xtip_c"]),
                 "tip_w": np.asarray(st["tip_w"], float).copy(),
                 "tip_c": np.asarray(st.get("tip_c"), float).copy(),
                 "depth_target": None, "mode": str(log.get("mode") or "")}
        obs = getattr(self, "_obs", None)
        if obs is not None:
            entry["depth_target"] = obs.target_depth
        if act is not None:
            a = np.asarray(act, float).reshape(2, 2)
            entry.update({"v_cmd_w": float(a[0, 0]), "w_cmd_w": float(a[0, 1]),
                          "v_cmd_c": float(a[1, 0])})
        else:
            entry.update({"v_cmd_w": 0.0, "w_cmd_w": 0.0, "v_cmd_c": 0.0})
        if self._f_on:
            self._f_entries.append(dict(entry))
            if len(self._f_entries) > 64:
                self._f_entries = self._f_entries[-64:]
        if self._g_on and group in G_PHASE_PUSH:
            near = any(n in self.j2_names and not self.j2_done.get(n)
                       and abs(float(st["s_w"]) - float(a)) <= 9.0
                       for n, a in self.junctions)
            if near:
                feat = self._g_features_at(st, st["s_w"])
                if feat is not None:
                    rec = dict(feat)
                    rec.update({"step": cs, "s_w": float(st["s_w"]),
                                "group": group})
                    self._g_hist.append(rec)
                    if len(self._g_hist) > 40:
                        self._g_hist = self._g_hist[-40:]

    # ------------------------------------------------------------------
    # G 特征与几何
    # ------------------------------------------------------------------
    def _g_geom(self, name: str):
        mon = self.mons.get(name)
        if mon is None or mon.grp is None:
            return None
        g_t = mon.grp.get(mon.target)
        if g_t is None:
            return None
        jj = {"name": name, "arc": float(mon.arc),
              "point_mm": np.asarray(g_t.P[0], float),
              "target": mon.target, "competitors": list(mon.competitors)}
        return jj, mon.grp

    def _g_features_at(self, st: Dict, s_w: float):
        """对最接近的未完成分岔计算当前帧 G 特征（含 live 弯头/轴向）。"""
        cand = None
        for n, a in self.junctions:
            if n not in self.j2_names or self.j2_done.get(n):
                continue
            if cand is None or abs(float(s_w) - float(a)) < abs(
                    float(s_w) - float(cand[1])):
                cand = (n, float(a))
        if cand is None:
            return None
        name, arc = cand
        geo = self._g_geom(name)
        if geo is None:
            return None
        jj, grp = geo
        try:
            t_m = mother_tangent(self.ref.tangents, self.ref.s, arc)
        except Exception:
            t_m = None
        feat = g_features(jj, grp, st.get("tip_w"), st.get("tan_w"),
                          bend=st.get("bend"), axis=st.get("axis"),
                          t_mother=t_m)
        feat["_s_w"] = float(s_w)
        feat["_arc"] = arc
        feat["_tip_junction_mm"] = None
        try:
            tip = np.asarray(st.get("tip_w"), float)
            feat["_tip_junction_mm"] = float(np.linalg.norm(
                tip - np.asarray(jj["point_mm"], float)))
        except Exception:
            pass
        return feat

    def _g_eval_now(self, st: Dict, group: str) -> Optional[Dict]:
        """决策时点评估 G 触发（用已完成同相段历史 + 当前帧）。

        只取与当前帧连续的**后缀**（相位切换/断帧后重建窗口；否则历史中的
        一次 pause_realign 断帧会永久阻断触发直到 40 帧老化——L1B 缺陷）。
        """
        feat = self._g_features_at(st, float(st["s_w"]))
        if feat is None:
            return None
        feat["step"] = int(st.get("control_step", self._step_idx))
        arc = feat["_arc"]
        s_w = feat["_s_w"]
        d = float(arc) - float(s_w)
        if not (float(self.cfg_bsf["g_lead_min_mm"]) <= d
                <= float(self.cfg_bsf["g_lead_max_mm"])):
            return None
        tj = feat.get("_tip_junction_mm")
        if tj is None or float(tj) < float(self.cfg_bsf["g_tip_lead_min_mm"]):
            return None
        hist = [f for f in self._g_hist if f.get("group") == group
                and f.get("step") is not None]
        suffix = [feat]
        prev = int(feat["step"])
        for f in reversed(hist):
            if int(f["step"]) == prev - 1:
                suffix.insert(0, f)
                prev = int(f["step"])
            else:
                break
        frames = suffix
        ev = g_eval(frames, self.cfg_bsf)
        # 记录级诊断：每次评估都落盘（不改变动作），暴露最早断点
        x_vals = {}
        for f in frames[-int(self.cfg_bsf["g_debounce_frames"]):]:
            for n, e in (f.get("competitors") or {}).items():
                x_vals.setdefault(n, []).append(e.get("x"))
        self._ev4({"event": "bsf_g_window", "junction": feat.get("junction"),
                   "group": group, "s_w": s_w, "lead_mm": d,
                   "tip_junction_mm": tj, "n_consecutive": len(frames),
                   "x_min": {n: (min(v) if all(x is not None for x in v) else None)
                             for n, v in x_vals.items()},
                   "bend_side": (None if ev is None else ev.get("bend_side")),
                   "axis_side": (None if ev is None else ev.get("axis_side")),
                   "armed": ev is not None,
                   "competitor": None if ev is None else ev.get("competitor")})
        if ev is None:
            return None
        ev["arc"] = arc
        ev["s_w"] = s_w
        ev["lead_mm"] = d
        ev["tip_junction_mm"] = tj
        return ev

    # ------------------------------------------------------------------
    # G 干预：结束父类 prac（若存在）→ v4 接管 → 有界几何滚转 → 观察
    # ------------------------------------------------------------------
    def _g_takeover(self, st: Dict, name: str, ev: Dict) -> Dict:
        obs = self._obs
        self._ev4({"event": "bsf_g_trigger", "junction": name,
                   "s_w": ev["s_w"], "lead_mm": ev["lead_mm"],
                   "competitor": ev.get("competitor"), "x": ev.get("x"),
                   "x_trend": ev.get("x_trend"),
                   "bend_side": ev.get("bend_side"),
                   "axis_side": ev.get("axis_side"),
                   "tip_junction_mm": ev.get("tip_junction_mm"),
                   "modules": self.bsf_modules})
        # v1e：同一分岔首次接近内最多 g_max_rounds 次矫正；第 2 次及以后
        # 不重建 v4 状态（保留预算/证据连续性），只在既有 j2 上追加滚转。
        if self.j2 is None or self.j2.get("name") != name:
            self._v4_start(name, st, "g_preentry")
        j = self.j2
        j.setdefault("g_round", 0)
        j["g_round"] = int(j.get("g_round", 0)) + 1
        direc = g_roll_direction(ev, st.get("axis"), st.get("bend"),
                                 float(self.roll_sign))
        if direc is None:
            self._ev4({"event": "bsf_g_direction_undetermined",
                       "junction": name, "s_w": float(st["s_w"]),
                       "why": "bend_or_axis_missing_or_aligned"})
            return self._v4_step(st)
        need = min(float(self.cfg_bsf["g_roll_rad_max"]),
                   max(float(self.cfg_bsf["g_roll_rad_min"]),
                       abs(float(direc["theta_rad"]))
                       + float(self.cfg_bsf["g_roll_margin_rad"])))
        perm = self.perm.roll(obs, need)
        if not perm["allowed"]:
            self._ev4({"event": "bsf_g_roll_denied", "junction": name,
                       "why": perm["why"], "s_w": float(st["s_w"]),
                       "need_rad": need})
            return self._v4_step(st)
        steps = max(1, int(math.ceil(
            need / max(float(self.cfg_bsf["g_roll_omega"]) * float(self.step_dt),
                       1e-9))))
        err0 = self._target_dir_error(st, name)
        j["prealign"] = {
            "left": int(steps),
            "omega": float(self.cfg_bsf["g_roll_omega"]),
            "target_rad": float(direc["w_phys_sign"]) * float(need),
            "roll_done": 0.0, "signed_roll": 0.0,
            "err_before": err0, "err_after": None,
            "depth_before": obs.target_depth, "d_target_before": obs.target_d,
            "s_w_before": float(st["s_w"]), "phase_before": float(self._base_phase),
            "competitor": ev.get("competitor"),
            "round": int(j.get("g_round", 0)), "begin_step": int(self._step_idx),
            "bsf_g": {"x": ev.get("x"), "theta_rad": direc.get("theta_rad"),
                      "w_phys_sign": direc.get("w_phys_sign"),
                      "need_rad": need},
        }
        self._set_phase("PREALIGN")
        self._ev4({"event": "bsf_g_prealign_begin", "junction": name,
                   "planned_rad": need, "steps": int(steps),
                   "theta_rad": direc.get("theta_rad"),
                   "signed": direc.get("w_phys_sign"),
                   "competitor": ev.get("competitor"),
                   "err_before": err0, "s_w": float(st["s_w"]),
                   "phase_source": self._phase_source,
                   "phase_rad": float(self._base_phase),
                   "round": int(j.get("g_round", 0))})
        return self._v4_step(st)

    # ------------------------------------------------------------------
    # F 干预：窗口低效 → 观察 → 路由 PROBE（C1 评估链）
    # ------------------------------------------------------------------
    def _f_state_of(self, name: str) -> Dict:
        return self._f_state.setdefault(
            str(name), {"armed": 0, "interventions": 0, "disabled": False,
                        "last_improve_mm": None, "last_verdict": None})

    def _f_check(self, st: Dict, obs) -> bool:
        """返回 True 表示本步已由 F 产生动作（路由 PROBE）。"""
        j = self.j2
        name = str(j.get("name"))
        fs = self._f_state_of(name)
        if fs["disabled"] or int(fs["interventions"]) >= int(
                self.cfg_bsf["f_max_interventions"]):
            return False
        if obs.capture()[0] != "FALSE":
            fs["armed"] = 0
            return False
        metrics = f_window_metrics(self._f_entries, self.cfg_bsf)
        feat = self._g_features_at(st, float(st["s_w"]))
        bias = None
        d_depth = None
        if metrics.get("valid") and metrics.get("wire"):
            win = self._f_entries[-int(self.cfg_bsf["f_window"]):]
            disp = (np.asarray(win[-1]["tip_w"], float)
                    - np.asarray(win[0]["tip_w"], float))
            if np.linalg.norm(disp) > 1e-6 and feat is not None:
                vals = []
                for e in (feat.get("competitors") or {}).values():
                    n = e.get("n")
                    if n is not None:
                        vals.append(float(np.dot(disp, np.asarray(n, float))))
                bias = min(vals) if vals else None
            dep0 = win[0].get("depth_target")
            dep1 = obs.target_depth
            if dep0 is not None and dep1 is not None:
                d_depth = float(dep1) - float(dep0)
        cls = f_classify(metrics, {
            "depth_target": obs.target_depth,
            "capture_flag": obs.capture()[0],
            "phase": str(j.get("v4_phase") or ""),
            "d_depth_win": d_depth, "wire_bias_mm": bias,
            "cath_support": cath_support(metrics, self.cfg_bsf)
            and not self._e_ablate}, self.cfg_bsf)
        self._ev4({"event": "bsf_f_window", "junction": name,
                   "classification": cls["classification"],
                   "why": cls["why"], "valid": metrics.get("valid"),
                   "window_why": metrics.get("why"),
                   "eta": (metrics.get("wire") or {}).get("eta"),
                   "feed_mm": (metrics.get("wire") or {}).get("feed_pos_mm"),
                   "bias_mm": bias, "d_depth_mm": d_depth,
                   "cath": metrics.get("cath"),
                   "cath_support": bool(cls.get("cath_support")),
                   "armed": int(fs["armed"]), "s_w": float(st["s_w"])})
        if cls["classification"] in ("biased_competitor", "inefficient_mother"):
            fs["armed"] = int(fs["armed"]) + 1
        else:
            fs["armed"] = 0
            return False
        need = int(self.cfg_bsf["f_observe_windows"])
        if cls.get("cath_support"):
            need = 1   # 导管响应佐证双器械共同低效 → 观察窗口缩短（E 消融屏蔽此路径）
        if int(fs["armed"]) < need:
            return False
        fs["interventions"] = int(fs["interventions"]) + 1
        self._ev4({"event": "bsf_f_intervene", "junction": name,
                   "classification": cls["classification"],
                   "why": cls["why"], "s_w": float(st["s_w"]),
                   "interventions": int(fs["interventions"]),
                   "depth": obs.target_depth})
        self._set_phase("PROBE")
        self._probe_begin(obs, "f_inefficiency")
        return True

    # ------------------------------------------------------------------
    def _prac_step(self, st: Dict) -> Optional[Dict]:
        # 前缀回放/恢复层活跃时不干预（与 C1 控制权语义一致）
        if (self._g_on and self.j2 is None and self.jr is None
                and not self.script and self.ego is None
                and not self.recovering):
            self._last_st = st
            self._obs = self._build_obs(st)
            self._obs_id = int(self._obs.obs_id) if self._obs is not None else None
            ev = self._g_eval_now(st, "prac")
            if ev is not None and self._g_preentry_ok(self._obs, ev):
                name = ev.get("_name")
                if name is not None:
                    return self._g_takeover(st, name, ev)
        return super()._prac_step(st)

    def _g_nearest_name(self, s_w: float) -> Optional[str]:
        best = None
        for n, a in self.junctions:
            if n not in self.j2_names or self.j2_done.get(n):
                continue
            if best is None or abs(float(s_w) - float(a)) < abs(
                    float(s_w) - float(best[1])):
                best = (n, float(a))
        return None if best is None else best[0]

    def _g_preentry_ok(self, obs, ev: Dict) -> bool:
        """首次进入前的硬性前提：无任何进入证据、无捕获、观测完整。"""
        if obs is None or not obs.complete or not obs.safety_ok:
            return False
        if obs.capture()[0] != "FALSE":
            return False
        es = self._cur_entry or {}
        if str(es.get("state")) in ("entered_target", "entered_competitor"):
            return False
        name = ev.get("_name") or self._g_nearest_name(float(ev["s_w"]))
        if name is None:
            return False
        dep = obs.target_depth
        if dep is not None and float(dep) >= float(self.cfg_v4["enter_depth_mm"]):
            return False
        for v in (obs.competitors or {}).values():
            d = v.get("depth_mm")
            if d is not None and float(d) >= float(
                    self.cfg_v4["capture_depth_mm"]):
                return False
        ev["_name"] = name
        return True

    def _v4_step(self, st: Dict) -> Dict:
        j = self.j2
        if j is not None and not self._passthrough:
            phase = str(j.get("v4_phase") or "")
            obs = self._obs
            if obs is None or obs.junction != j["name"]:
                return super()._v4_step(st)
            if (self._g_on and phase in ("APPROACH", "REAPPROACH")
                    and int(j.get("trial", 0)) == 0
                    and int(j.get("g_round", 0)) < int(
                        self.cfg_bsf["g_max_rounds"])):
                ev = self._g_eval_now(st, phase.lower())
                if ev is not None and self._g_preentry_ok(obs, ev):
                    return self._g_takeover(st, j["name"], ev)
            if (self._f_on and phase in ("APPROACH", "REAPPROACH")):
                if self._f_check(st, obs):
                    return super()._v4_step(st)
        return super()._v4_step(st)

    def _probe_eval(self, st, obs, p) -> Dict:
        out = super()._probe_eval(st, obs, p)
        if self._f_on and self.j2 is not None and str(
                (p or {}).get("why")) == "f_inefficiency":
            name = str(self.j2.get("name"))
            fs = self._f_state_of(name)
            improve = 0.0
            if out.get("d_depth") is not None:
                improve = max(improve, float(out["d_depth"]))
            look = None
            try:
                if obs.tip is not None:
                    look = self._target_lookahead(
                        self.j2["name"], obs.target_depth, 2.0)
            except Exception:
                look = None
            a_look = (p or {}).get("anchor", {}).get("d_look")
            if look is not None and a_look is not None and obs.tip is not None:
                improve = max(
                    improve, float(a_look)
                    - float(np.linalg.norm(obs.tip - look)))
            fs["last_improve_mm"] = improve
            fs["last_verdict"] = out.get("verdict")
            if (float(improve) < float(self.cfg_bsf["f_min_improve_mm"])
                    and int(fs["interventions"]) >= int(
                        self.cfg_bsf["f_max_interventions"])):
                fs["disabled"] = True
                self._ev4({"event": "bsf_f_disabled", "junction": name,
                           "why": "no_recomputable_improvement",
                           "improve_mm": improve})
            else:
                fs["armed"] = 0
        return out

    def _v4_start(self, name: str, st: Dict, reason: str) -> None:
        super()._v4_start(name, st, reason)
        if self._bsf_on():
            self._f_state_of(name).setdefault("armed", 0)
            self._f_state_of(name)["armed"] = 0
            if self.j2 is not None:
                self.j2.setdefault("g_round", 0)


def make_controller_class(mode: str = "BSF"):
    return BSFController
