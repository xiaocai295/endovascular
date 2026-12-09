"""统一基础导航控制器（unified_long_range_navigation_v1）。

设计
----
- 继承 `controller_v3.V3Controller`：复用已通过真实长程验证的速度调制、
  滚转对准、导管跟随、分叉进入评估、推进受阻恢复与安全逻辑；
- **所有分叉使用同一套穿越策略**：`j2["names"]` 由任务的分叉列表动态生成，
  触发条件是相对当前分叉的几何窗口/真实受阻，不使用 J2/J3 绝对弧长；
- `handover="jam"`：`act_s`（历史绝对弧长）不参与接管；
- 不按目标 branch ID 选择动作序列：每个分叉的 target/sibling 只用于
  几何观测与到达判据，动作来自同一状态机；
- 日志增加 NORMAL/APPROACH/CROSSING/RELEASE/REALIGN 状态标签，便于统一评价。

物理/安全参数完全继承，不修改。

本文件在 v1 基础上修复的真实缺陷（全部由 `results/dev_branch_137_full2`
的 332 步真实记录支持，见 FAILURE_ANALYSIS F-A05…F-A12）：

1. `_jam_now` 只用**目标支深度**判受阻；尖端在分岔口外侧、目标支深度恒为 0
   时永远判不出受阻（第 199–330 步），于是空推 131 步。
   → 增加“偏离目标支”受阻判据：目标支深度≈0 且竞争支有深度，或竞争支已入走廊，
   且材料在进给而真实弧长不推进。
2. `_j2_hist` 是**全局单表**且只在分叉邻域追加，跨分叉共享。
   → 按当前分岔独立维护（写入去重，按 `_step_idx` 唯一）。
3. `release` 的完成判据是“目标支深度 <= 0.55 或回撤量达标”，目标支深度在
   竞争支状态恒为 0 → 第一步就判完成（第 213 步 `partial_release`），
   回撤未退出竞争支却转入 roll/push。
   → 退出必须由**竞争支真实深度 < 阈值且所有出口均未占用**认证；
   缺失观测不得认证；回撤预算耗尽 ≠ 退出成功。
4. `deep_retract` 的完成判据 `s_w <= arc-0.80` 在尖端横向偏离参考路径时
   永远不成立（弧长投影饱和在分岔点，第 267–291 步恒为 78.528）。
   → 改为按竞争支深度与实际回撤量判完成；仍未退出则明确停止，不再进入普通推进。
5. `approach2` 在竞争支未真实退出时直接低速重推（第 292–330 步），
   目标路径净推进为零。
   → `approach2` 每一步都要求出口已清空，否则退回回撤；并有独立步数预算。
6. 局部恢复（release/deep_retract/approach2/roll）没有纳入累计回撤、
   累计旋转与重试预算。
   → 控制器级累计预算（步数/回撤 mm/旋转 rad/重试次数），超限显式停止。
7. 预处理协议的对准环节只用一次标定增益 `g` 做开环滚转；标定落在
   `g_min` 夹紧值时（第 150 步 g=0.15，真实值约 0.6），错误方向被放大：
   第 151–198 步持续 +1.5 rad/s，`roll_error` 从 −0.55 rad 单调恶化到
   −2.22 rad，钩头正对竞争支 b48（123.8°）。
   → 增加滚转有效性监督（连续 3 步无改善即翻转相位方向，最多 2 次）
   与“分叉前大误差不推进”保护（|err| 过大且距分叉 < 2.5 mm 时暂停进给）。
8. `RELEASE / REALIGN / CROSSING` 状态映射按前缀匹配，`j2_roll`、`j2_release`
   被 "j2" 前缀吞掉，全部计成 CROSSING（本轮 REALIGN=0）。
   → 按模式标签显式映射。

9.（v9 冻结后的唯一控制层改动，2026-12-09）**非有限观测门控**：
   `_competitors_clear` / `_outlets_clear` / `_competitor_captured` 直接用
   `float(depth) >= lim` 比较，NaN 的该比较恒为 False，于是非有限竞争支深度会被
   当作“已清空”并放行推进，违反本文件已声明的“缺失观测不得认证退出”契约。
   → 全部深度/距离先经 `_finite_or_none()`，非有限值等价于缺失（拒绝认证）。
   该改动对全部观测有限的轨迹（v9/b131_v8/b49_v8 归档中 0 条非有限深度）无影响，
   不改变任何阈值、层级或动作序列；`policy_hash` 因此与 v9 不同，另记
   `policy_hash_legacy` 与 `policy_config_hash` 以便逐项对账。
"""
from __future__ import annotations

from typing import Dict, Optional, Tuple

import numpy as np

from controller_v3 import V3Controller, _unit


def _finite_or_none(x) -> Optional[float]:
    """有限数才返回 float；None/NaN/Inf/非数值统一返回 None（= 观测缺失）。

    修 9：NaN 参与 `>=`/`<` 比较恒为 False，旧实现会把 NaN 深度当作
    “竞争支已清空”从而放行推进；此处把非有限值一律降级为“缺失”，
    与“缺失观测不得认证退出”的既有契约一致。
    """
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if np.isfinite(v) else None


# 统一恢复参数（全部为通用量，不含任何 branch ID / 绝对弧长）
RECOVERY_DEFAULTS: Dict[str, object] = {
    "sib_enter_depth_mm": 0.50,     # 竞争支“已进入”的局部深度阈值
    "sib_exit_depth_mm": 0.55,      # 竞争支“已退出”的局部深度阈值（严格小于）
    "release_depth": 0.55,          # 目标支口部卸载深度阈值（回撤完成判据之一）
    "release_steps": 8,             # 第一层协同回撤步数
    "release_v": -2.5,
    "deep_retract_steps": 40,       # 第二层深回撤步数（按竞争支深度验收）
    "deep_retract_v": -3.0,
    "release_retreat_mm": 0.55,     # 单层回撤的最小有效回撤量
    "keep_expo_mm": 3.2,            # 露出量低于此值时导管同步回撤
    "max_cum_retract_mm": 45.0,     # 控制器级累计回撤预算
    "max_cum_roll_rad": 32.0,       # 控制器级累计（导丝）滚转预算
    "max_cum_recovery_steps": 260,  # 控制器级累计恢复步数预算
    "roll_omega": 2.5,
    "roll_rad": 1.31,
    "roll_max": 6,
    "push_v": 1.0,
    "push_steps": 5,
    "probe_steps": 3,
    "approach2_v": 2.0,
    "approach2_v_near": 0.7,
    "approach2_steps": 24,
    "reapproach_max": 6,
    "enter_v": 0.55,
    "enter_dither_w": 0.30,
    "enter_dither_every": 2,
    "enter_depth": 2.0,
    "enter_steps": 3,
    "enter_budget": 40,
    # 深度确认口径：尖端已在目标支深处（沿支弧长）且明显领先竞争支时，
    # 即使偏离中心线（inside=False，贴壁）也应认证进入，避免成功路径反复“重对齐”。
    "deep_enter_depth": 2.0,
    "deep_enter_lead_mm": 0.30,
    "eval_tol_mm": 0.10,
    "cfm_tol_mm": 0.0,
    "pre_enter_depth": 0.0,
    "jam_win": 4,
    "jam_feed_mm": 0.22,
    "jam_gain_mm": 0.10,
    "jam_depth_mm": 0.15,
    "jam_min_depth": 0.45,
    # 预处理对准监督
    "align_hold_err_rad": 1.00,     # 距分叉 < hold_mm 时允许推进的最大 roll_error
    "align_hold_mm": 2.50,
    "align_hold_max_steps": 6,
    "roll_sup_window": 3,           # 滚转监督窗口（步）
    "roll_sup_min_gain_rad": 0.02,  # 窗口内 |err| 最小下降量
    "roll_flip_max": 2,
}


class UnifiedController(V3Controller):
    def __init__(self, ref, junctions, goal_mm, actuator: str = "both",
                 cath_exposure_mm: float = 2.5,
                 recovery: Optional[Dict] = None, **kw):
        names = tuple(str(n) for n, _ in junctions)
        crossing = dict(kw.pop("crossing", {}) or {})
        j2 = {"names": names, "plan": "phase", "handover": "jam"}
        j2.update(crossing)
        rec = dict(RECOVERY_DEFAULTS)
        for k, v in (recovery or {}).items():
            if k == "j2":
                j2.update(v or {})
            else:
                rec[k] = v
        super().__init__(ref, junctions, goal_mm, j2=j2,
                         actuator=actuator, cath_exposure_mm=cath_exposure_mm, **kw)
        self.rec: Dict[str, object] = rec
        self.rec_effective = {"actuator": str(actuator),
                              "cath_exposure_mm": float(cath_exposure_mm),
                              "recovery": dict(rec),
                              "j2": dict(self.j2p)}
        # 控制器级累计预算（跨分叉，不在 _j2_start 重置）
        self._rec_cum = {"steps": 0, "retract_mm": 0.0, "roll_rad": 0.0,
                         "cath_roll_rad": 0.0, "trials": 0, "recoveries": 0}
        self._hist_by: Dict[str, list] = {}
        # 预处理滚转监督状态
        self._sup: Optional[Dict] = None
        self._sup_junction: Optional[str] = None
        self._hold_steps = 0
        self._roll_events: list = []

    # ------------------------------------------------------------------
    # 状态标签（显式映射；修 7）
    # ------------------------------------------------------------------
    _REALIGN_TAGS = {"roll", "align", "align_done", "lateral", "lateral_done",
                     "pre_align_roll", "carina_align", "pause_realign",
                     "probe_pos", "probe_neg", "measure_pos", "measure_neg",
                     "settle", "enter_refresh", "release_done"}
    _RELEASE_TAGS = {"release", "deep_begin", "deep_retract", "deep_done",
                     "jr_backout", "jr_retry", "jr_settle", "jr_settle_hold",
                     "jr_exit_confirmed", "backout"}

    @classmethod
    def _unified_state(cls, log: Dict) -> str:
        mode = str(log.get("mode") or "")
        tag = mode.rsplit(":", 1)[-1] if ":" in mode else mode
        tag = tag.split("[", 1)[0]
        if mode.startswith(("stopped", "recover", "stall_detected")):
            return "RELEASE"
        if tag in cls._RELEASE_TAGS:
            return "RELEASE"
        if tag in cls._REALIGN_TAGS:
            return "REALIGN"
        if mode.startswith(("push",)):
            return "NORMAL"
        if mode.startswith(("j2", "jr", "cf", "prac")):
            return "CROSSING"
        return "APPROACH"

    def step(self, st: Dict) -> Dict:
        if not self._sup_junction:
            self._sup = None
        out = super().step(st)
        log = out.get("log")
        if isinstance(log, dict):
            log["state"] = self._unified_state(log)
            log["rec_cum"] = dict(self._rec_cum)
            out["log"] = log
        return out

    # ------------------------------------------------------------------
    # 观测：竞争支深度 + 分岔独立历史（修 1/2）
    # ------------------------------------------------------------------
    def _j2_state(self, st: Dict, name: str) -> Dict:
        out = super()._j2_state(st, name)
        # 非有限观测一律降级为 None（缺失），避免 NaN 参与比较产生误放行
        for _k in ("depth", "d_target", "d_sib"):
            out[_k] = _finite_or_none(out.get(_k))
        es = self._cur_entry or {}
        if es.get("junction") == name:
            comps = es.get("competitors") or {}
            vals = {n: _finite_or_none(v.get("depth_mm"))
                    for n, v in comps.items()}
            known = [v for v in vals.values() if v is not None]
            out["sib_depth"] = max(known) if known else None
            out["sib_inside"] = any(bool(v.get("inside"))
                                    for v in comps.values())
            out["sib_n_unknown"] = int(sum(1 for v in vals.values()
                                           if v is None))
            out["entry_state"] = es.get("state")
        else:
            out["sib_depth"] = None
            out["sib_inside"] = None
            out["sib_n_unknown"] = None
            out["entry_state"] = es.get("state") if es else None
        self._push_hist(name, out)
        return out

    def _push_hist(self, name: str, obs: Dict) -> None:
        h = self._hist_by.setdefault(name, [])
        rec = {"step": int(self._step_idx), "s_w": float(obs["s_w"]),
               "xtip_w": float(obs["xtip_w"]), "xtip_c": float(obs["xtip_c"]),
               "depth": obs.get("depth"), "d_target": obs.get("d_target"),
               "d_sib": obs.get("d_sib"), "sib_depth": obs.get("sib_depth")}
        if h and h[-1]["step"] == rec["step"]:
            h[-1] = rec
        else:
            h.append(rec)
        if len(h) > 16:
            del h[:-16]

    def _jam_now(self, name: str) -> bool:
        cfg = self.jx_cfg.get(name, self.j2p) if hasattr(self, "jx_cfg") else self.j2p
        h = self._hist_by.get(name) or []
        w = int(cfg["jam_win"])
        if len(h) < w + 1:
            return False
        h0, cur = h[-(w + 1)], h[-1]
        fed = (cur["xtip_w"] - h0["xtip_w"]) >= float(cfg["jam_feed_mm"])
        if not fed:
            return False
        gain = cur["s_w"] - h0["s_w"]
        if gain > float(cfg["jam_gain_mm"]):
            return False
        arc = None
        for n, a in self.junctions:
            if n == name:
                arc = float(a)
                break
        near = bool(arc is not None and cur["s_w"] >= arc - 1.5)
        # A) 目标支已到口部且深度不增（历史判据）
        dep0, dep1 = h0.get("depth"), cur.get("depth")
        if dep0 is not None and dep1 is not None:
            pre_mm = float(cfg.get("jam_pre_mm") or 0.0)
            pre_ok = bool(pre_mm > 0.0 and arc is not None
                          and cur["s_w"] >= arc - pre_mm)
            if (float(dep1) >= float(cfg["jam_min_depth"]) or pre_ok):
                if (float(dep1) - float(dep0)) <= float(cfg["jam_depth_mm"]):
                    return True
        # B) 目标支深度≈0 但尖端已被竞争支占据 / 目标口部不成立（本轮真实失败构型）
        if near:
            sib = cur.get("sib_depth")
            off_target = bool(dep1 is None or float(dep1) <= 0.15)
            if off_target and sib is not None and float(sib) >= float(
                    self.rec["sib_enter_depth_mm"]):
                return True
        return False

    # ------------------------------------------------------------------
    # 出口清空判定（修 3/6）：缺失观测不得认证
    # ------------------------------------------------------------------
    def _competitors_clear(self, name: str) -> Tuple[bool, Dict]:
        """只有竞争支（错误支）必须清空；目标支深度不参与“能否再次推进”的门控。

        依据：历史成功 D2 在 J2 的 release 结束时尖端已经在目标支 b153 内
        （弧长 79.585 > 分岔 78.528），要求“目标支深度 <0.55”会把成功路径判成
        未退出。这里把门控收敛为：
        - 观测必须属于当前分岔；
        - 全部竞争支深度必须已知且 < `sib_exit_depth_mm`；
        - 目标支深度只用于判断“已经进入目标支”（成功）或“卸载程度”。
        """
        es = self._cur_entry or {}
        info = {"junction": es.get("junction"), "why": "",
                "sib_depth": None, "n_unknown": None, "target_depth": None}
        if es.get("junction") != name:
            info["why"] = "junction_observation_missing"
            return False, info
        comps = es.get("competitors") or {}
        if not comps:
            info["why"] = "no_competitor_observation"
            return False, info
        vals = {n: _finite_or_none(v.get("depth_mm")) for n, v in comps.items()}
        info["n_unknown"] = int(sum(1 for v in vals.values() if v is None))
        info["target_depth"] = _finite_or_none(es.get("depth_target_mm"))
        known = [v for v in vals.values() if v is not None]
        info["sib_depth"] = max(known) if known else None
        if info["n_unknown"]:
            info["why"] = "competitor_depth_missing"
            return False, info
        lim = float(self.rec["sib_exit_depth_mm"])
        bad = {n: v for n, v in vals.items() if v >= lim}
        if bad:
            info["why"] = "competitor_still_inside"
            info["bad"] = bad
            return False, info
        info["why"] = "cleared"
        return True, info

    def _outlets_clear(self, name: str) -> Tuple[bool, Dict]:
        es = self._cur_entry or {}
        info = {"junction": es.get("junction"), "known": False, "why": "",
                "target_depth": None, "sib_depth": None, "sib_inside": None,
                "n_unknown": None}
        if es.get("junction") != name:
            info["why"] = "junction_observation_missing"
            return False, info
        tdep = _finite_or_none(es.get("depth_target_mm"))
        comps = es.get("competitors") or {}
        if not comps:
            info["why"] = "no_competitor_observation"
            return False, info
        vals = {n: _finite_or_none(v.get("depth_mm")) for n, v in comps.items()}
        n_unknown = int(sum(1 for v in vals.values() if v is None))
        info.update({"target_depth": tdep, "n_unknown": n_unknown,
                     "sib_depth": max([v for v in vals.values()
                                       if v is not None], default=None),
                     "sib_inside": any(bool(v.get("inside"))
                                       for v in comps.values())})
        if tdep is None:
            info["why"] = "target_depth_missing"
            return False, info
        if n_unknown:
            info["why"] = "competitor_depth_missing"
            return False, info
        lim = float(self.rec["sib_exit_depth_mm"])
        bad = {n: v for n, v in vals.items() if v >= lim}
        if bad:
            info["why"] = "competitor_still_inside"
            info["bad"] = bad
            return False, info
        if tdep >= lim:
            info["why"] = "target_still_inside"
            return False, info
        info["known"] = True
        info["why"] = "cleared"
        return True, info

    def _sib_depth_ok(self, js: Dict) -> bool:
        if self.j2 is None:
            return False
        ok, _info = self._competitors_clear(self.j2["name"])
        return bool(ok)

    def _competitor_captured(self, es: Dict = None):
        """竞争支是否**真的**捕获了尖端。

        两个真实反例决定了判据必须是“深度 + 距离优势”的组合：
        1. 只看“竞争支投影深度 >= 0.5”会虚报：分支中心线在分岔后可能再次贴近
           目标支上的尖端（本轮记录：b3 在 J1 后 s_w=68.36、d_b156=0.955、
           d_b155=1.571，尖端在目标支内，b155 投影深度却 >1.5）。
        2. 只看 `inside` 也会虚报：分岔口两管腔走廊重叠，尖端同时落在
           b156（d=0.650）与 b155（d=0.788）内，监测器对两支都报 inside=True。
        因此要求同时满足：`depth >= sib_enter_depth_mm` 且
        `dS < dT - 0.05`（尖端离竞争支中心线明显更近）。缺失距离观测时不得认证。
        """
        es = self._cur_entry if es is None else es
        es = es or {}
        comps = es.get("competitors") or {}
        if not comps:
            return False, None, "no_competitor_observation"
        if es.get("junction") is None:
            return False, None, "junction_observation_missing"
        dT = _finite_or_none(es.get("d_target_mm"))
        if dT is None:
            return False, None, "target_distance_missing"
        lim = float(self.rec["sib_enter_depth_mm"])
        best = None
        for n, v in comps.items():
            d = _finite_or_none(v.get("depth_mm"))
            dS = _finite_or_none(v.get("d_mm"))
            if d is None or dS is None:
                continue
            if d < lim:
                continue
            if dS < dT - 0.05:
                if best is None or dS < best[1]:
                    best = (n, dS)
        if best is not None:
            return True, best[0], "closer"
        return False, None, "not_captured"

    def _deep_entry_ok(self, js: Dict) -> bool:
        """深度确认：沿目标支的真实进入深度足够且明显领先竞争支。"""
        dep, dT, dS = js.get("depth"), js.get("d_target"), js.get("d_sib")
        if dep is None or dT is None or dS is None:
            return False
        if float(dep) < float(self.rec["deep_enter_depth"]):
            return False
        return bool(float(dS) - float(dT) >= float(self.rec["deep_enter_lead_mm"]))

    def _wrong_entry_now(self, js: Dict) -> bool:
        cap, _n, _why = self._competitor_captured(self._cur_entry)
        if cap:
            return True
        dep, dT, dS = js.get("depth"), js.get("d_target"), js.get("d_sib")
        if (js.get("sib_inside") and dep is not None and float(dep) <= 0.25
                and dT is not None and dS is not None
                and float(dS) < float(dT)):
            return True
        return False

    # ------------------------------------------------------------------
    def _j2_start(self, name: str, st: Dict, reason: str) -> None:
        super()._j2_start(name, st, reason)
        if self.j2 is None:
            return
        self.j2.update({"cum_retract_mm": 0.0, "cum_roll_rad": 0.0,
                        "deep_cycles": 0, "reapproach": 0,
                        "wrong_entry": False, "exit_verified": False,
                        "last_exit": None, "no_resp": 0,
                        "retract_layer": 0, "no_progress": 0,
                        "last_best_depth": 0.0, "force_deep": False})
        if reason in ("takeover", "jam"):
            self.j2["trial"] = 1   # 受阻接管后必须先改变相位再推进
        self._rec_cum["recoveries"] += 1
        self._ev({"event": "j2_begin_unified", "junction": name,
                  "reason": reason, "s_w": float(st["s_w"]),
                  "rec_cum": dict(self._rec_cum)})

    # ------------------------------------------------------------------
    def _j2_action(self, st: Dict, v_w: float, w_w: float, v_c: float,
                   tag: str, extra: Optional[Dict] = None) -> Dict:
        self._rec_cum["steps"] += 1
        if v_w < 0:
            self._rec_cum["retract_mm"] += abs(float(v_w)) * self.step_dt
        if v_c < 0:
            self._rec_cum["retract_mm"] += abs(float(v_c)) * self.step_dt
        self._rec_cum["roll_rad"] += abs(float(w_w)) * self.step_dt
        out = super()._j2_action(st, v_w, w_w, v_c, tag, extra)
        if self.j2 is not None:
            self.j2["cum_retract_mm"] = float(self._rec_cum["retract_mm"])
            self.j2["cum_roll_rad"] = float(self._rec_cum["roll_rad"])
        if out.get("action") is not None and str(self.actuator) == "both":
            a = np.array(out["action"], float, copy=True)
            a[1, 1] = float(w_w)
            out["action"] = a
            self._rec_cum["cath_roll_rad"] += abs(float(w_w)) * self.step_dt
            log = out.get("log") or {}
            log["omega_cmd_cath"] = float(w_w)
            out["log"] = log
            if tag.startswith("roll") and self.j2 is not None:
                self.j2["cum_roll_rad"] = float(self._rec_cum["roll_rad"])
        return out

    def _budget_stop(self, name: str, why: str) -> Optional[str]:
        if float(self._rec_cum["retract_mm"]) > float(self.rec["max_cum_retract_mm"]):
            return f"recovery_budget_retract_exhausted:{name}"
        if float(self._rec_cum["roll_rad"]) > float(self.rec["max_cum_roll_rad"]):
            return f"recovery_budget_roll_exhausted:{name}"
        if int(self._rec_cum["steps"]) > int(self.rec["max_cum_recovery_steps"]):
            return f"recovery_budget_steps_exhausted:{name}"
        return None

    def _stop_j2(self, st: Dict, js: Dict, why: str) -> Dict:
        j = self.j2
        self.stop_reason = why
        self._ev({"event": "j2_stop", "junction": j["name"] if j else None,
                  "why": why, "s_w": js.get("s_w"),
                  "depth": js.get("depth"), "sib_depth": js.get("sib_depth"),
                  "exit_verified": j.get("exit_verified") if j else None,
                  "rec_cum": dict(self._rec_cum)})
        self.j2 = None
        return {"action": None,
                "log": {"mode": "stopped_j2", "stop_reason": why,
                        "s_w": js.get("s_w")},
                "stop": why}

    # ------------------------------------------------------------------
    def _j2_step(self, st: Dict) -> Dict:
        j = self.j2
        p = self.j2p
        r = self.rec
        js = self._j2_state(st, j["name"])
        dep, dT, dS = js.get("depth"), js.get("d_target"), js.get("d_sib")
        expo = js.get("expo")
        if dep is not None and float(dep) > float(j["max_depth"]):
            j["max_depth"] = float(dep)
        ah = j.get("adv_hist")
        if ah is None:
            ah = j["adv_hist"] = []
        ah.append((float(js["s_w"]), float(dep or 0.0)))
        if len(ah) > 8:
            j["adv_hist"] = ah[-8:]
        phase = j["phase"]
        comp_ok, cinfo = self._competitors_clear(j["name"])

        bstop = self._budget_stop(j["name"], "")
        if bstop is not None:
            return self._stop_j2(st, js, bstop)

        # ---------------- 导管后置（long 方案） ----------------
        if phase == "cath_retract":
            if expo >= float(p["long_expo"]) - 0.2 or j["left"] <= 0:
                j["phase"] = "approach"
                j["left"] = 0
                return self._j2_action(st, 0.0, 0.0, 0.0, "cath_done")
            j["left"] -= 1
            ok = bool(st.get("safety_ok")) and self._clearance_ahead(st) >= (
                self.cfg.cath_radius_mm + self.cfg.cath_clearance_margin_mm)
            v_c = float(p["cath_retract_v"]) if ok else 0.0
            return self._j2_action(st, 0.0, 0.0, v_c, "cath_retract")

        # ---------------- 接近 ----------------
        if phase == "approach":
            if self._wrong_entry_now(js):
                j["wrong_entry"] = True
                j["trial"] = max(int(j["trial"]), 1)
                self._ev({"event": "wrong_entry", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT,
                          "d_sib": dS, "sib_depth": js.get("sib_depth")})
                return self._enter_release(st, js, "approach_wrong_entry")
            d_j = float(j["arc"]) - float(js["s_w"])
            v = float(r["approach2_v"]) if d_j > 1.5 else float(
                r["approach2_v_near"])
            w = 0.0
            if j.get("eff") and j.get("g") and abs(float(j["g"])) > 1e-6:
                desired, _ = self.desired_dir(float(js["s_w"]))
                err = self.roll_error(st.get("axis"), st.get("bend"), desired)
                if err is not None and abs(err) > 0.20:
                    w = float(np.clip(-0.8 * float(err)
                                      / (abs(float(j["g"])) * self.step_dt),
                                      -1.5, 1.5))
            v_c = self._cath_follow(st, v, float(j.get("approach_expo",
                                                       p["expo_target"])))
            if ((dep is not None and float(dep) >= float(r["enter_depth"])
                 and self._cfm_ok(st, js, dT)) or self._deep_entry_ok(js)):
                j["entry_ok"] = int(j["entry_ok"]) + 1
            else:
                j["entry_ok"] = 0
            if int(j["entry_ok"]) >= int(r["enter_steps"]):
                return self._j2_success(st, js)
            if (float(r["pre_enter_depth"]) > 0 and dep is not None
                    and float(dep) >= float(r["pre_enter_depth"]) and js.get("inside")):
                j["phase"] = "enter"
                j["entry_ok"] = 0
                j["left"] = int(r["enter_budget"])
            if self._jam_now(j["name"]):
                j["phase"] = "hold"
                j["left"] = 1
                self._ev({"event": "jam_detected", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT,
                          "d_sib": dS, "sib_depth": js.get("sib_depth"),
                          "expo": expo})
            elif (dS is not None and dT is not None and float(dS) < float(dT) - 0.10
                  and float(js["s_w"]) > float(j["arc"]) - 0.2):
                j["phase"] = "hold"
                j["left"] = 1
                self._ev({"event": "competitor_drift", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT,
                          "d_sib": dS})
            return self._j2_action(st, v, w, v_c, "approach")

        # ---------------- 空载 ----------------
        if phase == "hold":
            j["left"] -= 1
            if j["left"] <= 0:
                j["phase"] = "push"
                j["probe"] = True
                j["left"] = int(r["probe_steps"])
                j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                               "s_w": js["s_w"], "xtip_w": js["xtip_w"]}
            return self._j2_action(st, 0.0, 0.0, 0.0, "hold")

        # ---------------- 协同回撤（唯一退出通道） ----------------
        if phase == "release":
            return self._release_step(st, js, comp_ok, cinfo)

        # ---------------- 滚转（要求竞争支已清空） ----------------
        if phase == "roll":
            if not comp_ok:
                self._ev({"event": "roll_blocked_not_clear", "junction": j["name"],
                          "s_w": js["s_w"], "why": cinfo.get("why"),
                          "sib_depth": cinfo.get("sib_depth")})
                return self._enter_release(st, js, "roll_not_clear")
            j["left"] -= 1
            g = 0.5 if j.get("half_roll") else 1.0
            w = float(r["roll_omega"]) * self.roll_sign * g
            j["roll_cmd"] = float(j["roll_cmd"]) + abs(w) * self.step_dt
            if j["left"] <= 0:
                j["phase"] = "approach2"
                j["left"] = int(r["approach2_steps"])
                j["reapproach"] = int(j["reapproach"]) + 1
                j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                               "s_w": js["s_w"], "xtip_w": js["xtip_w"]}
            return self._j2_action(st, 0.0, w, 0.0, "roll",
                                   {"roll_trial": int(j["trial"]),
                                    "roll_total_rad": float(j["roll_cmd"])})

        # ---------------- 低速试探推进 ----------------
        if phase == "push":
            if not comp_ok:
                return self._enter_release(st, js, "push_not_clear")
            j["left"] -= 1
            v = float(r["push_v"])
            w = 0.0
            if j["probe"] is False and j.get("anchor") is not None and dep is not None:
                if (float(dep) - float(j["anchor"]["depth"] or 0.0)) < 0.03 \
                        and j["left"] <= 2:
                    j["left"] = 0
            if self._wrong_entry_now(js) and dep is not None and float(dep) < 0.3:
                return self._enter_release(st, js, "push_wrong_entry")
            if j["left"] <= 0:
                j["phase"] = "eval"
                j["left"] = 1
            return self._j2_action(st, v, w, 0.0,
                                   "probe_push" if j["probe"] else "push")

        # ---------------- 评估 ----------------
        if phase == "eval":
            a = j["anchor"] or {}
            d_dep = (float(dep) - float(a["depth"])) if (
                dep is not None and a.get("depth") is not None) else None
            d_t = (float(dT) - float(a["d_target"])) if (
                dT is not None and a.get("d_target") is not None) else None
            d_s = (float(dS) - float(a["d_sib"])) if (
                dS is not None and a.get("d_sib") is not None) else None
            inside_hit = self._corridor_ok(
                st, js, dT, float(r.get("eval_tol_mm", 0.10)))
            feed = float(js["xtip_w"]) - float(a.get("xtip_w") or js["xtip_w"])
            u, adv = self._j2_motion()
            axis = _unit(js.get("axis"))
            align = None
            if u is not None and axis is not None:
                align = float(np.degrees(np.arccos(
                    float(np.clip(np.dot(u, axis), -1.0, 1.0)))))
            sib_now = js.get("sib_depth")
            sib0 = None
            if isinstance(a.get("sib_depth"), (int, float)):
                sib0 = float(a["sib_depth"])
            verdict = "reject"
            if dep is not None:
                if self._deep_entry_ok(js):
                    verdict = "enter"
                elif float(dep) >= float(r["enter_depth"]) and inside_hit:
                    verdict = "enter"
                elif d_dep is not None and d_dep >= 0.45 and inside_hit:
                    verdict = "enter"
                elif (sib_now is not None and sib0 is not None
                      and float(sib_now) >= float(r["sib_enter_depth_mm"])
                      and float(sib_now) - sib0 >= 0.30):
                    verdict = "competitor"
                elif (sib_now is not None
                      and float(sib_now) >= float(r["sib_enter_depth_mm"])
                      and (dep is None or float(dep) <= 0.25)):
                    verdict = "competitor"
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
                      "d_d_sib": d_s, "sib_depth": sib_now,
                      "inside": inside_hit, "feed_mm": feed,
                      "tip_adv_mm": adv, "motion_align_deg": align,
                      "roll_cmd": float(j["roll_cmd"]), "verdict": verdict,
                      "max_depth": float(j["max_depth"]),
                      "rec_cum": dict(self._rec_cum)})
            if verdict == "enter":
                j["phase"] = "enter"
                j["entry_ok"] = 0
                j["left"] = int(r["enter_budget"])
                return self._j2_action(st, 0.0, 0.0, 0.0, "eval_enter")
            if verdict == "push_more" and not j.get("pushed_more"):
                j["pushed_more"] = True
                j["phase"] = "push"
                j["left"] = max(2, int(r["push_steps"]) // 2)
                j["probe"] = False
                j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                               "s_w": js["s_w"], "xtip_w": js["xtip_w"],
                               "sib_depth": js.get("sib_depth")}
                return self._j2_action(st, 0.0, 0.0, 0.0, "eval_push_more")
            j["trial"] = int(j["trial"]) + 1
            self._rec_cum["trials"] += 1
            j["pushed_more"] = False
            if int(j["trial"]) > int(r["roll_max"]):
                return self._stop_j2(st, js, f"j2_search_exhausted:{j['name']}")
            self._ev({"event": "eval_next", "junction": j["name"],
                      "trial": int(j["trial"]), "verdict": verdict})
            return self._next_attempt(st, js, f"eval:{verdict}")

        # ---------------- 深度回撤后重新接近 ----------------
        if phase == "approach2":
            if not comp_ok:
                return self._enter_release(st, js, "approach2_not_clear")
            if self._wrong_entry_now(js):
                j["wrong_entry"] = True
                return self._enter_release(st, js, "approach2_wrong_entry")
            j["left"] -= 1
            d_j = float(j["arc"]) - float(js["s_w"])
            v = float(r["approach2_v"]) if d_j > 1.5 else float(
                r["approach2_v_near"])
            v_c = self._cath_follow(st, v, float(j.get("approach_expo",
                                                       p["expo_target"])))
            if ((dep is not None and float(dep) >= float(r["enter_depth"])
                 and self._cfm_ok(st, js, dT)) or self._deep_entry_ok(js)):
                j["entry_ok"] = int(j["entry_ok"]) + 1
            else:
                j["entry_ok"] = 0
            if int(j["entry_ok"]) >= int(r["enter_steps"]):
                return self._j2_success(st, js)
            if self._jam_now(j["name"]):
                self._ev({"event": "jam_detected_2", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep, "d_target": dT})
                return self._enter_release(st, js, "approach2_jam")
            if j["left"] <= 0:
                j["trial"] = int(j["trial"]) + 1
                self._rec_cum["trials"] += 1
                if int(j["trial"]) > int(r["roll_max"]) or int(
                        j["reapproach"]) >= int(r["reapproach_max"]):
                    return self._stop_j2(st, js,
                                         f"j2_search_exhausted:{j['name']}")
                return self._next_attempt(st, js, "approach2_timeout")
            return self._j2_action(st, v, 0.0, v_c, "approach2")

        # ---------------- 进入确认 ----------------
        if phase == "enter":
            j["left"] -= 1
            ok = ((dep is not None and float(dep) >= float(r["enter_depth"])
                   and self._cfm_ok(st, js, dT)
                   and js.get("state") != "entered_competitor")
                  or self._deep_entry_ok(js))
            j["entry_ok"] = int(j["entry_ok"]) + 1 if ok else 0
            if int(j["entry_ok"]) >= int(r["enter_steps"]):
                return self._j2_success(st, js)
            if j["left"] <= 0:
                self._ev({"event": "enter_timeout", "junction": j["name"],
                          "s_w": js["s_w"], "depth": dep,
                          "best_depth": float(j["max_depth"])})
                j["trial"] = int(j["trial"]) + 1
                self._rec_cum["trials"] += 1
                if int(j["trial"]) > int(r["roll_max"]):
                    return self._stop_j2(st, js, f"j2_search_exhausted:{j['name']}")
                return self._next_attempt(st, js, "enter_timeout")
            w = 0.0
            if (j["steps"] % max(int(r["enter_dither_every"]), 1)) == 0:
                w = float(r["enter_dither_w"]) * (
                    1.0 if (j["steps"] // 2) % 2 == 0 else -1.0) * self.roll_sign
            v_c = 0.0
            if expo is not None and expo < 2.0:
                v_c = self._cath_follow(st, 0.0, 2.0)
            return self._j2_action(st, float(r["enter_v"]), w, v_c, "enter")

        return self._j2_action(st, 0.0, 0.0, 0.0, f"unknown:{phase}")

    # ------------------------------------------------------------------
    def _enter_release(self, st: Dict, js: Dict, why: str,
                       force_deep: bool = False) -> Dict:
        j = self.j2
        j["phase"] = "release"
        if force_deep:
            j["retract_layer"] = 2
            j["deep_cycles"] = int(j.get("deep_cycles", 0)) + 1
            j["left"] = int(self.rec["deep_retract_steps"])
        else:
            j["left"] = int(self.rec["release_steps"])
            j["retract_layer"] = 1
        j["release_from"] = float(js["s_w"])
        j["exit_verified"] = False
        j["release_reason"] = why
        j["force_deep"] = bool(force_deep)
        self._ev({"event": "release_begin", "junction": j["name"], "why": why,
                  "s_w": js["s_w"], "depth": js.get("depth"),
                  "sib_depth": js.get("sib_depth"), "trial": int(j["trial"]),
                  "force_deep": bool(force_deep),
                  "no_progress": int(j.get("no_progress", 0)),
                  "cum_retract_mm": float(self._rec_cum["retract_mm"])})
        return self._j2_action(st, 0.0, 0.0, 0.0, "release_begin")

    def _account_progress(self, j: Dict) -> int:
        """一次尝试结束时的进展记账（用于连续无进展 → 强制深回撤/停止）。"""
        best = float(j.get("max_depth") or 0.0)
        last = float(j.get("last_best_depth") or 0.0)
        if best - last >= 0.20:
            j["no_progress"] = 0
        else:
            j["no_progress"] = int(j.get("no_progress", 0)) + 1
        j["last_best_depth"] = best
        return int(j["no_progress"])

    def _next_attempt(self, st: Dict, js: Dict, why: str) -> Dict:
        """失败后进入下一次尝试：连续无进展则升级为深回撤，超出上限显式停止。"""
        j = self.j2
        np_ = self._account_progress(j)
        deep_used = int(j.get("deep_cycles", 0))
        if np_ >= 4 or (np_ >= 2 and deep_used >= 2):
            self._ev({"event": "no_progress_stop", "junction": j["name"],
                      "why": why, "no_progress": int(np_),
                      "deep_cycles": int(deep_used),
                      "max_depth": float(j.get("max_depth") or 0.0),
                      "s_w": js.get("s_w")})
            return self._stop_j2(st, js, f"j2_no_progress:{j['name']}")
        force_deep = bool(np_ >= 2 and deep_used < 2)
        return self._enter_release(st, js, why, force_deep=force_deep)

    def _after_release(self, j: Dict, tdep, js: Dict, s_w: float) -> None:
        """回撤结束后的相位选择（修 b131/J3：已进入支口时不再无条件滚转）。

        依据：b131 第 296 步 release 结束时目标支深度 0.375 mm（尖端已在 b131 口内），
        随后 4 步滚转把尖端从 arc 78.46 拉回 77.84、最近分支退回 b154，之后再也进不去。
        规则：只有尖端确实退到支口之外（目标深度 <= 0.25 mm）时才滚转换相位；
        仍在口内则直接重新接近/推进。
        """
        r = self.rec
        roll_steps = int(np.ceil(float(r["roll_rad"])
                                 / max(float(r["roll_omega"]) * self.step_dt, 1e-9)))
        if int(j["trial"]) <= 0:
            j["phase"] = "push"
            j["left"] = int(r["probe_steps"])
            j["probe"] = True
        elif tdep is None or float(tdep) <= 0.25:
            j["phase"] = "roll"
            j["left"] = roll_steps
            j["probe"] = False
        else:
            j["phase"] = "approach2"
            j["left"] = int(r["approach2_steps"])
            j["reapproach"] = int(j.get("reapproach", 0)) + 1
            j["probe"] = False
        j["anchor"] = {"depth": tdep, "d_target": js.get("d_target"),
                       "d_sib": js.get("d_sib"), "s_w": s_w,
                       "xtip_w": js["xtip_w"], "sib_depth": js.get("sib_depth")}
        j["half_roll"] = False
        j["force_deep"] = False

    def _release_step(self, st: Dict, js: Dict, comp_ok: bool,
                      cinfo: Dict) -> Dict:
        j = self.j2
        r = self.rec
        s_w = float(js["s_w"])
        tdep = js.get("depth")
        moved = (float(j["release_from"]) - s_w
                 if j.get("release_from") is not None else 0.0)
        unload_ok = bool(moved >= float(r["release_retreat_mm"])
                         or (tdep is not None
                             and float(tdep) <= float(r["release_depth"])
                             and moved >= 0.20))
        # 已经真实进入目标支（深度 >= enter_depth 且走廊内）→ 直接成功
        if (comp_ok and tdep is not None
                and float(tdep) >= float(r["enter_depth"])
                and (js.get("inside") or self._deep_entry_ok(js))):
            return self._j2_success(st, js)
        if comp_ok and unload_ok and s_w <= float(j["arc"]) + 1.0:
            j["exit_verified"] = True
            j["last_exit"] = {"clear": True, "why": "competitor_cleared",
                              "moved_mm": moved, "s_w": s_w,
                              "target_depth": tdep,
                              "cum_retract_mm": float(self._rec_cum["retract_mm"])}
            self._after_release(j, tdep, js, s_w)
            self._ev({"event": "release_done", "junction": j["name"],
                      "trial": int(j["trial"]), "s_w": s_w,
                      "depth": tdep, "sib_depth": js.get("sib_depth"),
                      "moved_mm": moved, "expo": js.get("expo"),
                      "release_state": "exit_verified",
                      "next_phase": j["phase"],
                      "cum_retract_mm": float(self._rec_cum["retract_mm"])})
            return self._j2_action(st, 0.0, 0.0, 0.0, "release_done")
        j["left"] -= 1
        if j["left"] <= 0:
            layer = int(j.get("retract_layer", 1))
            if comp_ok:
                # 竞争支已真实退出，但本层未达到卸载量：允许有限重对齐（记录不完全卸载）
                j["exit_verified"] = True
                j["last_exit"] = {"clear": True, "why": "competitor_cleared_unload_partial",
                                  "moved_mm": moved, "s_w": s_w,
                                  "target_depth": tdep,
                                  "cum_retract_mm": float(self._rec_cum["retract_mm"])}
                self._after_release(j, tdep, js, s_w)
                self._ev({"event": "release_done", "junction": j["name"],
                          "trial": int(j["trial"]), "s_w": s_w, "depth": tdep,
                          "sib_depth": js.get("sib_depth"), "moved_mm": moved,
                          "release_state": "exit_verified_unload_partial",
                          "next_phase": j["phase"],
                          "cum_retract_mm": float(self._rec_cum["retract_mm"])})
                return self._j2_action(st, 0.0, 0.0, 0.0, "release_done")
            if layer == 1 and int(j.get("deep_cycles", 0)) < 2:
                j["retract_layer"] = 2
                j["deep_cycles"] = int(j.get("deep_cycles", 0)) + 1
                j["left"] = int(r["deep_retract_steps"])
                j["release_from"] = s_w
                self._ev({"event": "release_escalate", "junction": j["name"],
                          "s_w": s_w, "why": cinfo.get("why"),
                          "sib_depth": cinfo.get("sib_depth"),
                          "depth": tdep,
                          "cum_retract_mm": float(self._rec_cum["retract_mm"])})
            else:
                j["exit_verified"] = False
                j["last_exit"] = {"clear": False, "why": cinfo.get("why"),
                                  "moved_mm": moved, "s_w": s_w,
                                  "sib_depth": cinfo.get("sib_depth")}
                self._ev({"event": "release_unverified", "junction": j["name"],
                          "s_w": s_w, "why": cinfo.get("why"),
                          "sib_depth": cinfo.get("sib_depth"),
                          "depth": tdep,
                          "cum_retract_mm": float(self._rec_cum["retract_mm"])})
                return self._stop_j2(st, js, f"j2_exit_unverified:{j['name']}")
        deep = int(j.get("retract_layer", 1)) == 2
        v_w = float(r["deep_retract_v"]) if deep else float(r["release_v"])
        keep = float(r["keep_expo_mm"]) + (0.5 if deep else 0.0)
        v_c = v_w if (js.get("expo") is not None
                      and float(js["expo"]) <= keep) else 0.0
        return self._j2_action(st, v_w, 0.0, v_c,
                               "deep_retract" if deep else "release",
                               {"release_layer": int(j.get("retract_layer", 1)),
                                "clear_why": cinfo.get("why"),
                                "sib_depth": cinfo.get("sib_depth"),
                                "moved_mm": moved})

    # ------------------------------------------------------------------
    # 预处理协议：滚转有效性监督 + 分叉前大误差不推进（修 7）
    # ------------------------------------------------------------------
    def _prac_step(self, st: Dict) -> Optional[Dict]:
        # 竞争支真实深度已确认进入时立即终止预处理协议（不等监测器 3 步滞回）。
        # 本轮真实记录：第 190 步 b48 深度已 0.388 mm、第 197 步才确认，多推 2.0 mm。
        if self.prac is not None:
            es0 = self._cur_entry or {}
            if es0.get("junction") == self.prac.get("name"):
                cap, _n, why = self._competitor_captured(es0)
                if cap:
                    self._ev({"event": "prac_abort_competitor",
                              "junction": self.prac.get("name"),
                              "step": int(self._step_idx),
                              "s_w": float(st["s_w"]),
                              "competitor": _n, "why": why})
                    self._end(False, "competitor_depth", float(st["s_w"]))
        out = super()._prac_step(st)
        if out is None:
            return None
        log = out.get("log")
        if not isinstance(log, dict):
            return out
        prac = log.get("prac") or {}
        jname = prac.get("junction")
        if jname is not None and jname != self._sup_junction:
            self._sup_junction = jname
            self._sup = None
            self._hold_steps = 0
        act = out.get("action")
        if act is None:
            return out
        a = np.array(act, float, copy=True)
        err = log.get("roll_error_rad")
        w = float(a[0, 1])
        if abs(w) > 1e-9 and err is not None and jname is not None:
            sgn = 1.0 if w > 0 else -1.0
            sup = self._sup
            if sup is None or sup.get("sign") != sgn:
                self._sup = {"sign": sgn, "n": 0, "err0": abs(float(err)),
                             "flips": int(sup.get("flips", 0)) if sup else 0}
                sup = self._sup
            sup["n"] = int(sup["n"]) + 1
            if sup["n"] >= int(self.rec["roll_sup_window"]):
                gain = float(sup["err0"]) - abs(float(err))
                if gain < float(self.rec["roll_sup_min_gain_rad"]) \
                        and abs(float(err)) > 0.6:
                    if int(sup["flips"]) < int(self.rec["roll_flip_max"]):
                        sup["flips"] = int(sup["flips"]) + 1
                        a[0, 1] = -w
                        if str(self.actuator) == "both":
                            a[1, 1] = -w
                        self._roll_events.append(
                            {"event": "roll_sign_flip", "junction": jname,
                             "step": int(self._step_idx), "err": float(err),
                             "from": sgn, "to": -sgn,
                             "flips": int(sup["flips"]),
                             "window_gain_rad": float(gain)})
                        self._ev(self._roll_events[-1])
                        if int(sup["flips"]) >= int(self.rec["roll_flip_max"]):
                            # 相位搜索已无响应：停止用增益做滚转，避免继续放大误差
                            if isinstance(self.prac, dict):
                                self.prac["eff"] = False
                sup["n"] = 0
                sup["err0"] = abs(float(err))
        elif abs(w) < 1e-9:
            self._sup = None
        # 分叉前大误差保护：不带着错误钩头方向推进到分岔口
        nj = None
        for n, arc in self.junctions:
            if n in self.j2_names and not self.j2_done.get(n):
                if 0.0 < float(arc) - float(st["s_w"]) <= float(
                        self.rec["align_hold_mm"]):
                    nj = (n, float(arc))
                    break
        if (nj is not None and err is not None
                and abs(float(err)) > float(self.rec["align_hold_err_rad"])
                and float(a[0, 0]) > 0.0):
            if self._hold_steps < int(self.rec["align_hold_max_steps"]):
                self._hold_steps += 1
                a[0, 0] = 0.0
                log["align_hold"] = {"junction": nj[0], "err": float(err),
                                     "held_steps": int(self._hold_steps)}
                log["v_cmd_wire"] = 0.0
        elif nj is None:
            self._hold_steps = 0
        out["action"] = a
        out["log"] = log
        return out
