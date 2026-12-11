"""分支引导与偏离恢复研究版控制器（M1 / M2 / M3）。

独立于冻结 v9：不修改 `controller_unified.py`、`runner_unified.py`、
物理/安全/器件参数与历史运行产物。研究版通过继承复用既有能力：

    V3Controller → UnifiedController → ResearchController(M1) → M2 → M3

动作仍只下发基端四维命令，所有动作经 runner 的 `validate_action()`。

M1（基础判据修复，任务 §4）
--------------------------
M1-1 竞争支进入/退出阈值重叠：exit(0.40) < enter(0.50)，且退出门控要求
     连续 `sib_exit_frames`(3) 帧清空；观测不完整（缺任一竞争支/非有限）
     一律不清空。
M1-2 竞争支未退出时的动作权限：`approach` / `enter` 相位在竞争支真实捕获时
     不得继续正向推进，直接进入有限回撤。
M1-3 单帧进入认证：`_j2_success` 前统一经过连续 `enter_steps` 帧确认；
     不足则退回 `enter` 相位继续确认，不再单帧宣布成功。
M1-4 分岔口部推进受阻盲区：受阻判据增加“已到口部 + 目标深度低于
     `jam_min_depth` + 尖端中心在走廊外（d_target−radius ≥ slack）+
     材料在进给而弧长不增”的分支。
M1-5 恢复预算遗漏：script / jr / ego / j2 动作统一计入 `_rec_cum`
     （纯记账；已由 `_j2_action` 计入的不重复）。
M1-6 无进展相位语义：`_account_progress` 按 push / exit / reestablish 分类，
     只有 push 相位的无进展计数进入停止判据。
M1-7 快速穿越漏判：研究版监测器增加“目标支内累计深度 ≥1.0 mm”认证通道。

M2（仅在 M1 无效时启用，任务 §5）
--------------------------------
M2-1 目标支方向反馈：用目标支口部切向与尖端钩头方向的 roll_error 作为
     方向依据，先做有限纯滚转对准（≤4 步/分岔）。
M2-2 有限交替滚转搜索：±0.6 / ±1.2 / ±1.31 rad 共 6 个候选，每个候选后
     接 3 步 0.7 mm/s 试探推进；不重复近似状态下已判定无效的候选。
M2-3 试探推进与动作响应记忆：记录每个候选的 Δdepth/Δs/ΔdT/ΔdS/roll 响应，
     接受条件为 Δdepth ≥0.15 mm 或 Δs ≥0.10 mm；否则进入下一候选。
M2-4 搜索预算：每分岔最多 6 候选 × 2 轮，累计滚转 ≤8 rad；超限显式停止。

M3（仅当 M2 仍失败，任务 §5）
---------------------------
M3-1 有限导管支撑位置调整：依次尝试导管后退 2 mm（增大自由段）与
     前进 1.5 mm（增加支撑），每个支撑位置只重复 2 个滚转候选。
M3-2 支撑调整同样计入恢复预算，且受安全层与单步超时守护。
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import time
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np

from branch_entry import RetryBudget
from controller_unified import UnifiedController, _finite_or_none
from controller_v3 import _unit
from research_monitor import wrap_monitors

M1_DEFAULTS: Dict[str, object] = {
    # M1-1 滞回与多帧退出
    "sib_exit_depth_mm": 0.40,
    "sib_exit_frames": 3,
    # M1-4 口部受阻
    "jam_mouth_min_depth_mm": 0.10,
    "jam_mouth_slack_mm": -0.05,
    "jam_mouth_back_mm": 0.50,
    "jam_mouth_fwd_mm": 1.00,
    # M1-7 快速穿越
    "traversal_min_mm": 1.00,
    "traversal_confirm_depth_mm": 1.00,
    "traversal_lead_mm": 0.05,
}

M2R_DEFAULTS: Dict[str, object] = {
    # F02：绝对参考相位候选（度），0 为纯推进基线
    "m2r_phases_deg": [0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0],
    "m2r_roll_omega": 2.50,
    "m2r_push_v": 0.70,
    "m2r_push_steps": 3,          # F03：实际执行 3 步
    "m2r_max_cycles": 1,          # 一轮完整 7 候选
    "m2r_accept_depth_mm": 0.15,
    "m2r_accept_arc_mm": 0.10,    # 只作辅助证据，不单独接受
    "m2r_max_roll_rad": 8.00,     # F07：硬约束，动作前裁剪
    "m2r_min_phase_rad": 0.02,
    "m2r_lookahead_mm": 2.00,     # geometry 变体
    "m2r_geom_lead_mm": 0.05,
    "m2r_support_targets": [
        {"kind": "retract", "delta_expo_mm": 2.0, "v_c": -2.0, "steps": 8},
        {"kind": "advance", "delta_expo_mm": -1.5, "v_c": 1.5, "steps": 6},
    ],
    "m2r_support_min_achieved_mm": 0.50,
    "m2r_support_phases_deg": [30.0, -30.0],
}

_RESEARCH_SOURCES = (
    "research_controller.py",
    "research_monitor.py",
    "entry_eval_research.py",
    "runner_research.py",
)


def _sha(path: Path) -> str:
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except Exception:
        return ""


def _flat_action(a) -> Tuple[float, float, float, float]:
    arr = np.asarray(a, float).reshape(-1)
    return (float(arr[0]), float(arr[1]), float(arr[2]), float(arr[3]))


class ResearchController(UnifiedController):
    """M1：必要基础判据修复；保留原有方向控制与恢复机制。"""

    MODE = "M1"

    def __init__(self, *args, **kw):
        self.mode = str(os.environ.get("RESEARCH_MODE", self.MODE)).upper()
        self._variant = str(os.environ.get("RESEARCH_VARIANT",
                                           self.mode)).upper()
        self._m2r_flip = (self._variant in ("M2R_FLIP", "M2_R_FLIP")
                          or str(os.environ.get("RESEARCH_M2_FLIP", "0")) == "1")
        self._n_substeps = int(os.environ.get("RESEARCH_N_SUBSTEPS", "44"))
        self._last_control_step = -1
        self._base_phase_rad = 0.0
        self._confirm_step: Dict[str, int] = {}
        self._res_dir = Path(__file__).resolve().parent
        self._outdir = Path(os.environ.get("RESEARCH_OUTDIR", ".")).resolve()
        self._res_fh = None
        self._prefix = None
        self._prefix_actions: Dict[int, list] = {}
        self._prefix_before: Dict[int, dict] = {}
        self._prefix_n = 0
        self._handover_done = True
        self._handover_step: Optional[int] = None
        self._accounted_step: Optional[int] = None
        self._prefix_shadow = False
        self._clear_streak: Dict[str, int] = {}
        self._clear_streak_step: Dict[str, int] = {}
        self._m2 = None
        self._m2_mem: Dict[str, dict] = {}
        self._m2_guidance: Dict[str, int] = {}
        self._m2_g_est: Optional[float] = None
        self._m3 = None
        self._last_prefix_err: Dict[int, dict] = {}
        self._prefix_violation = None
        super().__init__(*args, **kw)
        # V3Controller 会把 _outdir 写成 PRAC_OUTDIR 字符串；研究层统一为 Path
        try:
            self._outdir = Path(
                os.environ.get("RESEARCH_OUTDIR")
                or getattr(self, "_outdir", None) or ".").resolve()
        except Exception:
            self._outdir = Path(".").resolve()
        # M1 阈值必须在冻结 recovery 默认值之后覆盖
        self.rec.update(M1_DEFAULTS)
        self.rec_effective["recovery"] = dict(self.rec)
        self.rec_effective["mode"] = self.mode
        # 观测层：快速穿越 + 观测完整性
        self.mons = wrap_monitors(self.mons, self.rec)
        self._load_prefix()
        self._open_research_log()
        self._write_manifest()

    # ------------------------------------------------------------------
    # 研究运行记录
    # ------------------------------------------------------------------
    def _open_research_log(self) -> None:
        try:
            self._outdir.mkdir(parents=True, exist_ok=True)
            self._res_fh = open(self._outdir / "research_events.jsonl", "a",
                                encoding="utf-8")
        except Exception:
            self._res_fh = None

    def _write_manifest(self) -> None:
        try:
            payload = {
                "schema": "branch_recovery_research_v2",
                "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "mode": self.mode,
                "variant": self._variant,
                "m2r_flip": bool(self._m2r_flip),
                "n_substeps_per_step": int(self._n_substeps),
                "controller_class": type(self).__name__,
                "sources": {n: _sha(self._res_dir / n) for n in _RESEARCH_SOURCES},
                "recovery_effective": {
                    k: (list(v) if isinstance(v, tuple) else v)
                    for k, v in self.rec.items()},
                "m2_effective": ({k: v for k, v in self.rec.items()
                                  if str(k).startswith("m2")}
                                 if self._variant.startswith("M2R") else {}),
                "m3_effective": ({k: v for k, v in self.rec.items()
                                  if str(k).startswith("m3")}
                                 if self._variant == "M2R_SUPPORT" else {}),
                "prefix": None if self._prefix is None else {
                    "path": os.environ.get("RESEARCH_PREFIX"),
                    "sha256": self._prefix.get("sha256"),
                    "source_run": self._prefix.get("source_run"),
                    "n_prefix": self._prefix.get("n_prefix"),
                    "handover_step": self._prefix.get("handover_step"),
                },
                "frozen_v9_controller_sha256": _sha(
                    self._res_dir.parent / "unified_long_range_navigation_v1"
                    / "controller_unified.py"),
                "frozen_v9_runner_sha256": _sha(
                    self._res_dir.parent / "unified_long_range_navigation_v1"
                    / "runner_unified.py"),
            }
            (self._outdir / "research_manifest.json").write_text(
                json.dumps(payload, ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception:
            pass

    def _ev(self, ev: Dict) -> None:
        super()._ev(ev)
        if self._res_fh is None:
            return
        try:
            rec = dict(ev)
            rec.setdefault("research_mode", self.mode)
            rec.setdefault("research_variant", self._variant)
            rec.setdefault("m2r_flip", bool(self._m2r_flip))
            cs = int(self._last_control_step)
            rec.setdefault("control_step", cs)
            rec.setdefault("decision_step", cs)
            rec.setdefault("observation_id_before",
                           max(0, (cs - 1) * int(self._n_substeps)))
            rec.setdefault("observation_id_after",
                           max(0, cs * int(self._n_substeps)))
            self._res_fh.write(json.dumps(rec, ensure_ascii=False,
                                          default=float) + "\n")
            self._res_fh.flush()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # 前缀回放与接管（相同冷启动 + 真实历史动作前缀）
    # ------------------------------------------------------------------
    def _load_prefix(self) -> None:
        path = os.environ.get("RESEARCH_PREFIX")
        if not path:
            return
        p = Path(path)
        if not p.is_file():
            raise SystemExit(f"研究前缀不存在: {p}")
        data = json.loads(p.read_text(encoding="utf-8"))
        self._prefix = data
        self._prefix_actions = {int(k): v for k, v in
                                (data.get("actions") or {}).items()}
        self._prefix_before = {int(k): v for k, v in
                               (data.get("before") or {}).items()}
        self._prefix_n = int(data.get("n_prefix") or 0)
        self._handover_done = self._prefix_n <= 0
        self._handover_step = int(data.get("handover_step")
                                  or (self._prefix_n + 1))
        self._ev({"event": "research_prefix_loaded",
                  "path": str(p), "n_prefix": self._prefix_n,
                  "handover_step": self._handover_step,
                  "source_run": data.get("source_run"),
                  "prefix_action_sha256": data.get("action_sha256")})

    def _prefix_state_check(self, st: Dict, step: int,
                            exp: Optional[dict]) -> Optional[dict]:
        if not exp:
            return None
        da = (abs(float(st["s_w"]) - float(exp["arc_mm"]))
              if exp.get("arc_mm") is not None else None)
        dx = (abs(float(st["xtip_w"]) - float(exp["xtip_w"]))
              if exp.get("xtip_w") is not None else None)
        dtip = None
        if exp.get("tip_pos_mm") is not None:
            dtip = float(np.linalg.norm(
                np.asarray(st["tip_w"], float)
                - np.asarray(exp["tip_pos_mm"], float)))
        bad = []
        if da is not None and da > 0.05:
            bad.append("arc")
        if dx is not None and dx > 0.10:
            bad.append("xtip")
        if dtip is not None and dtip > 0.10:
            bad.append("tip")
        if not bad:
            return None
        return {"step": int(step), "arc_err_mm": da, "xtip_err_mm": dx,
                "tip_err_mm": dtip, "fields": bad,
                "expected": exp,
                "actual": {"arc_mm": float(st["s_w"]),
                           "xtip_w": float(st["xtip_w"]),
                           "tip_pos_mm": list(map(float, st["tip_w"]))}}

    def _prefix_stop(self, why: str, detail: dict) -> Dict:
        self.stop_reason = why
        self._prefix_violation = detail
        try:
            (self._outdir / "research_prefix_mismatch.json").write_text(
                json.dumps(detail, ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception:
            pass
        self._ev({"event": "prefix_mismatch", "why": why, **(detail or {})})
        return {"action": None,
                "log": {"mode": "stopped_prefix_mismatch",
                        "stop_reason": why},
                "stop": why}

    def _begin_handover(self, st: Dict) -> None:
        self._handover_step = int(st.get("control_step", self._handover_step))
        # 决策层状态清零：M1/M2 从同一物理状态、同一干净决策状态开始
        self.j2 = None
        self.jr = None
        self.prac = None
        self.script = []
        self.ego = None
        self.recovering = False
        self.stop_reason = None
        self.j2_done = {n: False for n in self.j2_names}
        self._hist_by = {}
        self._clear_streak = {}
        self._clear_streak_step = {}
        self._rec_cum = {"steps": 0, "retract_mm": 0.0, "roll_rad": 0.0,
                         "cath_roll_rad": 0.0, "trials": 0, "recoveries": 0}
        self._accounted_step = None
        self.budget = RetryBudget(self.lim)
        self._m2 = None
        self._m2_guidance = {}
        self._m3 = None
        self._step_idx = max(int(getattr(self, "_step_idx", -1)),
                             int(self._prefix_n))
        self._base_phase_rad = 0.0
        self._confirm_step = {}
        self._last_control_step = int(self._handover_step)
        engaged = self._handover_engage_competitor(st)
        self._ev({"event": "research_handover",
                  "control_step": self._handover_step,
                  "s_w": float(st["s_w"]), "xtip_w": float(st["xtip_w"]),
                  "depth": (self._cur_entry or {}).get("depth_target_mm"),
                  "competitors": (self._cur_entry or {}).get("competitors"),
                  "prefix_n": self._prefix_n,
                  "engaged_junction": engaged,
                  "mode": self.mode})

    def _handover_engage_competitor(self, st: Dict) -> Optional[str]:
        """B 类初始状态：接管时尖端已在竞争支内，必须在该分岔继续恢复。

        真实反例（离线复现）：b116/B 接管时 s_w=78.963 > J2.arc=78.628，
        PracticalController 只准备“前方”分岔，于是跳过 J2 去 prep J3，
        竞争支捕获从未进入恢复状态机。这里在接管时显式启动同一 `_j2` 状态机
        （不是第二套控制器），相位从 hold 开始，第一步就会因竞争支未清空
        转入 release。
        """
        es = self._cur_entry or {}
        name = es.get("junction")
        if not name or es.get("state") != "entered_competitor":
            return None
        comps = es.get("competitors") or {}
        depths = [_finite_or_none(v.get("depth_mm"))
                  for v in comps.values()]
        known = [d for d in depths if d is not None]
        best = max(known) if known else None
        if best is None or float(best) < float(self.rec["sib_enter_depth_mm"]):
            return None
        arc = None
        for n, a in self.junctions:
            if n == name:
                arc = float(a)
                break
        if arc is None:
            return None
        s_w = float(st["s_w"])
        if not (arc - 3.0 <= s_w <= arc + 3.5):
            return None
        self._j2_start(name, st, "takeover")
        if self.j2 is None:
            return None
        self.j2["phase"] = "hold"
        self.j2["left"] = 1
        self.j2["handover_recovery"] = True
        self.j2["handover_competitor_depth"] = float(best)
        self._ev({"event": "handover_engage_competitor", "junction": name,
                  "s_w": s_w, "arc": arc, "competitor_depth": float(best),
                  "target_depth": es.get("depth_target_mm"),
                  "mode": self.mode})
        return str(name)

    def _observe_prefix(self, st: Dict, cs: int) -> None:
        """前缀阶段只更新观测/进入监测，不运行任何决策逻辑（F08）。"""
        self._last_control_step = int(cs)
        s_w = float(st["s_w"])
        tip = np.asarray(st["tip_w"], float)
        best = None
        for name, mon in self.mons.items():
            near = abs(s_w - mon.arc) <= 12.0
            active = mon.state in ("entered_target", "entered_competitor")
            if not (near or active):
                continue
            es = mon.update(int(cs), tip, s_w)
            if best is None or abs(s_w - mon.arc) < abs(
                    s_w - self.mons[best["junction"]].arc):
                best = es
        if best is not None:
            self._cur_entry = best
            self.entry_log.append(best)
            if len(self.entry_log) > 2000:
                self.entry_log = self.entry_log[-2000:]
        self._j2_tip.append(tip.copy())
        if len(self._j2_tip) > 5:
            self._j2_tip = self._j2_tip[-5:]

    def step(self, st: Dict) -> Dict:
        if not self._handover_done:
            cs = int(st.get("control_step", -1))
            if cs <= self._prefix_n:
                act = self._prefix_actions.get(cs)
                if act is None:
                    return self._prefix_stop(
                        "prefix_action_missing", {"step": cs})
                bad = self._prefix_state_check(
                    st, cs, self._prefix_before.get(cs))
                if bad is not None:
                    return self._prefix_stop("prefix_mismatch", bad)
                self._observe_prefix(st, cs)
                v = [float(x) for x in np.asarray(act, float).reshape(-1)]
                return {"action": np.asarray(act, float).reshape(2, 2),
                        "log": {"mode": "prefix_replay",
                                "prefix_step": int(cs),
                                "v_cmd_wire": v[0], "omega_cmd_wire": v[1],
                                "v_cmd_cath": v[2], "omega_cmd_cath": v[3]}}
            # 接管前最后校验
            bad = self._prefix_state_check(
                st, self._handover_step,
                self._prefix.get("handover_expected"))
            if bad is not None:
                return self._prefix_stop("prefix_handover_mismatch", bad)
            self._begin_handover(st)
            self._handover_done = True
        self._last_control_step = int(st.get("control_step",
                                             self._last_control_step))
        out = super().step(st)
        self._account_unified_recovery(out)
        if out.get("action") is not None:
            v_w, w_w, _v_c, _w_c = _flat_action(out["action"])
            self._base_phase_rad += float(w_w) * float(
                self.roll_sign) * float(self.step_dt)
        return out

    # ------------------------------------------------------------------
    # M1-5 恢复预算：统一记账（不改变动作）
    # ------------------------------------------------------------------
    def _j2_action(self, *args, **kw) -> Dict:
        out = super()._j2_action(*args, **kw)
        self._accounted_step = self._step_idx
        return out

    def _account_action(self, action) -> None:
        v_w, w_w, v_c, w_c = _flat_action(action)
        if v_w < 0:
            self._rec_cum["retract_mm"] += abs(v_w) * self.step_dt
        if v_c < 0:
            self._rec_cum["retract_mm"] += abs(v_c) * self.step_dt
        self._rec_cum["roll_rad"] += abs(w_w) * self.step_dt
        if str(self.actuator) == "both":
            self._rec_cum["cath_roll_rad"] += abs(w_c) * self.step_dt
        self._rec_cum["steps"] += 1

    def _account_unified_recovery(self, out: Dict) -> None:
        if out.get("action") is None:
            return
        if self._accounted_step == self._step_idx:
            return
        mode = str((out.get("log") or {}).get("mode") or "")
        if not mode.startswith(("recover", "jr", "ego", "script", "stall",
                                "endgame")):
            return
        self._account_action(out["action"])
        self._accounted_step = self._step_idx

    # ------------------------------------------------------------------
    # M1-1 出口清空：滞回 + 多帧 + 完整性
    # ------------------------------------------------------------------
    def _competitors_clear(self, name: str) -> Tuple[bool, Dict]:
        ok, info = super()._competitors_clear(name)
        es = self._cur_entry or {}
        if es.get("observation_complete") is False:
            ok = False
            info["why"] = "observation_incomplete"
        if self._clear_streak_step.get(name) != self._step_idx:
            prev = int(self._clear_streak.get(name, 0))
            self._clear_streak[name] = prev + 1 if ok else 0
            self._clear_streak_step[name] = int(self._step_idx)
        need = int(self.rec["sib_exit_frames"])
        streak = int(self._clear_streak.get(name, 0))
        info["exit_streak"] = streak
        info["exit_need"] = need
        if ok and streak < need:
            ok = False
            info["why"] = "exit_confirmation_pending"
        return bool(ok), info

    def _outlets_clear(self, name: str) -> Tuple[bool, Dict]:
        ok, info = super()._outlets_clear(name)
        es = self._cur_entry or {}
        if es.get("observation_complete") is False:
            ok = False
            info["why"] = "observation_incomplete"
        return bool(ok), info

    # ------------------------------------------------------------------
    # M1-4 口部受阻盲区
    # ------------------------------------------------------------------
    def _push_hist(self, name: str, obs: Dict) -> None:
        super()._push_hist(name, obs)
        h = self._hist_by.get(name) or []
        if h:
            h[-1].update({"radius": obs.get("radius"),
                          "inside": obs.get("inside"),
                          "obs_complete": (self._cur_entry or {}).get(
                              "observation_complete")})

    def _jam_now(self, name: str) -> bool:
        if super()._jam_now(name):
            return True
        cfg = (self.jx_cfg.get(name, self.j2p)
               if hasattr(self, "jx_cfg") else self.j2p)
        h = self._hist_by.get(name) or []
        w = int(cfg["jam_win"])
        if len(h) < w + 1:
            return False
        h0, cur = h[-(w + 1)], h[-1]
        fed = (cur["xtip_w"] - h0["xtip_w"]) >= float(cfg["jam_feed_mm"])
        if not fed:
            return False
        if (cur["s_w"] - h0["s_w"]) > float(cfg["jam_gain_mm"]):
            return False
        if cur.get("obs_complete") is False:
            return False
        dep = _finite_or_none(cur.get("depth"))
        dT = _finite_or_none(cur.get("d_target"))
        rad = _finite_or_none(cur.get("radius"))
        arc = None
        for n, a in self.junctions:
            if n == name:
                arc = float(a)
                break
        if dep is None or dT is None or rad is None or arc is None:
            return False
        # 口部偏心卡滞：已有少量目标深度但远低于 jam_min_depth，
        # 尖端中心在走廊外（dT−R ≥ slack），且已在口部前后窗口内。
        if not (float(self.rec["jam_mouth_min_depth_mm"]) <= float(dep)
                < float(cfg["jam_min_depth"])):
            return False
        if float(dT) - float(rad) < float(self.rec["jam_mouth_slack_mm"]):
            return False
        if not (arc - float(self.rec["jam_mouth_back_mm"])
                <= cur["s_w"] <= arc + float(self.rec["jam_mouth_fwd_mm"])):
            return False
        self._ev({"event": "jam_mouth_detected", "junction": name,
                  "s_w": cur["s_w"], "depth": dep, "d_target": dT,
                  "radius": rad, "feed_mm": cur["xtip_w"] - h0["xtip_w"],
                  "gain_mm": cur["s_w"] - h0["s_w"]})
        return True

    # ------------------------------------------------------------------
    # M1-2 / M1-3 动作权限与多帧进入确认
    # ------------------------------------------------------------------
    def _entry_confirm(self, st: Dict, js: Dict) -> int:
        j = self.j2
        if j is None:
            return 0
        name = str(j.get("name"))
        if int(self._confirm_step.get(name, -999)) == int(self._step_idx):
            # F07：同一个真实观测只允许计数一次（防止 _m2_step 与 _j2_success 重复）
            return int(j.get("entry_ok") or 0)
        dep = _finite_or_none(js.get("depth"))
        ok = bool(
            dep is not None and float(dep) >= float(self.rec["enter_depth"])
            and (bool(js.get("inside")) or self._deep_entry_ok(js))
            and js.get("state") != "entered_competitor")
        prev = int(j.get("entry_ok") or 0)
        n = prev + 1 if ok else 0
        j["entry_ok"] = n
        self._confirm_step[name] = int(self._step_idx)
        return n

    def _j2_success(self, st: Dict, js: Dict) -> Dict:
        n = self._entry_confirm(st, js)
        need = int(self.rec["enter_steps"])
        if n < need:
            j = self.j2
            if j is not None:
                j["phase"] = "enter"
                j["entry_ok"] = int(n)
                j["left"] = int(self.rec["enter_budget"])
                self._ev({"event": "entry_confirmation_pending",
                          "junction": j["name"], "s_w": js.get("s_w"),
                          "depth": js.get("depth"), "confirm_frames": int(n),
                          "need": int(need)})
                return self._j2_action(st, 0.0, 0.0, 0.0, "entry_pending")
        return super()._j2_success(st, js)

    def _j2_step(self, st: Dict) -> Dict:
        j = self.j2
        if j is not None:
            j["_last_phase"] = str(j.get("phase"))
            j["_last_st"] = None
            if str(j.get("phase", "")).startswith("m2_"):
                return self._m2_step(st)
            if str(j.get("phase")) in ("approach", "enter"):
                js = self._j2_state(st, j["name"])
                cap, _n, _why = self._competitor_captured(self._cur_entry)
                if cap:
                    # M1-2：竞争支真实捕获时，approach/enter 无权继续正向推进
                    self._ev({"event": "phase_gate_competitor",
                              "junction": j["name"],
                              "phase": str(j.get("phase")),
                              "s_w": js.get("s_w"),
                              "depth": js.get("depth"),
                              "sib_depth": js.get("sib_depth")})
                    return self._enter_release(
                        st, js, f"{j.get('phase')}_competitor_not_clear")
        return super()._j2_step(st)

    # ------------------------------------------------------------------
    # M1-6 无进展相位语义
    # ------------------------------------------------------------------
    def _account_progress(self, j: Dict) -> int:
        phase = str(j.get("_last_phase") or j.get("phase") or "")
        if phase in ("release", "deep_retract"):
            cls = "exit"
        elif phase in ("roll", "approach2", "enter", "m2_roll", "m2_push",
                       "m2_eval"):
            cls = "reestablish"
        else:
            cls = "push"
        by = j.setdefault("no_progress_by_phase", {"push": 0, "exit": 0,
                                                   "reestablish": 0})
        best = float(j.get("max_depth") or 0.0)
        last = float(j.get("last_best_depth") or 0.0)
        if best - last >= 0.20:
            by["push"] = 0
            by["exit"] = 0
            by["reestablish"] = 0
        elif cls == "push":
            by["push"] = int(by.get("push", 0)) + 1
        elif cls == "exit":
            by["exit"] = int(by.get("exit", 0)) + 1
        else:
            by["reestablish"] = int(by.get("reestablish", 0)) + 1
        j["last_best_depth"] = best
        j["no_progress"] = int(by["push"])
        self._ev({"event": "progress_account", "junction": j.get("name"),
                  "phase_class": cls, "by_phase": dict(by),
                  "max_depth": best, "s_w": j.get("_last_s_w")})
        return int(by["push"])

    def _j2_state(self, st: Dict, name: str) -> Dict:
        out = super()._j2_state(st, name)
        if self.j2 is not None:
            self.j2["_last_s_w"] = float(st.get("s_w", 0.0))
        return out

    # ------------------------------------------------------------------
    # M2 hooks（M1 中为空）
    # ------------------------------------------------------------------
    def _m2_step(self, st: Dict) -> Dict:
        j = self.j2
        js = self._j2_state(st, j["name"])
        return super()._j2_step(st)

    def _m2_enabled(self) -> bool:
        return False


class M2RController(ResearchController):
    """M2-R：绝对相位有限搜索 + 完整步数试探 + 严格评价。

    修复 F01–F07：
    - F01：不使用动作记忆，候选只会被真实执行或因预算/相位无变化而显式记录；
    - F02：候选为目标绝对相位（相对释放后参考相位），最后一步执行剩余角度；
    - F03：试探推进严格执行 `m2r_push_steps` 步；
    - F05：只记录同一纯滚转动作前后的方向变化与有符号实际滚转量，
      不混入历史累计滚转或后续推进；
    - F06：先检查安全/完整性/竞争支，再区分 approach / transport / entry；
    - F07：滚转、回撤、步数在动作前裁剪，预算硬约束。
    """

    MODE = "M2R"

    def __init__(self, *args, **kw):
        self._last_st_for_m2 = None
        self._m2r_support_i = 0
        super().__init__(*args, **kw)
        self.rec.update(M2R_DEFAULTS)
        self.rec_effective["recovery"] = dict(self.rec)
        self._write_manifest()

    # ------------------------------------------------------------------
    def _m2r_phase_order(self):
        phases = [float(x) for x in self.rec["m2r_phases_deg"]]
        if not self._m2r_flip:
            return phases
        if not phases:
            return []
        out = [phases[0]]
        for i in range(1, len(phases) - 1, 2):
            out.extend([phases[i + 1], phases[i]])
        if len(phases) % 2 == 0:
            out.append(phases[-1])
        return out

    def _target_dir_error(self, st: Dict, name: str) -> Optional[float]:
        g = self._j2_geom(name)
        desired = np.asarray(g.T[0], float) if g is not None else None
        axis = st.get("axis")
        bend = st.get("bend")
        if desired is None or axis is None or bend is None:
            return None
        try:
            return self.roll_error(axis, bend, desired)
        except Exception:
            return None

    def _m2r_candidates(self, st: Dict, js: Dict) -> list:
        return [{"theta_deg": float(p),
                 "target_phase_rad": float(math.radians(p))}
                for p in self._m2r_phase_order()]

    def _target_lookahead(self, name: str, depth, lookahead_mm: float):
        g = self._j2_geom(name)
        if g is None or depth is None:
            return None
        s = min(float(g.length), float(depth) + float(lookahead_mm))
        try:
            i = int(np.searchsorted(g.s, s)) - 1
            i = max(0, min(i, len(g.P) - 2))
            t = (s - float(g.s[i])) / max(float(g.s[i + 1] - g.s[i]), 1e-9)
            return np.asarray(g.P[i] + t * (g.P[i + 1] - g.P[i]), float)
        except Exception:
            return None

    def _m2r_new(self, st: Dict, js: Dict) -> Dict:
        j = self.j2
        name = j["name"]
        ref = float(self._base_phase_rad)
        return {
            "junction": name, "i": -1, "phase": "roll",
            "cands": self._m2r_candidates(st, js),
            "ref_phase": ref, "roll_rad": 0.0, "left": 0,
            "planned_delta": 0.0, "omega": 0.0,
            "anchor": None, "err0": self._target_dir_error(st, name),
            "post_roll_err": None, "g_local": None,
            "attempted": 0, "completed": 0, "skipped_noop": 0,
            "resume": False, "cycles": 0, "budget_exhausted": False,
            "look0": self._target_lookahead(
                name, js.get("depth"), float(self.rec["m2r_lookahead_mm"])),
            "last": None, "support_verified": [],
        }

    def _m2r_delta(self, target_phase_rad: float) -> float:
        d = float(target_phase_rad) - (
            float(self._base_phase_rad) - float(self._m2["ref_phase"]))
        return float((d + math.pi) % (2.0 * math.pi) - math.pi)

    def _m2r_prepare_roll(self, st: Dict, js: Dict,
                          advance: bool = True) -> Optional[Dict]:
        m = self._m2
        if m is None:
            return None
        if advance:
            m["i"] = int(m["i"]) + 1
        elif int(m["i"]) < 0:
            m["i"] = 0
        omega = float(self.rec["m2r_roll_omega"])
        min_phase = float(self.rec["m2r_min_phase_rad"])
        while int(m["i"]) < len(m["cands"]):
            c = m["cands"][int(m["i"])]
            delta = self._m2r_delta(c["target_phase_rad"])
            if abs(delta) < min_phase and abs(c["theta_deg"]) <= 1e-9:
                # 0° 候选 = 纯推进基线：不产生零滚转步
                m["planned_delta"] = 0.0
                m["left"] = 0
                m["phase"] = "push"
                m["left"] = int(self.rec["m2r_push_steps"])
                m["anchor"] = {
                    "depth": js.get("depth"), "d_target": js.get("d_target"),
                    "d_sib": js.get("d_sib"), "s_w": js.get("s_w"),
                    "xtip_w": js.get("xtip_w"), "expo": js.get("expo"),
                    "look0": None, "d_look0": None}
                m["err0"] = self._target_dir_error(st, m["junction"])
                m["attempted"] = int(m["attempted"]) + 1
                j = self.j2
                j["phase"] = "m2r_push"
                j["left"] = int(m["left"])
                self._ev({"event": "m2r_candidate_begin",
                          "junction": m["junction"],
                          "candidate": int(m["i"]),
                          "theta_deg": 0.0, "target_phase_rad": 0.0,
                          "delta_rad": 0.0, "steps": 0,
                          "pure_push": True,
                          "s_w": js.get("s_w"), "depth": js.get("depth")})
                return c
            if abs(delta) < min_phase and abs(c["theta_deg"]) > 1e-9:
                # 目标相位与当前相位相同：这是零动作，不是“已验证无效”
                m["skipped_noop"] = int(m["skipped_noop"]) + 1
                self._ev({"event": "m2r_candidate_noop_phase",
                          "junction": m["junction"],
                          "candidate": int(m["i"]),
                          "theta_deg": float(c["theta_deg"]),
                          "delta_rad": float(delta),
                          "reason": "target_phase_equals_current"})
                m["i"] = int(m["i"]) + 1
                continue
            remaining = float(self.rec["m2r_max_roll_rad"]) - float(
                m["roll_rad"])
            if remaining <= min_phase:
                m["budget_exhausted"] = True
                return None
            if abs(delta) > remaining:
                delta = math.copysign(remaining, delta)
                c["clipped"] = True
            m["planned_delta"] = float(delta)
            m["left"] = max(1, int(math.ceil(
                abs(delta) / max(omega * self.step_dt, 1e-9))))
            m["omega"] = omega
            m["phase"] = "roll"
            look0 = self._target_lookahead(
                m["junction"], js.get("depth"),
                float(self.rec["m2r_lookahead_mm"]))
            d_look0 = None
            try:
                if look0 is not None and "tip_w" in st:
                    d_look0 = float(np.linalg.norm(
                        np.asarray(st["tip_w"], float)
                        - np.asarray(look0, float)))
            except Exception:
                d_look0 = None
            m["anchor"] = {
                "depth": js.get("depth"), "d_target": js.get("d_target"),
                "d_sib": js.get("d_sib"), "s_w": js.get("s_w"),
                "xtip_w": js.get("xtip_w"), "expo": js.get("expo"),
                "look0": look0, "d_look0": d_look0,
            }
            m["err0"] = self._target_dir_error(st, m["junction"])
            m["attempted"] = int(m["attempted"]) + 1
            j = self.j2
            j["phase"] = "m2r_roll"
            j["left"] = int(m["left"])
            self._ev({"event": "m2r_candidate_begin",
                      "junction": m["junction"],
                      "candidate": int(m["i"]),
                      "theta_deg": float(c["theta_deg"]),
                      "target_phase_rad": float(c["target_phase_rad"]),
                      "current_phase_rad": float(
                          self._base_phase_rad - m["ref_phase"]),
                      "delta_rad": float(m["planned_delta"]),
                      "steps": int(m["left"]),
                      "clipped": bool(c.get("clipped", False)),
                      "s_w": js.get("s_w"), "depth": js.get("depth")})
            return c
        return None

    def _m2r_enter_release(self, st: Dict, js: Dict, why: str) -> Dict:
        j = self.j2
        if j is None:
            return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_no_j2")
        if float(self._rec_cum["retract_mm"]) >= float(
                self.rec["max_cum_retract_mm"]) - 0.20:
            return self._stop_j2(
                st, js, f"recovery_budget_retract_exhausted:{j['name']}")
        if int(self._rec_cum["steps"]) >= int(
                self.rec["max_cum_recovery_steps"]) - 1:
            return self._stop_j2(
                st, js, f"recovery_budget_steps_exhausted:{j['name']}")
        if self._m2 is not None:
            self._m2["resume"] = True
        return self._enter_release(st, js, why)

    def _release_step(self, st: Dict, js: Dict, comp_ok: bool,
                      cinfo: Dict) -> Dict:
        # F07：回撤动作前裁剪，避免最后一层回撤越过累计预算
        need = abs(float(self.rec["deep_retract_v"])) * float(self.step_dt)
        if float(self.rec["max_cum_retract_mm"]) - float(
                self._rec_cum["retract_mm"]) < need:
            return self._stop_j2(
                st, js, f"recovery_budget_retract_exhausted:{self.j2['name']}")
        return super()._release_step(st, js, comp_ok, cinfo)

    # ------------------------------------------------------------------
    def _m2r_step(self, st: Dict) -> Dict:
        j = self.j2
        if j is None:
            return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_no_j2")
        js = self._j2_state(st, j["name"])
        if int(self._rec_cum["steps"]) >= int(
                self.rec["max_cum_recovery_steps"]) - 1:
            return self._stop_j2(
                st, js, f"recovery_budget_steps_exhausted:{j['name']}")
        if self._m2 is None:
            self._m2 = self._m2r_new(st, js)
        m = self._m2
        phase = str(m.get("phase"))
        if str(j.get("phase", "")) == "m2r_support" or phase == "support":
            return self._m2r_support_step(st, js)
        if phase == "exhausted":
            hook = self._m2r_exhausted(st, js)
            if hook is not None:
                return hook
            why = ("m2r_roll_budget_exhausted" if m.get("budget_exhausted")
                   else "m2r_search_exhausted")
            return self._stop_j2(st, js, f"{why}:{j['name']}")
        comp_ok, cinfo = self._competitors_clear(j["name"])
        if phase == "support":
            return self._m2r_support_step(st, js)

        if phase == "roll":
            if not bool(st.get("safety_ok")):
                return self._stop_j2(
                    st, js, f"m2r_safety_not_ok:{j['name']}")
            if not comp_ok:
                self._ev({"event": "m2r_roll_blocked_not_clear",
                          "junction": j["name"], "why": cinfo.get("why"),
                          "sib_depth": cinfo.get("sib_depth")})
                return self._m2r_enter_release(
                    st, js, "m2r_roll_not_clear")
            left = int(m.get("left", 0))
            if left <= 0:
                m["phase"] = "push"
                m["left"] = int(self.rec["m2r_push_steps"])
                j["phase"] = "m2r_push"
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_roll_done")
            remaining = self._m2r_delta(
                float(m["cands"][int(m["i"])]["target_phase_rad"]))
            omega = float(m["omega"])
            if left <= 1 or abs(remaining) <= omega * self.step_dt * 0.75:
                w_phys = remaining / max(self.step_dt, 1e-9)
            else:
                w_phys = math.copysign(omega, remaining)
            w_phys = float(np.clip(w_phys, -omega, omega))
            allowed = float(self.rec["m2r_max_roll_rad"]) - float(
                m["roll_rad"])
            if allowed <= float(self.rec["m2r_min_phase_rad"]):
                m["budget_exhausted"] = True
                m["phase"] = "exhausted"
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_roll_budget")
            if abs(w_phys) * self.step_dt > allowed:
                w_phys = math.copysign(
                    allowed / max(self.step_dt, 1e-9), w_phys)
            sign = float(self.roll_sign) if abs(self.roll_sign) > 1e-9 else 1.0
            w_cmd = w_phys / sign
            m["left"] = left - 1
            m["roll_rad"] = float(m["roll_rad"]) + abs(
                w_phys * self.step_dt)
            j["left"] = int(m["left"])
            if m["left"] <= 0:
                m["post_roll_err"] = self._target_dir_error(
                    st, j["name"])
                if (m["post_roll_err"] is not None
                        and m.get("err0") is not None
                        and abs(float(m["roll_rad"])) > 1e-6):
                    m["g_local"] = (
                        float(m["post_roll_err"]) - float(m["err0"])) / float(
                            m["roll_rad"])
                m["phase"] = "push"
                m["left"] = int(self.rec["m2r_push_steps"])
                j["phase"] = "m2r_push"
            return self._j2_action(
                st, 0.0, float(w_cmd), 0.0, "m2r_roll",
                {"m2r_candidate": int(m["i"]),
                 "m2r_phase_rad": float(
                     self._base_phase_rad - m["ref_phase"]),
                 "m2r_roll_rad": float(m["roll_rad"])})

        if phase == "push":
            if int(self._rec_cum["steps"]) >= int(
                    self.rec["max_cum_recovery_steps"]) - 1:
                return self._stop_j2(
                    st, js, f"recovery_budget_steps_exhausted:{j['name']}")
            if not bool(st.get("safety_ok")):
                return self._stop_j2(
                    st, js, f"m2r_safety_not_ok:{j['name']}")
            if not comp_ok:
                return self._m2r_enter_release(
                    st, js, "m2r_push_not_clear")
            left = int(m.get("left", 0))
            if left <= 0:
                m["phase"] = "eval"
                j["phase"] = "m2r_eval"
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_push_done")
            m["left"] = left - 1
            j["left"] = int(m["left"])
            v = float(self.rec["m2r_push_v"])
            v_c = self._cath_follow(
                st, v, float(j.get("approach_expo",
                                   self.j2p["expo_target"])))
            return self._j2_action(st, v, 0.0, v_c, "m2r_push",
                                   {"m2r_push_left": int(m["left"])})

        # eval
        return self._m2r_eval(st, js)

    # ------------------------------------------------------------------
    def _m2r_eval(self, st: Dict, js: Dict) -> Dict:
        j = self.j2
        m = self._m2
        a = m.get("anchor") or {}
        dep = _finite_or_none(js.get("depth"))
        dT = _finite_or_none(js.get("d_target"))
        dS = _finite_or_none(js.get("d_sib"))
        s_w = _finite_or_none(js.get("s_w"))
        d_depth = (float(dep) - float(a["depth"])
                   if dep is not None and a.get("depth") is not None else None)
        d_s = (float(s_w) - float(a["s_w"])
               if s_w is not None and a.get("s_w") is not None else None)
        d_t = (float(dT) - float(a["d_target"])
               if dT is not None and a.get("d_target") is not None else None)
        d_sib = (float(dS) - float(a["d_sib"])
                 if dS is not None and a.get("d_sib") is not None else None)
        complete = bool((self._cur_entry or {}).get("observation_complete",
                                                   True))
        safe = bool(st.get("safety_ok"))
        cap, cap_name, cap_why = self._competitor_captured(self._cur_entry)
        n_entry = self._entry_confirm(st, js)
        need = int(self.rec["enter_steps"])
        if n_entry >= need and safe and complete:
            verdict = "enter"
        elif cap:
            verdict = "competitor"
        elif not safe or not complete:
            verdict = "unsafe_or_incomplete"
        elif (d_depth is not None
              and float(d_depth) >= float(self.rec["m2r_accept_depth_mm"])
              and (d_t is None or float(d_t) <= 0.05)
              and self._m2r_accept_extra(st, js, m)):
            verdict = "approach"
        elif d_s is not None and float(d_s) >= float(
                self.rec["m2r_accept_arc_mm"]):
            verdict = "transport_only"
        else:
            verdict = "reject"
        m["last"] = {"verdict": verdict, "d_depth": d_depth, "d_s": d_s,
                     "d_target": d_t, "d_sib": d_sib,
                     "candidate": int(m["i"])}
        self._ev({"event": "m2r_candidate_eval", "junction": j["name"],
                  "candidate": int(m["i"]),
                  "theta_deg": (None if m["i"] < 0 else float(
                      m["cands"][int(m["i"])]["theta_deg"])),
                  "s_w": s_w, "depth": dep, "d_target": dT, "d_sib": dS,
                  "d_depth": d_depth, "d_s": d_s, "d_d_target": d_t,
                  "d_d_sib": d_sib, "verdict": verdict,
                  "safe": safe, "observation_complete": complete,
                  "competitor_captured": bool(cap),
                  "competitor": cap_name, "competitor_why": cap_why,
                  "entry_frames": int(n_entry),
                  "roll_rad": float(m.get("roll_rad", 0.0)),
                  "post_roll_err": m.get("post_roll_err"),
                  "g_local": m.get("g_local"),
                  "attempted": int(m.get("attempted", 0)),
                  "completed": int(m.get("completed", 0)),
                  "rec_cum": dict(self._rec_cum)})
        if verdict == "enter":
            m["completed"] = int(m.get("completed", 0)) + 1
            self._m2 = None
            return self._j2_success(st, js)
        if verdict == "competitor":
            m["resume"] = True
            return self._m2r_enter_release(
                st, js, "m2r_candidate_competitor")
        if verdict == "approach":
            m["completed"] = int(m.get("completed", 0)) + 1
            self._m2 = None
            j["phase"] = "approach2"
            j["left"] = int(self.rec["approach2_steps"])
            j["reapproach"] = int(j.get("reapproach", 0)) + 1
            j["anchor"] = {"depth": dep, "d_target": dT, "d_sib": dS,
                           "s_w": s_w, "xtip_w": js.get("xtip_w"),
                           "sib_depth": js.get("sib_depth")}
            return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_accept")
        nxt = self._m2r_prepare_roll(st, js, advance=True)
        if nxt is not None:
            return self._j2_action(st, 0.0, 0.0, 0.0,
                                   "m2r_next_candidate")
        m["phase"] = "exhausted"
        hook = self._m2r_exhausted(st, js)
        if hook is not None:
            return hook
        why = ("m2r_roll_budget_exhausted" if m.get("budget_exhausted")
               else "m2r_search_exhausted")
        return self._stop_j2(st, js, f"{why}:{j['name']}")

    def _m2r_accept_extra(self, st: Dict, js: Dict, m: Dict) -> bool:
        return True

    def _m2r_exhausted(self, st: Dict, js: Dict) -> Optional[Dict]:
        return None

    def _m2r_support_step(self, st: Dict, js: Optional[Dict] = None) -> Dict:
        if js is None:
            js = self._j2_state(st, self.j2["name"])
        return self._j2_action(st, 0.0, 0.0, 0.0, "m2r_support_unknown")

    # ------------------------------------------------------------------
    def _after_release(self, j: Dict, tdep, js: Dict, s_w: float) -> None:
        if self._m2 is not None and self._m2.get("resume"):
            self._m2["resume"] = False
            c = self._m2r_prepare_roll(
                getattr(self, "_last_st_for_m2", None) or {}, js,
                advance=True)
            if c is not None:
                return
            self._m2["phase"] = "exhausted"
            j["phase"] = "m2r_exhausted"
            return
        super()._after_release(j, tdep, js, s_w)

    def _next_attempt(self, st: Dict, js: Dict, why: str) -> Dict:
        if self._m2 is None:
            self._m2 = self._m2r_new(st, js)
            c = self._m2r_prepare_roll(st, js, advance=False)
        else:
            c = self._m2r_prepare_roll(st, js, advance=True)
        if c is not None:
            return self._j2_action(st, 0.0, 0.0, 0.0,
                                   "m2r_start_candidate")
        self._m2["phase"] = "exhausted"
        hook = self._m2r_exhausted(st, js)
        if hook is not None:
            return hook
        why2 = ("m2r_roll_budget_exhausted"
                if self._m2.get("budget_exhausted")
                else "m2r_search_exhausted")
        return self._stop_j2(st, js, f"{why2}:{self.j2['name']}")

    def _j2_step(self, st: Dict) -> Dict:
        self._last_st_for_m2 = st
        if self.j2 is not None and str(
                self.j2.get("phase", "")).startswith("m2r_"):
            return self._m2r_step(st)
        return super()._j2_step(st)


class M2RGeometry(M2RController):
    """M2-R-geometry：绝对相位候选按目标前瞻点/距离优势排序与接受。"""

    MODE = "M2R_GEOMETRY"

    def _m2r_candidates(self, st: Dict, js: Dict) -> list:
        cands = super()._m2r_candidates(st, js)
        err = self._target_dir_error(st, js.get("name") or (
            self.j2["name"] if self.j2 else ""))
        if err is None:
            return cands
        pred = float(np.clip(math.degrees(-float(err)), -90.0, 90.0))
        return sorted(cands, key=lambda c: (
            abs(float(c["theta_deg"]) - pred), float(c["theta_deg"])))

    def _m2r_accept_extra(self, st: Dict, js: Dict, m: Dict) -> bool:
        dT = _finite_or_none(js.get("d_target"))
        dS = _finite_or_none(js.get("d_sib"))
        if dT is None or dS is None:
            return False
        if float(dT) - float(dS) < -float(self.rec["m2r_geom_lead_mm"]):
            return False
        look1 = self._target_lookahead(
            m["junction"], js.get("depth"),
            float(self.rec["m2r_lookahead_mm"]))
        a = m.get("anchor") or {}
        d0 = a.get("d_look0")
        if look1 is None or d0 is None:
            return False
        try:
            d1 = float(np.linalg.norm(
                np.asarray(st["tip_w"], float) - np.asarray(look1, float)))
            return bool(float(d1) <= float(d0)
                        - float(self.rec["m2r_geom_lead_mm"]))
        except Exception:
            return False


class M2RSupport(M2RController):
    """M2-R-support：完整候选失败后，有限、可验证的轴向支撑调整。"""

    MODE = "M2R_SUPPORT"

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self._m2r_support_i = 0

    def _m2r_exhausted(self, st: Dict, js: Dict) -> Optional[Dict]:
        targets = list(self.rec["m2r_support_targets"])
        while int(self._m2r_support_i) < len(targets):
            plan = dict(targets[int(self._m2r_support_i)])
            self._m2r_support_i = int(self._m2r_support_i) + 1
            expo = _finite_or_none(js.get("expo"))
            if expo is None:
                self._ev({"event": "m2r_support_unavailable",
                          "junction": self.j2["name"],
                          "reason": "exposure_missing"})
                continue
            self._m3 = {
                "plan": plan, "i": int(self._m2r_support_i) - 1,
                "left": int(plan["steps"]), "expo0": float(expo),
                "target_expo": float(expo) + float(plan["delta_expo_mm"]),
                "achieved": None, "verified": False,
            }
            self._ev({"event": "m2r_support_begin",
                      "junction": self.j2["name"],
                      "support": int(self._m3["i"]),
                      "kind": plan.get("kind"),
                      "v_c": float(plan["v_c"]),
                      "steps": int(plan["steps"]),
                      "expo_before_mm": float(expo),
                      "expo_target_mm": float(self._m3["target_expo"])})
            self.j2["phase"] = "m2r_support"
            return self._m2r_support_step(st, js)
        return None

    def _m2r_support_step(self, st: Dict, js: Optional[Dict] = None) -> Dict:
        if js is None:
            js = self._j2_state(st, self.j2["name"])
        j = self.j2
        m = self._m3
        if m is None:
            return self._j2_action(st, 0.0, 0.0, 0.0,
                                   "m2r_support_done")
        left = int(m.get("left", 0))
        if left <= 0:
            expo1 = _finite_or_none(js.get("expo"))
            achieved = (None if expo1 is None
                        else float(expo1) - float(m["expo0"]))
            target = float(m["target_expo"]) - float(m["expo0"])
            ok = bool(achieved is not None
                      and abs(float(achieved)) >= float(
                          self.rec["m2r_support_min_achieved_mm"]))
            m["achieved"] = achieved
            m["verified"] = ok
            self._ev({"event": "m2r_support_end",
                      "junction": j["name"], "support": int(m["i"]),
                      "expo_before_mm": float(m["expo0"]),
                      "expo_after_mm": expo1,
                      "achieved_mm": achieved, "target_mm": target,
                      "verified": ok})
            self._m3 = None
            if not ok:
                # 未达到可验证的支撑位置：不声称该位置已验证，继续下一个
                hook = self._m2r_exhausted(st, js)
                if hook is not None:
                    return hook
                return self._stop_j2(
                    st, js, f"m2r_support_unverified:{j['name']}")
            # 支撑后以缩小的绝对相位候选重启 M2-R
            self._m2 = self._m2r_new(st, js)
            phases = [float(x) for x in self.rec["m2r_support_phases_deg"]]
            self._m2["cands"] = [
                {"theta_deg": p, "target_phase_rad": math.radians(p)}
                for p in phases]
            c = self._m2r_prepare_roll(st, js, advance=False)
            if c is not None:
                return self._j2_action(st, 0.0, 0.0, 0.0,
                                       "m2r_support_retry")
            hook = self._m2r_exhausted(st, js)
            if hook is not None:
                return hook
            return self._stop_j2(st, js,
                                 f"m2r_support_exhausted:{j['name']}")
        m["left"] = left - 1
        j["left"] = int(m["left"])
        return self._j2_action(
            st, 0.0, 0.0, float(m["plan"]["v_c"]), "m2r_support",
            {"m2r_support": int(m["i"]), "m2r_support_left": int(m["left"])})


def make_controller_class(mode: str):
    m = str(mode).upper()
    if m in ("M1",):
        return ResearchController
    if m in ("M2", "M2R", "M2R_FLIP", "M2_R", "M2_R_FLIP"):
        return M2RController
    if m in ("M3", "M2R_SUPPORT", "M2_R_SUPPORT"):
        return M2RSupport
    if m in ("M2R_GEOMETRY", "M2_R_GEOMETRY"):
        return M2RGeometry
    raise SystemExit(f"未知研究模式: {mode}")
