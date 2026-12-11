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

M2_DEFAULTS: Dict[str, object] = {
    "m2_roll_omega": 2.50,
    "m2_radii": [0.60, 0.60, 1.20, 1.20, 1.31, 1.31],
    "m2_push_v": 0.70,
    "m2_push_steps": 3,
    "m2_max_cycles": 2,
    "m2_accept_depth_mm": 0.15,
    "m2_accept_arc_mm": 0.10,
    "m2_guidance_max_steps": 4,
    "m2_guidance_err_rad": 0.35,
    "m2_guidance_win_mm": 3.00,
    "m2_max_roll_rad": 8.00,
}

M3_DEFAULTS: Dict[str, object] = {
    "m3_supports": [{"v_c": -2.0, "steps": 8}, {"v_c": 1.5, "steps": 6}],
    "m3_radii": [0.60, 0.60],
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
                "schema": "branch_recovery_research_v1",
                "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "mode": self.mode,
                "controller_class": type(self).__name__,
                "sources": {n: _sha(self._res_dir / n) for n in _RESEARCH_SOURCES},
                "recovery_effective": {
                    k: (list(v) if isinstance(v, tuple) else v)
                    for k, v in self.rec.items()},
                "m2_effective": ({k: v for k, v in self.rec.items()
                                  if str(k).startswith("m2_")}
                                 if self.mode in ("M2", "M3") else {}),
                "m3_effective": ({k: v for k, v in self.rec.items()
                                  if str(k).startswith("m3_")}
                                 if self.mode == "M3" else {}),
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
            rec.setdefault("control_step", self._handover_step)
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
                # 影子决策：保持进入监测与内部状态连续；动作一律丢弃
                self._prefix_shadow = True
                try:
                    shadow = super().step(st)
                finally:
                    self._prefix_shadow = False
                if shadow.get("stop") == "interrupted":
                    return shadow
                self.stop_reason = None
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
        out = super().step(st)
        self._account_unified_recovery(out)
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
        dep = _finite_or_none(js.get("depth"))
        ok = bool(
            dep is not None and float(dep) >= float(self.rec["enter_depth"])
            and (bool(js.get("inside")) or self._deep_entry_ok(js))
            and js.get("state") != "entered_competitor")
        prev = int(j.get("entry_ok") or 0)
        n = prev + 1 if ok else 0
        j["entry_ok"] = n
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


class ResearchControllerM2(ResearchController):
    """M2：M1 + 目标方向反馈 + 有限交替滚转搜索 + 试探推进 + 响应记忆。"""

    MODE = "M2"

    def __init__(self, *args, **kw):
        self._last_st_for_m2 = None
        self._m2_flip = str(os.environ.get("RESEARCH_M2_FLIP", "0")) == "1"
        super().__init__(*args, **kw)
        self.rec.update(M2_DEFAULTS)
        self.rec_effective["recovery"] = dict(self.rec)
        self._write_manifest()

    def _m2_enabled(self) -> bool:
        return True

    # ------------------------------------------------------------------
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

    def _m2_new(self, st: Dict, js: Dict) -> Dict:
        j = self.j2
        err = self._target_dir_error(st, j["name"])
        base = -1.0 if (err is not None and float(err) > 0) else 1.0
        if getattr(self, "_m2_flip", False):
            base = -base
        radii = [float(x) for x in self.rec["m2_radii"]]
        omega = float(self.rec["m2_roll_omega"])
        cands = []
        for i, rad in enumerate(radii):
            sgn = base if i % 2 == 0 else -base
            steps = max(1, int(math.ceil(rad / max(omega * self.step_dt, 1e-9))))
            cands.append({"omega": sgn * omega, "rad": float(rad),
                          "steps": int(steps), "sign": float(sgn)})
        return {"junction": j["name"], "i": 0, "phase": "roll",
                "cands": cands, "resume": False, "cycles": 0,
                "roll_rad": 0.0, "anchor": None, "err0": err,
                "active": True, "last": None}

    def _m2_key(self, js: Dict, omega: float) -> str:
        j = self.j2
        return "|".join([
            str(j["name"]),
            f"{float(js.get('s_w') or 0.0):.1f}",
            f"{float(js.get('depth') or -1.0):.1f}",
            f"{float(omega):+.2f}"])

    def _m2_set_roll(self, st: Dict, js: Dict,
                     advance: bool = False) -> Optional[Dict]:
        c = self._m2_prepare_roll(st, js, advance=advance)
        if c is None:
            return None
        m = self._m2
        self._ev({"event": "m2_candidate_begin",
                  "junction": m["junction"], "candidate": int(m["i"]),
                  "omega": float(c["omega"]), "rad": float(c["rad"]),
                  "steps": int(c["steps"]),
                  "s_w": js.get("s_w"), "depth": js.get("depth"),
                  "d_target": js.get("d_target"), "d_sib": js.get("d_sib"),
                  "err0": (m.get("anchor") or {}).get("err")})
        return self._j2_action(st, 0.0, 0.0, 0.0, "m2_candidate_begin")

    def _m2_record(self, js: Dict, d_depth, d_s, d_t, d_sib,
                   verdict: str) -> None:
        m = self._m2
        c = m["cands"][int(m["i"])]
        key = self._m2_key(js, c["omega"])
        gain = max([x for x in (d_depth, d_s) if x is not None], default=-9.0)
        mem = self._m2_mem.setdefault(key, {"n": 0, "gain": gain})
        mem["n"] = int(mem.get("n", 0)) + 1
        mem["gain"] = float(max(float(mem.get("gain", -9.0)), gain))
        m["last"] = {"key": key, "d_depth": d_depth, "d_s": d_s,
                     "d_target": d_t, "d_sib": d_sib, "verdict": verdict,
                     "gain": gain}
        self._ev({"event": "m2_candidate_eval", "junction": m["junction"],
                  "candidate": int(m["i"]), "omega": float(c["omega"]),
                  "s_w": js.get("s_w"), "depth": js.get("depth"),
                  "d_target": js.get("d_target"), "d_sib": js.get("d_sib"),
                  "d_depth": d_depth, "d_s": d_s, "d_d_target": d_t,
                  "d_d_sib": d_sib, "gain": gain, "verdict": verdict,
                  "memory": dict(mem)})

    def _m2_prepare_roll(self, st: Dict, js: Dict,
                         advance: bool = False) -> Optional[Dict]:
        """只设置候选状态，不产生动作（供 _after_release 使用）。"""
        m = self._m2
        if m is None:
            return None
        if advance:
            m["i"] = int(m["i"]) + 1
        while int(m["i"]) < len(m["cands"]):
            c = m["cands"][int(m["i"])]
            key = self._m2_key(js, c["omega"])
            mem = self._m2_mem.get(key) or {}
            if int(mem.get("n", 0)) >= 1 and float(mem.get("gain", 1.0)) < 0.05:
                self._ev({"event": "m2_skip_known_ineffective",
                          "junction": m["junction"], "key": key,
                          "mem": mem})
                m["i"] = int(m["i"]) + 1
                continue
            break
        if int(m["i"]) >= len(m["cands"]):
            return None
        c = m["cands"][int(m["i"])]
        m["phase"] = "roll"
        m["left"] = int(c["steps"])
        m["anchor"] = {
            "depth": js.get("depth"), "d_target": js.get("d_target"),
            "d_sib": js.get("d_sib"), "s_w": js.get("s_w"),
            "xtip_w": js.get("xtip_w"),
            "err": self._target_dir_error(st, m["junction"])}
        j = self.j2
        j["phase"] = "m2_roll"
        j["left"] = int(c["steps"])
        return c

    def _m2_step(self, st: Dict) -> Dict:
        j = self.j2
        if j is None:
            return super()._j2_step(st)
        js = self._j2_state(st, j["name"])
        if self._m2 is None:
            self._m2 = self._m2_new(st, js)
        m = self._m2
        phase = str(m.get("phase"))
        if phase == "exhausted":
            hook = self._m2_exhausted(st, js)
            if hook is not None:
                return hook
            return self._stop_j2(st, js, f"m2_search_exhausted:{j['name']}")
        comp_ok, cinfo = self._competitors_clear(j["name"])
        if phase == "roll":
            if not comp_ok:
                m["resume"] = True
                self._ev({"event": "m2_roll_blocked_not_clear",
                          "junction": j["name"], "why": cinfo.get("why"),
                          "sib_depth": cinfo.get("sib_depth")})
                return self._enter_release(st, js, "m2_roll_not_clear")
            m["left"] = int(m.get("left", 1)) - 1
            c = m["cands"][int(m["i"])]
            w = float(c["omega"]) * self.roll_sign
            m["roll_rad"] = float(m.get("roll_rad", 0.0)) + abs(w) * self.step_dt
            j["left"] = int(m["left"])
            if m["left"] <= 0:
                m["phase"] = "push"
                m["left"] = int(self.rec["m2_push_steps"])
                j["phase"] = "m2_push"
            return self._j2_action(st, 0.0, w, 0.0, "m2_roll",
                                   {"m2_candidate": int(m["i"]),
                                    "m2_roll_rad": float(m["roll_rad"])})
        if phase == "push":
            if not comp_ok:
                m["resume"] = True
                return self._enter_release(st, js, "m2_push_not_clear")
            m["left"] = int(m.get("left", 1)) - 1
            j["left"] = int(m["left"])
            if m["left"] <= 0:
                m["phase"] = "eval"
                j["phase"] = "m2_eval"
                return self._j2_action(st, 0.0, 0.0, 0.0, "m2_push_done")
            v = float(self.rec["m2_push_v"])
            v_c = self._cath_follow(st, v, float(j.get("approach_expo",
                                                       self.j2p["expo_target"])))
            return self._j2_action(st, v, 0.0, v_c, "m2_push")
        # eval
        a = m.get("anchor") or {}
        dep = js.get("depth")
        s = js.get("s_w")
        d_depth = (float(dep) - float(a["depth"])
                   if dep is not None and a.get("depth") is not None else None)
        d_s = (float(s) - float(a["s_w"])
               if s is not None and a.get("s_w") is not None else None)
        d_t = (float(js.get("d_target")) - float(a["d_target"])
               if js.get("d_target") is not None
               and a.get("d_target") is not None else None)
        d_sib = (float(js.get("d_sib")) - float(a["d_sib"])
                 if js.get("d_sib") is not None
                 and a.get("d_sib") is not None else None)
        # 更新滚转增益记忆（Δerr / Δcmd）
        err1 = self._target_dir_error(st, j["name"])
        if err1 is not None and a.get("err") is not None \
                and abs(float(m.get("roll_rad") or 0.0)) > 1e-6:
            g = (float(err1) - float(a["err"])) / float(m["roll_rad"])
            self._m2_g_est = (g if self._m2_g_est is None
                              else 0.7 * self._m2_g_est + 0.3 * g)
        n = self._entry_confirm(st, js)
        if n >= int(self.rec["enter_steps"]):
            self._m2_record(js, d_depth, d_s, d_t, d_sib, "enter")
            self._m2 = None
            return self._j2_success(st, js)
        if ((d_depth is not None
             and float(d_depth) >= float(self.rec["m2_accept_depth_mm"]))
                or (d_s is not None
                    and float(d_s) >= float(self.rec["m2_accept_arc_mm"]))):
            self._m2_record(js, d_depth, d_s, d_t, d_sib, "accept")
            self._m2 = None
            j["phase"] = "approach2"
            j["left"] = int(self.rec["approach2_steps"])
            j["reapproach"] = int(j.get("reapproach", 0)) + 1
            j["anchor"] = {"depth": dep, "d_target": js.get("d_target"),
                           "d_sib": js.get("d_sib"), "s_w": s, "xtip_w":
                           js.get("xtip_w"), "sib_depth": js.get("sib_depth")}
            return self._j2_action(st, 0.0, 0.0, 0.0, "m2_accept")
        cap, _n, _why = self._competitor_captured(self._cur_entry)
        if cap:
            self._m2_record(js, d_depth, d_s, d_t, d_sib, "competitor")
            m["resume"] = True
            return self._enter_release(st, js, "m2_candidate_competitor")
        self._m2_record(js, d_depth, d_s, d_t, d_sib, "reject")
        nxt = self._m2_set_roll(st, js, advance=True)
        if nxt is not None:
            return nxt
        if int(m.get("cycles", 0)) + 1 < int(self.rec["m2_max_cycles"]):
            m["cycles"] = int(m.get("cycles", 0)) + 1
            m["i"] = 0
            m["roll_rad"] = 0.0
            nxt = self._m2_set_roll(st, js, advance=False)
            if nxt is not None:
                return nxt
        hook = self._m2_exhausted(st, js)
        if hook is not None:
            return hook
        return self._stop_j2(st, js, f"m2_search_exhausted:{j['name']}")

    def _m2_exhausted(self, st: Dict, js: Dict) -> Optional[Dict]:
        """M2 候选耗尽后的扩展点；M1/M2 不扩展。"""
        return None

    def _after_release(self, j: Dict, tdep, js: Dict, s_w: float) -> None:
        st = getattr(self, "_last_st_for_m2", None)
        if self._m2 is None and st is not None \
                and int(j.get("trial", 0)) > 0 \
                and (tdep is None or float(tdep) <= 0.25):
            # M2：退出后直接进入候选搜索，而不是先执行一次固定符号滚转
            self._m2 = self._m2_new(st, js)
            if self._m2_prepare_roll(st, js, advance=False) is not None:
                return
        if self._m2 is not None and self._m2.get("resume"):
            self._m2["resume"] = False
            if st is not None:
                c = self._m2_prepare_roll(st, js, advance=True)
                if c is not None:
                    return
            # 候选在退出期间耗尽：下一控制步由 M2 明确停止
            self._m2["phase"] = "exhausted"
            j["phase"] = "m2_exhausted"
            return
        super()._after_release(j, tdep, js, s_w)

    # 记录最近一次 j2 观测对应的 st，供 _after_release 使用
    def _j2_step(self, st: Dict) -> Dict:
        self._last_st_for_m2 = st
        if self.j2 is not None and str(self.j2.get("phase")).startswith("m2_"):
            return self._m2_step(st)
        if self.j2 is not None and str(self.j2.get("phase")) in (
                "approach", "enter"):
            js = self._j2_state(st, self.j2["name"])
            cap, _n, _why = self._competitor_captured(self._cur_entry)
            if cap:
                return self._enter_release(
                    st, js, f"{self.j2.get('phase')}_competitor_not_clear")
        return super()._j2_step(st)

    def _next_attempt(self, st: Dict, js: Dict, why: str) -> Dict:
        if self._m2 is None:
            self._m2 = self._m2_new(st, js)
            cur = self._m2_set_roll(st, js, advance=False)
        else:
            cur = self._m2_set_roll(st, js, advance=True)
        if cur is not None:
            return cur
        return self._stop_j2(st, js, f"m2_search_exhausted:{self.j2['name']}")

    # ------------------------------------------------------------------
    # 分岔前目标方向反馈（M2-1）
    # ------------------------------------------------------------------
    def _prac_step(self, st: Dict) -> Optional[Dict]:
        out = super()._prac_step(st)
        if out is None or out.get("action") is None:
            return out
        s_w = float(st["s_w"])
        name = None
        for n, arc in self.junctions:
            if n in self.j2_names and not self.j2_done.get(n):
                if 0.0 < float(arc) - s_w <= float(self.rec["m2_guidance_win_mm"]):
                    name = n
                    break
        if name is None:
            return out
        if int(self._m2_guidance.get(name, 0)) >= int(
                self.rec["m2_guidance_max_steps"]):
            return out
        err = self._target_dir_error(st, name)
        if err is None or abs(float(err)) < float(
                self.rec["m2_guidance_err_rad"]):
            return out
        a = np.array(out["action"], float, copy=True)
        if a[0, 0] <= 0.0:
            return out
        g = self._m2_g_est
        if g is None or abs(g) < 1e-6:
            w = -float(np.sign(err)) * float(self.rec["m2_roll_omega"])
        else:
            w = float(np.clip(-0.8 * float(err) / (abs(g) * self.step_dt),
                              -float(self.rec["m2_roll_omega"]),
                              float(self.rec["m2_roll_omega"])))
        a[0, 0] = 0.0
        a[0, 1] = float(w)
        self._m2_guidance[name] = int(self._m2_guidance.get(name, 0)) + 1
        log = out.get("log") or {}
        log["mode"] = f"m2_guide[{name}]"
        log["m2_guidance"] = {"junction": name, "err": float(err),
                              "steps": int(self._m2_guidance[name]),
                              "g_est": self._m2_g_est}
        self._ev({"event": "m2_guidance", "junction": name,
                  "s_w": s_w, "err": float(err), "w_cmd": float(w),
                  "g_est": self._m2_g_est,
                  "step": int(self._m2_guidance[name])})
        out["action"] = a
        out["log"] = log
        return out


class ResearchControllerM3(ResearchControllerM2):
    """M3：M2 仍失败时，有限调整导管支撑位置（仅 2 个位置）。"""

    MODE = "M3"

    def __init__(self, *args, **kw):
        self._m3_i = 0
        super().__init__(*args, **kw)
        self.rec.update(M3_DEFAULTS)
        self.rec_effective["recovery"] = dict(self.rec)
        self._write_manifest()

    def _j2_step(self, st: Dict) -> Dict:
        # 支撑相位以 m3_support 命名，必须显式分派，否则会落到未知相位
        if self._m3 is not None or str(
                (self.j2 or {}).get("phase", "")).startswith("m3_"):
            return self._m3_step(st)
        return super()._j2_step(st)

    def _m2_step(self, st: Dict) -> Dict:
        if self._m3 is not None:
            return self._m3_step(st)
        return super()._m2_step(st)

    def _m3_step(self, st: Dict) -> Dict:
        j = self.j2
        js = self._j2_state(st, j["name"])
        m = self._m3
        left = int(m.get("left", 0)) - 1
        m["left"] = left
        j["phase"] = "m3_support"
        if left <= 0:
            # 支撑调整完成：以缩小的候选集重启 M2
            self._m2 = self._m2_new(st, js)
            self._m2["cands"] = self._m2["cands"][:2]
            self._m3 = None
            nxt = self._m2_set_roll(st, js, advance=False)
            if nxt is not None:
                return nxt
            hook = self._m2_exhausted(st, js)
            if hook is not None:
                return hook
            return self._stop_j2(st, js, f"m3_search_exhausted:{j['name']}")
        return self._j2_action(st, 0.0, 0.0, float(m["v_c"]), "m3_support",
                               {"m3_support": int(m["i"]),
                                "m3_left": int(left)})

    def _m2_exhausted(self, st: Dict, js: Dict) -> Optional[Dict]:
        while int(self._m3_i) < len(self.rec["m3_supports"]):
            plan = self.rec["m3_supports"][int(self._m3_i)]
            self._m3 = {"i": int(self._m3_i),
                        "left": int(plan["steps"]),
                        "v_c": float(plan["v_c"])}
            self._m3_i = int(self._m3_i) + 1
            self._ev({"event": "m3_support_begin", "junction":
                      self.j2["name"], "support": int(self._m3["i"]),
                      "v_c": float(self._m3["v_c"]),
                      "steps": int(self._m3["left"])})
            return self._m3_step(st)
        return None


def make_controller_class(mode: str):
    m = str(mode).upper()
    if m == "M1":
        return ResearchController
    if m == "M2":
        return ResearchControllerM2
    if m == "M3":
        return ResearchControllerM3
    raise SystemExit(f"未知研究模式: {mode}")
