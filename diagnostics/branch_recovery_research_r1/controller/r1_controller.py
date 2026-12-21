"""R1 统一分岔恢复控制器（重建版 r1cand_v1r，最小差异修复）。

重要说明
--------
本文件是对已冻结运行 r1cand_v1 的语义重建。原 r1_controller.py 在 2026-12-20
01:50 前后从磁盘丢失（controller/tools/launch/tests 目录被清空），但当时启动的
两个实验（r1a/r1b）仍以内存中的 v1 代码运行。本文件依据：
  1) 冻结基线 V5Controller（C1，branch_recovery_research_c1/controller/v5_controller.py）；
  2) 21 条离线行为规范（summary/r1_offline_tests.json 的 R1T04..R1T21 语义）。
逐条重建 R1 与 C1 的最小差异。凡离线规范无法唯一确定的内部常量，均已显式标注
"重建"，并保持与 C1 阈值一致或取保守值，不改变任何 C1 已冻结的安全/预算语义。

与 V5(C1) 的策略差异（唯一策略变量 = 再接近阶段的同周期恢复阶梯 + 远分岔发散趋势有界滚转）
------------------------------------------------------------------------------------
- R1A 再接近复用低效推进检测：REAPPROACH 阶段在支口附近持续推送却无深度/弧长
  进展（低效推进，21 帧窗口）时，不再继续原样推送，进入同周期恢复阶梯。
- R1B 同周期恢复阶梯（单一最小变量逐级升级，替代 C1 的盲目卸载-重推循环）：
  1) 导管支撑微调（m4_support，单变量=导管曝光，受曝光下限与支撑预算约束）；
  2) 支撑无效 → 短卸载退出 + 一次有界滚转（方向沿用冻结 roll_sign）；
  3) 阶梯用尽 → 显式停止（r1_no_progress_cycle_repeat），不再原样重试。
- R1C 远分岔发散趋势：预对齐后仍连续再次捕获同一竞争支且距分岔点较远时，
  触发一次有界滚转（b49 机制）。

保护（必须与 C1 一致，逐条离线验证）：
  b137 渐进进展周期不触发同周期门；b22 渐进接近不触发滚转；首发散为 None 时
  C1/R1 动作一致；预对齐触发语义与 C1 完全一致；捕获门/退出认证与 C1 一致。

其余状态机、权限、预算、安全、到达判据与 V5(C1) 完全一致。
"""
from __future__ import annotations

import math
import os
from typing import Dict, Optional

import numpy as np

from v5_controller import (FALSE, TRUE, UNKNOWN, Obs, V5Controller,
                           V5_DEFAULTS, _finite_or_none)

# ---------------------------------------------------------------------------
# R1 专属参数（在 V5 之上新增；不覆盖任何 V5 已有阈值）
# ---------------------------------------------------------------------------
R1_DEFAULTS: Dict[str, object] = {
    # 同周期恢复阶梯（b131 无效卸载循环）
    "r1_support_steps_max": 2,      # 导管支撑微调最多步数（重建）
    "r1_roll_rad": 0.70,            # 同周期有界滚转量级 rad（重建，小于预对齐 1.32）
    "r1_roll_omega": 2.50,          # 与 roll_omega 一致
    "r1_recovery_cycles_max": 2,    # 同周期阶梯最多轮数；超出 → 停止（重建）
    # 远分岔发散趋势（b49 重复捕获）
    "r1_far_junction_mm": 4.0,      # 距分岔点超过该值视为"远"（重建）
    "r1_divergence_trend_cycles": 2,  # 连续 N 次退出后再次捕获同一竞争支 → 趋势（重建）
}


class R1Controller(V5Controller):
    MODE = "R1"

    def __init__(self, *args, **kw):
        # 以 C1 为冻结基线初始化，随后仅叠加 R1 策略变量
        os.environ["RESEARCH_V5_INTERVENTION"] = "C1"
        super().__init__(*args, **kw)
        self._v4_intervention = str(
            os.environ.get("RESEARCH_R1_INTERVENTION", "R1")).upper()
        self.cfg_v4.update(R1_DEFAULTS)
        # R1 仅新增参数、不改变 V5 已有阈值，观测层无需重包装；重写清单以记录 R1
        self._write_manifest()

    # ------------------------------------------------------------------
    # R1 状态字段（统一在 _v4_start 与 _v4_step 迁移中补齐）
    # ------------------------------------------------------------------
    @staticmethod
    def _r1_state_fields() -> Dict[str, object]:
        return {"r1_recovery": None, "r1_support_done": 0,
                "r1_roll_done": 0, "r1_cycle": 0}

    def _v4_start(self, name: str, st: Dict, reason: str):
        super()._v4_start(name, st, reason)
        if self.j2 is not None:
            self.j2.update(self._r1_state_fields())

    def _v4_step(self, st: Dict) -> Dict:
        j = self.j2
        if j is not None:
            for k, v in self._r1_state_fields().items():
                j.setdefault(k, v)
        return super()._v4_step(st)

    # ------------------------------------------------------------------
    # R1A：REAPPROACH 复用低效推进检测
    # ------------------------------------------------------------------
    def _phase_reapproach(self, st, obs, gate) -> Dict:
        j = self.j2
        # 捕获 / 退出未认证 / 观测不完整 / 进入达成 与原 C1 完全一致
        if gate["capture"] == TRUE:
            self._set_phase("COMPETITOR_CAPTURED")
            return self._phase_captured(st, obs, gate)
        if gate["why"] == "exit_not_certified":
            return self._phase_release(st, obs, gate)
        if gate["why"] in ("observation_incomplete", "capture_unknown"):
            return self._act(st, obs, 0.0, 0.0, 0.0, "reapproach_hold_unknown")
        ok, why = obs.entry_ok()
        n_entry = self._entry_count(obs, ok)
        if ok and n_entry >= int(self.cfg_v4["enter_frames"]):
            self._enter_verify()
            return self._phase_verify(st, obs, gate)
        # R1A：支口附近再接近推送却无进展 → 同周期恢复阶梯（替代盲目重推）
        if self._low_transmission(obs):
            return self._r1_recovery_step(st, obs, gate)
        at_mouth = self._at_mouth(obs)
        if (self.cfg_v4["reapproach_split"] and at_mouth
                and obs.in_selection_region() == TRUE):
            self._set_phase("PROBE")
            self._probe_begin(obs, "reapproach_entered_region")
            return self._phase_probe(st, obs, self.perm.forward(obs))
        if at_mouth and self._jam_now(j["name"]):
            if self.cfg_v4["reapproach_split"]:
                self._set_phase("PROBE")
                self._probe_begin(obs, "reapproach_jam")
                return self._phase_probe(st, obs, self.perm.forward(obs))
            self._set_phase("JAMMED")
            j["left"] = 1
            return self._act(st, obs, 0.0, 0.0, 0.0, "reapproach_jam")
        j["left"] = int(j.get("left", 0)) - 1
        d_j = float(j["arc"]) - float(obs.s_w or 0.0)
        v = (float(self.cfg_v4["reapp_v_far"]) if d_j > float(
            self.cfg_v4["reapp_near_mm"])
            else float(self.cfg_v4["reapp_v_near"]))
        v_c = self.perm.cath_follow(
            st, v, float(j.get("approach_expo", self.j2p["expo_target"])))
        if int(j["left"]) <= 0:
            j["reapp"] = int(j.get("reapp", 0)) + 1
            if int(j["reapp"]) > int(self.cfg_v4["reapp_max_cycles"]):
                return self._stop_junction(
                    obs, f"v4_reapproach_budget:{j['name']}")
            j["left"] = int(self.cfg_v4["reapp_steps"])
            self._ev4({"event": "v4_reapproach_cycle",
                       "junction": j["name"], "cycle": int(j["reapp"]),
                       "s_w": obs.s_w, "depth": obs.target_depth,
                       "d_target": obs.target_d, "gate": gate["why"]})
        return self._act(st, obs, v, 0.0, v_c, "reapproach",
                         {"left": int(j["left"])})

    # ------------------------------------------------------------------
    # R1B：同周期恢复阶梯（support → 短卸载+有界滚转 → 停止）
    # ------------------------------------------------------------------
    def _r1_recovery_step(self, st, obs, gate) -> Dict:
        j = self.j2
        rec = j.get("r1_recovery")
        if rec is None:
            rec = j["r1_recovery"] = {"stage": "support", "support_done": 0,
                                      "roll_done": 0, "unload_done": False}
        # 阶段 1：导管支撑微调（单变量，受曝光下限 + 支撑预算约束）
        if rec["stage"] == "support":
            if int(rec["support_done"]) < int(
                    self.cfg_v4["r1_support_steps_max"]):
                p = self.perm.cath_support(obs)
                if not p["allowed"]:
                    # 支撑预算耗尽 → 进入下一阶段（不再重试支撑）
                    rec["stage"] = "roll"
                else:
                    rec["support_done"] = int(rec["support_done"]) + 1
                    v_c = self.perm.cath_follow(
                        st, 0.0, float(self.cfg_v4["keep_expo_mm"]))
                    self._ev4({"event": "r1_support_micro_adjust",
                               "junction": j["name"],
                               "support_done": int(rec["support_done"]),
                               "expo": obs.expo,
                               "keep_expo_mm": float(self.cfg_v4["keep_expo_mm"])})
                    return self._act(st, obs, 0.0, 0.0, v_c, "m4_support",
                                     {"r1_stage": "support",
                                      "support_done": int(rec["support_done"])})
            else:
                rec["stage"] = "roll"
        # 阶段 2：短卸载退出 + 一次有界滚转
        if rec["stage"] == "roll":
            if not rec.get("unload_done"):
                # 短卸载（release_layer=1），退出后回到本阶梯继续滚转
                rec["unload_done"] = True
                self._release_begin(obs, force_deep=False,
                                    reason="r1_support_failed")
                return self._phase_release(st, obs, self.perm.forward(obs))
            if not int(rec.get("roll_done", 0)):
                if self._r1_bounded_roll_begin(obs):
                    rec["roll_done"] = 1
                    return self._phase_prealign(st, obs, self.perm.forward(obs))
                # 滚转被权限拒绝（预算/选支区）→ 落回 REAPPROACH 单次，不无限重试
                rec["stage"] = "stop"
            else:
                # 滚转已完成一轮 → 阶梯用尽
                rec["stage"] = "stop"
        # 阶段 3：阶梯用尽 → 显式停止（不再原样重试）
        self._ev4({"event": "r1_no_progress_cycle_repeat",
                   "junction": j["name"], "s_w": obs.s_w,
                   "depth": obs.target_depth,
                   "support_done": int(rec.get("support_done", 0)),
                   "roll_done": int(rec.get("roll_done", 0)),
                   "cycle": int(j.get("r1_cycle", 0))})
        return self._stop_junction(obs, f"r1_no_progress_cycle_repeat:{j['name']}")

    def _r1_bounded_roll_begin(self, obs: Obs) -> bool:
        j = self.j2
        need = abs(float(self.cfg_v4["r1_roll_rad"]))
        perm = self.perm.roll(obs, need)
        if not perm["allowed"]:
            self._ev4({"event": "r1_roll_denied", "junction": j["name"],
                       "why": perm["why"], "s_w": obs.s_w,
                       "depth": obs.target_depth})
            return False
        steps = max(1, int(math.ceil(
            need / max(float(self.cfg_v4["r1_roll_omega"])
                       * float(self.step_dt), 1e-9))))
        err0 = self._target_dir_error(self._last_st or {}, j["name"])
        j["prealign"] = {
            "left": int(steps), "omega": float(self.cfg_v4["r1_roll_omega"]),
            "target_rad": need, "roll_done": 0.0, "signed_roll": 0.0,
            "err_before": err0, "err_after": None,
            "depth_before": obs.target_depth, "d_target_before": obs.target_d,
            "s_w_before": obs.s_w, "phase_before": float(self._base_phase),
            "competitor": None, "round": 0,
            "begin_step": int(self._step_idx),
        }
        self._set_phase("PREALIGN")
        self._ev4({"event": "r1_bounded_roll_begin", "junction": j["name"],
                   "planned_rad": need, "steps": int(steps),
                   "s_w": obs.s_w, "depth": obs.target_depth})
        return True

    # ------------------------------------------------------------------
    # R1C：远分岔发散趋势 → 一次有界滚转（b49 机制）
    # ------------------------------------------------------------------
    def _prealign_due(self, obs: Obs) -> bool:
        j = self.j2
        # 保护：预对齐触发语义与 C1 完全一致；R1 仅新增"远分岔发散趋势"路径
        base = super()._prealign_due(obs)
        if base:
            return True
        hist = j.get("capture_log") or []
        if len(hist) < int(self.cfg_v4["r1_divergence_trend_cycles"]):
            return False
        # 连续多次退出后再次捕获同一竞争支，且距分岔点较远 → 发散趋势
        last_comp = hist[-1].get("competitor")
        if not last_comp:
            return False
        recent = [e for e in hist
                  if e.get("competitor") == last_comp and e.get("exit_step")]
        if len(recent) < int(self.cfg_v4["r1_divergence_trend_cycles"]):
            return False
        tj = _finite_or_none(obs.tip_junction_mm)
        far = (tj is not None
               and float(tj) > float(self.cfg_v4["r1_far_junction_mm"]))
        self._ev4({"event": "r1_divergence_trend_check", "junction": j["name"],
                   "far_from_junction": bool(far),
                   "tip_junction_mm": tj,
                   "repeated": len(recent)})
        return bool(far)

    # ------------------------------------------------------------------
    # 停止语义与 C1 一致，仅新增 R1 停止原因透传（无额外放宽）
    # ------------------------------------------------------------------


def make_controller_class(mode: str = "R1"):
    m = str(mode).upper()
    if m == "R1":
        return R1Controller
    return V5Controller
