"""固定成功前缀后停止/微推的局部探针策略。

只替换基端动作，不改场景、物理或碰撞参数：
  hold  : 从 split+1 起四个基端动作全部为 0
  pulse : 先零动作保持 PROBE_PRE_HOLD 步，再施加一步 v_w=PROBE_PULSE_MM/0.132，
          随后继续零动作保持
所有动作仍通过 BeamAdapter 的 xtip/rotationInstrument 基端控制执行。
"""
from __future__ import annotations

import json
import os

import numpy as np

EFFECTIVE_DURATION = 44 * 0.003  # 0.132 s


class ReplayThenProbePolicy:
    name = "replay_then_probe"

    def __init__(self, args):
        here = os.path.dirname(os.path.abspath(__file__))
        root = os.path.abspath(os.path.join(here, "..", ".."))
        self.ref = os.environ.get("PROBE_REF", "er_a87")
        self.mode = os.environ.get("PROBE_MODE", "hold")
        self.split = int(os.environ.get("PROBE_SPLIT", "0"))
        self.pre_hold = int(os.environ.get("PROBE_PRE_HOLD", "20"))
        self.pulse_mm = float(os.environ.get("PROBE_PULSE_MM", "0.1"))
        self.hold_after = int(os.environ.get("PROBE_HOLD_AFTER", "20"))
        ref_path = os.environ.get(
            "PROBE_REF_PATH",
            os.path.join(root, "diagnostics", "branch37_junction51_prerotation",
                         "trajectories", f"{self.ref}.json"))
        d = json.load(open(ref_path, encoding="utf-8"))
        self.ref_actions = [np.asarray(r["action_req"], dtype=float)
                            for r in d["records"]]
        self.pulse_step = self.split + 1 + self.pre_hold
        self.end_step = self.pulse_step + self.hold_after
        self._pulse_done = False

    def act(self, ctx):
        step = int(ctx["step"])
        if step <= self.split:
            return self.ref_actions[step].copy(), {
                "policy_stage": "replay", "stage_idx": 0,
                "ref_case": self.ref, "ref_step": step,
            }
        zeros = np.zeros((2, 2), dtype=float)
        if self.mode == "hold":
            return zeros, {"policy_stage": "probe_hold", "stage_idx": 0,
                           "post_step": step - self.split}
        if self.mode == "pulse":
            if step < self.pulse_step:
                return zeros, {"policy_stage": "probe_pre_hold", "stage_idx": 0,
                               "post_step": step - self.split}
            if step == self.pulse_step:
                self._pulse_done = True
                vw = self.pulse_mm / EFFECTIVE_DURATION
                return np.array([[vw, 0.0], [0.0, 0.0]], dtype=float), {
                    "policy_stage": "probe_pulse", "stage_idx": 0,
                    "pulse_mm_cmd": self.pulse_mm, "vw_cmd": vw,
                    "post_step": step - self.split,
                }
            return zeros, {"policy_stage": "probe_hold_after", "stage_idx": 0,
                           "post_step": step - self.split}
        raise ValueError(f"unknown PROBE_MODE={self.mode}")
