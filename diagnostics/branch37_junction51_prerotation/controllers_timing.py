"""Phase 1：让第二段滚转可以在 stage-1 hold 期间按 s 触发（提前滚转）。

原 MultiStagePolicy 只在 steer 状态检查下一段触发；stage-1 hold 会继续推进到
s≈92 mm，导致“s=87/88 的第二段滚转”实际被推迟到 92 mm。这里只增加
hold 期间的触发抢占，其他状态机/导丝/导管逻辑完全沿用原类。
"""
from __future__ import annotations

import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
import run_case as R  # noqa: E402


class TimedMultiStagePolicy(R.MultiStagePolicy):
    def act(self, ctx):
        if self.state == "steer":
            if (self.idx < len(self.stages)
                    and ctx["path_s"] >= self.stages[self.idx]["s"]):
                ph = math.radians(self.stages[self.idx]["phase_deg"])
                self.sign = 1.0 if ph >= 0 else -1.0
                self.n_rot = int(round(abs(ph) / (self.omega * R.EFFECTIVE_DURATION)))
                self.k = 0
                self.state = "rotate"
            else:
                act, tag = self.steer.act(ctx)
                tag = dict(tag)
                tag.update({"policy_stage": "steer", "stage_idx": self.idx})
                return act, tag
        if self.state == "rotate":
            if self.k < self.n_rot:
                self.k += 1
                return (np.array([[self.phase_v_w, self.sign * self.omega],
                                  [self.phase_v_c, 0.0]], dtype=float),
                        {"policy_stage": "rotate", "stage_idx": self.idx,
                         "rot_step": self.k, "n_rot": self.n_rot})
            self.state = "hold"
            self.h = 0
        if self.state == "hold":
            # 关键：下一段的 s 在 hold 期间到达 -> 立即抢占，开始下一段滚转
            if (self.idx + 1 < len(self.stages)
                    and ctx["path_s"] >= self.stages[self.idx + 1]["s"]):
                self.idx += 1
                self.state = "steer"
                return self.act(ctx)
            if self.h < self.hold_steps:
                self.h += 1
                return (np.array([[self.v_w, 0.0], [self.v_c, 0.0]], dtype=float),
                        {"policy_stage": "hold", "stage_idx": self.idx,
                         "hold": self.h})
            self.idx += 1
            self.state = "steer"
        act, tag = self.steer.act(ctx)
        tag = dict(tag)
        tag.update({"policy_stage": "steer", "stage_idx": self.idx})
        return act, tag
