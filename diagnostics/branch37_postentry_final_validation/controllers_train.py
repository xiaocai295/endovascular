"""有限增量、状态反馈的 51 内脉冲串策略（不旋转、不动导管）。

从固定成功前缀 split 后：
  1) 零动作保持 PRE_HOLD 步，等待梁形态松弛；
  2) 重复最多 MAX_PULSES 次：一步 v_w=PULSE_MM/0.132，然后零动作 HOLD 步；
  3) arc51 >= GOAL 或 arc 从最大值回退 > EXIT_DROP 时全部置零并停止。
这是 E2 结果 A 的有限连续验证，不是随机搜索，也不施加远端引导。
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402

EFFECTIVE_DURATION = 44 * 0.003


def _load_branch(name="brain_branch_51"):
    data = json.load(open(L.BRANCH_JSON, encoding="utf-8"))["branches"]
    for b in data:
        if b["name"] != name:
            continue
        c = np.asarray(b["coordinates"], dtype=float)
        r = np.asarray(b["radii"], dtype=float)
        seg = np.diff(c, axis=0)
        sl = np.linalg.norm(seg, axis=1)
        s = np.concatenate([[0.0], np.cumsum(sl)])
        return c, r, s
    raise KeyError(name)


def _project(p, c, r, s):
    a = c[:-1]
    ab = c[1:] - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0.0, 1.0)
    q = a + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    arc = float(s[k] + t[k] * (s[k + 1] - s[k]))
    rloc = float(r[k] + t[k] * (r[k + 1] - r[k]))
    return float(d[k]), arc, rloc


class PulseTrainPolicy:
    name = "pulse_train"

    def __init__(self, args):
        self.ref = os.environ.get("TRAIN_REF", "er_b87")
        self.split = int(os.environ.get("TRAIN_SPLIT", "81"))
        self.pre_hold = int(os.environ.get("TRAIN_PRE_HOLD", "60"))
        self.pulse_mm = float(os.environ.get("TRAIN_PULSE_MM", "0.2"))
        self.hold_steps = int(os.environ.get("TRAIN_HOLD", "20"))
        self.max_pulses = int(os.environ.get("TRAIN_MAX_PULSES", "4"))
        self.goal = float(os.environ.get("TRAIN_ARC_GOAL", "10.4"))
        self.exit_drop = float(os.environ.get("TRAIN_EXIT_DROP", "0.2"))
        ref_path = os.environ.get(
            "TRAIN_REF_PATH", os.path.join(
                ROOT, "diagnostics", "branch37_junction51_prerotation",
                "trajectories", f"{self.ref}.json"))
        d = json.load(open(ref_path, encoding="utf-8"))
        self.ref_actions = [np.asarray(r["action_req"], dtype=float)
                            for r in d["records"]]
        self.c, self.r, self.s = _load_branch()
        self.arc_max = -1.0
        self.exited = False
        self.goal_hit = False
        self.pulses = 0

    def act(self, ctx):
        step = int(ctx["step"])
        if step <= self.split:
            return self.ref_actions[step].copy(), {
                "policy_stage": "replay", "stage_idx": 0,
                "ref_case": self.ref, "ref_step": step,
            }
        p = np.asarray(ctx["tip"], dtype=float)
        d, arc, rloc = _project(p, self.c, self.r, self.s)
        self.arc_max = max(self.arc_max, arc)
        if not self.exited and arc < self.arc_max - self.exit_drop:
            self.exited = True
        if arc >= self.goal:
            self.goal_hit = True
        zeros = np.zeros((2, 2), dtype=float)
        tag = {"post_step": step - self.split, "arc51": round(arc, 3),
               "arc_max": round(self.arc_max, 3), "pulses": self.pulses}
        if self.exited:
            return zeros, {"policy_stage": "train_exit_stop", **tag}
        if self.goal_hit:
            return zeros, {"policy_stage": "train_goal_stop", **tag}
        k = step - self.split - 1
        if k < self.pre_hold:
            return zeros, {"policy_stage": "train_pre_hold", **tag}
        k2 = k - self.pre_hold
        cycle = self.hold_steps + 1
        pulse_idx = k2 // cycle
        phase = k2 % cycle
        if pulse_idx >= self.max_pulses:
            return zeros, {"policy_stage": "train_done", **tag}
        if phase == 0:
            self.pulses = pulse_idx + 1
            vw = self.pulse_mm / EFFECTIVE_DURATION
            return np.array([[vw, 0.0], [0.0, 0.0]], dtype=float), {
                "policy_stage": "train_pulse", "pulse_idx": self.pulses,
                "pulse_mm_cmd": self.pulse_mm, **tag}
        return zeros, {"policy_stage": "train_hold", "pulse_idx": pulse_idx + 1, **tag}
