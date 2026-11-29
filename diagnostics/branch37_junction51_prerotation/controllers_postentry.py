"""进入 branch_51 后的最小控制策略：固定成功前缀，只替换进入后的动作。

不修改物理、血管、导丝/导管模型或判据。前缀动作逐位重放参考轨迹
（默认 er_a87 / er_b87）到 POST_SPLIT；之后按 POST_MODE 执行：

  hold : v_w=0, omega=0, v_c=0（停止滚转并短时保持，诊断用）
  slow : v_w=POST_VW, omega=0, v_c=0（停止滚转 + 较小基端推进）
  original : 继续重放参考动作（保真核对用，不参与新控制结论）

进入后一旦检测到 51 有向弧长从最大值回退超过 POST_EXIT_DROP，立即
把动作置零（post_exit_stop）；到达 POST_ARC_GOAL 后也置零
（post_goal_stop），避免无效过送。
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
    """投影到 branch_51；c[0] 是近端，返回 (d, arc_raw, r_local)。"""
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


class ReplayThenPostPolicy:
    name = "replay_then_post"

    def __init__(self, args):
        ref = os.environ.get("POST_REF", "er_a87")
        self.mode = os.environ.get("POST_MODE", "hold")
        self.split = int(os.environ.get("POST_SPLIT", "0"))
        self.vw = float(os.environ.get("POST_VW", "5.0"))
        self.hold_steps = int(os.environ.get("POST_HOLD", "8"))
        self.arc_goal = float(os.environ.get("POST_ARC_GOAL", "10.4"))
        self.exit_drop = float(os.environ.get("POST_EXIT_DROP", "0.2"))

        ref_path = os.environ.get(
            "POST_REF_PATH", os.path.join(HERE, "trajectories", f"{ref}.json"))
        d = json.load(open(ref_path, encoding="utf-8"))
        self.ref_actions = [np.asarray(r["action_req"], dtype=float)
                            for r in d["records"]]
        self.c, self.r, self.s = _load_branch()
        self.arc_max = -1.0
        self.exited = False
        self.goal = False
        self.hold_i = 0

    def act(self, ctx):
        step = int(ctx["step"])
        if step <= self.split:
            return self.ref_actions[step].copy(), {
                "policy_stage": "replay", "stage_idx": 0,
                "ref_case": os.environ.get("POST_REF", "er_a87"),
                "ref_step": step,
            }
        if self.mode == "original":
            a = self.ref_actions[min(step, len(self.ref_actions) - 1)].copy()
            return a, {"policy_stage": "post_original", "stage_idx": 0}

        p = np.asarray(ctx["tip"], dtype=float)
        d, arc, rloc = _project(p, self.c, self.r, self.s)
        self.arc_max = max(self.arc_max, arc)
        if not self.exited and arc < self.arc_max - self.exit_drop:
            self.exited = True
        if not self.goal and arc >= self.arc_goal:
            self.goal = True

        zeros = np.zeros((2, 2), dtype=float)
        base = {"post_step": step - self.split, "split": self.split,
                "arc51": round(arc, 3), "arc_max": round(self.arc_max, 3),
                "d51": round(d, 3), "r51": round(rloc, 3)}
        if self.exited:
            return zeros, {"policy_stage": "post_exit_stop", **base}
        if self.goal:
            return zeros, {"policy_stage": "post_goal_stop", **base}
        if self.mode == "hold":
            self.hold_i += 1
            return zeros, {"policy_stage": "post_hold",
                           "hold": self.hold_i, **base}
        if self.mode == "slow":
            return np.array([[self.vw, 0.0], [0.0, 0.0]], dtype=float), {
                "policy_stage": "post_slow", **base}
        raise ValueError(f"unknown POST_MODE={self.mode}")
