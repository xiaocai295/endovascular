"""D2/D3 控制器：C0_original / C1_progress_guard / C2_direction_guidance /
C3_conditional_recovery。

只输出基端 [平移, 旋转]；不调用 set_tip_guide，不修改远端状态或物理参数。
C1 只改推进门控；C2 只改局部方向判据；C3 在 C2 上加有限回撤恢复。
"""
from __future__ import annotations

import math
import os
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
if OLD not in sys.path:
    sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402
from entry_criteria import (BranchIndex, ON_ROUTE, TARGET_BRANCH,
                            MARGIN_MM, MAX_D_RATIO, FORWARD_ALIGN)

# 与旧 run_case 一致：每个 env step 44 个 3ms 子步
N_SUBSTEPS = 44
SIM_DT = 0.003
EFFECTIVE_DURATION = N_SUBSTEPS * SIM_DT

OFF_ROUTE = {"brain_branch_155", "brain_branch_47", "brain_branch_50",
             "brain_branch_153"}


def _up(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros_like(v)


@dataclass
class Obs:
    label: Optional[str]
    d_best: float
    r_best: float
    signed: float
    margin: float
    arc: float
    forward: float
    off_route: bool
    on_route: bool
    ambiguous: bool
    lateral_dev: float = float("nan")


class BranchObserver:
    def __init__(self, path: L.PathIndex, bindex: BranchIndex, signed_cache=None):
        self.path = path
        self.bindex = bindex
        self._mesh = L.COLLISION_OBJ

    def observe(self, ctx) -> Obs:
        p = np.asarray(ctx["tip"], dtype=float)
        move = np.asarray(ctx.get("move_dir", np.zeros(3)), dtype=float)
        cand = self.bindex.candidates(p)
        ds, rs, arcs, fwds = {}, {}, {}, {}
        for nm in cand:
            d, arc, r, tang, _ = self.bindex.project(p, nm)
            ds[nm] = d
            rs[nm] = r
            arcs[nm] = arc
            fwds[nm] = float(np.dot(move, tang))
        if not ds:
            return Obs(None, float("inf"), 0.0, 0.0, 0.0, 0.0, 0.0,
                       False, False, True)
        order = sorted(ds.items(), key=lambda kv: kv[1])
        best, d_best = order[0]
        d_second = order[1][1] if len(order) > 1 else float("inf")
        margin = d_second - d_best
        signed = float(L.signed_clearance(p[None, :], self._mesh)[0])
        label = None
        if (margin >= MARGIN_MM and signed > 0.0
                and d_best <= MAX_D_RATIO * rs[best] + 0.05):
            label = best
        # 任何不在目标路线上的支都算 off-route（154/141 等也会被识别）
        off = (label is not None) and (label not in ON_ROUTE)
        on = label in ON_ROUTE if label is not None else False
        ambiguous = (label is None and d_best <= 2.0)
        # 目标路径横向偏差（用最近路径点）
        s, i, dpath, _ = self.path.project(p)
        return Obs(label, float(d_best), float(rs[best]), signed, float(margin),
                   float(arcs[best]), float(fwds[best]), off, on, ambiguous,
                   float(dpath))


class SteerCore:
    """A0 路径跟随律；direction_mode='C0' 保留原判据，'C2' 用 desired 判据。"""

    def __init__(self, v_push=15.0, v_slow=8.0, v_retract=10.0, omega_max=1.8,
                 k_rot=1.2, push_angle=0.90, dev_margin=0.20, lookahead_mm=10.0,
                 align_eps=0.82, perp_eps=0.25, direction_mode="C0",
                 direction_from_s=0.0,
                 v_cath_max=12.0, cath_lookahead_mm=15.0,
                 r_cath_hard=0.45, cath_margin=0.05,
                 delta_min=3.0, delta_max=25.0, delta_ref=10.0, kp_follow=0.5):
        self.v_push = v_push
        self.v_slow = v_slow
        self.v_retract = v_retract
        self.omega_max = omega_max
        self.k_rot = k_rot
        self.push_angle = push_angle
        self.dev_margin = dev_margin
        self.lookahead_mm = lookahead_mm
        self.align_eps = align_eps
        self.perp_eps = perp_eps
        self.direction_mode = direction_mode
        self.direction_from_s = float(direction_from_s)
        # 与旧 SteerPolicy 完全一致的导管跟随律
        self.v_cath_max = v_cath_max
        self.cath_lookahead_mm = cath_lookahead_mm
        self.r_cath_hard = r_cath_hard
        self.cath_margin = cath_margin
        self.delta_min = delta_min
        self.delta_max = delta_max
        self.delta_ref = delta_ref
        self.kp_follow = kp_follow

    def _min_radius_ahead(self, path, radii, i, lookahead):
        j = int(np.searchsorted(path.s, float(path.s[i]) + lookahead, side="left"))
        j = min(max(j, i + 1), len(radii) - 1)
        return float(np.min(radii[i:j + 1])), j

    def act(self, ctx):
        path = ctx["path"]
        i = ctx["path_idx"]
        tip = np.asarray(ctx["tip"], float)
        d_tip = np.asarray(ctx["dir"], float)
        axis = np.asarray(ctx["axis"], float)
        s = float(ctx["path_s"])
        j = int(np.searchsorted(path.s, s + self.lookahead_mm, side="left"))
        j = min(max(j, i + 1), len(path.s) - 1)
        t_now = path.tangents[i]
        t_fut = path.tangents[j]
        lateral = path.path[i] - tip
        ln = float(np.linalg.norm(lateral))
        desired = 0.65 * t_fut + 0.35 * t_now + 0.10 * lateral / max(ln, 0.5)
        desired = _up(desired)
        if float(np.linalg.norm(desired)) < 1e-9:
            desired = t_now

        d_perp = d_tip - float(np.dot(d_tip, axis)) * axis
        d_perp_norm = float(np.linalg.norm(d_perp))
        if d_perp_norm < 1e-6:
            d_perp = path.normals[i]
            d_perp_norm = float(np.linalg.norm(d_perp))
        d_perp = _up(d_perp)
        des_perp = desired - float(np.dot(desired, axis)) * axis
        if float(np.linalg.norm(des_perp)) < 1e-6:
            des_perp = path.normals[i]
        des_perp = _up(des_perp)

        use_c2 = (self.direction_mode == "C2"
                  and float(ctx["path_s"]) >= self.direction_from_s)
        if not use_c2:
            align = float(np.dot(d_tip, t_now))
            cancel = (align > self.align_eps or d_perp_norm < self.perp_eps)
        else:
            align = float(np.dot(d_tip, desired))
            cancel = (align > 0.90 and d_perp_norm < 0.20)
        if cancel:
            angle = 0.0
            omega_w = 0.0
        else:
            cross = np.cross(d_perp, des_perp)
            angle = math.atan2(float(np.dot(cross, axis)),
                               float(np.dot(d_perp, des_perp)))
            omega_w = float(np.clip(self.k_rot * angle, -self.omega_max,
                                    self.omega_max))

        local_r = float(ctx["path_radii"][i])
        dev = float(np.linalg.norm(tip - path.path[i]))
        inside = dev <= max(local_r, 0.3) + self.dev_margin
        if abs(angle) < self.push_angle and inside:
            v_w = self.v_push * (1.0 - 0.5 * abs(angle) / self.push_angle)
        else:
            v_w = self.v_slow

        # 导管跟随（与旧 SteerPolicy 相同）
        r_min_c, _ = self._min_radius_ahead(
            path, ctx["path_radii"], i, self.cath_lookahead_mm)
        l_w, l_c = float(ctx["ins"][0]), float(ctx["ins"][1])
        delta = l_w - l_c
        narrow = r_min_c < self.r_cath_hard + self.cath_margin
        if narrow:
            v_c = 0.0
            if delta < 0.0:
                v_c = -self.v_retract
        else:
            if delta < self.delta_min:
                v_c = -self.v_retract if delta < 0.0 else 0.0
            elif delta > self.delta_max:
                v_c = self.v_cath_max
            else:
                v_c = float(np.clip(
                    v_w - self.kp_follow * (delta - self.delta_ref),
                    -self.v_retract, self.v_cath_max))
        if v_c > 0.0:
            v_c = min(v_c, max(0.0, v_w - 1.0))

        action = np.array([[v_w, omega_w], [v_c, 0.0]], dtype=float)
        return action, {"align": align, "bend_err": float(angle), "dev": dev,
                        "local_r": local_r, "direction_mode": self.direction_mode,
                        "delta": delta, "narrow": bool(narrow)}


class StagedController:
    """阶段触发滚转 + 可选推进门控 + 可选有限恢复。"""

    def __init__(self, stages, mode="C0", path=None, bindex=None,
                 hold_steps=6, omega=3.14, v_w=15.0, v_c=12.0,
                 phase_v_w=0.0, lookahead_mm=10.0,
                 # C1 guard
                 guard_slow=3.0, guard_stall_steps=8, guard_stop_steps=16,
                 guard_from_s=85.0, max_overfeed_mm=25.0,
                 # C3 recovery (batch-frozen)
                 rec_retract_v=-6.0, rec_retract_max=6,
                 rec_roll_deg=90.0, rec_probe_v=4.0, rec_probe_steps=6,
                 rec_max_attempts=2, rec_continue_after_accept=False):
        self.stages = sorted(
            [dict(s=float(x["s"]), phase_deg=float(x["phase_deg"])) for x in stages],
            key=lambda x: x["s"])
        self.mode = mode
        self.path = path
        self.hold_steps = int(hold_steps)
        self.omega = float(omega)
        self.v_w = float(v_w)
        self.v_c = float(v_c)
        self.phase_v_w = float(phase_v_w)
        self.lookahead_mm = float(lookahead_mm)
        self.core = SteerCore(
            v_push=v_w, v_slow=8.0, lookahead_mm=lookahead_mm,
            # C2 的方向判据在第二分叉造成回退（D2 结果），因此 C3 使用 C1 的
            # 原方向判据 + 恢复，而不是 C2 的方向判据。
            direction_mode="C0" if mode in ("C0", "C1", "C3") else "C2",
            direction_from_s=guard_from_s, v_cath_max=v_c)
        self.observer = BranchObserver(path, bindex) if bindex is not None else None

        self.idx = 0
        self.state = "steer"
        self.k = 0
        self.h = 0
        self.sign = 1.0
        self.n_rot = 0
        self.stop_requested = False
        self.stop_reason = ""
        # guard state
        self.s_last = -1.0
        self.stall = 0
        self.guard_slow = float(guard_slow)
        self.guard_stall_steps = int(guard_stall_steps)
        self.guard_stop_steps = int(guard_stop_steps)
        self.guard_from_s = float(guard_from_s)
        self.max_overfeed_mm = float(max_overfeed_mm)
        # recovery state
        self.rec = None
        self.rec_attempts = 0
        self.rec_retract_v = float(rec_retract_v)
        self.rec_retract_max = int(rec_retract_max)
        self.rec_roll = math.radians(float(rec_roll_deg))
        self.rec_probe_v = float(rec_probe_v)
        self.rec_probe_steps = int(rec_probe_steps)
        self.rec_max_attempts = int(rec_max_attempts)
        self.rec_continue_after_accept = bool(rec_continue_after_accept)
        self.off_route_streak = 0
        self.recovery_log = []

    # ---------- nominal stage machine ----------
    def _nominal(self, ctx):
        if self.state == "steer":
            if (self.idx < len(self.stages)
                    and ctx["path_s"] >= self.stages[self.idx]["s"]):
                ph = math.radians(self.stages[self.idx]["phase_deg"])
                self.sign = 1.0 if ph >= 0 else -1.0
                self.n_rot = int(round(abs(ph) / (self.omega * EFFECTIVE_DURATION)))
                self.k = 0
                self.state = "rotate"
            else:
                act, tag = self.core.act(ctx)
                tag = dict(tag)
                tag.update({"policy_stage": "steer", "stage_idx": self.idx})
                return act, tag
        if self.state == "rotate":
            if self.k < self.n_rot:
                self.k += 1
                return (np.array([[self.phase_v_w, self.sign * self.omega],
                                  [0.0, 0.0]], dtype=float),
                        {"policy_stage": "rotate", "stage_idx": self.idx,
                         "rot_step": self.k, "n_rot": self.n_rot})
            self.state = "hold"
            self.h = 0
        if self.state == "hold":
            if self.h < self.hold_steps:
                self.h += 1
                return (np.array([[self.v_w, 0.0], [self.v_c, 0.0]], dtype=float),
                        {"policy_stage": "hold", "stage_idx": self.idx,
                         "hold": self.h})
            self.idx += 1
            self.state = "steer"
        act, tag = self.core.act(ctx)
        tag = dict(tag)
        tag.update({"policy_stage": "steer", "stage_idx": self.idx})
        return act, tag

    # ---------- C1 guard ----------
    def _guard(self, act, ctx, obs):
        act = act.copy()
        tag = {}
        s = float(ctx["path_s"])
        ins_w = float(ctx["ins"][0])
        # 过送硬保护（全程）
        if ins_w - s > self.max_overfeed_mm:
            act[:, 0] = np.minimum(act[:, 0], 0.0)
            tag["guard"] = "overfeed"
        # 在目标分叉之前不介入，保证 C0/C1/C2 共享同一可靠前缀
        if s < self.guard_from_s:
            tag.setdefault("guard", "pre_junction")
            return act, tag
        # 非目标支持续深入：禁止正向推进
        if obs.off_route and obs.forward > 0.3:
            act[:, 0] = 0.0
            tag["guard"] = "off_route_stop"
        # 交汇点归属不确定：保守减速
        elif obs.ambiguous:
            act[0, 0] = min(act[0, 0], self.guard_slow)
            act[1, 0] = min(act[1, 0], self.guard_slow)
            tag["guard"] = "ambiguous_slow"
        # 在目标支上但运动背离：减速
        elif obs.on_route and obs.forward < -0.3:
            act[0, 0] = min(act[0, 0], self.guard_slow)
            tag["guard"] = "backward_slow"
        # 长时间无有效进度
        if s > self.s_last + 0.3:
            self.s_last = s
            self.stall = 0
        else:
            self.stall += 1
        if self.stall >= self.guard_stall_steps:
            act[0, 0] = 0.0
            act[1, 0] = 0.0
            tag["guard"] = "stall_stop"
        if self.stall >= self.guard_stop_steps:
            self.stop_requested = True
            self.stop_reason = "stall_guard"
            tag["guard"] = "stop"
        tag["stall"] = self.stall
        return act, tag

    # ---------- C3 recovery ----------
    def _recovery_step(self, ctx, obs):
        act = np.zeros((2, 2), dtype=float)
        st = self.rec["state"]
        tag = {"policy_stage": f"recovery_{st}", "attempt": self.rec_attempts}
        if st == "retract":
            act[0, 0] = self.rec_retract_v
            self.rec["steps"] += 1
            # 只要实际尖端离开非目标支，就提前结束回撤（不假定基端回撤=尖端回撤）
            left = (not obs.off_route) or (obs.label in ON_ROUTE)
            if left:
                self.rec["state"] = "roll"
                self.rec["steps"] = 0
            elif self.rec["steps"] >= self.rec_retract_max:
                self.rec["state"] = "roll"
                self.rec["steps"] = 0
        elif st == "roll":
            self.rec["steps"] += 1
            sign = 1.0 if self.rec_roll >= 0 else -1.0
            act[0, 1] = sign * self.omega
            if self.rec["steps"] >= max(1, int(round(abs(self.rec_roll)
                                                     / (self.omega * EFFECTIVE_DURATION)))):
                self.rec["state"] = "probe"
                self.rec["steps"] = 0
        elif st == "probe":
            self.rec["steps"] += 1
            act[0, 0] = self.rec_probe_v
            if obs.label == TARGET_BRANCH and obs.forward > 0.3:
                self.rec["state"] = "accepted"
                tag["recovery_result"] = "accepted_51"
            elif self.rec["steps"] >= self.rec_probe_steps:
                self.rec["state"] = "failed"
                tag["recovery_result"] = "failed_probe"
        elif st in ("accepted", "failed"):
            self.rec_attempts += 1
            if st == "accepted" and self.rec_continue_after_accept:
                self.rec = None
                self.rec_attempts = 0
                return act, tag
            if st == "accepted" or self.rec_attempts >= self.rec_max_attempts:
                self.stop_requested = True
                self.stop_reason = "recovery_accepted" if st == "accepted" else "recovery_exhausted"
                self.rec = None
                return act, tag
            self.rec = {"state": "retract", "steps": 0,
                        "entry_arc": obs.arc if obs.label else 0.0}
            tag["policy_stage"] = "recovery_retract"
        return act, tag

    def act(self, ctx):
        obs = self.observer.observe(ctx) if self.observer is not None else None

        if self.mode == "C3" and float(ctx["path_s"]) >= self.guard_from_s:
            # 触发：非目标支被确认且正在深入，或目标支长时间停滞
            if obs is not None and obs.off_route and obs.forward > 0.5:
                self.off_route_streak += 1
            else:
                self.off_route_streak = 0
            if self.rec is None and self.off_route_streak >= 1:
                self.rec = {"state": "retract", "steps": 0,
                            "entry_arc": obs.arc}
                self.recovery_log.append({"t": ctx["step"], "event": "trigger",
                                          "label": obs.label,
                                          "arc": obs.arc})
            if self.rec is not None:
                act, tag = self._recovery_step(ctx, obs)
                return act, tag

        act, tag = self._nominal(ctx)
        if self.mode in ("C1", "C2", "C3") and obs is not None:
            act, gtag = self._guard(act, ctx, obs)
            tag = dict(tag)
            tag.update(gtag)
            tag.update({"obs_label": obs.label, "obs_d_best": obs.d_best,
                        "obs_signed": obs.signed, "obs_margin": obs.margin,
                        "obs_forward": obs.forward, "obs_arc": obs.arc,
                        "obs_off_route": obs.off_route})
        return act, tag
