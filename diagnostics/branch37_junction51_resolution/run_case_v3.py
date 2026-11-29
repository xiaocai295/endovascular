#!/usr/bin/env python
"""运行一个脚本可达性 case（独立进程 = 一次冷启动）。

只用基端 [平移, 旋转] 动作；不调用 set_tip_guide，不注入远端位置/速度。

示例：
    DISPLAY=:99 python run_case.py --case-id g0a_r0 --impl nonmp --seed 0 \
        --policy fixed --steps 55 --out-dir diagnostics/.../trajectories
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import numpy as np

os.environ.setdefault("DISPLAY", ":99")
import multiprocessing as mp

mp.set_start_method("spawn", force=True)

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, "..", ".."))
_OLD = os.path.join(_ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, _HERE)
sys.path.insert(0, _OLD)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402
from controllers_v2 import StagedController  # noqa: E402

DURATION = 1.0 / 7.5  # fluoroscopy image_frequency
# SofaBeamAdapter 每步执行 int(DURATION/dt)=44 个 3ms 子步，实际仿真时间 0.132s。
N_SUBSTEPS = 44
SIM_DT = 0.003
EFFECTIVE_DURATION = N_SUBSTEPS * SIM_DT


class Ctx(dict):
    """策略可读的只读上下文。"""


class FixedPolicy:
    name = "fixed"

    def __init__(self, action):
        self.action = np.asarray(action, dtype=float)

    def act(self, ctx):
        return self.action.copy(), {}


class PhasePolicy:
    """先在基端做一次相对滚转（初始相位），然后只用平移推进。

    phase_at='start'：reset 后立即滚转 n 步，再推进；
    phase_at='pre_s'：推进到 path s >= pre_s_mm，再滚转 n 步，再推进。
    """

    name = "phase"

    def __init__(self, phase_deg, phase_at="start", pre_s_mm=60.0, omega=3.14,
                 v_w=10.0, v_c=0.0, phase_v_w=0.0, phase_v_c=0.0):
        self.phase = math.radians(phase_deg)
        self.phase_at = phase_at
        self.pre_s_mm = pre_s_mm
        self.omega = omega
        self.v_w = v_w
        self.v_c = v_c
        self.phase_v_w = phase_v_w
        self.phase_v_c = phase_v_c
        self.n_rot = int(round(abs(self.phase) / (omega * EFFECTIVE_DURATION))) if omega > 0 else 0
        self.sign = 1.0 if self.phase >= 0 else -1.0
        self.k = 0
        self.rotating = phase_at == "start" and self.n_rot > 0

    def act(self, ctx):
        if self.rotating and self.k < self.n_rot:
            self.k += 1
            return (np.array([[self.phase_v_w, self.sign * self.omega],
                              [self.phase_v_c, 0.0]], dtype=float),
                    {"phase": "rotate", "rot_step": self.k, "n_rot": self.n_rot})
        self.rotating = False
        if self.phase_at == "pre_s" and not getattr(self, "_rotated", False):
            if ctx["path_s"] < self.pre_s_mm:
                return (np.array([[self.v_w, 0.0], [self.v_c, 0.0]], dtype=float),
                        {"phase": "approach"})
            self._rotated = True
            self.rotating = True
            self.k = 1
            return (np.array([[self.phase_v_w, self.sign * self.omega],
                              [self.phase_v_c, 0.0]], dtype=float),
                    {"phase": "rotate", "rot_step": 1, "n_rot": self.n_rot})
        return (np.array([[self.v_w, 0.0], [self.v_c, 0.0]], dtype=float),
                {"phase": "push"})


class SteerPolicy:
    """A0 的特权路径跟随律（vessel CS 重实现）。

    - 把 J 头弯曲平面转向 look-ahead 路径切向；
    - 对齐时推进，不对齐时慢推；
    - 导管窄段保护 + 死区跟随；
    - stuck recovery 默认关闭（no_recovery=True）。
    """

    name = "steer"

    def __init__(self, v_push=15.0, v_slow=8.0, v_cath_max=12.0, v_retract=10.0,
                 omega_max=1.8, k_rot=1.2, push_angle=0.90, dev_margin=0.20,
                 lookahead_mm=10.0, cath_lookahead_mm=15.0,
                 r_cath_hard=0.45, cath_margin=0.05,
                 delta_min=3.0, delta_max=25.0, delta_ref=10.0, kp_follow=0.5,
                 no_recovery=True, stuck_steps=8, stuck_retract_steps=2,
                 align_eps=0.82, perp_eps=0.25):
        self.v_push = v_push
        self.v_slow = v_slow
        self.v_cath_max = v_cath_max
        self.v_retract = v_retract
        self.omega_max = omega_max
        self.k_rot = k_rot
        self.push_angle = push_angle
        self.dev_margin = dev_margin
        self.lookahead_mm = lookahead_mm
        self.cath_lookahead_mm = cath_lookahead_mm
        self.r_cath_hard = r_cath_hard
        self.cath_margin = cath_margin
        self.delta_min = delta_min
        self.delta_max = delta_max
        self.delta_ref = delta_ref
        self.kp_follow = kp_follow
        self.no_recovery = no_recovery
        self.stuck_steps = stuck_steps
        self.stuck_retract_steps = stuck_retract_steps
        self.align_eps = align_eps
        self.perp_eps = perp_eps
        self.state = {"s_last": -1.0, "stuck": 0, "recover_dir": 1}

    def _min_radius_ahead(self, path, radii, i, lookahead):
        j = int(np.searchsorted(path.s, float(path.s[i]) + lookahead, side="left"))
        j = min(max(j, i + 1), len(radii) - 1)
        return float(np.min(radii[i:j + 1])), j

    def act(self, ctx):
        path = ctx["path"]
        radii = ctx["path_radii"]
        i = ctx["path_idx"]
        tip = ctx["tip"]
        d_tip = ctx["dir"]
        axis = ctx["axis"]
        ins = ctx["ins"]

        tangents = path.tangents
        j = int(np.searchsorted(path.s, float(path.s[i]) + self.lookahead_mm, side="left"))
        j = min(max(j, i + 1), len(path.s) - 1)
        t_now = tangents[i]
        t_fut = tangents[j]
        lateral = path.path[i] - tip
        ln = float(np.linalg.norm(lateral))
        desired = 0.65 * t_fut + 0.35 * t_now + 0.10 * lateral / max(ln, 0.5)
        desired = L._up(desired)
        if np.linalg.norm(desired) < 1e-9:
            desired = t_now

        d_perp = d_tip - float(np.dot(d_tip, axis)) * axis
        d_perp_norm = float(np.linalg.norm(d_perp))
        if d_perp_norm < 1e-6:
            d_perp = path.normals[i]
            d_perp_norm = float(np.linalg.norm(d_perp))
        d_perp = L._up(d_perp)
        des_perp = desired - float(np.dot(desired, axis)) * axis
        if float(np.linalg.norm(des_perp)) < 1e-6:
            des_perp = path.normals[i]
        des_perp = L._up(des_perp)
        align = float(np.dot(d_tip, t_now))
        if align > self.align_eps or d_perp_norm < self.perp_eps:
            angle = 0.0
            omega_w = 0.0
        else:
            cross = np.cross(d_perp, des_perp)
            angle = math.atan2(float(np.dot(cross, axis)), float(np.dot(d_perp, des_perp)))
            omega_w = float(np.clip(self.k_rot * angle, -self.omega_max, self.omega_max))

        local_r = float(radii[i])
        dev = float(np.linalg.norm(tip - path.path[i]))
        inside = dev <= max(local_r, 0.3) + self.dev_margin
        if abs(angle) < self.push_angle and inside:
            v_w = self.v_push * (1.0 - 0.5 * abs(angle) / self.push_angle)
        else:
            v_w = self.v_slow

        s_w = float(path.s[i])
        if s_w > self.state["s_last"] + 0.3:
            self.state["stuck"] = 0
            self.state["s_last"] = s_w
        else:
            self.state["stuck"] += 1
        recovering = (not self.no_recovery) and self.state["stuck"] >= self.stuck_steps
        if recovering:
            v_w = -self.v_retract
            omega_w = self.omega_max if self.state.get("recover_dir", 1) >= 0 else -self.omega_max
            if self.state["stuck"] >= self.stuck_steps + self.stuck_retract_steps:
                self.state["stuck"] = 0
                self.state["recover_dir"] = -self.state.get("recover_dir", 1)

        r_min_c, _ = self._min_radius_ahead(path, radii, i, self.cath_lookahead_mm)
        l_w, l_c = float(ins[0]), float(ins[1])
        delta = l_w - l_c
        narrow = r_min_c < self.r_cath_hard + self.cath_margin
        if narrow:
            v_c = 0.0
            if delta < 0:
                v_c = -self.v_retract
        else:
            if delta < self.delta_min:
                v_c = -self.v_retract if delta < 0 else 0.0
            elif delta > self.delta_max:
                v_c = self.v_cath_max
            else:
                v_c = float(np.clip(
                    v_w - self.kp_follow * (delta - self.delta_ref),
                    -self.v_retract, self.v_cath_max))
        if v_c > 0:
            v_c = min(v_c, max(0.0, v_w - 1.0))

        action = np.array([[v_w, omega_w], [v_c, 0.0]], dtype=float)
        return action, {
            "phase": "steer", "bend_err": float(angle), "align": align,
            "dev": dev, "local_r": local_r, "recovering": bool(recovering),
            "stuck": int(self.state["stuck"]), "delta": delta, "narrow": bool(narrow),
        }


class SteerPhasePolicy:
    """steer 到分叉前 pre_s，然后做一次基端滚转，再纯推进。

    这是 G1 的核心干预：进入分叉前只改变 J 头相位，不改变任何物理参数。
    """

    name = "steer_phase"

    def __init__(self, phase_deg, pre_s_mm, omega=3.14, v_w=15.0, v_c=12.0,
                 phase_v_w=0.0, phase_v_c=0.0, lookahead_mm=10.0, steer_v_push=15.0,
                 steer_v_cath_max=12.0):
        self.pre_s_mm = pre_s_mm
        self.steer = SteerPolicy(v_push=steer_v_push, v_cath_max=steer_v_cath_max,
                                 no_recovery=True, lookahead_mm=lookahead_mm)
        self.phase = PhasePolicy(phase_deg, phase_at="pre_s", pre_s_mm=pre_s_mm,
                                 omega=omega, v_w=v_w, v_c=v_c,
                                 phase_v_w=phase_v_w, phase_v_c=phase_v_c)

    def act(self, ctx):
        if not getattr(self.phase, "_rotated", False) and ctx["path_s"] < self.pre_s_mm:
            act, tag = self.steer.act(ctx)
            tag = dict(tag)
            tag["policy_stage"] = "steer_approach"
            return act, tag
        act, tag = self.phase.act(ctx)
        tag = dict(tag)
        tag["policy_stage"] = "phase_then_push"
        return act, tag


class PhaseSteerPolicy:
    """steer -> 在 pre_s 做一次滚转 -> 纯推进 hold_steps -> 继续 steer。"""

    name = "phase_steer"

    def __init__(self, phase_deg, pre_s_mm, hold_steps=5, omega=3.14,
                 v_w=15.0, v_c=12.0, phase_v_w=0.0, phase_v_c=0.0,
                 lookahead_mm=10.0, steer_v_push=15.0, steer_v_cath_max=12.0):
        self.pre_s_mm = float(pre_s_mm)
        self.hold_steps = int(hold_steps)
        self.steer = SteerPolicy(v_push=steer_v_push, v_cath_max=steer_v_cath_max,
                                 no_recovery=True, lookahead_mm=lookahead_mm)
        self.phase = PhasePolicy(phase_deg, phase_at="pre_s", pre_s_mm=pre_s_mm,
                                 omega=omega, v_w=v_w, v_c=v_c,
                                 phase_v_w=phase_v_w, phase_v_c=phase_v_c)
        self.stage = "approach"
        self.hold = 0
        self.v_w = v_w
        self.v_c = v_c

    def act(self, ctx):
        if self.stage == "approach":
            if ctx["path_s"] < self.pre_s_mm:
                act, tag = self.steer.act(ctx)
                tag = dict(tag)
                tag["policy_stage"] = "steer_approach"
                return act, tag
            self.stage = "rotate"
        if self.stage == "rotate":
            act, tag = self.phase.act(ctx)
            tag = dict(tag)
            tag["policy_stage"] = "rotate"
            if tag.get("phase") != "rotate":
                self.stage = "hold"
            return act, tag
        if self.stage == "hold":
            self.hold += 1
            if self.hold >= self.hold_steps:
                self.stage = "steer_resume"
            return (np.array([[self.v_w, 0.0], [self.v_c, 0.0]], dtype=float),
                    {"policy_stage": "hold_push", "hold": self.hold})
        act, tag = self.steer.act(ctx)
        tag = dict(tag)
        tag["policy_stage"] = "steer_resume"
        return act, tag


class MultiStagePolicy:
    """按参考路径弧长触发的多段“滚转 + 保持推进”策略，段间继续 steer。"""

    name = "multi_stage"

    def __init__(self, stages, hold_steps=6, omega=3.14, v_w=15.0, v_c=12.0,
                 phase_v_w=0.0, phase_v_c=0.0, lookahead_mm=10.0,
                 steer_v_push=15.0):
        self.stages = [dict(s=float(x["s"]), phase_deg=float(x["phase_deg"]))
                       for x in stages]
        self.stages.sort(key=lambda x: x["s"])
        self.hold_steps = int(hold_steps)
        self.omega = float(omega)
        self.v_w = float(v_w)
        self.v_c = float(v_c)
        self.phase_v_w = float(phase_v_w)
        self.phase_v_c = float(phase_v_c)
        self.steer = SteerPolicy(v_push=steer_v_push, v_cath_max=v_c,
                                 no_recovery=True, lookahead_mm=lookahead_mm)
        self.idx = 0
        self.state = "steer"
        self.k = 0
        self.h = 0
        self.sign = 1.0
        self.n_rot = 0

    def act(self, ctx):
        if self.state == "steer":
            if (self.idx < len(self.stages)
                    and ctx["path_s"] >= self.stages[self.idx]["s"]):
                ph = math.radians(self.stages[self.idx]["phase_deg"])
                self.sign = 1.0 if ph >= 0 else -1.0
                self.n_rot = int(round(abs(ph) / (self.omega * EFFECTIVE_DURATION)))
                self.k = 0
                self.state = "rotate"
            else:
                act, tag = self.steer.act(ctx)
                tag = dict(tag)
                tag["policy_stage"] = "steer"
                tag["stage_idx"] = self.idx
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
            if self.h < self.hold_steps:
                self.h += 1
                return (np.array([[self.v_w, 0.0], [self.v_c, 0.0]], dtype=float),
                        {"policy_stage": "hold", "stage_idx": self.idx,
                         "hold": self.h})
            self.idx += 1
            self.state = "steer"
        act, tag = self.steer.act(ctx)
        tag = dict(tag)
        tag["policy_stage"] = "steer"
        tag["stage_idx"] = self.idx
        return act, tag


class ReplayPolicy:
    name = "replay"

    def __init__(self, actions):
        self.actions = np.asarray(actions, dtype=float)

    def act(self, ctx):
        k = min(ctx["step"], len(self.actions) - 1)
        return self.actions[k].copy(), {"phase": "replay"}


def build_policy(args, path=None, bindex=None):
    ctrl = getattr(args, "controller", "C0")
    if ctrl in ("C1", "C2", "C3"):
        return StagedController(
            json.loads(args.stages), mode=ctrl, path=path, bindex=bindex,
            hold_steps=args.hold_steps, v_w=args.v_w, v_c=args.v_c,
            phase_v_w=args.phase_v_w, lookahead_mm=args.lookahead_mm,
            guard_slow=args.guard_slow,
            guard_stall_steps=args.guard_stall_steps,
            guard_stop_steps=args.guard_stop_steps,
            guard_from_s=args.guard_from_s,
            max_overfeed_mm=args.max_overfeed_mm,
            rec_retract_v=args.rec_retract_v,
            rec_retract_max=args.rec_retract_max,
            rec_roll_deg=args.rec_roll_deg,
            rec_probe_v=args.rec_probe_v,
            rec_probe_steps=args.rec_probe_steps,
            rec_max_attempts=args.rec_max_attempts,
            rec_continue_after_accept=args.rec_continue)
    if args.policy == "fixed":
        return FixedPolicy([[args.v_w, 0.0], [args.v_c, 0.0]])
    if args.policy == "phase":
        return PhasePolicy(
            args.phase_deg, phase_at=args.phase_at, pre_s_mm=args.pre_s_mm,
            omega=args.omega, v_w=args.v_w, v_c=args.v_c,
            phase_v_w=args.phase_v_w, phase_v_c=args.phase_v_c)
    if args.policy == "steer":
        return SteerPolicy(
            v_push=args.v_w, v_cath_max=args.v_c, no_recovery=not args.recover,
            lookahead_mm=args.lookahead_mm)
    if args.policy == "steer_phase":
        return SteerPhasePolicy(
            args.phase_deg, args.pre_s_mm, omega=args.omega,
            v_w=args.v_w, v_c=args.v_c,
            phase_v_w=args.phase_v_w, phase_v_c=args.phase_v_c,
            lookahead_mm=args.lookahead_mm,
            steer_v_push=args.steer_v_push)
    if args.policy == "multi_stage":
        return MultiStagePolicy(
            json.loads(args.stages), hold_steps=args.hold_steps,
            omega=args.omega, v_w=args.v_w, v_c=args.v_c,
            phase_v_w=args.phase_v_w, phase_v_c=args.phase_v_c,
            lookahead_mm=args.lookahead_mm,
            steer_v_push=args.steer_v_push)
    if args.policy == "phase_steer":
        return PhaseSteerPolicy(
            args.phase_deg, args.pre_s_mm, hold_steps=args.hold_steps,
            omega=args.omega, v_w=args.v_w, v_c=args.v_c,
            phase_v_w=args.phase_v_w, phase_v_c=args.phase_v_c,
            lookahead_mm=args.lookahead_mm,
            steer_v_push=args.steer_v_push)
    if args.policy == "replay":
        z = json.load(open(args.replay, encoding="utf-8"))
        return ReplayPolicy(z["actions_executed"] if "actions_executed" in z else z)
    raise ValueError(args.policy)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--case-id", required=True)
    p.add_argument("--impl", choices=["nonmp", "mp"], default="nonmp")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--steps", type=int, default=55)
    p.add_argument("--policy",
                   choices=["fixed", "phase", "steer", "steer_phase",
                            "phase_steer", "multi_stage", "replay"],
                   default="fixed")
    p.add_argument("--steer-v-push", type=float, default=15.0)
    p.add_argument("--hold-steps", type=int, default=5)
    p.add_argument("--stages", default="[]",
                   help='JSON: [{"s":76,"phase_deg":-135},{"s":91,"phase_deg":-90}]')
    p.add_argument("--v-w", type=float, default=10.0)
    p.add_argument("--v-c", type=float, default=0.0)
    p.add_argument("--phase-deg", type=float, default=0.0)
    p.add_argument("--phase-at", choices=["start", "pre_s"], default="start")
    p.add_argument("--pre-s-mm", type=float, default=60.0)
    p.add_argument("--phase-v-w", type=float, default=0.0)
    p.add_argument("--phase-v-c", type=float, default=0.0)
    p.add_argument("--omega", type=float, default=3.14)
    p.add_argument("--lookahead-mm", type=float, default=10.0)
    p.add_argument("--recover", action="store_true")
    p.add_argument("--replay", default="")
    p.add_argument("--stop-s-mm", type=float, default=75.0)
    p.add_argument("--stop-on-branch", default="",
                   help="逗号分隔的分支名；actual 首次落在其中即停止（调试用）")
    p.add_argument("--step-timeout", type=float, default=600.0)
    p.add_argument("--wall-min", type=float, default=60.0)
    p.add_argument("--out-dir", default=os.path.join(_HERE, "trajectories"))
    p.add_argument("--no-internals", action="store_true")
    p.add_argument("--markers", action="store_true",
                   help="每个外层 step 前打印 [MARK]，用于把 SOFA 警告定位到 step")
    p.add_argument("--controller", choices=["C0", "C1", "C2", "C3"],
                   default="C0")
    p.add_argument("--guard-slow", type=float, default=3.0)
    p.add_argument("--guard-stall-steps", type=int, default=10)
    p.add_argument("--guard-stop-steps", type=int, default=24)
    p.add_argument("--guard-from-s", type=float, default=85.0)
    p.add_argument("--max-overfeed-mm", type=float, default=25.0)
    p.add_argument("--rec-retract-v", type=float, default=-6.0)
    p.add_argument("--rec-retract-max", type=int, default=6)
    p.add_argument("--rec-roll-deg", type=float, default=90.0)
    p.add_argument("--rec-probe-v", type=float, default=4.0)
    p.add_argument("--rec-probe-steps", type=int, default=6)
    p.add_argument("--rec-max-attempts", type=int, default=2)
    p.add_argument("--rec-continue", action="store_true",
                   help="D4: 接受 51 后继续向 116/65/37 导航，而不是停止")
    args = p.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    inter = L.make_runner(args.impl, step_timeout=args.step_timeout)
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    t0 = time.time()
    L.reset_episode(inter, args.seed)
    reset_wall = time.time() - t0

    vidx = L.VesselIndex(inter.vessel_tree)
    with_internals = (args.impl == "nonmp") and (not args.no_internals)

    state = L.read_state(inter, with_internals=with_internals)
    tip, d_tip, bend, axis = L.tip_frame(state["dof"])
    s0, i0, dpath0, _ = path.project(tip)
    tan, nor, bin_ = path.frame(i0)
    rot0 = state["rot"].copy()
    ins0 = state["ins"].copy()

    lcp = L.lcp_info(inter.simulation) if with_internals else {}
    n_substeps = int(DURATION / inter.simulation.dt_simulation) if args.impl == "nonmp" else None

    records = []
    arrays = {
        "dof": [state["dof"]], "vel": [state["vel"]], "ins": [state["ins"]],
        "rot": [state["rot"]], "tip": [tip], "dir": [d_tip],
        "act_req": [], "act_exec": [], "contacts_point": [], "contacts_line": [],
        "path_s": [s0], "path_dist": [dpath0], "actual": [], "branch_state": [],
        "d155": [], "d156": [], "d48": [], "d49": [], "d51": [], "d116": [], "d65": [], "d37": [],
    }
    prev_actual = None

    def catheter_tip(dof, ins):
        if float(ins[1]) <= 1e-9:
            return None, None
        seg = np.linalg.norm(np.diff(dof[:, :3], axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        target = float(ins[0] - ins[1])
        j = int(np.searchsorted(cum, max(target, 0.0), side="left"))
        j = int(np.clip(j, 1, len(dof) - 1))
        d = dof[j] - dof[j + 1] if j + 1 < len(dof) else dof[j] - dof[j - 1]
        n = float(np.linalg.norm(d))
        return dof[j], (d / n if n > 1e-9 else np.zeros(3))

    def observe(step):
        nonlocal prev_actual
        st = L.read_state(inter, with_internals=with_internals)
        tp, dd, bd, ax = L.tip_frame(st["dof"])
        sv, iv, pd, _ = path.project(tp)
        tn, nm, bn = path.frame(iv)
        actual, bstate, ad, aalign, local_r = vidx.identify(tp, dd, prev_actual)
        d = {nm: vidx.branch_distance(tp, nm)[0] for nm in
             ["brain_branch_155", "brain_branch_156", "brain_branch_48",
              "brain_branch_49", "brain_branch_51", "brain_branch_116",
              "brain_branch_65", "brain_branch_37"]}
        return st, tp, dd, bd, ax, sv, iv, pd, tn, nm, bn, actual, bstate, ad, aalign, local_r, d

    (state, tip, d_tip, bend, axis, s_cur, i_cur, dpath, tan, nor, bin_,
     actual, bstate, adist, aalign, local_r, dbr) = observe(-1)
    prev_actual = actual if actual != "junction" else None

    init_rec = {
        "kind": "initial", "step": -1, "impl": args.impl, "seed": args.seed,
        "rot0": rot0.tolist(), "ins0": ins0.tolist(),
        "tip": tip.tolist(), "dir": d_tip.tolist(),
        "bend_deg": float(math.degrees(bend)),
        "bend_phase_rad": L.bend_phase(d_tip, axis),
        "path_s": s_cur, "path_dist": dpath, "actual": actual, "branch_state": bstate,
        "lcp": lcp, "substeps_per_env_step": n_substeps,
        "index_first_node": state.get("index_first_node"),
        "reset_wall_s": reset_wall,
    }

    stopped_by = "max_steps"
    sim_error = False
    error_reason = None
    bindex = EC.BranchIndex(EC.load_branches(), path)
    policy = build_policy(args, path, bindex)
    stop_branches = {b.strip() for b in args.stop_on_branch.split(",") if b.strip()}
    prev_tip = np.asarray(tip, dtype=float).copy()

    for step in range(args.steps):
        if time.time() - t0 > args.wall_min * 60.0:
            stopped_by = "wall_clock"
            break
        move_vec = np.asarray(tip, dtype=float) - prev_tip
        mn = float(np.linalg.norm(move_vec))
        move_dir = move_vec / mn if mn > 1e-9 else np.zeros(3)
        # 记录“本步动作执行前”的尖端位置，供下一步计算实际位移方向。
        prev_tip = np.asarray(tip, dtype=float).copy()
        ctx = Ctx(
            step=step, tip=tip, dir=d_tip, axis=axis, ins=state["ins"],
            rot=state["rot"], path=path, path_idx=i_cur, path_s=s_cur,
            path_radii=np.asarray(inter.target.path_radii, dtype=float),
            dof=state["dof"], actual=actual, branch_state=bstate,
            move_dir=move_dir,
        )
        act_req, tag = policy.act(ctx)
        act_req = np.asarray(act_req, dtype=float).reshape(2, 2)
        if args.markers:
            print(f"[MARK] case={args.case_id} step={step} s={s_cur:.3f} "
                  f"actual={actual} ins=({state['ins'][0]:.2f},{state['ins'][1]:.2f})",
                  flush=True)
        try:
            inter.step(act_req)
        except Exception as exc:  # noqa: BLE001
            sim_error = True
            error_reason = f"exception:{type(exc).__name__}:{exc}"
            stopped_by = "exception"
            break
        act_exec = np.asarray(getattr(inter, "last_action", act_req), dtype=float).reshape(2, 2)

        # MP 超时/worker 失败后属性会被置 None；必须在读取几何之前拦截，
        # 避免把旧状态或默认值当成有效一步。
        if bool(getattr(inter.simulation, "simulation_error", False)) or (
                inter.simulation.dof_positions is None):
            sim_error = True
            error_reason = getattr(inter.simulation, "_error_reason",
                                   "simulation_error")
            stopped_by = "sim_error"
            arrays["act_req"].append(act_req)
            arrays["act_exec"].append(act_exec)
            break

        (state, tip, d_tip, bend, axis, s_cur, i_cur, dpath, tan, nor, bin_,
         actual, bstate, adist, aalign, local_r, dbr) = observe(step)

        if state["sim_error"] or state["dof"] is None or state["ins"] is None:
            sim_error = True
            error_reason = state.get("error_reason") or "simulation_error"
            stopped_by = "sim_error"
            arrays["act_req"].append(act_req)
            arrays["act_exec"].append(act_exec)
            break
        if not np.all(np.isfinite(state["dof"])):
            sim_error = True
            error_reason = "nan_in_dof"
            stopped_by = "nan"
            break

        cp, cl = L.contact_counts(inter.simulation) if with_internals else (-1, -1)
        prev_arr_tip = arrays["tip"][-1]
        move_vec = tip - prev_arr_tip
        move_dist = float(np.linalg.norm(move_vec))
        ctip, cdir = catheter_tip(state["dof"], state["ins"])
        if ctip is not None:
            cname, cd, cidx, cr = vidx.nearest(ctip)
        else:
            cname, cd, cr = None, None, None
        rec = {
            "kind": "step", "step": step,
            "action_req": act_req.tolist(), "action_exec": act_exec.tolist(),
            "ins": state["ins"].tolist(), "rot": state["rot"].tolist(),
            "ins_delta": (state["ins"] - arrays["ins"][-1]).tolist(),
            "rot_delta": (state["rot"] - arrays["rot"][-1]).tolist(),
            "tip": tip.tolist(), "dir": d_tip.tolist(),
            "move_vec": move_vec.tolist(), "move_dist": move_dist,
            "bend_deg": float(math.degrees(bend)),
            "bend_phase_rad": L.bend_phase(d_tip, axis),
            "path_s": s_cur, "path_frac": s_cur / path.length,
            "path_dist": dpath, "path_idx": int(i_cur),
            "actual": actual, "branch_state": bstate,
            "actual_d": float(adist), "actual_align": float(aalign),
            "local_r": float(local_r),
            "d_branches": dbr,
            "contacts_point": cp, "contacts_line": cl,
            "catheter_tip": ctip.tolist() if ctip is not None else None,
            "catheter_dir": cdir.tolist() if cdir is not None else None,
            "catheter_nearest_branch": cname,
            "catheter_nearest_d": cd,
            "catheter_local_r": cr,
            "policy_tag": tag,
        }
        records.append(rec)

        arrays["dof"].append(state["dof"])
        arrays["vel"].append(state["vel"])
        arrays["ins"].append(state["ins"])
        arrays["rot"].append(state["rot"])
        arrays["tip"].append(tip)
        arrays["dir"].append(d_tip)
        arrays["act_req"].append(act_req)
        arrays["act_exec"].append(act_exec)
        arrays["contacts_point"].append(cp)
        arrays["contacts_line"].append(cl)
        arrays["path_s"].append(s_cur)
        arrays["path_dist"].append(dpath)
        arrays["actual"].append(actual)
        arrays["branch_state"].append(bstate)
        for k, nm in [("d155", "brain_branch_155"), ("d156", "brain_branch_156"),
                      ("d48", "brain_branch_48"), ("d49", "brain_branch_49"),
                      ("d51", "brain_branch_51"), ("d116", "brain_branch_116"),
                      ("d65", "brain_branch_65"), ("d37", "brain_branch_37")]:
            arrays[k].append(dbr[nm])

        if actual not in ("junction", None):
            prev_actual = actual

        if s_cur >= args.stop_s_mm:
            stopped_by = "stop_s"
            break
        if stop_branches and actual in stop_branches:
            stopped_by = "stop_branch"
            break
        if getattr(policy, "stop_requested", False):
            stopped_by = "policy_stop"
            break

    # 保存
    out_json = os.path.join(args.out_dir, f"{args.case_id}.json")
    meta = {
        "case_id": args.case_id, "impl": args.impl, "seed": args.seed,
        "policy": args.policy, "controller": getattr(args, "controller", "C0"),
        "stop_reason": getattr(policy, "stop_reason", ""),
        "args": vars(args),
        "steps_requested": args.steps, "steps_run": len(records),
        "stopped_by": stopped_by, "sim_error": sim_error,
        "error_reason": error_reason, "wall_s": time.time() - t0,
        "initial": init_rec,
        "path_length_mm": path.length,
        "branch_intervals": vidx.path_label_intervals(path.path, path.s)[1],
        "lcp": lcp,
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(L.jsonable({**meta, "records": records}), f,
                  ensure_ascii=False, indent=1)

    npz = {
        "dof": np.asarray(arrays["dof"]),
        "ins": np.asarray(arrays["ins"]),
        "rot": np.asarray(arrays["rot"]),
        "tip": np.asarray(arrays["tip"]),
        "dir": np.asarray(arrays["dir"]),
        "actions_requested": np.asarray(arrays["act_req"]) if arrays["act_req"] else np.zeros((0, 2, 2)),
        "actions_executed": np.asarray(arrays["act_exec"]) if arrays["act_exec"] else np.zeros((0, 2, 2)),
        "contacts_point": np.asarray(arrays["contacts_point"]),
        "contacts_line": np.asarray(arrays["contacts_line"]),
        "path_s": np.asarray(arrays["path_s"]),
        "path_dist": np.asarray(arrays["path_dist"]),
        "actual": np.asarray(arrays["actual"], dtype=object),
        "branch_state": np.asarray(arrays["branch_state"], dtype=object),
    }
    if arrays["vel"][0] is not None and all(v is not None for v in arrays["vel"]):
        npz["vel"] = np.asarray(arrays["vel"])
    for k in ("d155", "d156", "d48", "d49", "d51", "d116", "d65", "d37"):
        npz[k] = np.asarray(arrays[k])
    np.savez_compressed(os.path.join(args.out_dir, f"{args.case_id}.npz"), **npz)

    print(json.dumps({
        "case_id": args.case_id, "impl": args.impl, "steps": len(records),
        "stopped_by": stopped_by, "sim_error": sim_error,
        "final_s": records[-1]["path_s"] if records else s_cur,
        "final_actual": records[-1]["actual"] if records else actual,
        "final_d156": records[-1]["d_branches"]["brain_branch_156"] if records else None,
        "wall_s": round(time.time() - t0, 1),
    }, ensure_ascii=False), flush=True)

    try:
        inter.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
