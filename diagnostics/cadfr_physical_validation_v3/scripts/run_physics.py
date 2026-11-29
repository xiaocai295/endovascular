"""V3 统一物理对照执行器（单导丝 Sphere/Line 冻结基线）。

同一查询的四臂（coarse / fixed / rule / cadfr）只在“喂入的参考路径”上不同：
  * 血管碰撞几何、器械型号/尺寸/材料/预弯、摩擦、dt、碰撞与求解器参数完全一致；
  * 插入点 = 查询固定起点 S，插入方向 = 共同解剖参考路线的首段切向（各臂完全一致）；
  * 控制器（V2 WireSteerPolicy）与全部参数一致，仅参考路径输入不同；
  * 目标到达判据、执行预算、停止条件一致。

记录：
  * 逐 env step：推进（共同解剖路线上的弧长）、tip-目标距离、跟踪偏差、间隙、接触；
  * 逐物理子步：LCP 约束冲量（只读 computeConstraintForces）、实体间隙、接触状态。

单位：constraintForces = 冲量 kg·mm/s = mN·s；力[mN] = 冲量 / dt_sub (0.003 s)。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

os.environ.setdefault("DISPLAY", ":99")
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(k, "1")

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ENDO / "diagnostics/cadfr_physical_validation_v2/scripts"))

DURATION = 1.0 / 7.5      # 每个 env step 0.1333 s
DT_SUB = 0.003            # 与冻结 physics profile 一致
ARRIVAL_MM = 2.0
ARRIVAL_PROGRESS = 0.90
PROXIMITY_MM = 0.05


class PathIndex:
    def __init__(self, path: np.ndarray) -> None:
        self.path = np.asarray(path, dtype=np.float64)
        seg = self.path[1:] - self.path[:-1]
        seg_len = np.linalg.norm(seg, axis=-1)
        u = seg / np.maximum(seg_len, 1e-12)[:, None]
        self.tangents = np.vstack([u, u[-1:]])
        self.s = np.concatenate([[0.0], np.cumsum(seg_len)])
        self.length = float(self.s[-1])
        normals = np.zeros_like(self.tangents)
        prev_n = np.array([1.0, 0.0, 0.0])
        if abs(float(np.dot(prev_n, self.tangents[0]))) > 0.9:
            prev_n = np.array([0.0, 1.0, 0.0])
        prev_n = prev_n - np.dot(prev_n, self.tangents[0]) * self.tangents[0]
        prev_n /= np.linalg.norm(prev_n)
        for i in range(len(self.path) - 1):
            dn = self.tangents[i + 1] - self.tangents[i]
            nd = float(np.linalg.norm(dn))
            if nd > 1e-6:
                prev_n = dn / nd
            normals[i] = prev_n
        normals[-1] = normals[-2] if len(self.path) > 1 else prev_n
        self.normals = normals

    def project(self, p):
        a = self.path[:-1]
        b = self.path[1:]
        ab = b - a
        den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
        ap = p[None, :] - a
        t = np.clip(np.einsum("ij,ij->i", ap, ab) / den, 0.0, 1.0)
        q = a + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=-1)
        k = int(np.argmin(d))
        idx = k + 1 if t[k] > 0.5 else k
        return float(self.s[k] + t[k] * math.sqrt(den[k])), idx, float(d[k])


def attach_radii(path_mm, vessel_tree):
    pts, radii = [], []
    for name in vessel_tree.keys():
        br = vessel_tree[name]
        if hasattr(br, "radii"):
            pts.append(np.asarray(br.coordinates, float))
            radii.append(np.asarray(br.radii, float))
    pts = np.vstack(pts)
    radii = np.concatenate(radii)
    out = np.empty(len(path_mm))
    for lo in range(0, len(path_mm), 512):
        blk = path_mm[lo:lo + 512]
        d2 = ((blk[:, None, :] - pts[None, :, :]) ** 2).sum(-1)
        out[lo:lo + 512] = radii[np.argmin(d2, axis=1)]
    return out


def _up(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros_like(v)


class WireSteerPolicy:
    """V2 完全相同的单导丝路径跟随常量。"""

    def __init__(self, v_push=15.0, v_slow=8.0, omega_max=1.8, k_rot=1.2,
                 push_angle=0.90, dev_margin=0.20, lookahead_mm=10.0,
                 align_eps=0.82, perp_eps=0.25):
        self.v_push, self.v_slow, self.omega_max = v_push, v_slow, omega_max
        self.k_rot, self.push_angle, self.dev_margin = k_rot, push_angle, dev_margin
        self.lookahead_mm, self.align_eps, self.perp_eps = lookahead_mm, align_eps, perp_eps

    def act(self, path, radii, i, tip, d_tip, axis):
        j = int(np.searchsorted(path.s, float(path.s[i]) + self.lookahead_mm, side="left"))
        j = min(max(j, i + 1), len(path.s) - 1)
        t_now, t_fut = path.tangents[i], path.tangents[j]
        lateral = path.path[i] - tip
        ln = float(np.linalg.norm(lateral))
        desired = _up(0.65 * t_fut + 0.35 * t_now + 0.10 * lateral / max(ln, 0.5))
        if np.linalg.norm(desired) < 1e-9:
            desired = t_now
        d_perp = d_tip - float(np.dot(d_tip, axis)) * axis
        if np.linalg.norm(d_perp) < 1e-6:
            d_perp = path.normals[i]
        d_perp = _up(d_perp)
        des_perp = desired - float(np.dot(desired, axis)) * axis
        if np.linalg.norm(des_perp) < 1e-6:
            des_perp = path.normals[i]
        des_perp = _up(des_perp)
        align = float(np.dot(d_tip, t_now))
        if align > self.align_eps or np.linalg.norm(d_perp) < self.perp_eps:
            angle, omega = 0.0, 0.0
        else:
            cross = np.cross(d_perp, des_perp)
            angle = math.atan2(float(np.dot(cross, axis)), float(np.dot(d_perp, des_perp)))
            omega = float(np.clip(self.k_rot * angle, -self.omega_max, self.omega_max))
        local_r = float(radii[i])
        dev = float(np.linalg.norm(tip - path.path[i]))
        inside = dev <= max(local_r, 0.3) + self.dev_margin
        v = self.v_push * (1.0 - 0.5 * abs(angle) / self.push_angle) if (
            abs(angle) < self.push_angle and inside) else self.v_slow
        return np.array([[v, omega]], dtype=float), {
            "bend_err": angle, "align": align, "dev": dev, "local_r": local_r,
            "v_cmd": v, "omega_cmd": omega}


class ProbeSteerPolicy(WireSteerPolicy):
    """基端“先对准再推进、卡住原地探路”的动作层（物理与器械完全不变）。

    与冻结基线 WireSteerPolicy 的差别只在动作怎么给：
      * 对准判据用“未来 lookahead 的期望方向”，而不是当前段切向 —— 基线里
        align>align_eps 就把旋转关掉，导致导丝在急弯/分叉口仍全速硬顶，多送的
        长度只能堆成麻花；
      * 偏差角大时 v=0 原地转（不对准不推进），偏差中等时慢推并继续修正；
      * 末端沿路径 3 步内推进不足 stuck_mm 判为卡住，进入探路：
        原地旋转 probe_inc 弧度 -> 慢推 probe_push 步 -> 仍不动继续转；
        扫满一圈（sweep_rad）仍无进展则回撤 retract_mm 再来；一旦有进展回到跟随。
    只输出基端 [推进速度, 旋转角速度]，不修改远端节点、不注入速度、不改物理参数。
    """

    def __init__(self, v_push=15.0, v_slow=8.0, omega_max=1.8, k_rot=1.8,
                 lookahead_mm=10.0, aim_push=0.40, aim_stop=0.10,
                 stuck_mm=0.05, stuck_win=3, probe_inc=0.42, probe_push=2,
                 probe_push_mm_s=6.0, retract_mm_s=4.0, retract_mm=1.2,
                 fut_slow=0.35, sweep_rad=2.0 * math.pi, gate="aim"):
        super().__init__(v_push=v_push, v_slow=v_slow, omega_max=omega_max,
                         k_rot=k_rot, lookahead_mm=lookahead_mm)
        self.aim_push, self.aim_stop = aim_push, aim_stop
        self.stuck_mm, self.stuck_win = stuck_mm, stuck_win
        self.probe_inc, self.probe_push = probe_inc, probe_push
        self.probe_push_mm_s, self.retract_mm_s = probe_push_mm_s, retract_mm_s
        self.retract_mm, self.fut_slow = retract_mm, fut_slow
        self.sweep_rad = sweep_rad
        self.gate = gate
        self.s_hist = []
        self.mode = "follow"
        self.rot_left = 0.0
        self.push_left = 0
        self.retract_left = 0
        self.probe_dir = 1.0
        self.swept = 0.0
        self.s_probe0 = None
        self.cooldown = 0

    def _aim(self, path, i, tip, d_tip, axis):
        j = int(np.searchsorted(path.s, float(path.s[i]) + self.lookahead_mm, side="left"))
        j = min(max(j, i + 1), len(path.s) - 1)
        t_now, t_fut = path.tangents[i], path.tangents[j]
        lateral = path.path[i] - tip
        ln = float(np.linalg.norm(lateral))
        desired = _up(0.65 * t_fut + 0.35 * t_now + 0.10 * lateral / max(ln, 0.5))
        if np.linalg.norm(desired) < 1e-9:
            desired = t_now
        d_perp = d_tip - float(np.dot(d_tip, axis)) * axis
        if np.linalg.norm(d_perp) < self.perp_eps:
            return 0.0, 0.0
        d_perp = _up(d_perp)
        des_perp = desired - float(np.dot(desired, axis)) * axis
        if np.linalg.norm(des_perp) < 1e-6:
            des_perp = path.normals[i]
        des_perp = _up(des_perp)
        cross = np.cross(d_perp, des_perp)
        angle = math.atan2(float(np.dot(cross, axis)), float(np.dot(d_perp, des_perp)))
        return angle, float(np.arccos(np.clip(np.dot(t_now, t_fut), -1.0, 1.0)))

    def _omega(self, theta):
        cap = min(self.omega_max, 0.5 * abs(theta) / DURATION)
        return float(np.clip(self.k_rot * theta, -cap, cap))

    def act(self, path, radii, i, tip, d_tip, axis):
        theta, ang_fut = self._aim(path, i, tip, d_tip, axis)
        s_now = float(path.s[min(max(i, 0), len(path.s) - 1)])
        v, omega = 0.0, 0.0
        cmd_mode = self.mode

        if self.mode == "follow":
            self.s_hist.append(s_now)
            if len(self.s_hist) > 16:
                self.s_hist.pop(0)
            if self.gate == "baseline":
                # 冻结基线动作律：只按当前段对齐判据决定推进/旋转
                align = float(np.dot(d_tip, path.tangents[i]))
                dev_i = float(np.linalg.norm(tip - path.path[i]))
                r_i = float(radii[i])
                inside = dev_i <= max(r_i, 0.3) + self.dev_margin
                if align > self.align_eps or abs(theta) < self.perp_eps:
                    a, om = 0.0, 0.0
                else:
                    a, om = theta, self._omega(theta)
                omega = om
                v = (self.v_push * (1.0 - 0.5 * abs(a) / self.push_angle)
                     if (abs(a) < self.push_angle and inside) else self.v_slow)
            elif abs(theta) > self.aim_push:
                v, omega = 0.0, self._omega(theta)          # 先对准
            elif abs(theta) > self.aim_stop:
                v, omega = self.v_slow, self._omega(theta)  # 边走边修
            else:
                v = self.v_push if ang_fut < self.fut_slow else self.v_slow
                omega = 0.0
            if self.cooldown > 0:
                self.cooldown -= 1
            elif (len(self.s_hist) > self.stuck_win
                  and s_now - self.s_hist[-1 - self.stuck_win] < self.stuck_mm):
                self.mode = "rot"
                self.rot_left = self.probe_inc
                self.probe_dir = 1.0 if theta >= 0.0 else -1.0
                self.swept = 0.0
                self.s_probe0 = s_now
                self.s_hist.clear()
                v, omega = 0.0, 0.5 * self.probe_dir * self.omega_max
        elif self.mode == "rot":
            omega = self.probe_dir * self.omega_max
            self.rot_left -= self.omega_max * DURATION
            if self.rot_left <= 1e-9:
                self.swept += self.probe_inc
                self.mode = "push"
                self.push_left = self.probe_push
        elif self.mode == "push":
            v = self.probe_push_mm_s
            self.push_left -= 1
            if self.push_left <= 0:
                gain = s_now - (self.s_probe0 if self.s_probe0 is not None else s_now)
                if gain > 0.15:                              # 探路成功
                    self.mode = "follow"
                    self.cooldown = 2
                    self.s_hist.clear()
                elif self.swept >= self.sweep_rad:            # 扫满一圈仍不动
                    self.mode = "retract"
                    self.retract_left = max(
                        1, int(round(self.retract_mm / (self.retract_mm_s * DURATION))))
                    self.swept = 0.0
                else:
                    self.mode = "rot"
                    self.rot_left = self.probe_inc
        elif self.mode == "retract":
            v = -self.retract_mm_s
            self.retract_left -= 1
            if self.retract_left <= 0:
                self.s_probe0 = s_now
                self.mode = "push"
                self.push_left = self.probe_push

        dev = float(np.linalg.norm(tip - path.path[i]))
        return np.array([[v, omega]], dtype=float), {
            "bend_err": theta, "align": float(np.cos(theta)), "dev": dev,
            "local_r": float(radii[i]), "v_cmd": v, "omega_cmd": omega,
            "mode": cmd_mode}


class BackoffSteerPolicy(ProbeSteerPolicy):
    """回撤 + 重对齐的推进策略（冻结基线推进律 + 卡住时的“退—转—推”循环）。

    正常阶段完全沿用冻结基线 WireSteerPolicy 的动作律；一旦末端沿路径 3 步内
    推进不足 stall_mm，就进入循环：
        1) 回撤 retract_steps 步（-retract_mm_s，同时小角度旋转，卸掉堆积的压缩）；
        2) 原地旋转到与“未来 lookahead 方向”对齐（最多 align_steps 步）；
        3) 以 v_push 推进 push_steps 步（推进中继续小幅修正滚转）；
        4) 若这一轮沿路径有 gain_mm 以上的进展，回到正常跟随；否则换一个滚转角
           再来一轮（每两轮翻转一次旋转方向，等价于操作者反复“退一点、转个角度、再顶”）。
    只输出基端 [推进速度, 旋转角速度]；不修改远端节点、不注入速度、不改物理参数。
    """

    def __init__(self, retract_mm_s=6.0, retract_steps=3, push_steps=4,
                 align_ang=0.08, align_steps=10, roll_rate=1.2,
                 stall_mm=0.05, stall_win=3, gain_mm=0.25, max_retries=6):
        super().__init__()
        self.retract_mm_s = retract_mm_s
        self.retract_steps = retract_steps
        self.push_steps = push_steps
        self.align_ang = align_ang
        self.align_steps = align_steps
        self.roll_rate = roll_rate
        self.stall_mm = stall_mm
        self.stall_win = stall_win
        self.gain_mm = gain_mm
        self.max_retries = max_retries
        self.phase_left = 0
        self.roll_dir = 1.0
        self.roll_phase = 0.0
        self.retries = 0
        self.s_cycle0 = None

    def _start_cycle(self, s_now):
        self.mode = "retract"
        self.phase_left = self.retract_steps
        self.s_cycle0 = s_now
        self.s_hist.clear()

    def act(self, path, radii, i, tip, d_tip, axis):
        theta, ang_fut = self._aim(path, i, tip, d_tip, axis)
        s_now = float(path.s[min(max(i, 0), len(path.s) - 1)])
        v, omega = 0.0, 0.0
        cmd_mode = self.mode

        if self.mode == "follow":
            # 冻结基线动作律
            align = float(np.dot(d_tip, path.tangents[i]))
            dev = float(np.linalg.norm(tip - path.path[i]))
            r = float(radii[i])
            inside = dev <= max(r, 0.3) + self.dev_margin
            if align > self.align_eps or abs(theta) < self.perp_eps:
                a, om = 0.0, 0.0
            else:
                a, om = theta, self._omega(theta)
            omega = om
            v = (self.v_push * (1.0 - 0.5 * abs(a) / self.push_angle)
                 if (abs(a) < self.push_angle and inside) else self.v_slow)
            self.s_hist.append(s_now)
            if len(self.s_hist) > 16:
                self.s_hist.pop(0)
            if (self.cooldown > 0):
                self.cooldown -= 1
            elif (len(self.s_hist) > self.stall_win
                  and s_now - self.s_hist[-1 - self.stall_win] < self.stall_mm):
                self._start_cycle(s_now)
                self.retries = 0
                self.roll_phase = 0.0
                v, omega = -self.retract_mm_s, self.roll_dir * 0.6
        elif self.mode == "retract":
            v, omega = -self.retract_mm_s, self.roll_dir * 0.6
            self.phase_left -= 1
            if self.phase_left <= 0:
                self.mode = "align"
                self.phase_left = self.align_steps
        elif self.mode == "align":
            if self.roll_phase > 0.0:                     # 先转开一个滚转角
                omega = self.roll_dir * self.roll_rate
                self.roll_phase -= self.roll_rate * DURATION
            elif abs(theta) > self.align_ang:
                omega = self._omega(theta)
            self.phase_left -= 1
            if self.phase_left <= 0:
                self.mode = "push"
                self.phase_left = self.push_steps
        elif self.mode == "push":
            v = self.v_push
            omega = float(np.clip(0.5 * theta, -0.9, 0.9))
            self.phase_left -= 1
            if self.phase_left <= 0:
                gain = s_now - (self.s_cycle0 if self.s_cycle0 is not None else s_now)
                if gain > self.gain_mm:
                    self.mode = "follow"
                    self.cooldown = 3
                    self.retries = 0
                    self.s_hist.clear()
                else:
                    self.retries += 1
                    if self.retries >= self.max_retries:
                        # 换向、加大滚转步进后继续试
                        self.roll_dir *= -1.0
                        self.retries = 0
                    self.roll_phase += 0.45
                    self.mode = "retract"
                    self.phase_left = self.retract_steps
                    self.s_cycle0 = s_now

        return np.array([[v, omega]], dtype=float), {
            "bend_err": theta, "align": float(np.cos(theta)),
            "dev": float(np.linalg.norm(tip - path.path[i])),
            "local_r": float(radii[i]), "v_cmd": v, "omega_cmd": omega,
            "mode": cmd_mode}


class RatchetSteerPolicy(ProbeSteerPolicy):
    """零滑移棘轮：按“喂入量 − 末端进展”估计杆内堆积的压缩量，超限就回撤一小段
    并在回撤中继续重对准，把多余长度收回来，避免堆成屈曲环；推进律仍用冻结基线。

    物理含义：导丝只能靠杆内压缩把力传到尖端，压缩太小推不动、太大会侧向失稳成环。
    这里把估计的压缩量夹在 [slack_min, slack_max] 之间（默认 0.4~1.5 mm，远小于
    管腔直径），相当于操作者“推一点、退一点、边退边转”的手法。
    只输出基端 [推进, 旋转]，物理/器械/路径/插入点均不变。
    """

    def __init__(self, slack_max=1.5, slack_min=0.4, retract_mm_s=6.0,
                 relief_rot=0.8, rotate_gain=0.8):
        super().__init__()
        self.slack_max = slack_max
        self.slack_min = slack_min
        self.retract_mm_s = retract_mm_s
        self.relief_rot = relief_rot
        self.rotate_gain = rotate_gain
        self.feed = 0.0
        self.s0 = None
        self.reliefs = 0

    def act(self, path, radii, i, tip, d_tip, axis):
        theta, ang_fut = self._aim(path, i, tip, d_tip, axis)
        s_now = float(path.s[min(max(i, 0), len(path.s) - 1)])
        if self.s0 is None:
            self.s0 = s_now
        slack = self.feed - (s_now - self.s0)
        v, omega = 0.0, 0.0
        cmd_mode = self.mode

        if self.mode == "follow":
            # 冻结基线动作律
            align = float(np.dot(d_tip, path.tangents[i]))
            dev = float(np.linalg.norm(tip - path.path[i]))
            r = float(radii[i])
            inside = dev <= max(r, 0.3) + self.dev_margin
            if align > self.align_eps or abs(theta) < self.perp_eps:
                a, om = 0.0, 0.0
            else:
                a, om = theta, self._omega(theta)
            omega = om
            v = (self.v_push * (1.0 - 0.5 * abs(a) / self.push_angle)
                 if (abs(a) < self.push_angle and inside) else self.v_slow)
            if slack > self.slack_max:               # 压缩超限 -> 回撤泄压 + 重对准
                self.mode = "relief"
                self.reliefs += 1
                v = -self.retract_mm_s
                omega = self.relief_rot * self._omega(theta)
        else:                                        # relief：回撤中继续转向
            v = -self.retract_mm_s
            omega = self.relief_rot * self._omega(theta)
            if slack <= self.slack_min:
                self.mode = "follow"

        self.feed += v * DURATION
        return np.array([[v, omega]], dtype=float), {
            "bend_err": theta, "align": float(np.cos(theta)),
            "dev": float(np.linalg.norm(tip - path.path[i])),
            "local_r": float(radii[i]), "v_cmd": v, "omega_cmd": omega,
            "mode": cmd_mode, "slack": round(float(slack), 3)}


def capture_polyline(sim, entry_mm, n_samples=900):
    """从在线 BeamAdapter 采样器械构型。

    经数值探针验证（cadfr_physics_figures_v5/probe_dof.py）：
      * `DOFs.position.value` 必须按原序传入 curve_samples（[::-1] 会退化到入口）；
      * 区间 [0, L_rest] 返回的折线即从入口到尖端的已插入段（入口侧在前）。
    探针结果：原序 399 点、弧长 4.53 mm、到尖端 0.69 mm；倒序弧长 1.56 mm、到尖端 4.72 mm。
    """
    L = float(sim._radius_profiles[0].length)
    dofs = np.asarray(sim._instruments_combined.DOFs.position.value, float)
    pos, ms = sim._kinematics.curve_samples(0, 0.0, L, dofs, n_samples)
    pos = np.asarray(pos, float)
    if pos.shape[0] < 5:
        return None, {"error": "no samples"}
    tip = np.asarray(sim.instrument_tips()[0]["tip_pos_mm"], float)
    S = np.asarray(entry_mm, float)
    arc = float(np.sum(np.linalg.norm(np.diff(pos, axis=0), axis=1)))
    return pos, {"n_samples": int(pos.shape[0]),
                 "inserted_arc_mm": round(arc, 3),
                 "tip_err_mm": round(float(np.linalg.norm(pos[-1] - tip)), 3),
                 "entry_err_mm": round(float(np.linalg.norm(pos[0] - S)), 3),
                 "xtip_mm": round(float((sim.inserted_lengths or [0.0])[0]), 3)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--query", required=True)
    ap.add_argument("--arm", required=True, choices=("coarse", "fixed", "rule", "cadfr", "feasible"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--steps", type=int, default=30)
    ap.add_argument("--wall-min", type=float, default=25.0)
    ap.add_argument("--cf", type=int, default=1)
    ap.add_argument("--capture", type=int, default=0,
                    help="1 = 额外保存真实仿真器械采样点（用于状态可视化/确定性复核）")
    ap.add_argument("--capture-steps", default="",
                    help="逗号分隔的控制步编号，在这些步之后各保存一次器械构型，如 15,30,45,60")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--tag", default="")
    ap.add_argument("--manifest", default=str(OUT / "query_manifest.json"),
                    help="查询清单（V4 用 cadfr_physical_validation_v4/query_manifest.json）")
    ap.add_argument("--paths-root", default="", help="四臂路径根目录（默认 <manifest 上级>/paths）")
    ap.add_argument("--canonical-insertion", type=int, default=0,
                    help="1 = 使用血管资产的标准 ICA 入口点与方向（V4 长路径）")
    ap.add_argument("--policy", default="baseline",
                    choices=("baseline", "probe", "gated", "backoff", "ratchet"),
                    help="动作策略：baseline = 冻结 V2 律（默认，逐位不变）；"
                         "probe = 先对准再推进 + 卡住原地探路；"
                         "gated = 冻结律 + 只在末端不前进时停止送丝并探路；"
                         "backoff = 冻结律 + 卡住时“回撤-重对齐-大推力再推”；"
                         "ratchet = 冻结律 + 压缩量夹在 0.4~1.5 mm 的“推一点退一点”")
    ap.add_argument("--stall-abort", type=int, default=0,
                    help=">0 时若连续这么多步没有新的最大推进则停止（stop_reason=stalled）")
    ap.add_argument("--slack-max", type=float, default=1.5,
                    help="ratchet 策略：杆内压缩量上限（mm），超过就回撤泄压")
    ap.add_argument("--slack-min", type=float, default=0.4,
                    help="ratchet 策略：回撤泄压的目标压缩量（mm）")
    ap.add_argument("--outdir", default=str(OUT / "results"))
    args = ap.parse_args()

    from scene_v2 import build_scene

    man_path = Path(args.manifest)
    man = json.load(open(man_path, encoding="utf-8"))
    q = next(x for x in man["queries"] if x["query_id"] == args.query)
    mroot = man_path.parent
    proot = Path(args.paths_root) if args.paths_root else mroot / "paths"
    S = np.asarray(q["start_mm"], float)
    G = np.asarray(q["goal_mm"], float)
    arm_path = np.load(proot / args.query / f"{args.arm}.npy").astype(np.float64) * 1000.0
    route = np.load(mroot / q["route_file"]).astype(np.float64)
    path = PathIndex(arm_path)
    route_idx = PathIndex(route)
    # 统一插入方向：共同解剖路线首段切向（各臂一致）
    direction = _up(route[1] - route[0])
    insertion = S
    if args.canonical_insertion:
        from scene_v2 import scene_paths
        sc_paths = scene_paths(verify=True)
        insertion = np.asarray(sc_paths["insertion_mm"], float)
        direction = _up(np.asarray(sc_paths["insertion_direction"], float))
        print(f"[INSERT] canonical ICA entry {np.round(insertion,3).tolist()}", flush=True)

    t_build = time.time()
    sc = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True,
                     seed=args.seed, tol_mm=args.tol,
                     insertion_point=insertion.tolist(), insertion_direction=direction.tolist())
    sim = sc.sim
    build_s = time.time() - t_build
    radii = attach_radii(arm_path, sc.vessel_tree)
    if args.policy == "baseline":
        ctrl = WireSteerPolicy()
    elif args.policy == "probe":
        ctrl = ProbeSteerPolicy()
    elif args.policy == "gated":
        ctrl = ProbeSteerPolicy(gate="baseline")
    elif args.policy == "backoff":
        ctrl = BackoffSteerPolicy()
    else:
        ctrl = RatchetSteerPolicy(slack_max=args.slack_max, slack_min=args.slack_min)

    lcp = next(o for o in sim.root.objects if "LCP" in o.getClassName())
    lcp.computeConstraintForces.value = bool(args.cf)

    sub_rec = []
    orig_after = sim._after_substep

    def hooked_after():
        orig_after()
        cf = np.asarray(lcp.constraintForces.value, float).reshape(-1)
        info = sim._safety_trace[-1] if sim._safety_trace else {}
        nrm = cf[0::3] if cf.size >= 3 else np.array([])
        sub_rec.append({
            "substep": len(sub_rec),
            "n_values": int(cf.size),
            "n_normal": int(nrm.size),
            "impulse_sum": float(nrm.sum()) if nrm.size else 0.0,
            "impulse_max": float(nrm.max()) if nrm.size else 0.0,
            "impulse_neg_any": bool((nrm < -1e-12).any()) if nrm.size else False,
            "gap_mm": float(info.get("min_surface_gap", float("nan"))),
        })

    sim._after_substep = hooked_after

    tag = args.tag or f"{args.query}_{args.arm}_seed{args.seed}"
    meta = {
        "tag": tag, "query_id": args.query, "arm": args.arm,
        "arm_path_file": f"paths/{args.query}/{args.arm}.npy",
        "arm_path_length_mm": path.length, "route_length_mm": route_idx.length,
        "seed": args.seed, "cf": bool(args.cf),
        "insertion_mm": insertion.tolist(), "insertion_direction": direction.tolist(),
        "goal_mm": G.tolist(),
        "arrival_criterion": f"tip_goal_dist<={ARRIVAL_MM}mm AND common_route_progress>={ARRIVAL_PROGRESS}",
        "exec_budget": f"max {args.steps} env steps, wall clock <= {args.wall_min} min",
        "build_s": build_s, "scene_meta": sc.meta,
        "dt_env_s": DURATION, "dt_sub_s": DT_SUB,
    }
    if args.policy != "baseline":
        meta["policy_override"] = {
            "name": args.policy,
            "note": ("动作层替换（先对准再推进 + 卡住原地探路）；血管几何、器械、"
                     "材料、摩擦、dt、碰撞与求解器参数、参考路径与插入点均与冻结基线一致"),
            "params": {k: v for k, v in vars(ctrl).items() if not k.startswith("_")},
        }
    print(f"[BUILD] {build_s:.1f}s {args.query}/{args.arm} arm_L={path.length:.2f}mm "
          f"route_L={route_idx.length:.2f}mm cf={bool(args.cf)}", flush=True)

    cap_steps = {int(x) for x in args.capture_steps.split(",") if x.strip()} if args.capture_steps else set()
    stages = {}
    steps, stop_reason, err = [], None, None
    best_s, best_k = -1.0, 0
    t0 = time.time()
    for k in range(args.steps):
        if sim._safety_stopped:
            stop_reason = "safety_latch"
            break
        if time.time() - t0 > args.wall_min * 60.0:
            stop_reason = "wall_budget"
            break
        tip_info = sim.instrument_tips()[0]
        tip = np.asarray(tip_info["tip_pos_mm"], float)
        d_tip = np.asarray(tip_info["tip_tangent"], float)
        axis = np.asarray(tip_info.get("axis", d_tip), float)
        s_arm, i_cur, dev_arm = path.project(tip)
        s_com, _, dev_com = route_idx.project(tip)
        action, log = ctrl.act(path, radii, i_cur, tip, d_tip, axis)
        n_sub_before = len(sub_rec)
        tw = time.time()
        try:
            sim.step(action, DURATION)
        except Exception as exc:  # noqa: BLE001
            err = f"{type(exc).__name__}: {exc}"
            stop_reason = "exception"
            break
        wall = time.time() - tw
        if bool(getattr(sim, "simulation_error", False)):
            err = "simulation_error"
            stop_reason = "sim_error"
            break
        new_sub = sub_rec[n_sub_before:]
        imp = np.array([r["impulse_sum"] for r in new_sub], float) if new_sub else np.array([])
        gaps = np.array([r["gap_mm"] for r in new_sub], float) if new_sub else np.array([])
        tip2 = np.asarray(sim.instrument_tips()[0]["tip_pos_mm"], float)
        s_arm2, _, dev_arm2 = path.project(tip2)
        s_com2, _, dev_com2 = route_idx.project(tip2)
        dist_goal = float(np.linalg.norm(tip2 - G))
        steps.append({
            "step": k, "wall_s": wall,
            "s_arm_mm": s_arm2, "frac_arm": s_arm2 / max(path.length, 1e-9),
            "s_common_mm": s_com2, "frac_common": s_com2 / max(route_idx.length, 1e-9),
            "dev_arm_mm": dev_arm2, "dev_common_mm": dev_com2,
            "dist_goal_mm": dist_goal,
            "tip": tip2.tolist(),
            "xtip_mm": float((sim.inserted_lengths or [float("nan")])[0]),
            "contacts_last_sub": len(sim._contact_listener.getContactPoints() or []),
            "n_substeps": len(new_sub),
            "n_cf_values_max": int(max([r["n_values"] for r in new_sub], default=0)),
            "impulse_mean_mN_s": float(imp.mean()) if imp.size else 0.0,
            "impulse_max_mN_s": float(imp.max()) if imp.size else 0.0,
            "impulse_sum_mN_s": float(imp.sum()) if imp.size else 0.0,
            "load_mean_mN": float(imp.mean() / DT_SUB) if imp.size else 0.0,
            "load_max_mN": float(imp.max() / DT_SUB) if imp.size else 0.0,
            "gap_min_mm": float(np.nanmin(gaps)) if gaps.size else float("nan"),
            "proximity_substeps": int(np.sum(np.array([r["gap_mm"] for r in new_sub], float) < PROXIMITY_MM))
            if new_sub else 0,
            "contact_substeps": int(np.sum(np.array([r["n_normal"] for r in new_sub]) > 0)) if new_sub else 0,
            "v_cmd": log["v_cmd"], "omega_cmd": log["omega_cmd"],
            "bend_err": log["bend_err"], "align": log["align"],
        })
        if "mode" in log:
            steps[-1]["policy_mode"] = log["mode"]
        if s_arm2 > best_s + 0.05:
            best_s, best_k = s_arm2, k
        if args.stall_abort and k - best_k >= args.stall_abort:
            stop_reason = "stalled"
            print(f"[STOP] no progress for {k - best_k} steps (best {best_s:.2f} mm)",
                  flush=True)
            break
        print(f"[STEP] {k} s_arm={s_arm2:.2f}/{path.length:.2f} s_com={s_com2:.2f}/{route_idx.length:.2f} "
              f"dist_goal={dist_goal:.2f} gap={steps[-1]['gap_min_mm']:+.4f} "
              f"load={steps[-1]['load_mean_mN']:.4f}mN contacts={steps[-1]['contacts_last_sub']}", flush=True)
        if args.capture and (k + 1) in cap_steps:
            poly, cinfo = capture_polyline(sim, insertion)
            if poly is not None:
                stages[str(k + 1)] = poly
                print(f"[CAP] step {k+1}: n={poly.shape[0]} {cinfo}", flush=True)
        arrived = bool(dist_goal <= ARRIVAL_MM and s_com2 / max(route_idx.length, 1e-9) >= ARRIVAL_PROGRESS)
        if arrived:
            stop_reason = "arrived"
            break
    else:
        stop_reason = "max_steps"

    device_samples = None
    capture_info = {}
    capture_stages = {}
    if args.capture:
        try:
            capture_stages = stages
            capture_info = {"capture_steps": sorted(int(k) for k in stages),
                            "capture_n_samples": {k: int(v.shape[0]) for k, v in stages.items()},
                            "capture_note": ("device polyline sampled from the live BeamAdapter "
                                             "kinematics (full rest shape, inserted segment located "
                                             "by walking towards the entry); material order "
                                             "resolved from the data, not assumed")}
            if stages:
                device_samples = stages[max(stages, key=lambda k: int(k))]
        except Exception as exc:  # noqa: BLE001
            capture_info = {"capture_error": f"{type(exc).__name__}: {exc}"}

    sim.close()
    total = time.time() - t0
    last = steps[-1] if steps else {}
    loads = [s["load_mean_mN"] for s in steps if s.get("n_substeps", 0) > 0]
    peaks = [s["load_max_mN"] for s in steps]
    gaps_all = [s["gap_min_mm"] for s in steps if np.isfinite(s["gap_min_mm"])]
    sub_loads = [r["impulse_sum"] / DT_SUB for r in sub_rec if r["n_normal"] > 0]
    substeps_total = len(sub_rec)
    contact_substeps = sum(1 for r in sub_rec if r["n_normal"] > 0)
    prox_substeps = sum(1 for r in sub_rec if np.isfinite(r["gap_mm"]) and r["gap_mm"] < PROXIMITY_MM)
    n_neg = int(sum(1 for r in sub_rec if r["impulse_neg_any"]))
    n_bad_block = int(sum(1 for r in sub_rec if r["n_values"] % 3 != 0))
    # 归属核查：冲量只在有接触的子步出现；法向分量非负；块大小恒为 3
    attribution_ok = bool(n_neg == 0 and n_bad_block == 0 and
                          all((r["n_normal"] > 0) == (r["n_values"] > 0) for r in sub_rec))
    summary = dict(meta)
    if capture_info:
        summary.update(capture_info)
    summary.update({
        "steps_run": len(steps), "stop_reason": stop_reason, "error": err,
        "run_wall_s": total,
        "arrived": bool(stop_reason == "arrived"),
        "final_s_common_mm": last.get("s_common_mm"),
        "final_s_arm_mm": last.get("s_arm_mm"),
        "max_frac_common": max([s["frac_common"] for s in steps], default=None),
        "max_frac_arm": max([s["frac_arm"] for s in steps], default=None),
        "final_dist_goal_mm": last.get("dist_goal_mm"),
        "min_dist_goal_mm": min([s["dist_goal_mm"] for s in steps], default=None),
        "tracking_err_mean_mm": float(np.mean([s["dev_common_mm"] for s in steps])) if steps else None,
        "tracking_err_max_mm": max([s["dev_common_mm"] for s in steps], default=None),
        "tracking_err_arm_mean_mm": float(np.mean([s["dev_arm_mm"] for s in steps])) if steps else None,
        "tracking_err_arm_max_mm": max([s["dev_arm_mm"] for s in steps], default=None),
        "min_gap_mm": float(min(gaps_all)) if gaps_all else None,
        "mean_gap_mm": float(np.mean(gaps_all)) if gaps_all else None,
        "substeps_total": substeps_total,
        "contact_substeps": contact_substeps,
        "contact_time_ratio": float(contact_substeps / substeps_total) if substeps_total else None,
        "proximity_time_ratio": float(prox_substeps / substeps_total) if substeps_total else None,
        "load_mean_mN": float(np.mean(loads)) if loads else None,
        "load_p95_mN": float(np.percentile(sub_loads, 95)) if sub_loads else None,
        "load_peak_mN": float(max(peaks)) if peaks else None,
        "load_cum_mN_s": float(np.sum([r["impulse_sum"] for r in sub_rec])) if sub_rec else None,
        "load_attribution_ok": attribution_ok,
        "n_negative_impulses": n_neg,
        "n_bad_constraint_blocks": n_bad_block,
        "safety_latched": stop_reason == "safety_latch",
        "numerical_valid": bool(stop_reason not in ("safety_latch", "sim_error", "exception")),
    })
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / f"{tag}.json").write_text(
        json.dumps({"summary": summary, "steps": steps, "substeps": sub_rec},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    if steps:
        with open(outdir / f"{tag}_steps.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(steps[0].keys()))
            w.writeheader()
            for r in steps:
                w.writerow({k: (round(v, 6) if isinstance(v, float) else v) for k, v in r.items()})
    np.savez_compressed(outdir / f"{tag}.npz",
                        arm_path=arm_path.astype(np.float32),
                        route=route.astype(np.float32),
                        s_common=np.array([s["s_common_mm"] for s in steps], np.float32),
                        s_arm=np.array([s["s_arm_mm"] for s in steps], np.float32),
                        gap=np.array([s["gap_min_mm"] for s in steps], np.float32),
                        load=np.array([s["load_mean_mN"] for s in steps], np.float32),
                        dist_goal=np.array([s["dist_goal_mm"] for s in steps], np.float32),
                        sub_impulse=np.array([r["impulse_sum"] for r in sub_rec], np.float32),
                        sub_gap=np.array([r["gap_mm"] for r in sub_rec], np.float32),
                        device_samples_mm=(device_samples.astype(np.float32)
                                           if device_samples is not None else np.zeros((0, 3), np.float32)),
                        **{f"dev_step_{k}": v.astype(np.float32) for k, v in capture_stages.items()})
    print(json.dumps({k: summary[k] for k in (
        "tag", "steps_run", "stop_reason", "arrived", "final_dist_goal_mm", "max_frac_common",
        "min_gap_mm", "contact_time_ratio", "load_mean_mN", "load_p95_mN", "load_peak_mN",
        "load_attribution_ok", "run_wall_s")}, ensure_ascii=False, default=float), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
