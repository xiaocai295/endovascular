"""51→116 最小补充验证策略：只把 arc51 目标从"整体终止"改为"阶段进展标记"。

保持不变的量：
  - 固定成功前缀（逐位重放参考轨迹的 action_req，step 0..split）；
  - 60 步零输入预保持；
  - 4 次 0.2 mm 微脉冲，每次脉冲后 20 步零输入；
  - seed、J-tip、导管状态、接触与求解器参数（完全沿用原 runner）。

唯一改变：arc51 >= 10.4 mm 只记录为进展标记，不再停止脉冲；
成功终止必须满足原先冻结的 entry_criteria 判据（真实分支归属 + 管内 + 前向对齐
+ 连续 >=4 步 + 有向弧长增益 >=2 mm），而不是 arc116 >= 2.0 单独判定。

安全门（除 run_case 自带的 max_steps / wall_clock / sim_error / NaN 外）：
  wall_penetration, nonphysical_jump, severe_deviation, offroute_entry,
  overfeed, unrecoverable_stall, lcp_step_burst, lcp_cumulative。
"""

from __future__ import annotations

import json
import math
import os
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
RES = os.path.join(ROOT, "diagnostics", "branch37_junction51_resolution")
for p in (OLD, RES):
    if p not in sys.path:
        sys.path.insert(0, p)

import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

N_SUBSTEPS = 44
SIM_DT = 0.003
EFFECTIVE_DURATION = N_SUBSTEPS * SIM_DT  # 0.132 s

# ---- 冻结判据（与 entry_criteria.py 一致，不新增阈值）----
MIN_RUN_STEPS = EC.MIN_RUN_STEPS          # 4
MIN_ARC_GAIN_MM = EC.MIN_ARC_GAIN_MM      # 2.0
MARGIN_MM = EC.MARGIN_MM                  # 0.15
FORWARD_ALIGN = EC.FORWARD_ALIGN          # 0.5
MAX_D_RATIO = EC.MAX_D_RATIO              # 1.5
MAX_D_ABS_MM = EC.MAX_D_ABS_MM            # 1.6

ON_ROUTE = {"brain_branch_1", "brain_branch_156", "brain_branch_48",
            "brain_branch_49", "brain_branch_51", "brain_branch_116",
            "brain_branch_65", "brain_branch_37"}

# ---- 安全门参数（本轮新增，只用于停止，不参与奖励/判据）----
ARC51_PROGRESS_MARK = 10.4     # 仅进展标记
JUMP_LIMIT_MM = 5.0            # 单步尖端位移上限（>正常 3 个量级）
DEV_LIMIT_MM = 2.5             # 距路线中心线上限
DEV_RUN = 10                   # 连续步数
OFFROUTE_RUN = 3               # 非目标分支连续归属步数
OVERFEED_LIMIT_MM = 5.0        # (实际送丝 - 尖端路径推进) 累计上限
STALL_WINDOW = 80              # 停滞观察窗
STALL_MIN_MM = 0.02            # 窗口内最小推进
LCP_STEP_BURST = 3             # 单步不收敛次数上限
LCP_TOTAL_LIMIT = 20           # split 后累计不收敛次数上限


def _angle_ok(signed: float) -> bool:
    return signed >= 0.0


class PulseCompletePolicy:
    name = "pulse_complete"

    def __init__(self, args):
        self.args = args
        self.ref = os.environ.get("COMPLETE_REF", "er_a87")
        self.split = int(os.environ.get("COMPLETE_SPLIT", "83"))
        self.pre_hold = int(os.environ.get("COMPLETE_PRE_HOLD", "60"))
        self.pulse_mm = float(os.environ.get("COMPLETE_PULSE_MM", "0.2"))
        self.hold_steps = int(os.environ.get("COMPLETE_HOLD", "20"))
        self.max_pulses = int(os.environ.get("COMPLETE_MAX_PULSES", "4"))
        ref_path = os.environ.get(
            "COMPLETE_REF_PATH",
            os.path.join(ROOT, "diagnostics", "branch37_junction51_prerotation",
                         "trajectories", f"{self.ref}.json"))
        d = json.load(open(ref_path, encoding="utf-8"))
        self.ref_actions = [np.asarray(r["action_req"], dtype=float)
                            for r in d["records"]]

        # 冻结几何与判据对象（只读）
        self.path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
        self.B = EC.load_branches()
        self.bindex = EC.BranchIndex(self.B, self.path)
        self._mesh_loaded = False

        # 运行状态
        self.prev_tip = None
        self.prev_arc116 = None
        self.prev_ins = None
        self.run_count = 0
        self.run_arc_pre = None
        self.stop_requested = False
        self.stop_reason = None
        self.ins_w_split = None
        self.path_s_split = None
        self.marker_hit = False
        self.pulses_done = 0
        self.pulse_log = []
        self._cur_pulse = None
        self.events = []
        self.steps = []
        self.dev_run = 0
        self.offroute_run = 0
        self.offroute_name = None
        self.path_hist = []
        self._watch_stop = False
        self._watch_reason = None
        self._watch_alive = True
        self._watch_thread = None

        log_path = os.environ.get("CASE_LOG")
        if log_path:
            self._watch_thread = threading.Thread(
                target=self._watch_log, args=(log_path,), daemon=True)
            self._watch_thread.start()

    # ---------------- LCP 只看日志，不改求解器 ----------------
    def _watch_log(self, path):
        cur = -1
        per_step = {}
        total_after_split = 0
        try:
            f = open(path, "r", encoding="utf-8", errors="ignore")
        except OSError:
            return
        while self._watch_alive and not self.stop_requested:
            line = f.readline()
            if not line:
                time.sleep(0.2)
                continue
            if "[MARK]" in line and " step=" in line:
                try:
                    cur = int(line.split(" step=")[1].split()[0])
                except Exception:
                    pass
                per_step.setdefault(cur, 0)
            if "No convergence" in line and cur >= 0:
                per_step[cur] = per_step.get(cur, 0) + 1
                if per_step[cur] >= LCP_STEP_BURST:
                    self._set_watch("lcp_step_burst")
                if cur > self.split:
                    total_after_split += 1
                    if total_after_split >= LCP_TOTAL_LIMIT:
                        self._set_watch("lcp_cumulative")

    def _set_watch(self, reason):
        if not self._watch_stop:
            self._watch_stop = True
            self._watch_reason = reason

    # ---------------- 安全门 ----------------
    def _stop(self, reason, step, **kw):
        if self.stop_requested:
            return
        self.stop_requested = True
        self.stop_reason = reason
        self.events.append({"kind": "stop", "reason": reason, "step": int(step),
                            "arc51": kw.get("arc51"), "arc116": kw.get("arc116"),
                            "d116": kw.get("d116"), "signed": kw.get("signed"),
                            "path_s": kw.get("path_s")})

    def _signed(self, p):
        try:
            return float(L.signed_clearance(
                np.asarray(p, float).reshape(1, 3), L.COLLISION_OBJ)[0])
        except Exception:
            return float("nan")

    def _metrics(self, p, move):
        cands = self.bindex.candidates(p)
        proj = {}
        for nm in cands:
            dd, aa, rr, tt, _ = self.bindex.project(p, nm)
            proj[nm] = (dd, aa, rr, tt)
        order = sorted(proj.items(), key=lambda kv: kv[1][0])
        best_nm, (best_d, best_arc, best_r, best_tan) = order[0]
        margin = (order[1][1][0] - best_d) if len(order) > 1 else float("nan")
        d51, arc51, r51, tan51, _ = self.bindex.project(p, "brain_branch_51")
        d116, arc116, r116, tan116, _ = self.bindex.project(p, "brain_branch_116")
        route_d = min(self.bindex.project(p, nm)[0] for nm in ON_ROUTE
                      if nm in self.B)
        return {
            "best": best_nm, "best_d": best_d, "best_r": best_r,
            "margin": margin, "arc51": arc51, "d51": d51, "r51": r51,
            "arc116": arc116, "d116": d116, "r116": r116,
            "fwd51": float(np.dot(move, tan51)) if float(np.linalg.norm(move)) > 1e-12 else 0.0,
            "fwd116": float(np.dot(move, tan116)) if float(np.linalg.norm(move)) > 1e-12 else 0.0,
            "route_d": route_d,
        }

    # ---------------- 主策略 ----------------
    def act(self, ctx):
        step = int(ctx["step"])
        p = np.asarray(ctx["tip"], dtype=float)
        ins = np.asarray(ctx["ins"], dtype=float)
        path_s = float(ctx["path_s"])

        zero = np.zeros((2, 2), dtype=float)

        # --- replay 前缀：逐位复现参考动作 ---
        if step <= self.split:
            act = self.ref_actions[step].copy()
            self.prev_tip = p
            self.prev_ins = ins.copy()
            self.path_hist.append(path_s)
            return act, {"policy_stage": "complete_replay", "ref_case": self.ref,
                         "ref_step": step}

        if self.ins_w_split is None:
            self.ins_w_split = float(ins[0])
            self.path_s_split = path_s
            self.prev_tip = p if self.prev_tip is None else self.prev_tip

        move = p - self.prev_tip if self.prev_tip is not None else np.zeros(3)
        move_n = float(np.linalg.norm(move))
        m = self._metrics(p, move)
        signed = self._signed(p)

        # --- 进展标记（不再是终止条件）---
        if not self.marker_hit and m["arc51"] >= ARC51_PROGRESS_MARK:
            self.marker_hit = True
            self.events.append({
                "kind": "progress_marker", "step": step,
                "arc51": round(m["arc51"], 4), "d116": round(m["d116"], 4),
                "path_s": round(path_s, 4), "ins_w": round(float(ins[0]), 4),
                "signed": round(signed, 4), "note": "arc51>=10.4, pulses continue"})

        # --- 冻结成功判据：116 sustained entry ---
        in_lumen = signed > 0.0
        best = m["best"]
        attributed = (np.isfinite(m["margin"]) and m["margin"] >= MARGIN_MM
                      and in_lumen
                      and m["best_d"] <= MAX_D_RATIO * m["best_r"] + 0.05
                      and m["best_d"] <= MAX_D_ABS_MM + m["best_r"])
        label = best if attributed else None
        good116 = (label == "brain_branch_116" and in_lumen
                   and m["fwd116"] >= FORWARD_ALIGN)
        if good116:
            if self.run_count == 0:
                self.run_arc_pre = self.prev_arc116
            self.run_count += 1
            if (self.run_count >= MIN_RUN_STEPS and self.run_arc_pre is not None
                    and (m["arc116"] - self.run_arc_pre) >= MIN_ARC_GAIN_MM):
                self.events.append({
                    "kind": "success_116", "step": step,
                    "run_steps": self.run_count,
                    "arc116_pre": round(float(self.run_arc_pre), 4),
                    "arc116_now": round(m["arc116"], 4),
                    "gain": round(float(m["arc116"] - self.run_arc_pre), 4),
                    "d116": round(m["d116"], 4),
                    "margin": round(float(m["margin"]), 4),
                    "signed": round(signed, 4)})
                self._stop("success_116_sustained", step,
                           arc51=m["arc51"], arc116=m["arc116"],
                           d116=m["d116"], signed=signed, path_s=path_s)
        else:
            self.run_count = 0
            self.run_arc_pre = None

        # --- 安全门 ---
        if not np.all(np.isfinite(p)):
            self._stop("nan_tip", step)
        elif move_n > JUMP_LIMIT_MM:
            self._stop("nonphysical_jump", step, arc51=m["arc51"],
                       arc116=m["arc116"], d116=m["d116"], signed=signed,
                       path_s=path_s)
        elif signed < 0.0:
            self._stop("wall_penetration", step, arc51=m["arc51"],
                       arc116=m["arc116"], d116=m["d116"], signed=signed,
                       path_s=path_s)
        else:
            self.dev_run = self.dev_run + 1 if m["route_d"] > DEV_LIMIT_MM else 0
            if self.dev_run >= DEV_RUN:
                self._stop("severe_deviation", step, arc51=m["arc51"],
                           arc116=m["arc116"], d116=m["d116"], signed=signed,
                           path_s=path_s)
            off = attributed and best not in ON_ROUTE
            if off:
                self.offroute_run += 1
                self.offroute_name = best
            else:
                self.offroute_run = 0
            if self.offroute_run >= OFFROUTE_RUN:
                self._stop("offroute_entry:%s" % self.offroute_name, step,
                           arc51=m["arc51"], arc116=m["arc116"],
                           d116=m["d116"], signed=signed, path_s=path_s)
            overfeed = ((float(ins[0]) - self.ins_w_split)
                        - (path_s - self.path_s_split))
            if overfeed > OVERFEED_LIMIT_MM:
                self._stop("overfeed", step, arc51=m["arc51"],
                           arc116=m["arc116"], d116=m["d116"],
                           signed=signed, path_s=path_s)
            if len(self.path_hist) > STALL_WINDOW:
                back = self.path_hist[-STALL_WINDOW]
                if (path_s - back) < STALL_MIN_MM:
                    self._stop("unrecoverable_stall", step, arc51=m["arc51"],
                               arc116=m["arc116"], d116=m["d116"],
                               signed=signed, path_s=path_s)
            if self._watch_stop:
                self._stop(self._watch_reason or "lcp_anomaly", step,
                           arc51=m["arc51"], arc116=m["arc116"],
                           d116=m["d116"], signed=signed, path_s=path_s)

        # --- 逐 step 记录 ---
        self.steps.append({
            "t": step, "tip": [round(float(x), 5) for x in p],
            "path_s": round(path_s, 5), "ins_w": round(float(ins[0]), 5),
            "ins_c": round(float(ins[1]), 5),
            "arc51": round(m["arc51"], 5), "d51": round(m["d51"], 5),
            "arc116": round(m["arc116"], 5), "d116": round(m["d116"], 5),
            "margin": round(float(m["margin"]), 5),
            "best": best, "label": label,
            "fwd51": round(m["fwd51"], 4), "fwd116": round(m["fwd116"], 4),
            "signed": round(signed, 5), "route_d": round(m["route_d"], 5),
            "move": round(move_n, 5),
        })

        if self.stop_requested:
            self.prev_tip = p
            self.prev_ins = ins.copy()
            self.path_hist.append(path_s)
            self.prev_arc116 = m["arc116"]
            return zero, {"policy_stage": "complete_stop",
                          "reason": self.stop_reason,
                          "arc51": round(m["arc51"], 4),
                          "arc116": round(m["arc116"], 4)}

        # --- 脉冲时序（与原计划完全一致）---
        k = step - self.split - 1
        if k < self.pre_hold:
            stage = "complete_pre_hold"
            act = zero
        else:
            k2 = k - self.pre_hold
            cycle = self.hold_steps + 1
            pulse_idx = k2 // cycle
            phase = k2 % cycle
            if pulse_idx >= self.max_pulses:
                stage = "complete_done"
                act = zero
            elif phase == 0:
                self.pulses_done = pulse_idx + 1
                vw = self.pulse_mm / EFFECTIVE_DURATION
                act = np.array([[vw, 0.0], [0.0, 0.0]], dtype=float)
                stage = "complete_pulse"
                if self._cur_pulse is not None:
                    self._finalize_pulse(path_s)
                self._cur_pulse = {
                    "idx": self.pulses_done, "t": step,
                    "cmd_mm": self.pulse_mm, "vw": round(vw, 4),
                    "pre": self._snap(p, m, signed, ins, path_s),
                    "post_max": None, "post_final": None,
                    "actual_d_ins": None,
                }
            else:
                stage = "complete_hold"
                act = zero

        # 更新当前脉冲的 post 段
        if self._cur_pulse is not None and stage in ("complete_hold", "complete_done"):
            snap = self._snap(p, m, signed, ins, path_s)
            if self._cur_pulse["post_max"] is None or \
                    m["arc116"] > self._cur_pulse["post_max"]["arc116"]:
                self._cur_pulse["post_max"] = snap
            self._cur_pulse["post_final"] = snap
            if self._cur_pulse["actual_d_ins"] is None and self.prev_ins is not None:
                self._cur_pulse["actual_d_ins"] = round(
                    float(ins[0]) - float(self.prev_ins[0]), 5)

        tag = {"policy_stage": stage, "post_step": k,
               "arc51": round(m["arc51"], 4), "arc116": round(m["arc116"], 4),
               "d116": round(m["d116"], 4), "signed": round(signed, 4),
               "pulses": self.pulses_done}
        if stage == "complete_pulse":
            tag["pulse_idx"] = self.pulses_done
            tag["pulse_mm_cmd"] = self.pulse_mm

        self.prev_tip = p
        self.prev_ins = ins.copy()
        self.path_hist.append(path_s)
        self.prev_arc116 = m["arc116"]
        return act, tag

    def _snap(self, p, m, signed, ins, path_s):
        return {"tip": [round(float(x), 5) for x in p],
                "arc51": round(m["arc51"], 5), "arc116": round(m["arc116"], 5),
                "d51": round(m["d51"], 5), "d116": round(m["d116"], 5),
                "margin": round(float(m["margin"]), 5),
                "fwd116": round(m["fwd116"], 4),
                "signed": round(signed, 5), "path_s": round(path_s, 5),
                "ins_w": round(float(ins[0]), 5), "ins_c": round(float(ins[1]), 5)}

    def _finalize_pulse(self, path_s):
        """把上一个脉冲的 post 段收口；post 值已由各 hold step 更新。"""
        if self._cur_pulse is None:
            return
        self._cur_pulse["post_final_path_s"] = round(float(path_s), 5)
        self.pulse_log.append(self._cur_pulse)
        self._cur_pulse = None

    def export(self, stopped_by=None):
        self._watch_alive = False
        if self._cur_pulse is not None:
            self.pulse_log.append(self._cur_pulse)
            self._cur_pulse = None
        return {
            "case": os.environ.get("COMPLETE_CASE", ""),
            "ref": self.ref, "split": self.split,
            "pre_hold": self.pre_hold, "pulse_mm": self.pulse_mm,
            "hold_steps": self.hold_steps, "max_pulses": self.max_pulses,
            "pulses_planned": self.max_pulses, "pulses_done": self.pulses_done,
            "marker_arc51": ARC51_PROGRESS_MARK, "marker_hit": self.marker_hit,
            "stop_requested": self.stop_requested, "stop_reason": self.stop_reason,
            "stopped_by": stopped_by,
            "ins_w_split": self.ins_w_split, "path_s_split": self.path_s_split,
            "safety": {"jump_mm": JUMP_LIMIT_MM, "dev_mm": DEV_LIMIT_MM,
                       "dev_run": DEV_RUN, "offroute_run": OFFROUTE_RUN,
                       "overfeed_mm": OVERFEED_LIMIT_MM,
                       "stall_window": STALL_WINDOW,
                       "stall_min_mm": STALL_MIN_MM,
                       "lcp_step_burst": LCP_STEP_BURST,
                       "lcp_total": LCP_TOTAL_LIMIT},
            "criteria": {"min_run_steps": MIN_RUN_STEPS,
                         "min_arc_gain_mm": MIN_ARC_GAIN_MM,
                         "margin_mm": MARGIN_MM,
                         "forward_align": FORWARD_ALIGN,
                         "max_d_ratio": MAX_D_RATIO,
                         "max_d_abs_mm": MAX_D_ABS_MM},
            "events": self.events, "pulses": self.pulse_log,
            "steps": self.steps,
        }
