"""Round 2：冷启动回放上一轮动作序列 → 修正后的分叉控制器进入 branch_155。

流程（单 worker、单进程，冻结物理配置）：
1. 真实脑血管入口冷启动（seed=0，simplified_research_v1 / simplified_sphere_line_v1）；
2. 按上一轮 `run_R1R2.json` 的 `records[].action` 逐步回放，回放期间执行全部
   新的安全检查（球 + 严格连续 + 非活动球审计 + 内外不可判定）；
3. 每步与上一轮同一步的弧长/xtip/尖端位置比对，确认冷启动可复现；
4. 到指定弧长（默认 58.4 mm，位于上一轮过度滚转开始之前）后切换到修正后的
   分叉控制器，同一次连续运行进入 brain_branch_155；
5. 进入判据运行前固定（见 ControllerConfig.entry_*），连续 3 个环境步满足
   且每步目标分支弧长增量 >= 0.05 mm 才算进入成功。

不做任何虚拟尖端引导；所有动作都是 (基端进给速度, 基端滚转角速度)。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

from scene import build_scene
from reference_path import (BranchSet, PathTracker, build_evidence, load_path,
                            oriented_from_junction)
from controller import ControllerConfig, RuleController

DURATION = 1.0 / 7.5
TARGET = "brain_branch_155"
OTHER = "brain_branch_156"
CHECKPOINTS_MM = [25.0, 40.0, 55.0]
_ROOT = Path(__file__).resolve().parents[1]   # diagnostics/brain_first_bifurcation_navigation


def _jsonable(x):
    if isinstance(x, dict):
        return {k: _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return x.item()
    return x


class Runner2:
    def __init__(self, args):
        self.args = args
        self.outdir = Path(args.outdir)
        self.outdir.mkdir(parents=True, exist_ok=True)
        self.records = []
        self.checkpoints = {}
        self.safety_trace = []
        self.entry_records = []
        self.replay_records = []
        self.stop_reason = None
        self.error = None
        self.phase = "replay"
        self.replay_mismatch = {}
        self.timing = {"build_s": 0.0, "run_s": 0.0, "step_wall_s": [], "phase": []}
        self.prev_target_arc = None
        self.max_arc_mm = 0.0
        self.max_arc_step = -1
        self.max_ds_mm = -1e9
        self.entry_start_pos = None
        self.entry_success_streak = 0
        self.entry_first_arc = None
        self.wrong_streak = 0

        t0 = time.time()
        self.scene = build_scene(args.device_profile, args.physics_profile,
                                 wire_only=True, seed=args.seed, tol_mm=args.tol,
                                 safety_step_mm=args.safety_step_mm)
        self.sim = self.scene.sim
        # 连续检查细分步长（判据不变，细分更精细 => 余量更紧、估计更接近真值）
        self.sim._safety_fn.step_mm = float(args.safety_step_mm)
        self.timing["build_s"] = time.time() - t0
        self.initial_safety = self.scene.meta["initial_safety"]

        self.ref = load_path("brain_branch_131")
        base = load_path("brain_branch_1")
        branches = BranchSet(["brain_branch_1", "brain_branch_155", "brain_branch_156"])
        J = branches.branch("brain_branch_1").points[-1]
        self.J = J
        self.s_j = float(self.ref.s[int(np.argmin(
            np.linalg.norm(self.ref.points - J[None, :], axis=1)))])
        self.target_line, self.att_t = oriented_from_junction(branches.branch(TARGET), J)
        self.other_line, self.att_o = oriented_from_junction(branches.branch(OTHER), J)
        self.evidence = build_evidence()
        self.tracker = PathTracker(self.ref, window_mm=6.0)
        self.tracker.reset(0)
        self.cfg = ControllerConfig()
        self.controller = RuleController(
            self.tracker, self.target_line, self.other_line, self.s_j,
            wire_rest_length=float(self.sim._radius_profiles[0].length), cfg=self.cfg)

        self.round1 = json.loads((Path(args.round1_json)).read_text())
        self.r1_records = {int(r["step"]): r for r in self.round1["records"]}
        n_cp = np.load(args.round1_npz)
        self.r1_npz = {k: n_cp[k] for k in n_cp.files}

    # ------------------------------------------------------------------
    def _dofs(self):
        return np.array(self.sim._instruments_combined.DOFs.position.value, dtype=float)

    def _sample_prox(self, x_rest):
        return self.sim._kinematics.sample(0, x_rest, self._dofs())

    def _tip(self):
        tips = self.sim.instrument_tips()
        if not tips:
            raise RuntimeError("instrument_tips 为空")
        return tips[0]

    def _last_safety(self) -> dict:
        return self.sim._safety_trace[-1] if self.sim._safety_trace else {}

    def _partial_dump(self, step):
        """周期性落盘（保护长预算运行的过程证据）。"""
        try:
            (self.outdir / "partial_records.json").write_text(
                json.dumps(_jsonable({
                    "step": int(step), "phase": self.phase,
                    "stop_reason": self.stop_reason,
                    "n_substeps": len(self.safety_trace),
                    "records": self.records,
                    "entry_records": self.entry_records,
                    "bif_events": self.controller.bif_events,
                }), ensure_ascii=False), encoding="utf-8")
        except Exception as exc:
            print(f"[warn] partial dump 失败: {type(exc).__name__}: {exc}", flush=True)

    def _clearance(self) -> dict:
        info = self._last_safety()
        cap = info.get("capsule_check") or {}
        return {"min_surface_gap": info.get("min_surface_gap"),
                "capsule_min_gap": cap.get("min_gap"),
                "n_active": info.get("n_active"),
                "ok": info.get("ok")}

    def _snapshot_frame(self) -> dict:
        snap = self.sim._mapping_snapshots[-1]
        m = snap["mapping"]
        kin_tables = []
        if self.sim._kinematics is not None:
            for t in self.sim._kinematics.tables:
                kin_tables.append({
                    "name": t.name,
                    "curv_abs": np.asarray(t.curv_abs, float).copy(),
                    "edge_list": np.asarray(t.edge_list, np.int64).copy(),
                    "length_list": np.asarray(t.length_list, float).copy(),
                    "d0": np.asarray(t.d0, float).copy(),
                    "d1": np.asarray(t.d1, float).copy(),
                })
        return {
            "dofs": np.array(self.sim._instruments_combined.DOFs.position.value, np.float32),
            "coll": np.asarray(snap["coll"], np.float32),
            "radii": np.asarray(snap["radii"], np.float32),
            "active": np.asarray(m["activated"], bool),
            "xpl": np.asarray(m["xPointList"], np.float32),
            "ids": np.asarray(m["idInstrument"], np.int32),
            "xtips": np.asarray(snap["xtips"], float),
            "rotations": np.asarray(self.sim._rotations, float),
            "tips": self.sim.instrument_tips(),
            "safety": {k: self._last_safety().get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "inactive_min_gap", "inactive_n_unique", "inactive_violation",
                "capsule_check")},
            "kin_tables": kin_tables,
        }

    # ------------------------------------------------------------------
    def _record(self, step, mode, tip, proj, ctrl, entry, action=None,
                step_wall=None, phase=None):
        info = self._last_safety()
        rec = {
            "step": int(step),
            "phase": phase or self.phase,
            "mode": mode,
            "action": None if action is None else np.asarray(action, float).reshape(-1).tolist(),
            "xtips_mm": np.asarray(self.sim._inserted_lengths, float).tolist(),
            "rotations_rad": np.asarray(self.sim._rotations, float).tolist(),
            "tip_pos_mm": tip["tip_pos_mm"],
            "tip_tangent": tip["tip_tangent"],
            "tip_beam": tip["beam"],
            "tip_bary": tip["bary"],
            "arc_mm": proj["arc_mm"],
            "lateral_mm": proj["lateral_mm"],
            "ds_mm": (None if not ctrl else ctrl.get("ds_mm")),
            "material_mm": float(np.asarray(self.sim._inserted_lengths)[0]),
            "d_material_mm": (None if not self.records else
                              float(np.asarray(self.sim._inserted_lengths)[0]
                                    - self.records[-1]["material_mm"])),
            "rotation_rad": float(np.asarray(self.sim._rotations)[0]),
            "d_rotation_rad": (None if not self.records else
                               float(np.asarray(self.sim._rotations)[0]
                                     - self.records[-1]["rotation_rad"])),
            "advance_efficiency": None,
            "path_tangent": proj["tangent"],
            "curvature_1_per_mm": proj["curvature_1_per_mm"],
            "safety": {k: info.get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "adjacent_spacing_p95_mm", "material_gap_max_mm",
                "inactive_min_gap", "inactive_n_unique", "inactive_violation",
                "sphere_violation", "capsule_violation")},
            "capsule": (info.get("capsule_check") or {}).get("min_gap"),
            "capsule_old_slack": (info.get("capsule_check") or {}).get("min_gap_old_slack"),
            "capsule_samples": (info.get("capsule_check") or {}).get("n_samples"),
            "capsule_near_segments": info.get("near_wall_segments"),
            "controller": ctrl,
            "entry": entry,
            "step_wall_s": step_wall,
            "safety_stopped": bool(self.sim._safety_stopped),
        }
        # 推进效率配对：rec_k 的材料增量对应「第 k 条动作」，
        # 该动作的空间增量出现在 rec_{k+1} 的 ds_mm 中。
        if self.records:
            prev = self.records[-1]
            if (prev.get("d_material_mm") not in (None, 0.0)
                    and rec["ds_mm"] is not None):
                prev["advance_efficiency"] = float(
                    rec["ds_mm"] / prev["d_material_mm"])
        self.records.append(rec)
        if rec["arc_mm"] is not None and float(rec["arc_mm"]) > self.max_arc_mm:
            self.max_arc_mm = float(rec["arc_mm"])
            self.max_arc_step = int(rec["step"])
        if rec["ds_mm"] is not None and float(rec["ds_mm"]) > self.max_ds_mm:
            self.max_ds_mm = float(rec["ds_mm"])
        if phase == "replay" or self.phase == "replay":
            self.replay_records.append(rec)
        return rec

    # ------------------------------------------------------------------ replay
    def _replay_steps(self):
        """回放上一轮记录的动作，返回使用的步数。"""
        acts = []
        for st in sorted(self.r1_records):
            if st < 0:
                continue
            a = self.r1_records[st].get("action")
            if a is None:
                break
            acts.append((st, np.asarray(a, float).reshape(1, 2)))
        n_switch = 0
        for st, a in acts:
            if float(self.r1_records[st]["arc_mm"]) > self.args.switch_arc:
                break
            n_switch += 1
        print(f"[replay] 计划回放 {n_switch} 步（上一轮弧长 <= {self.args.switch_arc} mm）",
              flush=True)
        t0 = time.time()
        tip = self._tip()
        proj = self.tracker.project_continuous(np.asarray(tip["tip_pos_mm"], float))
        prev_arc = proj["arc_mm"]
        self._record(-1, "initial_replay", tip, proj, None, None, phase="replay")
        self.checkpoints["initial"] = {"step": -1, "arc_mm": float(proj["arc_mm"]),
                                       "frame": self._snapshot_frame()}
        for k in range(n_switch):
            st = acts[k][0]
            action = acts[k][1].copy()
            t_step = time.time()
            self.sim.step(action, DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            tip = self._tip()
            proj = self.tracker.project_continuous(np.asarray(tip["tip_pos_mm"], float))
            entry = self.controller.target_entry_status(
                np.asarray(tip["tip_pos_mm"], float), np.asarray(tip["tip_tangent"], float))
            rec = self._record(st, "replay", tip, proj, None, entry,
                               action=action, step_wall=wall, phase="replay")
            self._compare_replay(st, rec)
            self._checkpoints(st, proj["arc_mm"], proj, tip, phase="replay")
            prev_arc = proj["arc_mm"]
            gap_s = rec["safety"].get("min_surface_gap")
            print(f"[replay {st:03d}] arc={proj['arc_mm']:7.2f} lat={proj['lateral_mm']:5.2f} "
                  f"xtip={np.asarray(self.sim._inserted_lengths)[0]:7.2f} "
                  f"gap={'None' if gap_s is None else format(gap_s, '.4f')} "
                  f"cap={rec['capsule']} wall={wall:5.1f}s", flush=True)
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch_during_replay"
                self._partial_dump(st)
                return n_switch, prev_arc
            if (k + 1) % 10 == 0:
                self._partial_dump(st)
        print(f"[replay] 完成 {n_switch} 步，用时 {time.time() - t0:.0f}s", flush=True)
        return n_switch, prev_arc

    def _compare_replay(self, st, rec):
        r1 = self.r1_records.get(int(st))
        if r1 is None:
            return
        if getattr(self, "_r1_tracker", None) is None:
            from reference_path import PathTracker as _PT
            self._r1_tracker = _PT(self.ref, window_mm=1e9)
        r1_cont = self._r1_tracker.project_continuous(
            np.asarray(r1["tip_pos_mm"], float))
        d_arc = abs(float(rec["arc_mm"]) - float(r1_cont["arc_mm"]))
        d_xtip = abs(float(rec["xtips_mm"][0]) - float(r1["xtips_mm"][0]))
        p0 = np.asarray(rec["tip_pos_mm"], float)
        p1 = np.asarray(r1["tip_pos_mm"], float)
        d_tip = float(np.linalg.norm(p0 - p1))
        cur = self.replay_mismatch.setdefault(
            "per_step", {"max_arc_mm": 0.0, "max_xtip_mm": 0.0, "max_tip_pos_mm": 0.0})
        cur["max_arc_mm"] = max(cur["max_arc_mm"], d_arc)
        cur["max_xtip_mm"] = max(cur["max_xtip_mm"], d_xtip)
        cur["max_tip_pos_mm"] = max(cur["max_tip_pos_mm"], d_tip)
        if d_tip > self.args.replay_max_mismatch_mm:
            self.stop_reason = "replay_mismatch"
            self.replay_mismatch["first_exceed"] = {
                "step": int(st), "tip_pos_mm": d_tip, "arc_mm": d_arc,
                "xtip_mm": d_xtip}

    # ------------------------------------------------------------------ entry
    def _checkpoints(self, step, arc, proj, tip, phase=""):
        for c in CHECKPOINTS_MM:
            key = f"arc_{int(c)}mm"
            if key in self.checkpoints:
                continue
            if arc >= c:
                self.checkpoints[key] = {
                    "step": int(step), "arc_mm": float(arc),
                    "lateral_mm": proj["lateral_mm"],
                    "frame": self._snapshot_frame(),
                }
                self._verify_checkpoint(key, tip, step)
                print(f"[checkpoint] {key} step={step} arc={arc:.2f} "
                      f"lateral={proj['lateral_mm']:.3f}", flush=True)
        if "junction_approach" not in self.checkpoints and arc >= self.s_j - 1.0:
            self.checkpoints["junction_approach"] = {
                "step": int(step), "arc_mm": float(arc),
                "s_junction_mm": float(self.s_j), "frame": self._snapshot_frame()}
            print(f"[checkpoint] junction_approach step={step} arc={arc:.2f}", flush=True)

    def _verify_checkpoint(self, key, tip, step):
        """与**同一步索引**的上一轮记录比对尖端位置/xtip（与投影口径无关）。"""
        r1 = self.r1_records.get(int(step))
        if r1 is None:
            return
        p_now = np.asarray(tip["tip_pos_mm"], float)
        p_r1 = np.asarray(r1["tip_pos_mm"], float)
        d = float(np.linalg.norm(p_now - p_r1))
        self.checkpoints[key]["replay_compare"] = {
            "step": int(step),
            "tip_pos_delta_mm": d,
            "xtip_delta_mm": abs(float(self.sim._inserted_lengths[0])
                                 - float(r1["xtips_mm"][0])),
        }
        if d > self.args.replay_max_mismatch_mm:
            self.replay_mismatch.setdefault("checkpoints", {})[key] = d

    def _entry_step(self, step, tip, proj):
        """连续投影进入判据 + 错误分支/回退监测。"""
        p = np.asarray(tip["tip_pos_mm"], float)
        tt = np.asarray(tip["tip_tangent"], float)
        entry = self.controller.target_entry_status(p, tt)
        s_t = entry["target_arc_mm"]
        if (s_t >= 0.2 and entry["target_lateral_mm"] <= 1.0
                and self.entry_start_pos is None):
            self.entry_start_pos = p.copy()
            self.entry_first_arc = float(s_t)
            print(f"[entry] 尖端进入目标分支投影区 arc={s_t:.3f} lateral="
                  f"{entry['target_lateral_mm']:.3f}", flush=True)

        travel_dot = None
        travel_dir = None
        if self.entry_start_pos is not None:
            d = p - np.asarray(self.entry_start_pos, float)
            n = float(np.linalg.norm(d))
            if n > 1e-9:
                travel_dir = d / n
                tan_mean = self.controller.target_branch.mean_tangent(
                    max(self.entry_first_arc or 0.0, 0.0), max(s_t, 0.0))
                travel_dot = float(np.dot(travel_dir, tan_mean))
            else:
                travel_dot = 0.0

        d_arc = (None if self.prev_target_arc is None
                 else float(s_t - self.prev_target_arc))
        self.prev_target_arc = float(s_t)
        safety_ok = bool(self._last_safety().get("ok", False))
        # 进入/错误分支判据只在真实分叉邻域有意义（否则分支投影只是端点吸附）
        near_entry = (self.s_j - float(proj["arc_mm"])) <= 1.5
        sat = (
            near_entry
            and entry["target_lateral_mm"] <= self.cfg.entry_lateral_max_mm
            and s_t >= self.cfg.entry_arc_min_mm
            and entry["margin_mm"] >= self.cfg.entry_other_margin_mm
            and entry["nearest_branch"] == "target"
            and (travel_dot is not None and travel_dot >= self.cfg.entry_travel_dot_min)
            and (d_arc is None or d_arc >= self.cfg.entry_progress_min_mm)
            and safety_ok
        )
        rec = {
            "step": int(step),
            "target_arc_mm": float(s_t),
            "target_lateral_mm": float(entry["target_lateral_mm"]),
            "target_radius_mm": float(entry["target_radius_mm"]),
            "other_arc_mm": float(entry["other_arc_mm"]),
            "other_lateral_mm": float(entry["other_lateral_mm"]),
            "margin_mm": float(entry["margin_mm"]),
            "nearest_branch": entry["nearest_branch"],
            "tip_target_angle_deg": float(entry["tip_target_angle_deg"]),
            "tip_target_dot": float(entry["tip_target_dot"]),
            "travel_dot": travel_dot,
            "travel_dir": None if travel_dir is None else travel_dir.tolist(),
            "d_target_arc_mm": d_arc,
            "safety_ok": safety_ok,
            "satisfied": bool(sat),
        }
        self.entry_records.append(rec)
        if sat:
            self.entry_success_streak += 1
        else:
            self.entry_success_streak = 0
        # 错误分支（156）判定：只在真实分叉邻域，且目标分支归属明确让位、
        # 沿 156 已有实际进度时成立
        wrong = (near_entry
                 and entry["nearest_branch"] == "other"
                 and entry["margin_mm"] <= -self.cfg.entry_other_margin_mm
                 and entry["other_arc_mm"] >= 1.0)
        self.wrong_streak = self.wrong_streak + 1 if wrong else 0
        if self.wrong_streak >= 3:
            # 本轮不做自动回撤（禁止未声明动作混合），直接以明确失败原因停止
            print("[entry] 连续 3 步归属对照分支 156，停止本轮单导丝实验", flush=True)
            self.stop_reason = "wrong_branch_156"
        return rec

    # ------------------------------------------------------------------ run
    def run(self):
        args = self.args
        wall_budget = args.max_wall_min * 60.0
        t_run0 = time.time()
        self.phase = "replay"
        n_replay, prev_arc = self._replay_steps()
        self.timing["replay_s"] = time.time() - t_run0
        self.timing["n_replay_steps"] = n_replay
        if self.stop_reason is not None:
            self.timing["run_s"] = time.time() - t_run0
            self._finalize(n_replay)
            return

        # ---- 切换到修正后的分叉控制器（只继承标定状态，不继承物理状态）----
        self.phase = "bifurcation"
        probe = self.round1.get("summary", {}).get("controller_roll_probe_events") or []
        roll_sign = float(probe[-1]["roll_sign"]) if probe else 1.0
        shist = [float(r["arc_mm"]) for r in self.replay_records[-6:]]
        self.controller.adopt_replay_state(shist, probe_done=bool(probe),
                                          roll_sign=roll_sign)
        # 已回放的弧长（供 stall 检测窗口）
        print(f"[switch] 回放结束 arc={prev_arc:.2f} dist_to_j={self.s_j - prev_arc:.2f} "
              f"→ 分叉控制器（roll_sign={roll_sign:+.0f}）", flush=True)
        self.checkpoints["switch"] = {"step": int(n_replay), "arc_mm": float(prev_arc),
                                      "frame": self._snapshot_frame()}
        tip = self._tip()
        proj = self.tracker.project_continuous(np.asarray(tip["tip_pos_mm"], float))
        self._record(n_replay, "switch", tip, proj, None,
                     self.controller.target_entry_status(
                         np.asarray(tip["tip_pos_mm"], float),
                         np.asarray(tip["tip_tangent"], float)),
                     phase="bifurcation")

        step = n_replay
        try:
            while True:
                if self.sim._safety_stopped:
                    self.stop_reason = "safety_latch"
                    break
                if step - n_replay >= args.max_bif_steps:
                    self.stop_reason = "max_bif_steps"
                    break
                if time.time() - t_run0 > wall_budget:
                    self.stop_reason = "wall_budget"
                    break
                tip_pos = np.asarray(tip["tip_pos_mm"], float)
                tip_tan = np.asarray(tip["tip_tangent"], float)
                clearance = self._clearance()
                # arc_prev 传 None：控制器用自身记忆计算上一条动作造成的真实增量
                out = self.controller.step(
                    tip_pos, tip_tan, self._sample_prox, None,
                    clearance=clearance,
                    material_mm=float(np.asarray(self.sim._inserted_lengths)[0]))
                if out.get("action") is None:
                    # 停止决策不转化为额外物理步：直接记录并退出
                    self._record(step, "stopped", tip,
                                 self.tracker.project_continuous(tip_pos), out["log"],
                                 None, action=None, step_wall=0.0,
                                 phase="bifurcation")
                    self.stop_reason = out.get("stop", "stopped")
                    break
                action = np.asarray(out["action"], float).reshape(1, 2)
                t_step = time.time()
                self.sim.step(action, DURATION)
                wall = time.time() - t_step
                self.timing["step_wall_s"].append(wall)
                self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
                tip = self._tip()
                proj = self.tracker.project_continuous(np.asarray(tip["tip_pos_mm"], float))
                entry = self._entry_step(step, tip, proj)
                self._record(step, out["log"]["mode"], tip, proj, out["log"], entry,
                             action=action, step_wall=wall, phase="bifurcation")
                self._checkpoints(step, proj["arc_mm"], proj, tip, phase="bifurcation")

                def _f(x, fmt="{:.3f}"):
                    return "None" if x is None else fmt.format(x)

                rec = self.records[-1]
                print(
                    f"[bif {step:03d}] {out['log']['mode']:<16s} "
                    f"v={_f(out['log'].get('v_cmd'), '{:5.2f}')} "
                    f"w={_f(out['log'].get('omega_cmd'), '{:6.3f}')} "
                    f"arc={proj['arc_mm']:7.2f} dJ={self.s_j - proj['arc_mm']:6.2f} "
                    f"ds={_f(rec.get('ds_mm'), '{:6.3f}')} "
                    f"dm={_f(rec.get('d_material_mm'), '{:6.3f}')} "
                    f"eff={_f(rec.get('advance_efficiency'), '{:5.2f}')} "
                    f"ang={_f(out['log'].get('target_angle_deg'), '{:6.2f}')} "
                    f"tarc={entry['target_arc_mm']:6.2f} tlat={entry['target_lateral_mm']:5.2f} "
                    f"roll={_f(out['log'].get('roll_abs_total_rad'), '{:5.2f}')} "
                    f"rec={out['log'].get('recovery_stage')} "
                    f"gap={_f(self._last_safety().get('min_surface_gap'), '{:.4f}')} "
                    f"wall={wall:5.1f}s", flush=True)
                if self.sim._safety_stopped:
                    self.stop_reason = "safety_latch"
                    break
                if self.stop_reason == "wrong_branch_156":
                    break
                if self.entry_success_streak >= self.cfg.entry_hold_steps:
                    self.stop_reason = "target_branch_entry_achieved"
                    break
                if proj["arc_mm"] >= self.ref.length - 0.5:
                    self.stop_reason = "reference_path_end"
                    break
                if (step - n_replay + 1) % 10 == 0:
                    self._partial_dump(step)
                step += 1
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
            self.stop_reason = "exception"
        self.timing["run_s"] = time.time() - t_run0
        self.timing["bifurcation_s"] = time.time() - t_run0 - self.timing["replay_s"]
        self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
        self._finalize(step)

    # ------------------------------------------------------------------ 输出
    def _finalize(self, n_steps):
        gaps = [t.get("min_surface_gap") for t in self.safety_trace
                if isinstance(t.get("min_surface_gap"), (int, float))]
        gaps = [float(g) for g in gaps if np.isfinite(g)]
        caps = [(t.get("capsule_check") or {}).get("min_gap") for t in self.safety_trace]
        caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]
        caps_old = [(t.get("capsule_check") or {}).get("min_gap_old_slack")
                    for t in self.safety_trace]
        caps_old = [float(g) for g in caps_old if isinstance(g, (int, float)) and np.isfinite(g)]
        spac = [t.get("adjacent_spacing_max_mm") for t in self.safety_trace
                if isinstance(t.get("adjacent_spacing_max_mm"), (int, float))]
        spac = [float(g) for g in spac if np.isfinite(g)]
        last = self.records[-1] if self.records else {}
        summary = {
            "case": "round2_bifurcation_entry",
            "seed": self.args.seed,
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "wire_only": True,
            "switch_arc_mm": float(self.args.switch_arc),
            "n_replay_steps": int(self.timing.get("n_replay_steps", 0)),
            "n_bif_steps": int(max(0, n_steps - self.timing.get("n_replay_steps", 0))),
            "n_env_steps": int(n_steps),
            "n_substeps": len(self.safety_trace),
            "dt_simulation_s": self.sim.dt_simulation,
            "safety_stopped": bool(self.sim._safety_stopped),
            "safety_info": _jsonable(self.sim._safety_info),
            "stop_reason": self.stop_reason,
            "error": self.error,
            "initial_safety": _jsonable(self.initial_safety),
            "replay_mismatch": _jsonable(self.replay_mismatch),
            "reference_path": {
                "file": "data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy",
                "length_mm": self.ref.length,
                "junction_arc_mm": self.s_j,
                "junction_J_mm": np.asarray(self.J, float).tolist(),
                "target_branch": TARGET,
                "other_branch": OTHER,
                "target_attach_mm": float(self.att_t),
                "other_attach_mm": float(self.att_o),
                "target_length_mm": float(self.target_line.length),
                "other_length_mm": float(self.other_line.length),
                "evidence": self.evidence,
            },
            "safety_step_mm": float(self.args.safety_step_mm),
            "entry_criteria": {
                "lateral_max_mm": self.cfg.entry_lateral_max_mm,
                "other_margin_min_mm": self.cfg.entry_other_margin_mm,
                "arc_min_mm": self.cfg.entry_arc_min_mm,
                "hold_steps": self.cfg.entry_hold_steps,
                "progress_min_mm": self.cfg.entry_progress_min_mm,
                "travel_dot_min": self.cfg.entry_travel_dot_min,
            },
            "controller_config": _jsonable(self.cfg.__dict__),
            "min_surface_gap_all_substeps_mm": float(min(gaps)) if gaps else None,
            "min_capsule_gap_all_substeps_mm": float(min(caps)) if caps else None,
            "min_capsule_gap_all_substeps_old_slack_mm": (
                float(min(caps_old)) if caps_old else None),
            "n_substeps_below_minus_tol": int(sum(g < -self.args.tol for g in gaps)),
            "n_capsule_below_minus_tol": int(sum(g < -self.args.tol for g in caps)),
            "max_adjacent_spacing_mm": float(max(spac)) if spac else None,
            "max_arc_mm": self.max_arc_mm,
            "max_arc_step": self.max_arc_step,
            "final_arc_mm": float(last.get("arc_mm", float("nan"))),
            "max_ds_mm": self.max_ds_mm,
            "n_stall_events": len(self.controller.stall_events),
            "recovery_events": self.controller.recovery_events,
            "roll_cmd_total_rad": float(self.controller.roll_cmd_total),
            "roll_abs_budget_used_rad": float(self.controller.bif_roll_abs),
            "anomaly_beams": getattr(self.sim, "_anomaly_beams", []),
            "max_xtip_mm": (float(np.max(self.sim._inserted_lengths))
                            if self.sim._inserted_lengths is not None else None),
            "junction_reached": bool(self.checkpoints.get("junction_approach") is not None),
            "entry_started": bool(self.entry_start_pos is not None),
            "entry_success": bool(self.entry_success_streak >= self.cfg.entry_hold_steps),
            "entry_success_streak": int(self.entry_success_streak),
            "entry_max_target_arc_mm": (float(max(r["target_arc_mm"] for r in self.entry_records))
                                        if self.entry_records else None),
            "entry_max_target_arc_at_lateral_le_mm": (
                float(max([r["target_arc_mm"] for r in self.entry_records
                           if r["target_lateral_mm"] <= self.cfg.entry_lateral_max_mm]
                          or [0.0]))),
            "entry_records": self.entry_records,
            "bifurcation_events": self.controller.bif_events,
            "controller_roll_events": self.controller.roll_events,
            "controller_roll_probe_events": self.controller.probe_events,
            "controller_stall_events": self.controller.stall_events,
            "timing": {
                "build_s": self.timing["build_s"],
                "run_s": self.timing["run_s"],
                "replay_s": self.timing.get("replay_s"),
                "bifurcation_s": self.timing.get("bifurcation_s"),
                "step_wall_s": {
                    "n": len(self.timing["step_wall_s"]),
                    "mean": (float(np.mean(self.timing["step_wall_s"]))
                             if self.timing["step_wall_s"] else None),
                    "p95": (float(np.percentile(self.timing["step_wall_s"], 95))
                            if self.timing["step_wall_s"] else None),
                    "max": (float(np.max(self.timing["step_wall_s"]))
                            if self.timing["step_wall_s"] else None),
                },
                "sim_internal": _jsonable(self.sim.timing),
            },
            "meta": _jsonable(self.scene.meta),
            "checkpoint_keys": sorted(self.checkpoints.keys()),
        }
        out = self.outdir
        (out / "run_round2.json").write_text(
            json.dumps(_jsonable({"summary": summary, "records": self.records,
                                  "safety_trace": self.safety_trace}),
                       ensure_ascii=False, indent=1), encoding="utf-8")

        arrays = {
            "step_arc_mm": np.array([r["arc_mm"] for r in self.records], float),
            "step_lateral_mm": np.array([r["lateral_mm"] for r in self.records], float),
            "step_tip_pos_mm": np.array([r["tip_pos_mm"] for r in self.records], float),
            "step_tip_tangent": np.array([r["tip_tangent"] for r in self.records], float),
            "step_xtips_mm": np.array([r["xtips_mm"] for r in self.records], float),
            "step_rotations_rad": np.array([r["rotations_rad"] for r in self.records], float),
            "step_action": np.array([[0.0, 0.0] if r["action"] is None else r["action"]
                                     for r in self.records], float),
            "step_min_gap_mm": np.array([r["safety"].get("min_surface_gap")
                                         if r["safety"].get("min_surface_gap") is not None
                                         else np.nan for r in self.records], float),
            "step_mode": np.array([r["mode"] for r in self.records]),
            "step_phase": np.array([r["phase"] for r in self.records]),
            "entry_target_arc_mm": np.array([e["target_arc_mm"] for e in self.entry_records], float),
            "entry_target_lateral_mm": np.array([e["target_lateral_mm"] for e in self.entry_records], float),
            "entry_other_lateral_mm": np.array([e["other_lateral_mm"] for e in self.entry_records], float),
            "entry_tip_angle_deg": np.array([e["tip_target_angle_deg"] for e in self.entry_records], float),
            "entry_satisfied": np.array([e["satisfied"] for e in self.entry_records], bool),
        }
        for key, cp in self.checkpoints.items():
            frame = cp.get("frame") if isinstance(cp, dict) else None
            if frame is None:
                continue
            for fk, fv in frame.items():
                if isinstance(fv, np.ndarray):
                    arrays[f"cp_{key}_{fk}"] = fv
                elif fk == "tips":
                    arrays[f"cp_{key}_tips_json"] = np.array(json.dumps(fv))
                elif fk == "safety":
                    arrays[f"cp_{key}_safety_json"] = np.array(json.dumps(fv))
                elif fk == "kin_tables":
                    for i, t in enumerate(fv):
                        for tk, tv in t.items():
                            if isinstance(tv, np.ndarray):
                                arrays[f"cp_{key}_kin{i}_{tk}"] = tv
        np.savez_compressed(out / "run_round2.npz", **arrays)

        with open(out / "safety_trace.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["substep", "ok", "reason", "min_surface_gap", "capsule_min_gap",
                        "capsule_min_gap_old_slack", "n_active", "n_outside_wall",
                        "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                        "inactive_min_gap", "max_slack_mm", "curve_stretch"])
            for t in self.safety_trace:
                cc = t.get("capsule_check") or {}
                w.writerow([t.get("substep"), t.get("ok"), t.get("reason", ""),
                            t.get("min_surface_gap"), cc.get("min_gap"),
                            cc.get("min_gap_old_slack"),
                            t.get("n_active"), t.get("n_outside_wall"),
                            t.get("n_below_tol"), t.get("n_ambiguous"),
                            t.get("adjacent_spacing_max_mm"),
                            t.get("inactive_min_gap"), cc.get("max_slack_mm"),
                            cc.get("curve_stretch")])
        with open(out / "entry_records.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["step", "target_arc_mm", "target_lateral_mm", "other_lateral_mm",
                        "margin_mm", "nearest", "tip_angle_deg", "travel_dot",
                        "d_target_arc_mm", "safety_ok", "satisfied"])
            for e in self.entry_records:
                w.writerow([e["step"], e["target_arc_mm"], e["target_lateral_mm"],
                            e["other_lateral_mm"], e["margin_mm"], e["nearest_branch"],
                            e["tip_target_angle_deg"], e["travel_dot"],
                            e["d_target_arc_mm"], e["safety_ok"], e["satisfied"]])
        with open(out / "bifurcation_events.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            cols = ["arc_mm", "dist_to_junction_mm", "burst_rolls", "burst_rolled_rad",
                    "ang_start_deg", "ang_best_deg", "ang_end_deg", "burst_sign",
                    "end_reason", "improved", "worsened", "action", "roll_total_rad",
                    "roll_abs_total_rad", "pure_roll_total", "roll_disabled"]
            w.writerow(cols)
            for e in self.controller.bif_events:
                w.writerow([e.get(c) for c in cols])

        # 失败前后构型（有则保存）
        fail = getattr(self.sim, "_safety_failure", None)
        if fail:
            fa = {}
            for side in ("before", "after"):
                snap = fail.get(side)
                if not isinstance(snap, dict):
                    continue
                for k in ("coll", "radii", "xtips"):
                    v = snap.get(k)
                    if isinstance(v, np.ndarray):
                        fa[f"{side}_{k}"] = v
                m = snap.get("mapping") or {}
                for k in ("xPointList", "idInstrument", "activated"):
                    v = m.get(k)
                    if isinstance(v, np.ndarray):
                        fa[f"{side}_{k}"] = v
            fa["info_json"] = np.array(json.dumps(_jsonable(fail.get("info"))))
            np.savez_compressed(out / "failure_frames.npz", **fa)

        (out / "timing.json").write_text(
            json.dumps(_jsonable(summary["timing"]), ensure_ascii=False, indent=1),
            encoding="utf-8")
        (out / "checkpoints.json").write_text(
            json.dumps(_jsonable({
                k: {kk: vv for kk, vv in v.items() if kk != "frame"}
                for k, v in self.checkpoints.items()}), ensure_ascii=False, indent=1),
            encoding="utf-8")
        print(json.dumps({k: summary[k] for k in (
            "n_env_steps", "n_substeps", "stop_reason", "max_arc_mm", "max_xtip_mm",
            "junction_reached", "entry_started", "entry_success",
            "entry_max_target_arc_mm", "min_surface_gap_all_substeps_mm",
            "min_capsule_gap_all_substeps_mm",
            "min_capsule_gap_all_substeps_old_slack_mm")}, ensure_ascii=False), flush=True)
        try:
            self.sim.close()
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device-profile", default="simplified_research_v1")
    ap.add_argument("--physics-profile", default="simplified_sphere_line_v1")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--switch-arc", type=float, default=58.4)
    ap.add_argument("--max-bif-steps", type=int, default=90)
    ap.add_argument("--max-wall-min", type=float, default=180.0)
    ap.add_argument("--replay-max-mismatch-mm", type=float, default=0.20)
    ap.add_argument("--round1-json", default=str(_ROOT / "results/main_R1R2/run_R1R2.json"))
    ap.add_argument("--round1-npz", default=str(_ROOT / "results/main_R1R2/run_R1R2.npz"))
    args = ap.parse_args()
    Runner2(args).run()


if __name__ == "__main__":
    main()
