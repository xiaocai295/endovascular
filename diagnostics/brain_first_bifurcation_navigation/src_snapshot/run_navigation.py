"""R1 + R2：真实脑血管入口冷启动 → 连续长距离 → 首个真实分叉目标进入。

- 单 worker、单进程；数值库线程固定 1；
- 冻结配置：simplified_research_v1 + simplified_sphere_line_v1 + v3.3 适配器；
- 参考路径：brain_branch_131_smoothed.npy（入口与 branch_1 逐位一致，
  66.7 mm 后进入 branch_155）；
- 目标分支：brain_branch_155；对照：brain_branch_156；
- 禁止任何虚拟尖端引导；所有动作都是 (基端进给速度, 基端滚转角速度)。

运行示例：
    python run_navigation.py --outdir ../results --seed 0 \
        --max-wall-min 95 --max-env-steps 150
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
CHECKPOINTS_MM = [25.0, 40.0, 55.0, 63.0]
TARGET = "brain_branch_155"
OTHER = "brain_branch_156"


def _quat_axis_x(q) -> np.ndarray:
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat(np.asarray(q, float)).as_matrix()[:, 0]


def _jsonable(x):
    if isinstance(x, dict):
        return {k: _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    return x


class Runner:
    def __init__(self, args):
        self.args = args
        self.outdir = Path(args.outdir)
        self.outdir.mkdir(parents=True, exist_ok=True)
        self.records = []
        self.checkpoints = {}
        self.safety_trace = []
        self.timing = {"build_s": 0.0, "run_s": 0.0, "step_wall_s": [], "step_substep_s": []}
        self.stop_reason = None
        self.error = None

        t0 = time.time()
        self.scene = build_scene(args.device_profile, args.physics_profile,
                                 wire_only=True, seed=args.seed, tol_mm=args.tol)
        self.sim = self.scene.sim
        self.timing["build_s"] = time.time() - t0
        self.initial_safety = self.scene.meta["initial_safety"]

        self.ref = load_path("brain_branch_131")
        self.base = load_path("brain_branch_1")
        branches = BranchSet(["brain_branch_1", "brain_branch_155", "brain_branch_156"])
        J = branches.branch("brain_branch_1").points[-1]
        self.s_j = float(self.ref.s[int(np.argmin(
            np.linalg.norm(self.ref.points - J[None, :], axis=1)))])
        self.J = J
        self.target_line, _ = oriented_from_junction(branches.branch(TARGET), J)
        self.other_line, _ = oriented_from_junction(branches.branch(OTHER), J)
        self.evidence = build_evidence()

        self.tracker = PathTracker(self.ref, window_mm=6.0)
        self.tracker.reset(0)
        cfg = ControllerConfig()
        self.controller = RuleController(
            self.tracker, self.target_line, self.other_line, self.s_j,
            wire_rest_length=float(self.sim._radius_profiles[0].length), cfg=cfg)

        self.checkpoint_done = set()
        self.junction_reached = False
        self.entry_success_streak = 0
        self.entry_records = []
        self.prev_arc = None
        self.prev_target_arc = None
        self.first_failure = None

    # ------------------------------------------------------------------
    def _dofs(self) -> np.ndarray:
        return np.array(self.sim._instruments_combined.DOFs.position.value, dtype=float)

    def _sample_prox(self, x_rest):
        return self.sim._kinematics.sample(0, x_rest, self._dofs())

    def _tip(self):
        tips = self.sim.instrument_tips()
        if not tips:
            raise RuntimeError("instrument_tips 为空")
        return tips[0]

    def _snapshot_frame(self) -> dict:
        snap = self.sim._mapping_snapshots[-1]
        m = snap["mapping"]
        info = self.sim._safety_trace[-1] if self.sim._safety_trace else {}
        return {
            "dofs": np.array(self.sim._instruments_combined.DOFs.position.value, dtype=np.float32),
            "coll": np.asarray(snap["coll"], dtype=np.float32),
            "radii": np.asarray(snap["radii"], dtype=np.float32),
            "active": np.asarray(m["activated"], dtype=bool),
            "xpl": np.asarray(m["xPointList"], dtype=np.float32),
            "ids": np.asarray(m["idInstrument"], dtype=np.int32),
            "xtips": np.asarray(snap["xtips"], dtype=np.float64),
            "rotations": np.asarray(self.sim._rotations, dtype=np.float64),
            "tips": self.sim.instrument_tips(),
            "safety": {k: info.get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "adjacent_spacing_p95_mm", "inactive_min_gap", "inactive_n_unique",
                "inactive_violation", "capsule_check")},
        }

    def run(self):
        args = self.args
        wall_budget = args.max_wall_min * 60.0
        t_run0 = time.time()
        tip = self._tip()
        proj = self.tracker.project(np.asarray(tip["tip_pos_mm"], float))
        self.prev_arc = proj["arc_mm"]
        self._record(-1, "initial", tip, proj, None, None)
        self.checkpoints["initial"] = self._snapshot_frame()

        step = 0
        try:
            while True:
                if self.sim._safety_stopped:
                    self.stop_reason = "safety_latch"
                    break
                if step >= args.max_env_steps:
                    self.stop_reason = "max_env_steps"
                    break
                if time.time() - t_run0 > wall_budget:
                    self.stop_reason = "wall_budget"
                    break
                tip_pos = np.asarray(tip["tip_pos_mm"], float)
                tip_tan = np.asarray(tip["tip_tangent"], float)
                out = self.controller.step(tip_pos, tip_tan, self._sample_prox, self.prev_arc)
                action = np.asarray(out["action"], float)
                t0 = time.time()
                self.sim.step(action, DURATION)
                step_wall = time.time() - t0
                self.timing["step_wall_s"].append(step_wall)
                self.timing["step_substep_s"].append(
                    step_wall / max(1, int(round(DURATION / self.sim.dt_simulation))))
                self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])

                tip = self._tip()
                proj = self.tracker.project(np.asarray(tip["tip_pos_mm"], float))
                entry = self.controller.target_entry_status(np.asarray(tip["tip_pos_mm"], float))
                self._record(step, out["log"]["mode"], tip, proj, out["log"], entry,
                             action=action, step_wall=step_wall)
                self._checkpoints(step, proj["arc_mm"], tip, proj)
                self._update_entry(step, proj, tip, entry)
                self.prev_arc = proj["arc_mm"]
                print(
                    f"[step {step:03d}] {out['log']['mode']:<10s} "
                    f"v={out['log'].get('v_cmd'):>6.2f} w={out['log'].get('omega_cmd'):>6.3f} "
                    f"arc={proj['arc_mm']:7.2f} lat={proj['lateral_mm']:5.2f} "
                    f"xtip={np.asarray(self.sim._inserted_lengths)[0]:7.2f} "
                    f"gap={self.sim._safety_trace[-1].get('min_surface_gap')} "
                    f"cap={(self.sim._safety_trace[-1].get('capsule_check') or {}).get('min_gap')} "
                    f"wall={step_wall:5.1f}s", flush=True)
                if out.get("stop"):
                    self.stop_reason = out["stop"]
                    break
                if self.sim._safety_stopped:
                    self.stop_reason = "safety_latch"
                    break
                if self.entry_success_streak >= 2:
                    self.stop_reason = "target_branch_entry_achieved"
                    break
                if proj["arc_mm"] >= self.ref.length - 0.5:
                    self.stop_reason = "reference_path_end"
                    break
                step += 1
        except Exception as exc:
            self.error = f"{type(exc).__name__}: {exc}"
            self.stop_reason = "exception"
            try:
                tip = self._tip()
            except Exception:
                pass
        self.timing["run_s"] = time.time() - t_run0
        self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
        self._finalize(step)

    # ------------------------------------------------------------------
    def _record(self, step, mode, tip, proj, ctrl, entry, action=None, step_wall=None):
        info = self.sim._safety_trace[-1] if self.sim._safety_trace else {}
        rec = {
            "step": int(step),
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
            "path_tangent": proj["tangent"],
            "curvature_1_per_mm": proj["curvature_1_per_mm"],
            "safety": {k: info.get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "adjacent_spacing_p95_mm", "material_gap_max_mm",
                "inactive_min_gap", "inactive_n_unique", "inactive_violation")},
            "capsule": (info.get("capsule_check") or {}).get("min_gap"),
            "capsule_samples": (info.get("capsule_check") or {}).get("n_samples"),
            "controller": ctrl,
            "entry": entry,
            "step_wall_s": step_wall,
            "safety_stopped": bool(self.sim._safety_stopped),
        }
        self.records.append(rec)

    def _checkpoints(self, step, arc, tip, proj):
        for c in CHECKPOINTS_MM:
            key = f"arc_{int(c)}mm"
            if key in self.checkpoint_done:
                continue
            if arc >= c:
                self.checkpoint_done.add(key)
                self.checkpoints[key] = {
                    "step": int(step), "arc_mm": float(arc),
                    "lateral_mm": proj["lateral_mm"],
                    "frame": self._snapshot_frame(),
                }
                print(f"[checkpoint] {key} step={step} arc={arc:.2f} lateral={proj['lateral_mm']:.3f}",
                      flush=True)
        if not self.junction_reached and arc >= self.s_j - 1.0:
            self.junction_reached = True
            self.checkpoints["junction_approach"] = {
                "step": int(step), "arc_mm": float(arc),
                "s_junction_mm": float(self.s_j),
                "frame": self._snapshot_frame(),
            }
            print(f"[checkpoint] junction_approach step={step} arc={arc:.2f}", flush=True)

    def _update_entry(self, step, proj, tip, entry):
        if proj["arc_mm"] < self.s_j - 0.5:
            self.entry_success_streak = 0
            return
        tan_t = np.asarray(entry["target_tangent"], float)
        tip_tan = np.asarray(tip["tip_tangent"], float)
        align = float(np.clip(np.dot(tan_t, tip_tan), -1, 1))
        arc_t = entry["target_arc_mm"]
        d_arc = None if self.prev_target_arc is None else arc_t - self.prev_target_arc
        self.prev_target_arc = arc_t
        sat = (
            entry["target_lateral_mm"] <= 0.65
            and arc_t >= 2.0
            and align >= 0.5
            and (d_arc is None or d_arc >= 0.05)
            and entry["nearest_branch"] == "target"
        )
        self.entry_records.append({
            "step": int(step), "target_arc_mm": float(arc_t),
            "target_lateral_mm": float(entry["target_lateral_mm"]),
            "other_lateral_mm": float(entry["other_lateral_mm"]),
            "nearest_branch": entry["nearest_branch"],
            "tip_target_alignment": align,
            "d_target_arc_mm": d_arc,
            "satisfied": bool(sat),
        })
        if sat:
            self.entry_success_streak += 1
        else:
            self.entry_success_streak = 0

    # ------------------------------------------------------------------
    def _finalize(self, n_steps):
        gaps = [t.get("min_surface_gap") for t in self.safety_trace
                if isinstance(t.get("min_surface_gap"), (int, float))]
        gaps = [float(g) for g in gaps if np.isfinite(g)]
        caps = [((t.get("capsule_check") or {}).get("min_gap")) for t in self.safety_trace]
        caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]
        spac = [t.get("adjacent_spacing_max_mm") for t in self.safety_trace
                if isinstance(t.get("adjacent_spacing_max_mm"), (int, float))]
        spac = [float(g) for g in spac if np.isfinite(g)]

        last = self.records[-1] if self.records else {}
        summary = {
            "case": "R1_R2",
            "seed": self.args.seed,
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "wire_only": True,
            "n_env_steps": int(n_steps),
            "n_substeps": len(self.safety_trace),
            "dt_simulation_s": self.sim.dt_simulation,
            "safety_stopped": bool(self.sim._safety_stopped),
            "safety_info": _jsonable(self.sim._safety_info),
            "stop_reason": self.stop_reason,
            "error": self.error,
            "initial_safety": _jsonable(self.initial_safety),
            "reference_path": {
                "file": "data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy",
                "length_mm": self.ref.length,
                "junction_arc_mm": self.s_j,
                "target_branch": TARGET,
                "other_branch": OTHER,
                "evidence": self.evidence,
            },
            "min_surface_gap_all_substeps_mm": float(min(gaps)) if gaps else None,
            "min_capsule_gap_all_substeps_mm": float(min(caps)) if caps else None,
            "n_substeps_below_minus_tol": int(sum(g < -self.args.tol for g in gaps)),
            "max_adjacent_spacing_mm": float(max(spac)) if spac else None,
            "max_arc_mm": float(last.get("arc_mm", np.nan)),
            "max_xtip_mm": float(np.max(self.sim._inserted_lengths)) if self.sim._inserted_lengths is not None else None,
            "junction_reached": bool(self.junction_reached),
            "entry_success": bool(self.entry_success_streak >= 2),
            "entry_success_streak": int(self.entry_success_streak),
            "entry_records": self.entry_records,
            "controller_roll_events": self.controller.roll_events,
            "controller_roll_probe_events": self.controller.probe_events,
            "controller_stall_events": self.controller.stall_events,
            "timing": {
                "build_s": self.timing["build_s"],
                "run_s": self.timing["run_s"],
                "step_wall_s": {
                    "n": len(self.timing["step_wall_s"]),
                    "mean": float(np.mean(self.timing["step_wall_s"])) if self.timing["step_wall_s"] else None,
                    "p95": float(np.percentile(self.timing["step_wall_s"], 95)) if self.timing["step_wall_s"] else None,
                    "max": float(np.max(self.timing["step_wall_s"])) if self.timing["step_wall_s"] else None,
                },
                "substep_wall_s": {
                    "mean": float(np.mean(self.timing["step_substep_s"])) if self.timing["step_substep_s"] else None,
                },
                "sim_internal": _jsonable(self.sim.timing),
            },
            "meta": _jsonable(self.scene.meta),
            "checkpoint_keys": sorted(self.checkpoints.keys()),
        }
        out = self.outdir
        (out / "run_R1R2.json").write_text(
            json.dumps(_jsonable({"summary": summary, "records": self.records,
                                  "safety_trace": self.safety_trace}),
                       ensure_ascii=False, indent=1), encoding="utf-8")

        # NPZ：逐环境步标量/小数组 + 检查点完整帧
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
        np.savez_compressed(out / "run_R1R2.npz", **arrays)

        with open(out / "safety_trace.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["substep", "ok", "reason", "min_surface_gap", "capsule_min_gap",
                        "n_active", "n_outside_wall", "n_below_tol", "n_ambiguous",
                        "adjacent_spacing_max_mm", "inactive_min_gap"])
            for t in self.safety_trace:
                cc = t.get("capsule_check") or {}
                w.writerow([t.get("substep"), t.get("ok"), t.get("reason", ""),
                            t.get("min_surface_gap"), cc.get("min_gap"),
                            t.get("n_active"), t.get("n_outside_wall"),
                            t.get("n_below_tol"), t.get("n_ambiguous"),
                            t.get("adjacent_spacing_max_mm"),
                            t.get("inactive_min_gap")])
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
            "junction_reached", "entry_success", "min_surface_gap_all_substeps_mm",
            "min_capsule_gap_all_substeps_mm", "max_adjacent_spacing_mm")},
            ensure_ascii=False), flush=True)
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
    ap.add_argument("--max-env-steps", type=int, default=150)
    ap.add_argument("--max-wall-min", type=float, default=95.0)
    args = ap.parse_args()
    Runner(args).run()


if __name__ == "__main__":
    main()
