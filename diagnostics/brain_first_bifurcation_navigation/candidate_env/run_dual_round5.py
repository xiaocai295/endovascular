"""Round 5：双器械回放 Round 4 实际动作序列 → 局部连续安全界认证 → 进入 branch_155。

流程（单 worker、单线程）：
1. 相同 seed 冷启动（与 Round 4 相同的两器械初始状态、导丝初始滚转）；
2. 回放 Round 4 正式运行的实际动作 0–65（最后一条只执行 5 子步的动作不作为完整动作）；
   回放期间执行完整安全检查（含 Round 5 局部连续认证）；
3. 校验 25/40/55/62/64 mm 检查点、两器械插入量与尖端构型；
4. 到达 64 mm 后：导管基端保持，导丝有限推进 + 响应式方向调整（沿用既有
   位置相关前视与统一滚转预算），进入 branch_155；
5. 记录真实阶段前后状态、逐动作响应、精化过程与失败构型。

不修改物理/器械/路径参数；不启动 SAC；不做参数扫描。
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
from dual_controller import DualConfig, DualRuleController
from collision_radius import envelope_radius_from_material, radius_jump_boundary_report

DURATION = 1.0 / 7.5
TARGET = "brain_branch_155"
OTHER = "brain_branch_156"
CHECKPOINTS_MM = [25.0, 40.0, 55.0, 62.0, 64.0]
ROUND4_LATCH_ARC_MM = 64.43232902601754
_ROOT = Path(__file__).resolve().parents[1]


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


def _proc_status():
    out = {}
    try:
        with open("/proc/self/status", encoding="utf-8") as fh:
            for line in fh:
                if line.startswith(("VmRSS:", "VmSize:", "Threads:")):
                    k, v = line.split(":", 1)
                    out[k] = v.strip()
    except Exception:
        pass
    try:
        with open("/proc/meminfo", encoding="utf-8") as fh:
            for line in fh:
                if line.startswith(("MemAvailable:", "MemFree:")):
                    k, v = line.split(":", 1)
                    out[k] = v.strip()
    except Exception:
        pass
    return out


class Runner5:
    def __init__(self, args):
        self.args = args
        self.outdir = Path(args.outdir)
        self.outdir.mkdir(parents=True, exist_ok=True)
        self.records = []
        self.checkpoints = {}
        self.safety_trace = []
        self.entry_records = []
        self.replay_check = []
        self.refinement_events = []
        self.stop_reason = None
        self.error = None
        self.phase = "replay"
        self.timing = {"build_s": 0.0, "replay_s": 0.0, "entry_s": 0.0,
                       "step_wall_s": []}
        self.max_arc_mm = 0.0
        self.entry_start_pos = None
        self.entry_success_streak = 0
        self.entry_first_arc = None
        self.prev_target_arc = None
        self.wrong_streak = 0
        self.health = []
        self.roll_sign = 1.0
        self.roll_probe = None
        self.replay_roll_total = 0.0
        self.replay_normal_roll = 0.0

        t0 = time.time()
        self.scene = build_scene(args.device_profile, args.physics_profile,
                                 wire_only=False, seed=args.seed, tol_mm=args.tol,
                                 safety_step_mm=args.safety_step_mm)
        self.sim = self.scene.sim
        self.sim._safety_fn.step_mm = float(args.safety_step_mm)
        self.timing["build_s"] = time.time() - t0
        self.initial_safety = self.scene.meta["initial_safety"]
        self.profiles = list(self.sim._radius_profiles)

        self.ref = load_path("brain_branch_131")
        branches = BranchSet(["brain_branch_1", "brain_branch_155", "brain_branch_156"])
        J = branches.branch("brain_branch_1").points[-1]
        self.J = J
        self.s_j = float(self.ref.s[int(np.argmin(
            np.linalg.norm(self.ref.points - J[None, :], axis=1)))])
        self.target_line, self.att_t = oriented_from_junction(branches.branch(TARGET), J)
        self.other_line, self.att_o = oriented_from_junction(branches.branch(OTHER), J)
        self.evidence = build_evidence()
        self.tracker_w = PathTracker(self.ref, window_mm=6.0)
        self.tracker_c = PathTracker(self.ref, window_mm=6.0)
        self.tracker_w.reset(0)
        self.tracker_c.reset(0)
        self.cfg = ControllerConfig()
        self.cfg.max_recoveries = 0
        self.wire_ctrl = RuleController(
            self.tracker_w, self.target_line, self.other_line, self.s_j,
            wire_rest_length=float(self.profiles[0].length), cfg=self.cfg)
        self.dual_cfg = DualConfig()
        self.dual_cfg.hold_catheter = True
        self.dual_cfg.max_interventions = 1
        self.dual_cfg.cath_intervention_advance_mm = 0.5
        self.dual_cfg.cath_intervention_v = 2.0
        self.dual = DualRuleController(self.wire_ctrl, self.tracker_w,
                                       self.tracker_c, self.dual_cfg,
                                       ref_length=self.ref.length,
                                       step_dt=float(args.step_dt))
        self.clearance_s = np.asarray(self.ref.s, float)
        self.clearance_r = np.asarray(
            self.sim._safety_fn.query.signed_clearance_simple(self.ref.points), float)
        r4 = json.loads(Path(args.round4_json).read_text())
        self.r4 = r4

    # ------------------------------------------------------------------
    def vessel_clearance_at(self, s: float, lookahead_mm: float) -> float:
        i0 = int(np.searchsorted(self.clearance_s, float(s), side="left"))
        i1 = int(np.searchsorted(self.clearance_s, float(s) + float(lookahead_mm),
                                 side="right")) - 1
        i0 = max(0, min(i0, len(self.clearance_s) - 1))
        i1 = max(i0, min(i1, len(self.clearance_s) - 1))
        return float(np.min(self.clearance_r[i0:i1 + 1]))

    def _dofs(self):
        return np.array(self.sim._instruments_combined.DOFs.position.value, dtype=float)

    def _sample_wire(self, x_rest):
        return self.sim._kinematics.sample(0, x_rest, self._dofs())

    def _tips_pair(self):
        tips = self.sim.instrument_tips()
        if len(tips) != 2:
            raise RuntimeError(f"期望 2 台器械，实际 {len(tips)}")
        return tips

    def _last_safety(self) -> dict:
        return self.sim._safety_trace[-1] if self.sim._safety_trace else {}

    def _clearance(self) -> dict:
        info = self._last_safety()
        cap = info.get("capsule_check") or {}
        return {"min_surface_gap": info.get("min_surface_gap"),
                "capsule_min_gap": cap.get("min_gap"),
                "n_active": info.get("n_active"),
                "ok": info.get("ok")}

    def _refinement_summary(self, info):
        ref = info.get("continuous_refinement")
        if not ref:
            return None
        out = {"all_passed": bool(ref.get("all_passed")),
               "bound_mm": ref.get("bound_mm"),
               "n_segments": ref.get("n_segments")}
        segs = []
        for s in ref.get("segments") or []:
            rr = s.get("refine") or {}
            pieces = []
            for p in rr.get("pieces") or []:
                pieces.append({
                    "global_rest_mm": p.get("global_rest_mm"),
                    "owner": p.get("owner_instrument"),
                    "cover": p.get("cover_instruments"),
                    "radius_env_mm": p.get("radius_env_mm"),
                    "bound_mm": p.get("bound_mm"),
                    "gap_min_sampled_mm": p.get("gap_min_sampled_mm"),
                    "status": p.get("status"),
                })
            segs.append({"m0": (s.get("segment") or {}).get("m0"),
                         "m1": (s.get("segment") or {}).get("m1"),
                         "passed": rr.get("passed"),
                         "bound_mm": rr.get("bound_mm"),
                         "n_pieces": rr.get("n_pieces"),
                         "pieces": pieces,
                         "n_points": rr.get("n_points")})
        out["segments"] = segs
        return out

    def _exposed_arc_mm(self, xtip_w: float, xtip_c: float) -> dict:
        e = float(xtip_w - xtip_c)
        out = {"material_mm": e, "arc_mm": None, "n_samples": 0}
        if e <= 1e-6:
            out["arc_mm"] = 0.0
            return out
        L = float(self.profiles[0].length)
        a, b = max(0.0, L - e), L
        n_sub = int(max(8, min(4000, np.ceil(e / 0.05))))
        try:
            dofs = self._dofs()
            P, _ = self.sim._kinematics.curve_samples(0, a, b, dofs, n_sub)
            p0, _, _, _, _ = self.sim._kinematics.sample(0, a, dofs)
            p1, _, _, _, _ = self.sim._kinematics.sample(0, b, dofs)
            pts = np.vstack([np.asarray(p0, float)[None, :], P,
                             np.asarray(p1, float)[None, :]])
            out["arc_mm"] = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
            out["n_samples"] = int(len(pts))
        except Exception as exc:
            out["error"] = f"{type(exc).__name__}: {exc}"
        return out

    # ------------------------------------------------------------- preflight
    def preflight(self):
        tips = self._tips_pair()
        snap = self.sim._mapping_snapshots[-1]
        m = snap["mapping"]
        coll = np.asarray(snap["coll"], float)
        radii = np.asarray(snap["radii"], float)
        xpl = np.asarray(m["xPointList"], float)
        ids = np.asarray(m["idInstrument"], int)
        xtips = np.asarray(snap["xtips"], float)
        exp_r = envelope_radius_from_material(self.profiles, xpl, ids, xtips)
        out = {
            "n_devices": len(self.profiles),
            "initial_xtips_mm": xtips.tolist(),
            "initial_rotations_rad": np.asarray(self.sim._rotations, float).tolist(),
            "initial_tips": tips,
            "n_collision_points": int(len(coll)),
            "n_active": int(np.sum(np.asarray(m["activated"], bool))),
            "max_abs_radius_diff_mm": float(np.max(np.abs(radii - exp_r))),
            "boundary_audit": radius_jump_boundary_report(
                self.profiles, xtips, xpl, ids, radii),
            "mapping_consistency": _jsonable(self.sim._mapping_consistency),
        }
        r4rec = (self.r4.get("records") or [])
        if r4rec:
            r4_init = r4rec[0]
            out["round4_initial_rotation_rad"] = (r4_init.get("rotations_rad") or [None])[0]
            out["initial_rotation_matches_round4"] = bool(
                abs(float(out["round4_initial_rotation_rad"])
                    - float(out["initial_rotations_rad"][0])) < 1e-12)
        self.preflight_info = out
        (self.outdir / "preflight.json").write_text(
            json.dumps(_jsonable(out), ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[preflight] n_pts={len(coll)} max|dR|={out['max_abs_radius_diff_mm']:.2e} "
              f"init_rot={out['initial_rotations_rad']} "
              f"match_round4={out.get('initial_rotation_matches_round4')}", flush=True)
        if out["max_abs_radius_diff_mm"] > 1e-9:
            raise RuntimeError("初始映射半径不一致")

    # ------------------------------------------------------------- frame
    def _snapshot_frame(self) -> dict:
        snap = self.sim._mapping_snapshots[-1]
        m = snap["mapping"]
        coll = np.asarray(snap["coll"], float)
        radii = np.asarray(snap["radii"], float)
        ids = np.asarray(m["idInstrument"], int)
        xpl = np.asarray(m["xPointList"], float)
        xtips = np.asarray(snap["xtips"], float)
        lens = np.array([p.length for p in self.profiles])
        gm = xpl + (xtips[ids] - lens[ids])
        sd = np.asarray(self.sim._safety_fn.query.signed_clearance_simple(coll), float)
        gap = sd - radii
        near = gap < 0.10
        kin_tables = []
        for t in self.sim._kinematics.tables:
            kin_tables.append({
                "name": t.name,
                "curv_abs": np.asarray(t.curv_abs, float).copy(),
                "edge_list": np.asarray(t.edge_list, np.int64).copy(),
                "length_list": np.asarray(t.length_list, float).copy(),
            })
        return {
            "dofs": np.array(self.sim._instruments_combined.DOFs.position.value,
                             np.float32),
            "coll": coll.astype(np.float32),
            "radii": radii.astype(np.float32),
            "ids": ids.astype(np.int32),
            "xpl": xpl.astype(np.float32),
            "global_material": gm.astype(np.float32),
            "active": np.asarray(m["activated"], bool),
            "xtips": xtips,
            "rotations": np.asarray(self.sim._rotations, float),
            "tips": self.sim.instrument_tips(),
            "near_wall_points": coll[near].astype(np.float32),
            "near_wall_gap": gap[near].astype(np.float32),
            "near_wall_gm": gm[near].astype(np.float32),
            "near_wall_ids": ids[near].astype(np.int32),
            "near_wall_radius": radii[near].astype(np.float32),
            "boundary_audit": radius_jump_boundary_report(
                self.profiles, xtips, xpl, ids, radii),
            "safety": {k: self._last_safety().get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "inactive_min_gap", "inactive_n_unique", "inactive_violation",
                "capsule_check", "worst_material_mm", "worst_global_index",
                "capsule_refined_pass", "capsule_refined_bound_mm")},
            "refinement": self._refinement_summary(self._last_safety()),
            "kin_tables": kin_tables,
        }

    # ------------------------------------------------------------- record
    def _record(self, step, mode, tips, projs, ctrl, entry, action=None,
                step_wall=None, phase=None, exposed=None, spatial=None):
        info = self._last_safety()
        tw, tc_ = tips[0], tips[1]
        xtips = np.asarray(self.sim._inserted_lengths, float)
        rots = np.asarray(self.sim._rotations, float)
        rec = {
            "step": int(step), "phase": phase or self.phase, "mode": mode,
            "action": None if action is None else np.asarray(action, float).reshape(-1).tolist(),
            "xtips_mm": xtips.tolist(), "rotations_rad": rots.tolist(),
            "tips": tips,
            "tip_pos_mm": tw["tip_pos_mm"], "tip_tangent": tw["tip_tangent"],
            "cath_tip_pos_mm": tc_["tip_pos_mm"],
            "cath_tip_tangent": tc_["tip_tangent"],
            "arc_mm": float(projs[0]["arc_mm"]),
            "lateral_mm": float(projs[0]["lateral_mm"]),
            "cath_arc_mm": float(projs[1]["arc_mm"]),
            "cath_lateral_mm": float(projs[1]["lateral_mm"]),
            "ds_mm": (None if not ctrl else ctrl.get("ds_wire_mm")),
            "cath_ds_mm": (None if not ctrl else ctrl.get("ds_cath_mm")),
            "material_mm": float(xtips[0]), "cath_material_mm": float(xtips[1]),
            "d_material_mm": (None if not self.records else
                              float(xtips[0] - self.records[-1]["material_mm"])),
            "cath_d_material_mm": (None if not self.records else
                                   float(xtips[1] - self.records[-1]["cath_material_mm"])),
            "rotation_rad": float(rots[0]), "cath_rotation_rad": float(rots[1]),
            "d_rotation_rad": (None if not self.records else
                               float(rots[0] - self.records[-1]["rotation_rad"])),
            "cath_d_rotation_rad": (None if not self.records else
                                    float(rots[1] - self.records[-1]["cath_rotation_rad"])),
            "exposure_material_mm": (float(xtips[0] - xtips[1])
                                     if exposed is None else exposed.get("material_mm")),
            "exposure_arc_mm": (None if exposed is None else exposed.get("arc_mm")),
            "tip_spatial_distance_mm": spatial,
            "tip_angle_vs_path_deg": None if not ctrl else ctrl.get("tip_angle_vs_path_deg"),
            "path_tangent": projs[0]["tangent"],
            "curvature_1_per_mm": projs[0]["curvature_1_per_mm"],
            "safety": {k: info.get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "inactive_min_gap", "inactive_violation",
                "sphere_violation", "capsule_violation",
                "capsule_violation_conservative", "capsule_refined_pass",
                "capsule_refined_bound_mm", "mapping_consistency")},
            "capsule": (info.get("capsule_check") or {}).get("min_gap"),
            "capsule_old_slack": (info.get("capsule_check") or {}).get("min_gap_old_slack"),
            "refinement": self._refinement_summary(info),
            "controller": ctrl, "entry": entry,
            "step_wall_s": step_wall,
            "safety_stopped": bool(self.sim._safety_stopped),
        }
        self.records.append(rec)
        if float(rec["arc_mm"]) > self.max_arc_mm:
            self.max_arc_mm = float(rec["arc_mm"])
        if rec.get("refinement"):
            self.refinement_events.append({
                "step": int(step), "phase": rec["phase"],
                "arc_mm": float(rec["arc_mm"]),
                "refinement": rec["refinement"]})
        return rec

    # ------------------------------------------------------------- replay
    def replay(self):
        recs = {int(r["step"]): r for r in (self.r4.get("records") or [])
                if int(r["step"]) >= 0}
        last = int(self.args.replay_last_step)
        steps = [k for k in sorted(recs) if k <= last]
        print(f"[replay] 计划回放 {len(steps)} 条动作（0–{last}；"
              f"最后一条历史动作 66 不作为完整动作）", flush=True)
        tips = self._tips_pair()
        proj = [self.tracker_w.project_continuous(
                    np.asarray(tips[0]["tip_pos_mm"], float)),
                self.tracker_c.project_continuous(
                    np.asarray(tips[1]["tip_pos_mm"], float))]
        self._record(-1, "initial", tips, proj, None, None, phase="replay",
                     exposed=self._exposed_arc_mm(*map(float, self.sim._inserted_lengths)),
                     spatial=tips[0].get("tip_spatial_distance_mm"))
        self.checkpoints["initial"] = {"step": -1, "arc_mm": float(proj[0]["arc_mm"]),
                                       "frame": self._snapshot_frame()}
        max_d = {"arc": 0.0, "xtip": 0.0, "tip": 0.0, "ctip": 0.0}
        self.replay_max_delta = max_d
        for k in steps:
            r4r = recs[k]
            raw = r4r.get("action")
            if raw is None:
                print(f"[replay] step {k} 无动作，停止回放", flush=True)
                break
            action = np.asarray(raw, float).reshape(2, 2)
            # 标定滚转方向：在 probe 动作前后测量 J 头弯曲方向旋转
            if k == 9:
                try:
                    ax0, bd0 = self.wire_ctrl.tip_geometry(
                        np.asarray(tips[0]["tip_pos_mm"], float),
                        np.asarray(tips[0]["tip_tangent"], float), self._sample_wire)
                except Exception:
                    ax0, bd0 = None, None
            else:
                ax0, bd0 = None, None
            t_step = time.time()
            self.sim.step(action, DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            tips = self._tips_pair()
            proj = [self.tracker_w.project_continuous(
                        np.asarray(tips[0]["tip_pos_mm"], float)),
                    self.tracker_c.project_continuous(
                        np.asarray(tips[1]["tip_pos_mm"], float))]
            if ax0 is not None and bd0 is not None:
                try:
                    ax1, bd1 = self.wire_ctrl.tip_geometry(
                        np.asarray(tips[0]["tip_pos_mm"], float),
                        np.asarray(tips[0]["tip_tangent"], float), self._sample_wire)
                    if ax1 is not None and bd1 is not None:
                        ax = ax0 + ax1
                        n = float(np.linalg.norm(ax))
                        if n > 1e-9:
                            ax = ax / n
                            ang = float(np.arctan2(
                                np.dot(np.cross(bd0, bd1), ax),
                                np.clip(np.dot(bd0, bd1), -1, 1)))
                            if abs(ang) > 0.05:
                                self.roll_sign = 1.0 if ang > 0 else -1.0
                            self.roll_probe = {"measured_rotation_rad": ang,
                                               "roll_sign": self.roll_sign}
                except Exception as exc:
                    self.roll_probe = {"error": f"{type(exc).__name__}: {exc}"}
            # 回放一致性
            arc_now = float(proj[0]["arc_mm"])
            xtip_now = float(np.asarray(self.sim._inserted_lengths, float)[0])
            p_now = np.asarray(tips[0]["tip_pos_mm"], float)
            c_now = np.asarray(tips[1]["tip_pos_mm"], float)
            d_arc = abs(arc_now - float(r4r["arc_mm"]))
            d_xtip = abs(xtip_now - float(r4r["xtips_mm"][0]))
            d_tip = float(np.linalg.norm(p_now - np.asarray(r4r["tip_pos_mm"], float)))
            d_ctip = float(np.linalg.norm(c_now - np.asarray(
                r4r.get("cath_tip_pos_mm") or r4r["tip_pos_mm"], float)))
            max_d["arc"] = max(max_d["arc"], d_arc)
            max_d["xtip"] = max(max_d["xtip"], d_xtip)
            max_d["tip"] = max(max_d["tip"], d_tip)
            max_d["ctip"] = max(max_d["ctip"], d_ctip)
            self.replay_check.append({"step": int(k), "d_arc_mm": d_arc,
                                      "d_xtip_mm": d_xtip, "d_tip_mm": d_tip,
                                      "d_cath_tip_mm": d_ctip})
            exposed = self._exposed_arc_mm(
                float(np.asarray(self.sim._inserted_lengths)[0]),
                float(np.asarray(self.sim._inserted_lengths)[1]))
            rec = self._record(k, "replay", tips, proj, None, None, action=action,
                               step_wall=wall, phase="replay", exposed=exposed,
                               spatial=tips[0].get("tip_spatial_distance_mm"))
            # 检查点
            for c in CHECKPOINTS_MM:
                key = f"arc_{int(c)}mm"
                if key in self.checkpoints or arc_now < c:
                    continue
                cp = {"step": int(k), "arc_mm": float(arc_now),
                      "cath_arc_mm": float(proj[1]["arc_mm"]),
                      "frame": self._snapshot_frame(),
                      "round4_step": int(k),
                      "round4_arc_mm": float(r4r["arc_mm"]),
                      "delta_tip_mm": d_tip}
                self.checkpoints[key] = cp
                self._compare_r4_checkpoint(key, k)
                print(f"[checkpoint] {key} step={k} arc={arc_now:.3f} "
                      f"delta_tip={d_tip:.4f}", flush=True)
            gap = self._last_safety().get("min_surface_gap")
            print(f"[replay {k:03d}] arc={arc_now:7.2f} carc={proj[1]['arc_mm']:7.2f} "
                  f"xw={xtip_now:7.2f} "
                  f"gap={'None' if gap is None else format(gap, '.4f')} "
                  f"cap={self._last_safety().get('capsule_check', {}).get('min_gap')} "
                  f"refined={self._last_safety().get('capsule_refined_pass')} "
                  f"wall={wall:5.1f}s", flush=True)
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch_during_replay"
                print(f"[replay] 安全锁存于 step {k}: "
                      f"{self._last_safety().get('reason')}", flush=True)
                return False
            if d_tip > 0.05 and getattr(self, "first_divergence", None) is None:
                self.first_divergence = {
                    "step": int(k), "arc_mm": float(arc_now),
                    "d_tip_mm": float(d_tip), "d_arc_mm": float(d_arc),
                    "d_xtip_mm": float(d_xtip),
                    "boundary": {
                        "n_adjusted": int(self.sim._diag_map.nBoundaryAdjusted.value),
                        "global": list(map(float,
                                           self.sim._diag_map.boundaryGlobalOut.value)),
                        "dist_mm": list(map(float,
                                            self.sim._diag_map.boundaryDistOut.value))},
                    "tip_contact": self._tip_contact_info(),
                    "safety": self._last_safety().get("reason"),
                }
                print(f"[replay] 首次轨迹差异 step {k}: d_tip={d_tip:.4f} mm "
                      f"arc={arc_now:.3f} tip_contact={self.first_divergence['tip_contact']}",
                      flush=True)
            if d_tip > self.args.replay_max_mismatch_mm:
                if not self.args.allow_replay_divergence:
                    self.stop_reason = "replay_mismatch"
                    print(f"[replay] 一致性超限 step {k}: {d_tip:.3f} mm", flush=True)
                    return False
            if (k + 1) % 10 == 0:
                self.health.append({"phase": "replay", "step": int(k),
                                    "wall_s": float(time.time() - self.t_start),
                                    "proc": _proc_status()})
        print(f"[replay] 完成，最大偏差 arc={max_d['arc']:.6f} xtip={max_d['xtip']:.6f} "
              f"tip={max_d['tip']:.6f} cath_tip={max_d['ctip']:.6f}; "
              f"roll_sign={self.roll_sign:+.0f} probe={self.roll_probe}", flush=True)
        return True

    def _tip_contact_info(self):
        try:
            xpl = np.array(self.sim._diag_map.xPointListOut.value, float)
            ids = np.array(self.sim._diag_map.idInstrumentOut.value, int)
            xt = np.array(self.sim._instruments_combined.m_ircontroller.xtip.value, float)
            lens = np.array([p.length for p in self.sim._radius_profiles], float)
            gm = xpl + (xt[ids] - lens[ids])
            k = int(np.argmin(np.abs(gm - xt[1]))) if len(xt) > 1 else -1
            lst = self.sim._contact_listener
            n = int(lst.getNumberOfContacts())
            elems = [list(map(int, e)) for e in lst.getContactElements()]
            return {"n_contacts": n, "tip_index": k,
                    "n_tip_sphere_contacts":
                        int(sum(1 for e in elems if k in (e[1], e[3])))}
        except Exception as exc:
            return {"error": f"{type(exc).__name__}: {exc}"}

    def _compare_r4_checkpoint(self, key, k):
        r4ck = None
        try:
            r4ck = json.loads((Path(self.args.round4_json).parent /
                               "checkpoints.json").read_text())
        except Exception:
            r4ck = None
        if r4ck and key in r4ck:
            self.checkpoints[key]["round4_checkpoint"] = r4ck[key]

    # ------------------------------------------------------------- entry
    def adopt_controller(self):
        hist = [r["arc_mm"] for r in self.records[-6:]]
        self.wire_ctrl.adopt_replay_state(hist, probe_done=True,
                                          roll_sign=self.roll_sign, arc_now=None)
        self.replay_roll_total = float(np.sum([
            abs(float(r["d_rotation_rad"] or 0.0)) for r in self.records]))
        probe_rot = 0.0
        if self.roll_probe and self.roll_probe.get("measured_rotation_rad") is not None:
            # probe 动作的指令滚转量（记录里 step 9 的 d_rotation）
            for r in self.records:
                if int(r["step"]) == 9:
                    probe_rot = abs(float(r["d_rotation_rad"] or 0.0))
        self.replay_normal_roll = max(0.0, self.replay_roll_total - probe_rot)
        self.wire_ctrl.normal_roll_used = float(self.replay_normal_roll)
        self.wire_ctrl.pre_takeover_roll_rad = float(self.replay_roll_total)

    def _entry_step(self, step, tip, proj):
        p = np.asarray(tip["tip_pos_mm"], float)
        tt = np.asarray(tip["tip_tangent"], float)
        entry = self.wire_ctrl.target_entry_status(p, tt)
        s_t = entry["target_arc_mm"]
        if (s_t >= 0.2 and entry["target_lateral_mm"] <= 1.0
                and self.entry_start_pos is None):
            self.entry_start_pos = p.copy()
            self.entry_first_arc = float(s_t)
        travel_dot = None
        travel_dir = None
        if self.entry_start_pos is not None:
            d = p - np.asarray(self.entry_start_pos, float)
            n = float(np.linalg.norm(d))
            if n > 1e-9:
                travel_dir = d / n
                tan_mean = self.wire_ctrl.target_branch.mean_tangent(
                    max(self.entry_first_arc or 0.0, 0.0), max(s_t, 0.0))
                travel_dot = float(np.dot(travel_dir, tan_mean))
            else:
                travel_dot = 0.0
        d_arc = (None if self.prev_target_arc is None
                 else float(s_t - self.prev_target_arc))
        self.prev_target_arc = float(s_t)
        safety_ok = bool(self._last_safety().get("ok", False))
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
            "step": int(step), "target_arc_mm": float(s_t),
            "target_lateral_mm": float(entry["target_lateral_mm"]),
            "other_arc_mm": float(entry["other_arc_mm"]),
            "other_lateral_mm": float(entry["other_lateral_mm"]),
            "margin_mm": float(entry["margin_mm"]),
            "nearest_branch": entry["nearest_branch"],
            "tip_target_angle_deg": float(entry["tip_target_angle_deg"]),
            "travel_dot": travel_dot, "d_target_arc_mm": d_arc,
            "safety_ok": safety_ok, "satisfied": bool(sat),
        }
        self.entry_records.append(rec)
        self.entry_success_streak = self.entry_success_streak + 1 if sat else 0
        wrong = (near_entry and entry["nearest_branch"] == "other"
                 and entry["margin_mm"] <= -self.cfg.entry_other_margin_mm
                 and entry["other_arc_mm"] >= 1.0)
        self.wrong_streak = self.wrong_streak + 1 if wrong else 0
        if self.wrong_streak >= 3:
            self.stop_reason = "wrong_branch_156"
        return rec

    def entry(self):
        self.adopt_controller()
        tips = self._tips_pair()
        proj = [self.tracker_w.project_continuous(
                    np.asarray(tips[0]["tip_pos_mm"], float)),
                self.tracker_c.project_continuous(
                    np.asarray(tips[1]["tip_pos_mm"], float))]
        self._record(len(self.records) - 1, "switch_entry", tips, proj, None, None,
                     phase="entry",
                     exposed=self._exposed_arc_mm(*map(float, self.sim._inserted_lengths)),
                     spatial=tips[0].get("tip_spatial_distance_mm"))
        step = int(self.records[-1]["step"]) + 1
        print(f"[entry] 接管 arc={proj[0]['arc_mm']:.3f} "
              f"dist_to_j={self.s_j - proj[0]['arc_mm']:.3f} "
              f"roll_sign={self.roll_sign:+.0f} "
              f"normal_roll_used={self.replay_normal_roll:.3f}", flush=True)
        for _ in range(self.args.max_entry_steps):
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                break
            if time.time() - self.t_start > self.args.max_wall_min * 60.0:
                self.stop_reason = "wall_budget"
                break
            tips = self._tips_pair()
            p_w = np.asarray(tips[0]["tip_pos_mm"], float)
            t_w = np.asarray(tips[0]["tip_tangent"], float)
            p_c = np.asarray(tips[1]["tip_pos_mm"], float)
            t_c = np.asarray(tips[1]["tip_tangent"], float)
            proj = [self.tracker_w.project_continuous(p_w),
                    self.tracker_c.project_continuous(p_c)]
            xtip_w = float(np.asarray(self.sim._inserted_lengths, float)[0])
            xtip_c = float(np.asarray(self.sim._inserted_lengths, float)[1])
            spatial = tips[0].get("tip_spatial_distance_mm")
            s_des = min(float(proj[0]["arc_mm"]) + self.cfg.lookahead_mm, self.ref.length)
            path_tan = np.asarray(self.tracker_w.at(s_des)["tangent"], float)
            tip_angle = float(np.degrees(np.arccos(np.clip(
                np.dot(t_w, path_tan), -1, 1))))
            out = self.dual.step(
                step=step, tip_w=p_w, tan_w=t_w, tip_c=p_c, tan_c=t_c,
                sample_prox=self._sample_wire, clearance=self._clearance(),
                xtip_w=xtip_w, xtip_c=xtip_c, spatial_dist=spatial,
                vessel_clearance_at=self.vessel_clearance_at,
                tip_angle_deg=tip_angle)
            if out.get("action") is None:
                exposed = self._exposed_arc_mm(xtip_w, xtip_c)
                self._record(step, "stopped", tips, proj, out["log"], None,
                             action=None, step_wall=0.0, phase="entry",
                             exposed=exposed, spatial=spatial)
                self.stop_reason = out.get("stop", "stopped")
                break
            action = np.asarray(out["action"], float).reshape(2, 2)
            t_step = time.time()
            self.sim.step(action, DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            tips = self._tips_pair()
            proj = [self.tracker_w.project_continuous(
                        np.asarray(tips[0]["tip_pos_mm"], float)),
                    self.tracker_c.project_continuous(
                        np.asarray(tips[1]["tip_pos_mm"], float))]
            xtip_w = float(np.asarray(self.sim._inserted_lengths, float)[0])
            xtip_c = float(np.asarray(self.sim._inserted_lengths, float)[1])
            entry = self._entry_step(step, tips[0], proj[0])
            exposed = self._exposed_arc_mm(xtip_w, xtip_c)
            self._record(step, out["log"].get("mode", "entry"), tips, proj,
                         out["log"], entry, action=action, step_wall=wall,
                         phase="entry", exposed=exposed,
                         spatial=tips[0].get("tip_spatial_distance_mm"))
            # 64.432 mm 原锁存位置复检
            if ("round4_latch_recheck" not in self.checkpoints
                    and proj[0]["arc_mm"] >= ROUND4_LATCH_ARC_MM):
                self.checkpoints["round4_latch_recheck"] = {
                    "step": int(step), "arc_mm": float(proj[0]["arc_mm"]),
                    "frame": self._snapshot_frame()}
                print(f"[checkpoint] round4_latch_recheck step={step} "
                      f"arc={proj[0]['arc_mm']:.4f} "
                      f"refined={self._last_safety().get('capsule_refined_pass')}", flush=True)
            if ("junction_approach" not in self.checkpoints
                    and proj[0]["arc_mm"] >= self.s_j - 1.0):
                self.checkpoints["junction_approach"] = {
                    "step": int(step), "arc_mm": float(proj[0]["arc_mm"]),
                    "frame": self._snapshot_frame()}
                print(f"[checkpoint] junction_approach step={step} "
                      f"arc={proj[0]['arc_mm']:.3f}", flush=True)
            gap = self._last_safety().get("min_surface_gap")
            print(f"[entry {step:03d}] {out['log'].get('mode', '?'):<24s} "
                  f"arc={proj[0]['arc_mm']:7.3f} carc={proj[1]['arc_mm']:7.3f} "
                  f"ds={out['log'].get('ds_wire_mm')} "
                  f"xw={xtip_w:7.2f} xc={xtip_c:7.2f} "
                  f"v={out['log'].get('v_cmd_wire')} w={out['log'].get('omega_cmd_wire')} "
                  f"gap={'None' if gap is None else format(gap, '.4f')} "
                  f"cap={self._last_safety().get('capsule_check', {}).get('min_gap')} "
                  f"refined={self._last_safety().get('capsule_refined_pass')} "
                  f"roll={out['log'].get('cmd_roll_wire_rad')} "
                  f"tarc={entry['target_arc_mm']:.2f} "
                  f"tlat={entry['target_lateral_mm']:.2f} "
                  f"wall={wall:5.1f}s", flush=True)
            if (step + 1) % 5 == 0:
                self.health.append({"phase": "entry", "step": int(step),
                                    "wall_s": float(time.time() - self.t_start),
                                    "proc": _proc_status()})
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                if self.dual.cur is not None:
                    self.dual.cur["ok"] = False
                    self.dual.cur["latch_state"] = {
                        "step": int(step), "arc_w": float(proj[0]["arc_mm"]),
                        "arc_c": float(proj[1]["arc_mm"]),
                        "xtip_w": xtip_w, "xtip_c": xtip_c,
                        "reason": self._last_safety().get("reason")}
                break
            if self.stop_reason == "wrong_branch_156":
                break
            if self.entry_success_streak >= self.cfg.entry_hold_steps:
                self.stop_reason = "target_branch_entry_achieved"
                break
            if proj[0]["arc_mm"] >= self.ref.length - 0.5:
                self.stop_reason = "reference_path_end"
                break
            step += 1
        return

    # ------------------------------------------------------------- run
    def run(self):
        self.t_start = time.time()
        self.preflight()
        if not self.replay():
            pass
        else:
            self.timing["replay_s"] = time.time() - self.t_start
            self.phase = "entry"
            self.entry()
        self.timing["run_s"] = time.time() - self.t_start
        self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
        self._finalize()

    # ------------------------------------------------------------- output
    def _action_table(self):
        rows = []
        prev = None
        for r in self.records:
            if r["step"] < 0:
                continue
            before = prev if prev is not None else r
            a = r.get("action") or [None, None, None, None]
            dmat = float(r["material_mm"]) - float(before["material_mm"])
            rows.append({
                "step": r["step"], "phase": r["phase"], "mode": r["mode"],
                "v_w_cmd": a[0], "w_w_cmd": a[1], "v_c_cmd": a[2], "w_c_cmd": a[3],
                "xtip_w_before": float(before["material_mm"]),
                "xtip_w_after": float(r["material_mm"]),
                "d_xtip_w": dmat,
                "xtip_c_before": float(before["cath_material_mm"]),
                "xtip_c_after": float(r["cath_material_mm"]),
                "d_xtip_c": float(r["cath_material_mm"]) - float(before["cath_material_mm"]),
                "arc_w_before": float(before["arc_mm"]),
                "arc_w_after": float(r["arc_mm"]),
                "response_ds_w": float(r["arc_mm"]) - float(before["arc_mm"]),
                "arc_c_before": float(before["cath_arc_mm"]),
                "arc_c_after": float(r["cath_arc_mm"]),
                "response_ds_c": float(r["cath_arc_mm"]) - float(before["cath_arc_mm"]),
                "decision_ds_w_reported": r.get("ds_mm"),
                "action_efficiency_w": (float(r["arc_mm"]) - float(before["arc_mm"])) / dmat
                if abs(dmat) > 1e-12 else None,
            })
            prev = r
        return rows

    def _finalize(self):
        gaps = [t.get("min_surface_gap") for t in self.safety_trace
                if isinstance(t.get("min_surface_gap"), (int, float))]
        gaps = [float(g) for g in gaps if np.isfinite(g)]
        caps = [(t.get("capsule_check") or {}).get("min_gap") for t in self.safety_trace]
        caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]
        caps_old = [(t.get("capsule_check") or {}).get("min_gap_old_slack")
                    for t in self.safety_trace]
        caps_old = [float(g) for g in caps_old if isinstance(g, (int, float)) and np.isfinite(g)]
        refined = [t for t in self.safety_trace if t.get("continuous_refinement")]
        refined_pass = [t for t in refined if t.get("capsule_refined_pass")]
        ref_events = []
        for t in refined:
            s = self._refinement_summary(t)
            if s is not None:
                ref_events.append({"substep": t.get("substep"), **s})
        last = self.records[-1] if self.records else {}
        summary = {
            "case": "round5_dual_replay_entry",
            "seed": self.args.seed,
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "wire_only": False,
            "n_env_steps": int(len([r for r in self.records if r["step"] >= 0])),
            "n_substeps": len(self.safety_trace),
            "stop_reason": self.stop_reason, "error": self.error,
            "safety_stopped": bool(self.sim._safety_stopped),
            "safety_info": _jsonable(self.sim._safety_info),
            "initial_safety": _jsonable(self.initial_safety),
            "preflight": self.preflight_info,
            "reference_path": {
                "file": "data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy",
                "length_mm": self.ref.length, "junction_arc_mm": self.s_j,
                "target_branch": TARGET, "other_branch": OTHER,
                "target_attach_mm": float(self.att_t),
                "other_attach_mm": float(self.att_o),
                "target_length_mm": float(self.target_line.length),
                "evidence": self.evidence},
            "dual_config": _jsonable(self.dual_cfg.__dict__),
            "controller_config": _jsonable(self.cfg.__dict__),
            "entry_criteria": {
                "lateral_max_mm": self.cfg.entry_lateral_max_mm,
                "other_margin_min_mm": self.cfg.entry_other_margin_mm,
                "arc_min_mm": self.cfg.entry_arc_min_mm,
                "hold_steps": self.cfg.entry_hold_steps,
                "progress_min_mm": self.cfg.entry_progress_min_mm,
                "travel_dot_min": self.cfg.entry_travel_dot_min},
            "replay": {
                "last_step": int(self.args.replay_last_step),
                "max_delta": getattr(self, "replay_max_delta", None),
                "first_divergence": getattr(self, "first_divergence", None),
                "allowed_divergence": bool(self.args.allow_replay_divergence),
                "check": self.replay_check,
                "roll_probe": self.roll_probe,
                "roll_sign": float(self.roll_sign),
                "roll_total_rad": float(self.replay_roll_total),
                "normal_roll_rad": float(self.replay_normal_roll)},
            "min_surface_gap_all_substeps_mm": float(min(gaps)) if gaps else None,
            "min_capsule_gap_all_substeps_mm": float(min(caps)) if caps else None,
            "min_capsule_gap_all_substeps_old_slack_mm": (
                float(min(caps_old)) if caps_old else None),
            "n_substeps_below_minus_tol": int(sum(g < -self.args.tol for g in gaps)),
            "n_capsule_below_minus_tol": int(sum(g < -self.args.tol for g in caps)),
            "n_refinement_substeps": int(len(refined)),
            "n_refinement_passed_substeps": int(len(refined_pass)),
            "n_refinement_failed_substeps": int(len(refined) - len(refined_pass)),
            "refinement_events": ref_events[:120],
            "n_refinement_events_total": int(len(ref_events)),
            "max_arc_mm": self.max_arc_mm,
            "final_arc_mm": float(last.get("arc_mm", float("nan"))),
            "final_cath_arc_mm": float(last.get("cath_arc_mm", float("nan"))),
            "final_exposure_material_mm": last.get("exposure_material_mm"),
            "final_exposure_arc_mm": last.get("exposure_arc_mm"),
            "roll_total_controller_rad": {
                "wire": float(self.dual.cmd_roll_wire),
                "cath": float(self.dual.cmd_roll_cath)},
            "roll_by_stage_rad": dict(self.dual.cmd_roll_by_stage),
            "local_roll_used_rad": float(self.dual.local_roll_used),
            "normal_roll_used_rad": float(self.wire_ctrl.normal_roll_used),
            "pre_takeover_roll_rad": float(self.wire_ctrl.pre_takeover_roll_rad),
            "interventions": self.dual.interventions,
            "n_interventions": len(self.dual.interventions),
            "junction_reached": bool(self.checkpoints.get("junction_approach") is not None),
            "entry_started": bool(self.entry_start_pos is not None),
            "entry_success": bool(self.entry_success_streak >= self.cfg.entry_hold_steps),
            "entry_success_streak": int(self.entry_success_streak),
            "entry_max_target_arc_mm": (float(max(r["target_arc_mm"]
                                                  for r in self.entry_records))
                                        if self.entry_records else None),
            "entry_records": self.entry_records,
            "round4_latch_recheck": {
                "target_arc_mm": ROUND4_LATCH_ARC_MM,
                "checkpoint": bool(self.checkpoints.get("round4_latch_recheck")),
                "step": (self.checkpoints.get("round4_latch_recheck") or {}).get("step"),
                "frame_available": bool(self.checkpoints.get("round4_latch_recheck"))},
            "timing": {
                "build_s": self.timing["build_s"],
                "replay_s": self.timing.get("replay_s"),
                "run_s": self.timing["run_s"],
                "step_wall_s": {
                    "n": len(self.timing["step_wall_s"]),
                    "mean": (float(np.mean(self.timing["step_wall_s"]))
                             if self.timing["step_wall_s"] else None),
                    "p95": (float(np.percentile(self.timing["step_wall_s"], 95))
                            if self.timing["step_wall_s"] else None),
                    "max": (float(np.max(self.timing["step_wall_s"]))
                            if self.timing["step_wall_s"] else None)},
                "sim_internal": _jsonable(self.sim.timing)},
            "meta": _jsonable(self.scene.meta),
            "checkpoint_keys": sorted(self.checkpoints.keys()),
            "health": self.health[-6:],
        }
        out = self.outdir
        (out / "run_round5.json").write_text(
            json.dumps(_jsonable({"summary": summary, "records": self.records,
                                  "safety_trace": self.safety_trace}),
                       ensure_ascii=False, indent=1), encoding="utf-8")
        arrays = {
            "step_arc_mm": np.array([r["arc_mm"] for r in self.records], float),
            "step_cath_arc_mm": np.array([r["cath_arc_mm"] for r in self.records], float),
            "step_tip_pos_mm": np.array([r["tip_pos_mm"] for r in self.records], float),
            "step_cath_tip_pos_mm": np.array([r["cath_tip_pos_mm"] for r in self.records], float),
            "step_xtips_mm": np.array([r["xtips_mm"] for r in self.records], float),
            "step_rotations_rad": np.array([r["rotations_rad"] for r in self.records], float),
            "step_action": np.array([[0.0, 0.0, 0.0, 0.0] if r["action"] is None
                                     else r["action"] for r in self.records], float),
            "step_min_gap_mm": np.array([r["safety"].get("min_surface_gap")
                                         if r["safety"].get("min_surface_gap") is not None
                                         else np.nan for r in self.records], float),
            "step_mode": np.array([r["mode"] for r in self.records]),
            "step_phase": np.array([r["phase"] for r in self.records]),
            "entry_target_arc_mm": np.array([e["target_arc_mm"] for e in self.entry_records], float),
            "entry_target_lateral_mm": np.array([e["target_lateral_mm"] for e in self.entry_records], float),
            "entry_satisfied": np.array([e["satisfied"] for e in self.entry_records], bool),
        }
        for key, cp in self.checkpoints.items():
            frame = cp.get("frame") if isinstance(cp, dict) else None
            if frame is None:
                continue
            for fk, fv in frame.items():
                if isinstance(fv, np.ndarray):
                    arrays[f"cp_{key}_{fk}"] = fv
                elif fk in ("tips", "safety", "boundary_audit", "refinement"):
                    arrays[f"cp_{key}_{fk}_json"] = np.array(json.dumps(_jsonable(fv)))
                elif fk == "kin_tables":
                    for i, t in enumerate(fv):
                        for tk, tv in t.items():
                            if isinstance(tv, np.ndarray):
                                arrays[f"cp_{key}_kin{i}_{tk}"] = tv
        np.savez_compressed(out / "run_round5.npz", **arrays)

        with open(out / "safety_trace.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["substep", "ok", "reason", "min_surface_gap", "capsule_min_gap",
                        "capsule_min_gap_old_slack", "n_active", "n_below_tol",
                        "adjacent_spacing_max_mm", "refined_pass", "refined_bound_mm"])
            for t in self.safety_trace:
                cc = t.get("capsule_check") or {}
                w.writerow([t.get("substep"), t.get("ok"), t.get("reason", ""),
                            t.get("min_surface_gap"), cc.get("min_gap"),
                            cc.get("min_gap_old_slack"), t.get("n_active"),
                            t.get("n_below_tol"), t.get("adjacent_spacing_max_mm"),
                            t.get("capsule_refined_pass"),
                            t.get("capsule_refined_bound_mm")])
        rows = self._action_table()
        with open(out / "dual_actions.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()) if rows else [])
            w.writeheader()
            w.writerows(rows)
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
        fail = getattr(self.sim, "_safety_failure", None)
        if fail:
            fa = {}
            for side in ("before", "after"):
                snap = fail.get(side)
                if not isinstance(snap, dict):
                    continue
                for k in ("coll", "radii", "xtips", "dofs", "dof_velocity"):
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
            json.dumps(_jsonable({k: {kk: vv for kk, vv in v.items() if kk != "frame"}
                                  for k, v in self.checkpoints.items()}),
                       ensure_ascii=False, indent=1), encoding="utf-8")
        print(json.dumps({k: summary[k] for k in (
            "n_env_steps", "n_substeps", "stop_reason", "max_arc_mm",
            "final_arc_mm", "final_cath_arc_mm", "junction_reached",
            "entry_started", "entry_success", "n_interventions",
            "n_refinement_substeps", "n_refinement_passed_substeps",
            "min_surface_gap_all_substeps_mm", "min_capsule_gap_all_substeps_mm")},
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
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--step-dt", type=float, default=44 * 0.003)
    ap.add_argument("--round4-json",
                    default=str(_ROOT / "results/round4_dual_support/run_round4.json"))
    ap.add_argument("--replay-last-step", type=int, default=65)
    ap.add_argument("--replay-max-mismatch-mm", type=float, default=0.20)
    ap.add_argument("--allow-replay-divergence", action="store_true")
    ap.add_argument("--max-entry-steps", type=int, default=40)
    ap.add_argument("--max-wall-min", type=float, default=120.0)
    args = ap.parse_args()
    Runner5(args).run()


if __name__ == "__main__":
    main()
