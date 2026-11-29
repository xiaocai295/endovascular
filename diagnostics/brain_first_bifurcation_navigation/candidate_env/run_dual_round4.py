"""Round 4：真实脑血管双器械（导丝 + 微导管）推进与导管辅助支撑最小物理验证。

冻结物理（不修改）：
- device_profile = simplified_research_v1（导丝 0.203 mm / 导管 0.50 mm，300 mm）
- physics_profile = simplified_sphere_line_v1（sphere+line、contactDistance=0.02 mm、
  dt=0.003 s、10 edges/mm、原摩擦与 LCP 配置、build_lcp=False）
- 181848 面脑血管碰撞网格、ICA 原入口、brain_branch_131_smoothed.npy

本轮只做：
1. 从入口合法冷启动（seed=0，导丝初始滚转与 Round 3 逐位一致）；
2. 双器械长距离跟进（导丝先行，导管按材料伸出量 8 mm 目标有限跟进）；
3. 到达历史受阻区后按冻结协议做一次有限干预（观察 → 导管跟进 → 保持 →
   导丝试探 → 评估；仅在明确方向依据下追加一次有限导丝局部滚转）；
4. 逐子步安全、逐动作记录、检查点完整构型。

不启动 SAC，不做参数扫描，不修改共享环境。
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
from collision_radius import (compute_collision_distribution,
                              envelope_radius_from_material,
                              radius_jump_boundary_report)
from vessel_safety_v2 import split_by_instrument

DURATION = 1.0 / 7.5
TARGET = "brain_branch_155"
OTHER = "brain_branch_156"
CHECKPOINTS_MM = [25.0, 40.0, 55.0]
STALL_ARC_MM = 61.25        # 历史受阻区（Round 3 峰值 61.377 / 末帧 61.206）
BEND_EXIT_MM = 64.0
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


class Runner4:
    def __init__(self, args):
        self.args = args
        self.outdir = Path(args.outdir)
        self.outdir.mkdir(parents=True, exist_ok=True)
        self.records = []
        self.checkpoints = {}
        self.safety_trace = []
        self.entry_records = []
        self.stop_reason = None
        self.error = None
        self.timing = {"build_s": 0.0, "run_s": 0.0, "step_wall_s": [],
                       "preflight_s": 0.0}
        self.prev_target_arc = None
        self.max_arc_mm = 0.0
        self.max_arc_step = -1
        self.min_exposure_mm = None
        self.max_exposure_mm = None
        self.entry_start_pos = None
        self.entry_success_streak = 0
        self.entry_first_arc = None
        self.wrong_streak = 0
        self.preflight = {}
        self.health = []
        self.s_j = None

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
        base = load_path("brain_branch_1")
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
        self.cfg.max_recoveries = 0          # 单导丝回撤恢复关闭，改用双器械协议
        self.wire_ctrl = RuleController(
            self.tracker_w, self.target_line, self.other_line, self.s_j,
            wire_rest_length=float(self.profiles[0].length), cfg=self.cfg)
        self.dual_cfg = DualConfig()
        self.dual = DualRuleController(self.wire_ctrl, self.tracker_w,
                                       self.tracker_c, self.dual_cfg,
                                       ref_length=self.ref.length,
                                       step_dt=float(args.step_dt))
        # 参考路径壁面净空（m，只读）
        self.clearance_s = np.asarray(self.ref.s, float)
        self.clearance_r = np.asarray(
            self.sim._safety_fn.query.signed_clearance_simple(self.ref.points), float)
        # 前缀最小值：用于 O(1) 查询 [s, s+look] 的最小净空
        self._prefix_min = self._build_prefix_min(self.clearance_r)
        self.round3 = None
        if args.round3_json and Path(args.round3_json).exists():
            try:
                self.round3 = json.loads(Path(args.round3_json).read_text())
            except Exception:
                self.round3 = None

    # ------------------------------------------------------------------
    @staticmethod
    def _build_prefix_min(r: np.ndarray) -> np.ndarray:
        out = np.empty(len(r))
        cur = np.inf
        for i, v in enumerate(r):
            cur = min(cur, float(v))
            out[i] = cur
        return out

    def vessel_clearance_at(self, s: float, lookahead_mm: float) -> float:
        s = float(s)
        i0 = int(np.searchsorted(self.clearance_s, s, side="left"))
        i1 = int(np.searchsorted(self.clearance_s, s + float(lookahead_mm),
                                 side="right")) - 1
        i0 = max(0, min(i0, len(self.clearance_s) - 1))
        i1 = max(i0, min(i1, len(self.clearance_s) - 1))
        # 区间内最小值 = 前缀最小值差分不可用；直接取局部切片（窗口 <= 3 mm）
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

    def _exposed_arc_mm(self, xtip_w: float, xtip_c: float) -> dict:
        """沿共享梁测量裸露导丝段（材料区间 [tip_c, tip_w]）的真实弧长。"""
        e = float(xtip_w - xtip_c)
        out = {"material_mm": e, "arc_mm": None, "n_samples": 0, "beam_ids": []}
        if e <= 1e-6:
            out["arc_mm"] = 0.0
            return out
        L = float(self.profiles[0].length)
        a = max(0.0, L - e)
        b = L
        n_sub = int(max(8, min(4000, np.ceil(e / 0.05))))
        try:
            dofs = self._dofs()
            P, M = self.sim._kinematics.curve_samples(0, a, b, dofs, n_sub)
            p0, _, beam0, _, _ = self.sim._kinematics.sample(0, a, dofs)
            p1, _, beam1, _, _ = self.sim._kinematics.sample(0, b, dofs)
            pts = np.vstack([np.asarray(p0, float)[None, :], P,
                             np.asarray(p1, float)[None, :]])
            out["arc_mm"] = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
            out["n_samples"] = int(len(pts))
            out["beam_ids"] = sorted({int(beam0), int(beam1)})
        except Exception as exc:
            out["error"] = f"{type(exc).__name__}: {exc}"
        return out

    # ------------------------------------------------------------- preflight
    def preflight_checks(self) -> dict:
        t0 = time.time()
        tips = self._tips_pair()
        snap = self.sim._mapping_snapshots[-1]
        coll = np.asarray(snap["coll"], float)
        radii = np.asarray(snap["radii"], float)
        m = snap["mapping"]
        xpl = np.asarray(m["xPointList"], float)
        ids = np.asarray(m["idInstrument"], int)
        xtips = np.asarray(snap["xtips"], float)
        lens = np.array([p.length for p in self.profiles])
        gm = xpl + (xtips[ids] - lens[ids])
        exp_r = envelope_radius_from_material(self.profiles, xpl, ids, xtips)
        max_rdiff = float(np.max(np.abs(radii - exp_r)))

        # ---- 导管覆盖边界（导管远端 = 半径突变处）两侧采样位置与半径一致性 ----
        # 注意：idInstrument 只有 0（重叠区曲线归导丝），真正的突变在“外包络半径”上：
        # global > xtip_c 之后导管不再覆盖，半径从 0.25 降到 0.1015。
        boundary = None
        idx_id_boundary = [k for k in range(1, len(ids)) if ids[k] != ids[k - 1]]
        bnd = radius_jump_boundary_report(self.profiles, xtips, xpl, ids, radii)
        for rec in bnd:
            rec["xtip_cath_mm"] = float(xtips[1])
            rec["catheter_last_point_at_tip"] = bool(
                abs(rec["local_before"].get("1", -1.0)
                    - float(self.profiles[1].length)) <= 1e-6)
        if bnd:
            boundary = bnd[0]

        # ---- 代表性双器械状态的纯几何审计（真实 profile，不依赖当前近零插入）----
        # 冷启动时导管尖端就在插入口，边界必然贴着基端截断点（步长会被 clamp），
        # 不能用来验证“边界两侧采样一致性”。这里用同一 profile 在典型双器械
        # 状态（xtips=[40,32] 与 [80,72]）重建碰撞点分布并审计。
        synth = []
        for xt_pair in ([40.0, 32.0], [80.0, 72.0]):
            xt_s = np.asarray(xt_pair, float)
            dist = compute_collision_distribution(self.profiles, xt_s)
            radii_s = envelope_radius_from_material(
                self.profiles, dist["x_local"], dist["instrument"], xt_s)
            rep = radius_jump_boundary_report(
                self.profiles, xt_s, dist["x_local"], dist["instrument"], radii_s)
            synth.append({"xtips_mm": xt_pair,
                          "n_points": int(len(radii_s)),
                          "n_jumps": int(len(rep)),
                          "records": rep})
        synth_ok = all(
            len(s["records"]) >= 1
            and all(r["radius_consistent"] and r["step_consistent"]
                    and r["boundary_inside_pair"] for r in s["records"])
            for s in synth)

        # ---- 跨器械区间：全局材料区间 + 各自局部 rest 坐标 + 梁覆盖 ----
        # 只审计“活动”碰撞点：冷启动时大量非活动点共享同一基端材料坐标，
        # 对退化区间做切分没有几何意义。
        dofs = self._dofs()
        act_mask = np.asarray(m["activated"], bool)
        gm_act = gm[act_mask]
        n_pairs = max(0, len(gm_act) - 1)
        max_pieces = 0
        n_cross_beam = 0
        n_invalid = 0
        n_degenerate = 0
        n_multi_piece = 0
        beam_ids_all = set()
        samples = []
        for k in range(n_pairs):
            a, b = float(gm_act[k]), float(gm_act[k + 1])
            if not np.isfinite(a) or not np.isfinite(b):
                n_invalid += 1
                continue
            if b <= a:
                n_degenerate += 1
                continue
            pieces = split_by_instrument(self.profiles, xtips, a, b)
            max_pieces = max(max_pieces, len(pieces))
            if len(pieces) > 1:
                n_multi_piece += 1
            beams_here = []
            for (dev, lo, hi) in pieces:
                mid_local = 0.5 * (lo + hi) - (xtips[dev] - lens[dev])
                if mid_local < -1e-9 or mid_local > lens[dev] + 1e-9:
                    n_invalid += 1
                beams_here.append(int(self.sim._kinematics._beam_for(dev, mid_local)[0]))
            if len(set(beams_here)) > 1:
                n_cross_beam += 1
            beam_ids_all.update(beams_here)
            if len(samples) < 5 and (k < 3 or len(pieces) > 1):
                samples.append({"i": int(k), "gm_a": a, "gm_b": b,
                                "pieces": [[int(d), float(lo), float(hi)]
                                           for d, lo, hi in pieces],
                                "beams": beams_here})
        for dev in (0, 1):
            tbl = self.sim._kinematics.tables[dev]
            if tbl.n_beams:
                beam_ids_all.update(np.asarray(tbl.edge_list, int).tolist())

        out = {
            "n_devices": int(len(self.profiles)),
            "initial_xtips_mm": xtips.tolist(),
            "initial_rotations_rad": np.asarray(self.sim._rotations, float).tolist(),
            "initial_tips": tips,
            "wire_initial_rotation_matches_round3": None,
            "n_collision_points": int(len(coll)),
            "n_active": int(np.sum(np.asarray(m["activated"], bool))),
            "n_points_instrument_0": int(np.sum(ids == 0)),
            "n_points_instrument_1": int(np.sum(ids == 1)),
            "max_abs_radius_diff_mm": max_rdiff,
            "boundary_records": bnd,
            "boundary": boundary,
            "id_boundaries": [int(k) for k in idx_id_boundary],
            "synthetic_boundary_audits": synth,
            "synthetic_boundary_ok": bool(synth_ok),
            "cross_instrument_pairs": {
                "n_pairs": int(n_pairs),
                "n_multi_piece": int(n_multi_piece),
                "n_cross_beam": int(n_cross_beam),
                "n_invalid_local_rest": int(n_invalid),
                "n_degenerate_material_pairs": int(n_degenerate),
                "max_pieces_per_pair": int(max_pieces),
                "n_beams_involved": int(len(beam_ids_all)),
                "samples": samples,
            },
            "device_beam_counts": [int(t.n_beams) for t in self.sim._kinematics.tables],
            "mapping_consistency": _jsonable(self.sim._mapping_consistency),
            "safety_step_mm": float(self.args.safety_step_mm),
            "elapsed_s": time.time() - t0,
        }
        r3 = (self.round3 or {}).get("records") or []
        if r3:
            r0 = np.asarray(r3[0].get("rotations_rad", []), float).reshape(-1)
            if len(r0):
                out["wire_initial_rotation_matches_round3"] = bool(
                    abs(float(r0[0]) - float(np.asarray(
                        self.sim._rotations, float)[0])) < 1e-12)
                out["round3_initial_rotation_rad"] = float(r0[0])
        # 预检硬门：
        # 1) 实际映射的半径必须与材料坐标严格一致；
        # 2) 跨器械区间必须能找到正确的局部 rest 坐标；
        # 3) 代表性双器械状态的半径突变边界两侧采样/半径必须一致。
        hard_ok = (max_rdiff <= 1e-9 and n_invalid == 0 and synth_ok)
        out["hard_gate_ok"] = bool(hard_ok)
        self.preflight = out
        (self.outdir / "preflight.json").write_text(
            json.dumps(_jsonable(out), ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[preflight] n_pts={len(coll)} id0={out['n_points_instrument_0']} "
              f"id1={out['n_points_instrument_1']} max|dR|={max_rdiff:.2e} "
              f"boundaries={len(bnd)} cross_beam_pairs={n_cross_beam} "
              f"hard_ok={hard_ok}", flush=True)
        if bnd:
            b0 = bnd[0]
            print(f"[preflight] boundary gm={b0['gm_before_mm']:.4f}->{b0['gm_after_mm']:.4f} "
                  f"r={b0['radius_before_mm']:.4f}->{b0['radius_after_mm']:.4f} "
                  f"step={b0['step_before_mm']}->{b0['step_after_mm']}", flush=True)
        if not hard_ok:
            raise RuntimeError(f"双器械预检硬门未通过: {out['hard_ok']} "
                               f"max|dR|={max_rdiff} invalid={n_invalid}")
        return out

    # ------------------------------------------------------------------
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
        bnd_audit = radius_jump_boundary_report(self.profiles, xtips, xpl, ids, radii)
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
            "boundary_audit": bnd_audit,
            "safety": {k: self._last_safety().get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "inactive_min_gap", "inactive_n_unique", "inactive_violation",
                "capsule_check", "worst_material_mm", "worst_global_index")},
            "kin_tables": kin_tables,
        }

    def _record(self, step, mode, tips, projs, ctrl, entry, action=None,
                step_wall=None, phase=None, exposed=None, spatial=None,
                extra=None):
        info = self._last_safety()
        tw, tc_ = tips[0], tips[1]
        xtips = np.asarray(self.sim._inserted_lengths, float)
        rots = np.asarray(self.sim._rotations, float)
        rec = {
            "step": int(step),
            "phase": phase or "dual",
            "mode": mode,
            "action": None if action is None else np.asarray(action, float).reshape(-1).tolist(),
            "xtips_mm": xtips.tolist(),
            "rotations_rad": rots.tolist(),
            "tips": tips,
            "tip_pos_mm": tw["tip_pos_mm"],
            "tip_tangent": tw["tip_tangent"],
            "cath_tip_pos_mm": tc_["tip_pos_mm"],
            "cath_tip_tangent": tc_["tip_tangent"],
            "arc_mm": float(projs[0]["arc_mm"]),
            "lateral_mm": float(projs[0]["lateral_mm"]),
            "cath_arc_mm": float(projs[1]["arc_mm"]),
            "cath_lateral_mm": float(projs[1]["lateral_mm"]),
            "ds_mm": (None if not ctrl else ctrl.get("ds_wire_mm")),
            "cath_ds_mm": (None if not ctrl else ctrl.get("ds_cath_mm")),
            "material_mm": float(xtips[0]),
            "cath_material_mm": float(xtips[1]),
            "d_material_mm": (None if not self.records else
                              float(xtips[0] - self.records[-1]["material_mm"])),
            "cath_d_material_mm": (None if not self.records else
                                   float(xtips[1] - self.records[-1]["cath_material_mm"])),
            "rotation_rad": float(rots[0]),
            "cath_rotation_rad": float(rots[1]),
            "d_rotation_rad": (None if not self.records else
                               float(rots[0] - self.records[-1]["rotation_rad"])),
            "cath_d_rotation_rad": (None if not self.records else
                                    float(rots[1] - self.records[-1]["cath_rotation_rad"])),
            "exposure_material_mm": (float(xtips[0] - xtips[1])
                                     if exposed is None else exposed.get("material_mm")),
            "exposure_arc_mm": (None if exposed is None else exposed.get("arc_mm")),
            "exposure_samples": (None if exposed is None else exposed.get("n_samples")),
            "tip_spatial_distance_mm": spatial,
            "tip_angle_vs_path_deg": None if not ctrl else ctrl.get("tip_angle_vs_path_deg"),
            "path_tangent": projs[0]["tangent"],
            "cath_path_tangent": projs[1]["tangent"],
            "curvature_1_per_mm": projs[0]["curvature_1_per_mm"],
            "advance_efficiency": None,
            "safety": {k: info.get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "adjacent_spacing_p95_mm", "material_gap_max_mm",
                "inactive_min_gap", "inactive_n_unique", "inactive_violation",
                "sphere_violation", "capsule_violation",
                "mapping_consistency")},
            "capsule": (info.get("capsule_check") or {}).get("min_gap"),
            "capsule_old_slack": (info.get("capsule_check") or {}).get("min_gap_old_slack"),
            "capsule_samples": (info.get("capsule_check") or {}).get("n_samples"),
            "near_wall_segments": info.get("near_wall_segments"),
            "controller": ctrl,
            "entry": entry,
            "extra": extra,
            "step_wall_s": step_wall,
            "safety_stopped": bool(self.sim._safety_stopped),
        }
        # 推进效率配对：材料增量属于本条动作，空间增量出现在下一条记录
        if self.records:
            prev = self.records[-1]
            if (prev.get("d_material_mm") not in (None, 0.0)
                    and rec["ds_mm"] is not None):
                prev["advance_efficiency"] = float(rec["ds_mm"] / prev["d_material_mm"])
        self.records.append(rec)
        if float(rec["arc_mm"]) > self.max_arc_mm:
            self.max_arc_mm = float(rec["arc_mm"])
            self.max_arc_step = int(rec["step"])
        e = float(rec["exposure_material_mm"])
        self.min_exposure_mm = e if self.min_exposure_mm is None else min(self.min_exposure_mm, e)
        self.max_exposure_mm = e if self.max_exposure_mm is None else max(self.max_exposure_mm, e)
        return rec

    # ------------------------------------------------------------- entry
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
        d_arc = (None if self.prev_target_arc is None else float(s_t - self.prev_target_arc))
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
            "step": int(step),
            "target_arc_mm": float(s_t),
            "target_lateral_mm": float(entry["target_lateral_mm"]),
            "other_arc_mm": float(entry["other_arc_mm"]),
            "other_lateral_mm": float(entry["other_lateral_mm"]),
            "margin_mm": float(entry["margin_mm"]),
            "nearest_branch": entry["nearest_branch"],
            "tip_target_angle_deg": float(entry["tip_target_angle_deg"]),
            "travel_dot": travel_dot,
            "d_target_arc_mm": d_arc,
            "safety_ok": safety_ok,
            "satisfied": bool(sat),
        }
        self.entry_records.append(rec)
        if sat:
            self.entry_success_streak += 1
        else:
            self.entry_success_streak = 0
        wrong = (near_entry and entry["nearest_branch"] == "other"
                 and entry["margin_mm"] <= -self.cfg.entry_other_margin_mm
                 and entry["other_arc_mm"] >= 1.0)
        self.wrong_streak = self.wrong_streak + 1 if wrong else 0
        if self.wrong_streak >= 3:
            self.stop_reason = "wrong_branch_156"
        return rec

    # ------------------------------------------------------------- checkpoints
    def _checkpoints(self, step, arc, projs, tips):
        for c in CHECKPOINTS_MM:
            key = f"arc_{int(c)}mm"
            if key in self.checkpoints or arc < c:
                continue
            self.checkpoints[key] = {
                "step": int(step), "arc_mm": float(arc),
                "cath_arc_mm": float(projs[1]["arc_mm"]),
                "spatial_distance_mm": tips[0].get("tip_spatial_distance_mm"),
                "exposure_material_mm": float(np.asarray(self.sim._inserted_lengths)[0]
                                              - np.asarray(self.sim._inserted_lengths)[1]),
                "frame": self._snapshot_frame(),
            }
            self._compare_round3(key, tips[0])
            print(f"[checkpoint] {key} step={step} arc={arc:.2f} "
                  f"cath_arc={projs[1]['arc_mm']:.2f}", flush=True)
        if "stall_region" not in self.checkpoints and arc >= STALL_ARC_MM:
            self.checkpoints["stall_region"] = {
                "step": int(step), "arc_mm": float(arc), "frame": self._snapshot_frame()}
            self._compare_round3("stall_region", tips[0])
            print(f"[checkpoint] stall_region step={step} arc={arc:.3f}", flush=True)
        if "bend_exit" not in self.checkpoints and arc >= BEND_EXIT_MM:
            self.checkpoints["bend_exit"] = {
                "step": int(step), "arc_mm": float(arc), "frame": self._snapshot_frame()}
            print(f"[checkpoint] bend_exit step={step} arc={arc:.3f}", flush=True)
        if "junction_approach" not in self.checkpoints and arc >= self.s_j - 1.0:
            self.checkpoints["junction_approach"] = {
                "step": int(step), "arc_mm": float(arc),
                "s_junction_mm": float(self.s_j), "frame": self._snapshot_frame()}
            print(f"[checkpoint] junction_approach step={step} arc={arc:.2f}", flush=True)

    def _compare_round3(self, key, tip_w):
        if not self.round3:
            return
        recs = self.round3.get("records") or []
        arc_now = float(self.checkpoints[key]["arc_mm"])
        best = None
        for r in recs:
            a = r.get("arc_mm")
            if a is None:
                continue
            d = abs(float(a) - arc_now)
            if best is None or d < best[0]:
                best = (d, r)
        if best is None:
            return
        p0 = np.asarray(tip_w["tip_pos_mm"], float)
        p1 = np.asarray(best[1]["tip_pos_mm"], float)
        self.checkpoints[key]["round3_reference"] = {
            "round3_step": int(best[1]["step"]),
            "round3_arc_mm": float(best[1]["arc_mm"]),
            "arc_diff_mm": float(arc_now - float(best[1]["arc_mm"])),
            "tip_pos_delta_mm": float(np.linalg.norm(p0 - p1)),
        }

    def _partial_dump(self, step):
        try:
            (self.outdir / "partial_records.json").write_text(
                json.dumps(_jsonable({
                    "step": int(step), "stop_reason": self.stop_reason,
                    "n_substeps": len(self.safety_trace),
                    "records": self.records,
                    "entry_records": self.entry_records,
                    "interventions": self.dual.interventions,
                    "health": self.health[-3:],
                }), ensure_ascii=False), encoding="utf-8")
        except Exception as exc:
            print(f"[warn] partial dump 失败: {type(exc).__name__}: {exc}", flush=True)

    # ------------------------------------------------------------- run
    def run(self):
        args = self.args
        wall_budget = args.max_wall_min * 60.0
        t_run0 = time.time()
        pf = self.preflight_checks()
        self.timing["preflight_s"] = time.time() - t_run0
        self.checkpoints["initial"] = {
            "step": -1, "arc_mm": float(self.tracker_w.project_continuous(
                np.asarray(self._tips_pair()[0]["tip_pos_mm"], float))["arc_mm"]),
            "frame": self._snapshot_frame()}
        # 初始状态记录（step=-1）：供后续材料增量/旋转增量使用
        tips0 = self._tips_pair()
        projs0 = [self.tracker_w.project_continuous(
                      np.asarray(tips0[0]["tip_pos_mm"], float)),
                  self.tracker_c.project_continuous(
                      np.asarray(tips0[1]["tip_pos_mm"], float))]
        self._record(-1, "initial", tips0, projs0, None, None, action=None,
                     step_wall=0.0, phase="initial",
                     exposed=self._exposed_arc_mm(
                         float(np.asarray(self.sim._inserted_lengths)[0]),
                         float(np.asarray(self.sim._inserted_lengths)[1])),
                     spatial=tips0[0].get("tip_spatial_distance_mm"))

        n_executed = 0
        step = 0
        try:
            while True:
                tips = self._tips_pair()
                tip_w, tip_c = tips[0], tips[1]
                p_w = np.asarray(tip_w["tip_pos_mm"], float)
                t_w = np.asarray(tip_w["tip_tangent"], float)
                p_c = np.asarray(tip_c["tip_pos_mm"], float)
                t_c = np.asarray(tip_c["tip_tangent"], float)
                proj_w = self.tracker_w.project_continuous(p_w)
                proj_c = self.tracker_c.project_continuous(p_c)
                projs = [proj_w, proj_c]
                xtip_w = float(np.asarray(self.sim._inserted_lengths, float)[0])
                xtip_c = float(np.asarray(self.sim._inserted_lengths, float)[1])
                spatial = tip_w.get("tip_spatial_distance_mm")
                # 方向依据指标：尖端切向 vs 前方 3 mm 路径切向（与控制器一致）
                s_des = min(float(proj_w["arc_mm"]) + self.cfg.lookahead_mm, self.ref.length)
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
                    self._record(step, "stopped", tips, projs, out["log"], None,
                                 action=None, step_wall=0.0, exposed=exposed,
                                 spatial=spatial)
                    self.stop_reason = out.get("stop", "stopped")
                    break
                action = np.asarray(out["action"], float).reshape(2, 2)
                t_step = time.time()
                self.sim.step(action, DURATION)
                wall = time.time() - t_step
                n_executed += 1
                self.timing["step_wall_s"].append(wall)
                self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
                tips = self._tips_pair()
                p_w = np.asarray(tips[0]["tip_pos_mm"], float)
                p_c = np.asarray(tips[1]["tip_pos_mm"], float)
                proj_w = self.tracker_w.project_continuous(p_w)
                proj_c = self.tracker_c.project_continuous(p_c)
                projs = [proj_w, proj_c]
                entry = self._entry_step(step, tips[0], proj_w)
                xtip_w = float(np.asarray(self.sim._inserted_lengths, float)[0])
                xtip_c = float(np.asarray(self.sim._inserted_lengths, float)[1])
                exposed = self._exposed_arc_mm(xtip_w, xtip_c)
                rec = self._record(step, out["log"].get("mode", "dual"),
                                   tips, projs, out["log"], entry,
                                   action=action, step_wall=wall, exposed=exposed,
                                   spatial=tips[0].get("tip_spatial_distance_mm"))
                self._checkpoints(step, proj_w["arc_mm"], projs, tips)

                def _f(x, fmt="{:.3f}"):
                    return "None" if x is None else fmt.format(x)

                lg = out["log"]
                print(
                    f"[dual {step:03d}] {lg.get('mode', '?'):<26s} "
                    f"arc={proj_w['arc_mm']:7.2f} carc={proj_c['arc_mm']:7.2f} "
                    f"ds={_f(rec.get('ds_mm'))} cds={_f(rec.get('cath_ds_mm'))} "
                    f"xw={xtip_w:7.2f} xc={xtip_c:7.2f} "
                    f"exp={xtip_w - xtip_c:6.2f} arcExp={_f(exposed.get('arc_mm'), '{:6.2f}')} "
                    f"spat={_f(rec.get('tip_spatial_distance_mm'), '{:5.2f}')} "
                    f"vw={_f(lg.get('v_cmd_wire'), '{:5.2f}')} "
                    f"vc={_f(lg.get('v_cmd_cath'), '{:5.2f}')} "
                    f"w={_f(lg.get('omega_cmd_wire'), '{:5.2f}')} "
                    f"eff={_f(rec.get('advance_efficiency'), '{:5.2f}')} "
                    f"ang={tip_angle:5.1f} "
                    f"gap={_f(self._last_safety().get('min_surface_gap'), '{:.4f}')} "
                    f"wall={wall:5.1f}s", flush=True)
                if (step + 1) % 10 == 0:
                    self.health.append({"step": int(step),
                                        "wall_s": float(time.time() - t_run0),
                                        "proc": _proc_status()})
                    self._partial_dump(step)
                if self.sim._safety_stopped:
                    self.stop_reason = "safety_latch"
                    break
                if self.stop_reason == "wrong_branch_156":
                    break
                if self.entry_success_streak >= self.cfg.entry_hold_steps:
                    self.stop_reason = "target_branch_entry_achieved"
                    break
                if proj_w["arc_mm"] >= self.ref.length - 0.5:
                    self.stop_reason = "reference_path_end"
                    break
                if time.time() - t_run0 > wall_budget:
                    self.stop_reason = "wall_budget"
                    break
                if step + 1 >= args.max_steps:
                    self.stop_reason = "max_steps"
                    break
                step += 1
        except Exception as exc:
            import traceback
            traceback.print_exc()
            self.error = f"{type(exc).__name__}: {exc}"
            self.stop_reason = "exception"
        self.timing["run_s"] = time.time() - t_run0
        self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
        self._finalize(n_executed)

    # ------------------------------------------------------------- output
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
        rots = np.array([r["rotations_rad"] for r in self.records], float) \
            if self.records else np.zeros((0, 2))
        if len(rots) > 1:
            d_rots = np.abs(np.diff(rots, axis=0))
            traj_roll = {"wire": float(d_rots[:, 0].sum()),
                         "cath": float(d_rots[:, 1].sum())}
        else:
            traj_roll = {"wire": 0.0, "cath": 0.0}
        summary = {
            "case": "round4_dual_support",
            "seed": self.args.seed,
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "wire_only": False,
            "n_env_steps": int(n_steps),
            "n_substeps": len(self.safety_trace),
            "dt_simulation_s": self.sim.dt_simulation,
            "step_dt_s": float(self.args.step_dt),
            "safety_stopped": bool(self.sim._safety_stopped),
            "safety_info": _jsonable(self.sim._safety_info),
            "stop_reason": self.stop_reason,
            "error": self.error,
            "initial_safety": _jsonable(self.initial_safety),
            "preflight": self.preflight,
            "checkpoint_boundary_audit": {
                k: cp["frame"]["boundary_audit"]
                for k, cp in self.checkpoints.items()
                if isinstance(cp.get("frame"), dict)
                and "boundary_audit" in cp["frame"]},
            "reference_path": {
                "file": "data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy",
                "length_mm": self.ref.length,
                "junction_arc_mm": self.s_j,
                "junction_J_mm": np.asarray(self.J, float).tolist(),
                "target_branch": TARGET, "other_branch": OTHER,
                "target_attach_mm": float(self.att_t),
                "other_attach_mm": float(self.att_o),
                "target_length_mm": float(self.target_line.length),
                "evidence": self.evidence,
            },
            "dual_config": _jsonable(self.dual_cfg.__dict__),
            "controller_config": _jsonable(self.cfg.__dict__),
            "entry_criteria": {
                "lateral_max_mm": self.cfg.entry_lateral_max_mm,
                "other_margin_min_mm": self.cfg.entry_other_margin_mm,
                "arc_min_mm": self.cfg.entry_arc_min_mm,
                "hold_steps": self.cfg.entry_hold_steps,
                "progress_min_mm": self.cfg.entry_progress_min_mm,
                "travel_dot_min": self.cfg.entry_travel_dot_min,
            },
            "min_surface_gap_all_substeps_mm": float(min(gaps)) if gaps else None,
            "min_capsule_gap_all_substeps_mm": float(min(caps)) if caps else None,
            "min_capsule_gap_all_substeps_old_slack_mm": (
                float(min(caps_old)) if caps_old else None),
            "n_substeps_below_minus_tol": int(sum(g < -self.args.tol for g in gaps)),
            "n_capsule_below_minus_tol": int(sum(g < -self.args.tol for g in caps)),
            "max_adjacent_spacing_mm": float(max(spac)) if spac else None,
            "max_arc_mm": self.max_arc_mm,
            "max_arc_step": self.max_arc_step,
            "max_xtip_mm": (float(np.max([r["material_mm"] for r in self.records]))
                            if self.records else None),
            "max_cath_xtip_mm": (float(np.max([r["cath_material_mm"] for r in self.records]))
                                 if self.records else None),
            "final_arc_mm": float(last.get("arc_mm", float("nan"))),
            "final_cath_arc_mm": float(last.get("cath_arc_mm", float("nan"))),
            "min_exposure_material_mm": self.min_exposure_mm,
            "max_exposure_material_mm": self.max_exposure_mm,
            "final_exposure_material_mm": last.get("exposure_material_mm"),
            "final_exposure_arc_mm": last.get("exposure_arc_mm"),
            "roll_total_trajectory_rad": traj_roll,
            "roll_total_controller_rad": {
                "wire": float(self.dual.cmd_roll_wire),
                "cath": float(self.dual.cmd_roll_cath)},
            "roll_by_stage_rad": dict(self.dual.cmd_roll_by_stage),
            "roll_cmd_total_rad": float(self.dual.cmd_roll_wire + self.dual.cmd_roll_cath),
            "normal_roll_used_rad": float(self.wire_ctrl.normal_roll_used),
            "normal_roll_events": self.wire_ctrl.normal_roll_events,
            "pre_takeover_roll_rad": float(self.wire_ctrl.pre_takeover_roll_rad),
            "local_roll_used_rad": float(self.dual.local_roll_used),
            "trans_cmd_total_mm": {"wire": float(self.dual.cmd_trans_wire),
                                   "cath": float(self.dual.cmd_trans_cath)},
            "n_stall_events": len(self.wire_ctrl.stall_events),
            "stall_events": self.wire_ctrl.stall_events,
            "interventions": self.dual.interventions,
            "n_interventions": len(self.dual.interventions),
            "cath_events": self.dual.cath_events[:200],
            "anomaly_beams": getattr(self.sim, "_anomaly_beams", []),
            "junction_reached": bool(self.checkpoints.get("junction_approach") is not None),
            "entry_started": bool(self.entry_start_pos is not None),
            "entry_success": bool(self.entry_success_streak >= self.cfg.entry_hold_steps),
            "entry_success_streak": int(self.entry_success_streak),
            "entry_max_target_arc_mm": (float(max(r["target_arc_mm"] for r in self.entry_records))
                                        if self.entry_records else None),
            "entry_records": self.entry_records,
            "timing": {
                "build_s": self.timing["build_s"],
                "preflight_s": self.timing.get("preflight_s"),
                "run_s": self.timing["run_s"],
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
            "health": self.health[-6:],
        }
        out = self.outdir
        (out / "run_round4.json").write_text(
            json.dumps(_jsonable({"summary": summary, "records": self.records,
                                  "safety_trace": self.safety_trace}),
                       ensure_ascii=False, indent=1), encoding="utf-8")

        arrays = {
            "step_arc_mm": np.array([r["arc_mm"] for r in self.records], float),
            "step_cath_arc_mm": np.array([r["cath_arc_mm"] for r in self.records], float),
            "step_lateral_mm": np.array([r["lateral_mm"] for r in self.records], float),
            "step_tip_pos_mm": np.array([r["tip_pos_mm"] for r in self.records], float),
            "step_cath_tip_pos_mm": np.array([r["cath_tip_pos_mm"] for r in self.records], float),
            "step_tip_tangent": np.array([r["tip_tangent"] for r in self.records], float),
            "step_xtips_mm": np.array([r["xtips_mm"] for r in self.records], float),
            "step_rotations_rad": np.array([r["rotations_rad"] for r in self.records], float),
            "step_action": np.array([[0.0, 0.0, 0.0, 0.0] if r["action"] is None
                                     else r["action"] for r in self.records], float),
            "step_min_gap_mm": np.array([r["safety"].get("min_surface_gap")
                                         if r["safety"].get("min_surface_gap") is not None
                                         else np.nan for r in self.records], float),
            "step_exposure_material_mm": np.array(
                [r["exposure_material_mm"] for r in self.records], float),
            "step_exposure_arc_mm": np.array(
                [np.nan if r["exposure_arc_mm"] is None else r["exposure_arc_mm"]
                 for r in self.records], float),
            "step_tip_spatial_mm": np.array(
                [np.nan if r["tip_spatial_distance_mm"] is None
                 else r["tip_spatial_distance_mm"] for r in self.records], float),
            "step_mode": np.array([r["mode"] for r in self.records]),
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
                elif fk in ("tips", "safety", "boundary_audit"):
                    arrays[f"cp_{key}_{fk}_json"] = np.array(json.dumps(_jsonable(fv)))
                elif fk == "kin_tables":
                    for i, t in enumerate(fv):
                        for tk, tv in t.items():
                            if isinstance(tv, np.ndarray):
                                arrays[f"cp_{key}_kin{i}_{tk}"] = tv
        np.savez_compressed(out / "run_round4.npz", **arrays)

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
        with open(out / "dual_steps.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["step", "mode", "stage_dual", "iv_index",
                        "v_w", "w_w", "v_c", "w_c",
                        "arc_w", "arc_c", "ds_w", "ds_c",
                        "xtip_w", "xtip_c", "d_xw", "d_xc",
                        "exposure_material", "exposure_arc", "spatial",
                        "tip_angle_deg", "advance_efficiency",
                        "min_gap", "capsule_gap", "wall_s"])
            for r in self.records:
                lg = r.get("controller") or {}
                act = r.get("action") or [None, None, None, None]
                w.writerow([r["step"], r["mode"], lg.get("stage_dual"),
                            lg.get("intervention_index"),
                            act[0], act[1], act[2], act[3],
                            r["arc_mm"], r["cath_arc_mm"], r["ds_mm"], r["cath_ds_mm"],
                            r["material_mm"], r["cath_material_mm"],
                            r["d_material_mm"], r["cath_d_material_mm"],
                            r["exposure_material_mm"], r["exposure_arc_mm"],
                            r["tip_spatial_distance_mm"], r["tip_angle_vs_path_deg"],
                            r["advance_efficiency"], r["safety"].get("min_surface_gap"),
                            r["capsule"], r["step_wall_s"]])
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
            "n_env_steps", "n_substeps", "stop_reason", "max_arc_mm",
            "final_arc_mm", "final_cath_arc_mm", "junction_reached",
            "entry_started", "entry_success", "n_interventions",
            "min_surface_gap_all_substeps_mm", "min_capsule_gap_all_substeps_mm",
            "roll_cmd_total_rad")}, ensure_ascii=False), flush=True)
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
    ap.add_argument("--max-steps", type=int, default=130)
    ap.add_argument("--max-wall-min", type=float, default=180.0)
    ap.add_argument("--round3-json",
                    default=str(_ROOT / "results/round3_bend_pass/run_round2.json"))
    args = ap.parse_args()
    Runner4(args).run()


if __name__ == "__main__":
    main()
