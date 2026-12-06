"""长程双器械自主导航正式 runner v5（采样预算修正 + 棱边伪法向标准实现）。

与 v4 runner_v4s 的差异（只有安全层两处 + 审计口径）：
1) 安全层换成 `VesselSafetyV4`：连续实体采样预算按段数放大（有推导的 45015 硬上限），
   棱边伪法向改为两邻接面单位法向等权；最近距离、半径、连续实体界、局部精化、
   −0.02 mm 容差与 0.02 mm 采样步长完全不变；
2) 逐子步记录符号修复审计：原符号/新符号/无符号距离/判定依据/歧义次数/耗时；
3) 分叉评价与后处理统一为同一口径：首次投影跨越 + 真实持续进入（目标支领先
   兄弟支 ≥0.15 mm 连续 3 步，且首次跨越之后）；
4) 同时统计“最大安全进度”（全程安全的环境步）与“含失败子步的最大进度”；
5) 其余（B 型导丝、seed 0、分叉控制、80 mm 后导管只跟随不追赶、E0–E4 恢复、
   到达判据、单 worker 单线程）与 v3 完全一致。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

_HERE = Path(__file__).resolve().parent
_PRIOR = _HERE.parent / "long_range_dual_nav_v1"
_V3 = _HERE.parent / "long_range_dual_nav_v3"
_ENDO = _HERE.parents[1]
_CAND = _ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (_V3, _CAND, _ENDO):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import math  # noqa: E402

import scene as _scene  # noqa: E402
from scene import build_scene  # noqa: E402
from reference_path import BranchSet, PathTracker, load_path, oriented_from_junction  # noqa: E402
from controller_v4 import LongRangeController, LRConfig  # noqa: E402

# ---- v5：安全层换成“有推导采样预算 + 标准棱边伪法向”版（几何标准不变）----
from vessel_safety_v4 import VesselSafetyV4  # noqa: E402

_scene.VesselSafetyV2 = VesselSafetyV4

# ---------------- 导丝尖端形态候选（只改自然预弯几何，其余参数不变） ----------------
# A: 原始 J-tip（Mirage 0.008 等效：R2.0 mm / 72°）
# B: 短弯型（同 72° 弯角，弯半径减半到 1.0 mm → 自由横向占用 1.382→0.691 mm）
# C: 近直型（诊断对照：R20 mm / 2°，等效直线，避免零长度退化拓扑）
TIP_CONFIGS = {
    "A": None,
    "B": {"tip_radius_mm": 1.0, "tip_angle_deg": 72.0,
          "rationale": "保持 72° 尖端指向能力，弯半径 2.0→1.0 mm，自由横向占用 1.382→0.691 mm，"
                       "与 131 段最小管腔半径 0.4–0.7 mm 匹配；rest 曲率 1.0/mm 对齐路径最紧曲率 0.97–1.02/mm"},
    "C": {"tip_radius_mm": 20.0, "tip_angle_deg": 2.0,
          "rationale": "近直型诊断对照（sagitta 0.012 mm），不用于正式导航"},
}


def apply_tip(which: str):
    cfg = TIP_CONFIGS.get(which)
    if cfg is None:
        return None
    orig = _scene.resolve_devices

    def _patched(profile, _o=orig, _c=cfg):
        d = _o(profile)
        g = d["micro_guidewire"]
        g["tip_radius"] = float(_c["tip_radius_mm"])
        g["tip_angle_rad"] = math.radians(float(_c["tip_angle_deg"]))
        g["tip_length"] = g["tip_radius"] * g["tip_angle_rad"]
        g["straight_tip_length"] = g["tip_length"]
        return d

    _scene.resolve_devices = _patched
    return cfg

DURATION = 1.0 / 7.5
CHECKPOINT_ARCS = [66.90, 72.20, 78.20, 80.0, 82.5, 83.5, 85.0, 88.0, 91.0, 94.0,
                   97.0, 98.5, 99.0]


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


class LRNav:
    def __init__(self, args):
        self.args = args
        self.outdir = Path(args.outdir)
        self.outdir.mkdir(parents=True, exist_ok=True)
        self.spec = json.loads((_PRIOR / "path_spec.json").read_text())
        self.goal = np.asarray(self.spec["task"]["final_goal_mm"], float)
        self.records = []
        self.checkpoints = {}
        self.safety_trace = []
        self.replay_check = []
        self.stop_reason = None
        self.phase = "replay"
        self.timing = {"build_s": 0.0, "replay_s": 0.0, "nav_s": 0.0, "step_wall_s": []}
        self.max_arc = 0.0
        self.health = []
        self.arrived = False
        self.arrival = None
        self.probe_done = (getattr(args, "mode", "replay") == "replay")
        self.probe_pending = False
        self.probe_state = None
        self.probe_result = None
        self.tip_hist = []          # 最近 4 步真实尖端位置（短窗口运动方向）
        self.lcp_probe = {}
        self.lcp_config = {}

        self.tip_name = getattr(args, "tip", "A")
        self.tip_cfg = apply_tip(self.tip_name)
        dev0 = _scene.resolve_devices(args.device_profile)["micro_guidewire"]
        self._tip_radius = float(dev0["tip_radius"])
        self._tip_angle_deg = float(math.degrees(dev0["tip_angle_rad"]))
        self._tip_angle = dev0["tip_angle_rad"]
        t0 = time.time()
        self.scene = build_scene(args.device_profile, args.physics_profile,
                                 wire_only=False, seed=args.seed, tol_mm=args.tol,
                                 safety_step_mm=args.safety_step_mm)
        self.sim = self.scene.sim
        self.timing["build_s"] = time.time() - t0
        self.initial_safety = self.scene.meta["initial_safety"]
        self.profiles = list(self.sim._radius_profiles)
        # ---- v5 采样预算审计（来自 VesselSafetyV4）----
        self.safety_fn = self.scene.safety
        self.budget_cfg = (self.safety_fn.config_summary()
                           if hasattr(self.safety_fn, "config_summary") else {})
        self.budget_audit = {}
        self._peak_capsule_samples = 0
        self._peak_capsule_segments = 0

        self.ref = load_path("brain_branch_131")
        branches = BranchSet(["brain_branch_1", "brain_branch_155", "brain_branch_156",
                              "brain_branch_154", "brain_branch_96",
                              "brain_branch_131", "brain_branch_141",
                              "brain_branch_126", "brain_branch_132"])
        self.branches = branches
        self.junctions = [(j["name"], j["arc_on_reference_mm"])
                          for j in self.spec["task"]["junctions"]]
        self.tracker_w = PathTracker(self.ref, window_mm=args.track_window_mm)
        self.tracker_c = PathTracker(self.ref, window_mm=args.track_window_mm)
        self.tracker_w.reset(0)
        self.tracker_c.reset(0)
        self.cfg = LRConfig()
        self.cfg.carina_roll_max_steps = int(getattr(args, "carina_roll", self.cfg.carina_roll_max_steps))
        self.cfg.carina_v = float(getattr(args, "carina_v", self.cfg.carina_v))
        self.cfg.v_creep_junction = float(getattr(args, "creep_v", self.cfg.v_creep_junction))
        self.cfg.v_open = float(getattr(args, "v_open", self.cfg.v_open))
        self.cfg.v_open_max_s = float(getattr(args, "v_open_max_s", self.cfg.v_open_max_s))
        self.cfg.v_open_kappa = float(getattr(args, "v_open_kappa", self.cfg.v_open_kappa))
        # v4 末段参数（默认值与 controller_v4 一致，可命令行覆盖）
        self.cfg.endgame_from_s = float(getattr(args, "endgame_from",
                                                self.cfg.endgame_from_s))
        self.cfg.endgame_exposure_min_mm = float(getattr(
            args, "endgame_exposure_min", self.cfg.endgame_exposure_min_mm))
        self.cfg.endgame_cath_max_v = float(getattr(
            args, "endgame_cath_max_v", self.cfg.endgame_cath_max_v))
        self.cfg.ego_push_v = float(getattr(args, "ego_push_v", self.cfg.ego_push_v))
        self.cfg.ego_push_v_hi = float(getattr(args, "ego_push_v_hi",
                                               self.cfg.ego_push_v_hi))
        self.cfg.ego_max_cycles = int(getattr(args, "ego_max_cycles",
                                              self.cfg.ego_max_cycles))
        # 分叉进入检查（目标分支 vs 兄弟分支，弧长取自冻结的 path_spec）
        arc_by_name = {j["name"]: float(j["arc_on_reference_mm"])
                       for j in self.spec["task"]["junctions"]}
        jchecks = [
            {"name": "J1", "arc": arc_by_name["J1"], "target": "b155", "sibling": "b156"},
            {"name": "J2", "arc": arc_by_name["J2"], "target": "b154", "sibling": "b96"},
            {"name": "J3", "arc": arc_by_name["J3"], "target": "b131", "sibling": "b141"},
        ]
        self.ctrl = LongRangeController(self.ref, self.junctions, self.goal,
                                        roll_sign=1.0, cfg=self.cfg,
                                        step_dt=args.step_dt,
                                        junction_checks=jchecks)
        self.jchecks = jchecks
        self.clearance_s = np.asarray(self.ref.s, float)
        self.clearance_r = np.asarray(
            self.sim._safety_fn.query.signed_clearance_simple(self.ref.points), float)
        self.r4 = json.loads(Path(args.round4_json).read_text())
        # 增量安全轨迹（防止长时间运行被中断时丢失证据）
        self._safety_fh = open(self.outdir / "safety_trace.csv", "w", newline="",
                               encoding="utf-8")
        self._safety_w = csv.writer(self._safety_fh)
        self._safety_w.writerow(["substep", "ok", "reason", "min_surface_gap",
                                 "capsule_min_gap", "n_active", "n_below_tol",
                                 "adjacent_spacing_max_mm", "refined_pass",
                                 "refined_bound_mm", "max_slack_mm", "curve_stretch",
                                 "n_outside_wall", "n_ambiguous", "worst_material_mm",
                                 "worst_x", "worst_y", "worst_z",
                                 "sign_ray_checked", "sign_flipped", "sign_amb",
                                 "sign_elapsed_s", "max_abs_xpl_diff_vs_py",
                                 "n_id_mismatch_vs_py",
                                 "capsule_samples", "capsule_budget",
                                 "capsule_segments_checked", "capsule_near_wall_segments",
                                 "capsule_theoretical_max"])
        self._safety_written = 0
        self._last_progress_step = -99

    def _flush_safety(self):
        trace = self.sim._safety_trace
        for t in trace[self._safety_written:]:
            cc = t.get("capsule_check") or {}
            sa = t.get("sign_audit") or {}
            mc = t.get("mapping_consistency") or {}
            sb = cc.get("sample_budget") or {}
            nsamp = cc.get("n_samples")
            if isinstance(nsamp, (int, np.integer)):
                self._peak_capsule_samples = max(self._peak_capsule_samples, int(nsamp))
            nseg = cc.get("n_segments_checked")
            if isinstance(nseg, (int, np.integer)):
                self._peak_capsule_segments = max(self._peak_capsule_segments, int(nseg))
            wp = t.get("worst_point")
            try:
                wp = [float(v) for v in np.asarray(wp, float).reshape(-1)[:3]] \
                    if wp is not None else [None, None, None]
            except Exception:
                wp = [None, None, None]
            self._safety_w.writerow([t.get("substep"), t.get("ok"), t.get("reason", ""),
                                     t.get("min_surface_gap"), cc.get("min_gap"),
                                     t.get("n_active"), t.get("n_below_tol"),
                                     t.get("adjacent_spacing_max_mm"),
                                     t.get("capsule_refined_pass"),
                                     t.get("capsule_refined_bound_mm"),
                                     cc.get("max_slack_mm"), cc.get("curve_stretch"),
                                     t.get("n_outside_wall"), t.get("n_ambiguous"),
                                     t.get("worst_material_mm"),
                                     wp[0], wp[1], wp[2],
                                     sa.get("n_ray_checked"),
                                     sa.get("n_flipped_vs_face_normal"),
                                     sa.get("n_ambiguous"),
                                     sa.get("elapsed_s"),
                                     mc.get("max_abs_xpl_diff_vs_python_reconstruction"),
                                     mc.get("n_id_mismatch_vs_python"),
                                     nsamp, sb.get("budget"),
                                     cc.get("n_segments_checked"),
                                     t.get("near_wall_segments"),
                                     sb.get("theoretical_max_samples")])
        self._safety_written = len(trace)
        self._safety_fh.flush()

    def _dump_progress(self, step: int):
        """增量落盘（原子替换）：轨迹记录 + 关键数组，避免长跑被中断丢失。"""
        if int(step) - int(self._last_progress_step) < 5:
            return
        self._last_progress_step = int(step)
        tmp = self.outdir / "progress.json.tmp"
        tmp.write_text(json.dumps(_jsonable({
            "step": int(step), "phase": self.phase,
            "n_records": len(self.records),
            "max_arc_mm": self.max_arc,
            "arrived": bool(self.arrived),
            "stop_reason": self.stop_reason,
            "records": self.records}), ensure_ascii=False), encoding="utf-8")
        tmp.replace(self.outdir / "progress.json")
        arrays = {
            "step": np.array([r["step"] for r in self.records], int),
            "step_arc_mm": np.array([r["arc_mm"] for r in self.records], float),
            "step_cath_arc_mm": np.array([r["cath_arc_mm"] for r in self.records], float),
            "step_tip_pos_mm": np.array([r["tip_pos_mm"] for r in self.records], float),
            "step_cath_tip_pos_mm": np.array([r["cath_tip_pos_mm"] for r in self.records], float),
            "step_xtips_mm": np.array([r["xtips_mm"] for r in self.records], float),
            "step_rotations_rad": np.array([r["rotations_rad"] for r in self.records], float),
            "step_action": np.array([r["action"] if r["action"] is not None
                                     else [0.0, 0.0, 0.0, 0.0] for r in self.records], float),
            "step_goal_distance_mm": np.array(
                [r["goal_distance_mm"] for r in self.records], float),
        }
        np.savez_compressed(self.outdir / "progress.npz", **arrays)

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

    def _sample_point(self, x_rest):
        p, _, _, _, _ = self._sample_wire(x_rest)
        return np.asarray(p, float)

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

    def _free_segment_metrics(self, xtip_w: float, xtip_c: float,
                              dofs: np.ndarray) -> dict:
        """自由伸出段（导管口→导丝尖）的真实形状，用于区分材料累积与局部屈曲。

        - free_rest_mm：该段材料长度（= 材料伸出量）；
        - free_arc_mm：该段真实空间弧长（离散采样，误差 << 0.01 mm）；
          free_arc - free_rest < 0 即该段存在轴向压缩（不是“材料坐标差”）；
        - free_arc_over_chord：弯曲累积程度（含波浪/回钩时会显著 >1）；
        - free_turn_total_deg：沿段积分转角（无符号），S 形/回钩会翻倍。
        """
        expo = float(xtip_w - xtip_c)
        if expo < 2.0 or float(xtip_w) < expo + 5.0:
            # 插入过浅时自由段材料坐标不在已插入梁内，采样无物理意义 → 明确标记无效
            return {"free_rest_mm": expo, "valid": False,
                    "reason": "insertion_too_shallow_for_free_segment",
                    "free_arc_mm": None, "free_arc_minus_rest_mm": None,
                    "free_chord_mm": None, "free_arc_over_chord": None,
                    "free_turn_total_deg": None, "free_max_kappa_1_per_mm": None}
        L = float(self.profiles[0].length)
        a = max(0.0, L - expo + 0.10)
        n = 40
        xs = np.linspace(a, L, n)
        pts = []
        for x in xs:
            p, _, _, _, _ = self.sim._kinematics.sample(0, float(x), dofs)
            pts.append(np.asarray(p, float))
        P = np.asarray(pts, float)
        seg = np.diff(P, axis=0)
        Ls = np.linalg.norm(seg, axis=1)
        keep = Ls > 1e-6
        arc = float(np.sum(Ls))
        chord = float(np.linalg.norm(P[-1] - P[0]))
        turn, kappa = None, None
        if int(keep.sum()) >= 2:
            sk = seg[keep]
            lk = Ls[keep]
            t = sk / lk[:, None]
            dots = np.clip(np.einsum("ij,ij->i", t[:-1], t[1:]), -1.0, 1.0)
            ang = np.degrees(np.arccos(dots))
            turn = float(ang.sum())
            kappa = float(np.max(ang / np.maximum((lk[1:] + lk[:-1]) / 2.0, 1e-9)))
        return {"free_rest_mm": expo, "valid": True, "free_arc_mm": arc,
                "free_arc_minus_rest_mm": arc - expo,
                "free_chord_mm": chord,
                "free_arc_over_chord": (arc / chord) if chord > 1e-9 else None,
                "free_turn_total_deg": turn,
                "free_max_kappa_1_per_mm": kappa}

    def _tip_motion(self, p_w, s_now: float) -> dict:
        self.tip_hist.append(np.asarray(p_w, float).copy())
        if len(self.tip_hist) > 4:
            self.tip_hist = self.tip_hist[-4:]
        if len(self.tip_hist) < 3:
            return {"tip_motion_mm": None, "tip_motion_dir": None,
                    "tip_motion_angle_vs_path_deg": None}
        d = self.tip_hist[-1] - self.tip_hist[-3]
        n = float(np.linalg.norm(d))
        if n < 0.02:
            return {"tip_motion_mm": n, "tip_motion_dir": None,
                    "tip_motion_angle_vs_path_deg": None}
        u = d / n
        i = int(np.clip(np.searchsorted(self.ref.s,
                                        min(float(s_now) + 1.0, self.ref.length)),
                        0, len(self.ref.points) - 1))
        tan = np.asarray(self.ref.tangents[i], float)
        return {"tip_motion_mm": n, "tip_motion_dir": u.tolist(),
                "tip_motion_angle_vs_path_deg": float(np.degrees(np.arccos(
                    np.clip(float(np.dot(u, tan)), -1.0, 1.0))))}

    # ------------------------------------------------------------------
    def preflight(self):
        tips = self._tips_pair()
        snap = self.sim._mapping_snapshots[-1]
        m = snap["mapping"]
        coll = np.asarray(snap["coll"], float)
        out = {
            "n_devices": len(self.profiles),
            "initial_xtips_mm": np.asarray(snap["xtips"], float).tolist(),
            "initial_rotations_rad": np.asarray(self.sim._rotations, float).tolist(),
            "initial_tips": tips,
            "n_collision_points": int(len(coll)),
            "n_active": int(np.sum(np.asarray(m["activated"], bool))),
            "mapping_consistency": _jsonable(self.sim._mapping_consistency),
            "reference_path_length_mm": float(self.ref.length),
            "goal_mm": self.goal.tolist(),
            "junctions": [{"name": n, "arc_mm": a} for n, a in self.junctions],
            "path_clearance_mm": {
                "min": float(np.min(self.clearance_r)),
                "at_arc_mm": float(self.clearance_s[int(np.argmin(self.clearance_r))]),
                "at_goal_mm": float(self.clearance_r[-1])},
            "arrival_criteria": self.spec["arrival_criteria"],
            "physics": self.scene.meta["physics"],
        }
        # ---- 实际生效的尖端几何 ----
        # 说明：场景初始化时映射仅 2 个点激活，碰撞点云不足以复算自由形态；
        # 因此以真正传入 WireRestShape 的 straightLength / spireDiameter(=2R) / keyPoints
        # 为“实际生效参数”，并用 B 组探针的横向跟踪与贴壁间隙作为物理生效旁证。
        prof0 = self.profiles[0]
        tip_len_cfg = float(prof0.length - prof0.straight_length)
        out["effective_tip_geometry"] = {
            "straight_length_mm": float(prof0.straight_length),
            "key_points": list(prof0.key_points),
            "num_edges_collis": list(prof0.num_edges_collis),
            "tip_length_mm_from_wire_rest_shape": tip_len_cfg,
            "tip_radius_mm": self._tip_radius,
            "tip_angle_deg": self._tip_angle_deg,
            "free_sagitta_mm": self._tip_radius * (1.0 - math.cos(math.radians(self._tip_angle_deg))),
            "rest_curvature_1_per_mm": 1.0 / self._tip_radius,
            "note": "straight_length 与 key_points 由实际 WireRestShape 读出；"
                    "spireDiameter=2*tip_radius、tip 段长度=length-straight_length 即实际预弯段",
        }
        out["tip_variant"] = self.tip_name
        out["tip_variant_cfg"] = self.tip_cfg
        # ---- LCP 求解信息可得性（显式记录；不可取得 = null，不是 0） ----
        lcp = self.sim._lcp
        lcp_cfg = {}
        for name in ("tolerance", "maxIt", "mu", "build_lcp"):
            try:
                v = getattr(lcp, name)
                lcp_cfg[name] = v.value if hasattr(v, "value") else v
            except Exception:
                lcp_cfg[name] = None
        self.lcp_config = lcp_cfg
        avail = {}
        for name in ("iterations", "toleranceThreshold"):
            try:
                getattr(lcp, name)
                avail[name] = True
            except Exception:
                avail[name] = False
        self.lcp_probe = {
            "iterations_available": bool(avail.get("iterations")),
            "residual_available": bool(avail.get("toleranceThreshold")),
            "config": lcp_cfg,
            "note": ("SOFA v23.06 的 LCPConstraintSolver Python 绑定只暴露配置字段"
                     "（tolerance/maxIt/mu/build_lcp），不提供逐次求解的迭代数与残差；"
                     "故逐子步 iter/residual 记为 null（不可取得 ≠ 0）。"),
            "evidence": "diagnostics/long_range_dual_nav_v3/probe_repro.json",
        }
        out["lcp_solver"] = self.lcp_probe
        # ---- 恢复机制核实：只存在快照，不存在经过验证的状态恢复入口 ----
        out["state_restore"] = {
            "snapshot_only": True,
            "loader_present": False,
            "note": ("runner 仅保存检查点快照（DOF/碰撞点/映射），没有对应的恢复函数，"
                     "也从未验证过恢复后的物理一致性；因此本轮必须冷启动。"),
        }
        r4rec = self.r4.get("records") or []
        if r4rec:
            out["round4_initial_rotation_rad"] = (r4rec[0].get("rotations_rad") or [None])[0]
            out["initial_rotation_matches_round4"] = bool(
                abs(float(out["round4_initial_rotation_rad"])
                    - float(out["initial_rotations_rad"][0])) < 1e-12)
        self.preflight_info = out
        (self.outdir / "preflight.json").write_text(
            json.dumps(_jsonable(out), ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[preflight] n_pts={len(coll)} init_rot={out['initial_rotations_rad']} "
              f"match_round4={out.get('initial_rotation_matches_round4')} "
              f"path_clear_min={out['path_clearance_mm']['min']:.3f}mm "
              f"at_s={out['path_clearance_mm']['at_arc_mm']:.2f} "
              f"goal_clear={out['path_clearance_mm']['at_goal_mm']:.3f}mm", flush=True)

    def _snapshot_frame(self) -> dict:
        snap = self.sim._mapping_snapshots[-1]
        m = snap["mapping"]
        return {
            "dofs": np.array(self.sim._instruments_combined.DOFs.position.value,
                             np.float32),
            "coll": np.asarray(snap["coll"], float).astype(np.float32),
            "radii": np.asarray(snap["radii"], float).astype(np.float32),
            "ids": np.asarray(m["idInstrument"], int).astype(np.int32),
            "xpl": np.asarray(m["xPointList"], float).astype(np.float32),
            "active": np.asarray(m["activated"], bool),
            "xtips": np.asarray(snap["xtips"], float),
            "rotations": np.asarray(self.sim._rotations, float),
            "tips": self.sim.instrument_tips(),
        }

    # ------------------------------------------------------------------
    def _record(self, step, mode, tips, proj, ctrl, action=None, step_wall=None,
                phase=None):
        info = self._last_safety()
        tw, tc_ = tips[0], tips[1]
        xtips = np.asarray(self.sim._inserted_lengths, float)
        rots = np.asarray(self.sim._rotations, float)
        p_w = np.asarray(tw["tip_pos_mm"], float)
        p_c = np.asarray(tc_["tip_pos_mm"], float)
        goal_dist = float(np.linalg.norm(p_w - self.goal))
        entry = self._attribution(p_w)
        cap = info.get("capsule_check") or {}
        try:
            dofs_now = self._dofs()
            free_seg = self._free_segment_metrics(float(xtips[0]), float(xtips[1]),
                                                  dofs_now)
        except Exception as exc:
            free_seg = {"error": f"{type(exc).__name__}: {exc}"}
        motion = self._tip_motion(p_w, float(proj[0]["arc_mm"]))
        rec = {
            "step": int(step), "phase": phase or self.phase, "mode": mode,
            "action": None if action is None else np.asarray(action, float).reshape(-1).tolist(),
            "xtips_mm": xtips.tolist(), "rotations_rad": rots.tolist(),
            "tip_pos_mm": p_w.tolist(), "tip_tangent": tw["tip_tangent"],
            "cath_tip_pos_mm": p_c.tolist(),
            "cath_tip_tangent": tc_["tip_tangent"],
            "arc_mm": float(proj[0]["arc_mm"]),
            "lateral_mm": float(proj[0]["lateral_mm"]),
            "cath_arc_mm": float(proj[1]["arc_mm"]),
            "cath_lateral_mm": float(proj[1]["lateral_mm"]),
            "material_mm": float(xtips[0]), "cath_material_mm": float(xtips[1]),
            "rotation_rad": float(rots[0]), "cath_rotation_rad": float(rots[1]),
            "exposure_material_mm": float(xtips[0] - xtips[1]),
            "tip_spatial_distance_mm": tw.get("tip_spatial_distance_mm"),
            "tip_angle_vs_path_deg": None if not ctrl else ctrl.get("tip_angle_vs_path_deg"),
            "tip_motion": motion,
            "free_segment": free_seg,
            "curvature_1_per_mm": proj[0]["curvature_1_per_mm"],
            "goal_distance_mm": goal_dist,
            "branch": entry,
            "safety": {k: info.get(k) for k in (
                "ok", "reason", "min_surface_gap", "n_active", "n_outside_wall",
                "n_below_tol", "n_ambiguous", "adjacent_spacing_max_mm",
                "capsule_refined_pass", "capsule_refined_bound_mm",
                "worst_material_mm", "worst_point")},
            "capsule": (info.get("capsule_check") or {}).get("min_gap"),
            "capsule_slack_mm": cap.get("max_slack_mm"),
            "capsule_curve_stretch": cap.get("curve_stretch"),
            "sign_audit": info.get("sign_audit"),
            "mapping_consistency": info.get("mapping_consistency"),
            "lcp": {"iterations": None, "residual": None,
                    "available": False,
                    "note": "SOFA v23.06 未暴露逐次求解迭代数/残差（null=不可取得，不是0）"},
            "controller": ctrl,
            "step_wall_s": step_wall,
            "safety_stopped": bool(self.sim._safety_stopped),
        }
        self.records.append(rec)
        if float(rec["arc_mm"]) > self.max_arc:
            self.max_arc = float(rec["arc_mm"])
        return rec

    def _attribution(self, p) -> dict:
        out = {}
        for n in ("brain_branch_1", "brain_branch_155", "brain_branch_156",
                  "brain_branch_154", "brain_branch_96", "brain_branch_131",
                  "brain_branch_141", "brain_branch_126", "brain_branch_132"):
            i, d = self.branches.nearest(n, p)
            out[n.replace("brain_branch_", "b")] = round(float(d), 4)
        best = min(out, key=lambda k: out[k])
        srt = sorted(out.values())
        return {"distances_mm": out, "nearest": best,
                "margin_mm": round(float(srt[1] - srt[0]), 4)}

    def _projections(self, tips):
        return [self.tracker_w.project_continuous(np.asarray(tips[0]["tip_pos_mm"], float)),
                self.tracker_c.project_continuous(np.asarray(tips[1]["tip_pos_mm"], float))]

    # ------------------------------------------------------------------
    def replay(self):
        recs = {int(r["step"]): r for r in (self.r4.get("records") or [])
                if int(r["step"]) >= 0}
        last = int(self.args.replay_last_step)
        steps = [k for k in sorted(recs) if k <= last]
        print(f"[replay] 回放 {len(steps)} 条动作（0–{last}）", flush=True)
        tips = self._tips_pair()
        proj = self._projections(tips)
        self._record(-1, "initial", tips, proj, None, phase="replay")
        self.checkpoints["initial"] = {"step": -1, "arc_mm": float(proj[0]["arc_mm"])}
        max_d = {"arc": 0.0, "tip": 0.0, "ctip": 0.0}
        for k in steps:
            r4r = recs[k]
            raw = r4r.get("action")
            if raw is None:
                print(f"[replay] step {k} 无动作，停止回放", flush=True)
                break
            action = np.asarray(raw, float).reshape(2, 2)
            t_step = time.time()
            self.sim.step(action, DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            self._flush_safety()
            self._dump_progress(k)
            tips = self._tips_pair()
            proj = self._projections(tips)
            arc_now = float(proj[0]["arc_mm"])
            d_arc = abs(arc_now - float(r4r["arc_mm"]))
            d_tip = float(np.linalg.norm(np.asarray(tips[0]["tip_pos_mm"], float)
                                         - np.asarray(r4r["tip_pos_mm"], float)))
            d_ctip = float(np.linalg.norm(np.asarray(tips[1]["tip_pos_mm"], float)
                                          - np.asarray(r4r.get("cath_tip_pos_mm")
                                                       or r4r["tip_pos_mm"], float)))
            max_d["arc"] = max(max_d["arc"], d_arc)
            max_d["tip"] = max(max_d["tip"], d_tip)
            max_d["ctip"] = max(max_d["ctip"], d_ctip)
            self.replay_check.append({"step": int(k), "d_arc_mm": d_arc,
                                      "d_tip_mm": d_tip, "d_cath_tip_mm": d_ctip})
            self._record(k, "replay", tips, proj, None, action=action,
                         step_wall=wall, phase="replay")
            gap = self._last_safety().get("min_surface_gap")
            print(f"[replay {k:03d}] arc={arc_now:7.2f} carc={proj[1]['arc_mm']:7.2f} "
                  f"gap={'None' if gap is None else format(gap, '.4f')} "
                  f"d_tip={d_tip:.4f} wall={wall:5.1f}s", flush=True)
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch_during_replay"
                return False
            if d_tip > self.args.replay_max_mismatch_mm:
                self.stop_reason = "replay_mismatch"
                self.replay_max_delta = max_d
                print(f"[replay] 一致性超限 step {k}: {d_tip:.3f} mm", flush=True)
                return False
            if (k + 1) % 10 == 0:
                self.health.append({"phase": "replay", "step": int(k),
                                    "wall_s": float(time.time() - self.t_start),
                                    "proc": _proc_status()})
        self.replay_max_delta = max_d
        print(f"[replay] 完成 max d_arc={max_d['arc']:.4f} d_tip={max_d['tip']:.4f} "
              f"d_ctip={max_d['ctip']:.4f}", flush=True)
        return True

    # ------------------------------------------------------------------
    def navigate(self):
        self.phase = "nav"
        tips = self._tips_pair()
        proj = self._projections(tips)
        if not self.records:
            self._record(-1, "initial", tips, proj, None, phase="nav")
        self._record(len(self.records) - 1, "switch_nav", tips, proj, None,
                     phase="nav")
        self.checkpoints["nav_takeover"] = {
            "step": int(self.records[-1]["step"]),
            "arc_mm": float(proj[0]["arc_mm"]),
            "cath_arc_mm": float(proj[1]["arc_mm"]),
            "frame": self._snapshot_frame()}
        step = int(self.records[-1]["step"]) + 1
        pure_roll_used = 0
        last_arc = float(proj[0]["arc_mm"])
        print(f"[nav] 接管 arc={proj[0]['arc_mm']:.3f} "
              f"carc={proj[1]['arc_mm']:.3f} "
              f"goal_dist={np.linalg.norm(np.asarray(tips[0]['tip_pos_mm'], float)-self.goal):.3f}",
              flush=True)
        for _ in range(self.args.max_nav_steps):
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
            proj = self._projections(tips)
            xtip_w = float(np.asarray(self.sim._inserted_lengths, float)[0])
            xtip_c = float(np.asarray(self.sim._inserted_lengths, float)[1])
            spatial = tips[0].get("tip_spatial_distance_mm")
            axis, bend = self.ctrl.tip_geometry(
                self._sample_point, p_w, float(self.profiles[0].length))
            safety_info = self._last_safety()
            attribution = self._attribution(p_w)["distances_mm"]
            s_des = min(float(proj[0]["arc_mm"]) + self.cfg.look_mm, self.ref.length)
            path_tan = np.asarray(self.tracker_w.at(s_des)["tangent"], float)
            tip_angle = float(np.degrees(np.arccos(np.clip(
                np.dot(t_w, path_tan), -1, 1))))
            st = {
                "s_w": float(proj[0]["arc_mm"]),
                "lateral_w": float(proj[0]["lateral_mm"]),
                "s_c": float(proj[1]["arc_mm"]),
                "tip_w": p_w, "tan_w": t_w, "tip_c": p_c, "tan_c": t_c,
                "xtip_w": xtip_w, "xtip_c": xtip_c, "spatial": spatial,
                "axis": axis, "bend": bend,
                "safety_ok": bool(safety_info.get("ok", False)),
                "clearance": self._clearance(),
                "vessel_clearance_at": self.vessel_clearance_at,
                "tip_angle_deg": tip_angle,
                "probe_done": True,
                "pure_roll_budget": pure_roll_used,
                "attribution": attribution,
            }
            # ---- 冷启动滚转方向标定（1 步纯滚转 + 1 步测量）----
            if not self.probe_done:
                if self.probe_pending and self.probe_state is not None:
                    b0 = self.probe_state.get("bend")
                    ax0 = self.probe_state.get("axis")
                    if (b0 is not None and bend is not None and ax0 is not None
                            and axis is not None):
                        axm = np.asarray(ax0, float) + np.asarray(axis, float)
                        n = float(np.linalg.norm(axm))
                        if n > 1e-9:
                            axm /= n
                            ang = float(np.arctan2(
                                float(np.dot(np.cross(np.asarray(b0, float),
                                                      np.asarray(bend, float)), axm)),
                                float(np.clip(np.dot(np.asarray(b0, float),
                                                     np.asarray(bend, float)), -1, 1))))
                            if abs(ang) > 0.05:
                                self.ctrl.roll_sign = 1.0 if ang > 0 else -1.0
                            self.probe_result = {"measured_rotation_rad": ang,
                                                 "roll_sign": self.ctrl.roll_sign,
                                                 "arc_mm": float(st["s_w"])}
                    self.probe_done = True
                    self.probe_pending = False
                    print(f"[probe] roll_sign={self.ctrl.roll_sign:+.0f} "
                          f"meas={self.probe_result}", flush=True)
                    self.ctrl.script = []
                    self.ctrl._push_anchor_s = None
                    self.ctrl._push_steps = 0
                elif float(st["s_w"]) >= float(self.args.probe_arc_mm):
                    self.probe_pending = True
                    self.probe_state = {"axis": None if axis is None else list(map(float, axis)),
                                        "bend": None if bend is None else list(map(float, bend))}
                    action = np.array([[0.0, 2.0], [0.0, 0.0]], float)
                    t_step = time.time()
                    self.sim.step(action, DURATION)
                    wall = time.time() - t_step
                    self.timing["step_wall_s"].append(wall)
                    self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
                    self._flush_safety()
                    tips = self._tips_pair()
                    proj = self._projections(tips)
                    self._record(step, "roll_probe", tips, proj,
                                 {"mode": "roll_probe", "omega_cmd_wire": 2.0},
                                 action=action, step_wall=wall, phase="nav")
                    print(f"[probe] step={step} arc={proj[0]['arc_mm']:.2f} 纯滚转标定", flush=True)
                    step += 1
                    continue
            out = self.ctrl.step(st)
            log = out["log"]
            log["tip_angle_vs_path_deg"] = tip_angle
            log["goal_distance_mm"] = float(np.linalg.norm(p_w - self.goal))
            if out.get("action") is None:
                self._record(step, "stopped", tips, proj, log, None, 0.0, phase="nav")
                self.stop_reason = out.get("stop", "stopped")
                break
            action = np.asarray(out["action"], float).reshape(2, 2)
            t_step = time.time()
            self.sim.step(action, DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            self._flush_safety()
            tips = self._tips_pair()
            proj = self._projections(tips)
            arc_now = float(proj[0]["arc_mm"])
            rec = self._record(step, log.get("mode", "nav"), tips, proj, log,
                               action=action, step_wall=wall, phase="nav")
            self._dump_progress(step)
            # 纯滚转预算：连续推进后重置
            if log.get("mode") == "pre_align_roll":
                pure_roll_used += 1
            elif float(action[0, 0]) > 0:
                pure_roll_used = 0
            if arc_now > last_arc + 0.02:
                pure_roll_used = 0
            last_arc = max(last_arc, arc_now)
            # 检查点
            for ca in CHECKPOINT_ARCS:
                key = f"arc_{int(ca)}mm"
                if key not in self.checkpoints and arc_now >= ca:
                    self.checkpoints[key] = {"step": int(step), "arc_mm": float(arc_now),
                                             "goal_distance_mm": rec["goal_distance_mm"],
                                             "frame": self._snapshot_frame()}
                    print(f"[checkpoint] {key} step={step} arc={arc_now:.3f} "
                          f"goal_dist={rec['goal_distance_mm']:.3f}", flush=True)
            goal_dist = rec["goal_distance_mm"]
            print(f"[nav {step:03d}] {log.get('mode', '?'):<26s} "
                  f"arc={arc_now:7.3f} lat={rec['lateral_mm']:5.2f} "
                  f"carc={proj[1]['arc_mm']:7.3f} "
                  f"v={log.get('v_cmd_wire')} w={log.get('omega_cmd_wire')} "
                  f"err={None if log.get('roll_error_rad') is None else round(log['roll_error_rad'], 2)} "
                  f"xw={xtip_w:7.2f} xc={xtip_c:7.2f} "
                  f"gap={'None' if rec['safety'].get('min_surface_gap') is None else format(rec['safety']['min_surface_gap'], '.4f')} "
                  f"cap={None if rec['capsule'] is None else round(rec['capsule'], 3)} "
                  f"ref={rec['safety'].get('capsule_refined_pass')} "
                  f"gd={goal_dist:6.3f} wall={wall:5.1f}s", flush=True)
            if (step + 1) % 5 == 0:
                self.health.append({"phase": "nav", "step": int(step),
                                    "wall_s": float(time.time() - self.t_start),
                                    "proc": _proc_status()})
            # 到达判定（运行前冻结）
            if self._arrival_ok(rec):
                self.arrived = True
                self.arrival = {"step": int(step), "arc_mm": float(arc_now),
                                "goal_distance_mm": float(goal_dist),
                                "lateral_mm": float(rec["lateral_mm"]),
                                "branch": rec["branch"],
                                "criteria": self.spec["arrival_criteria"]}
                self.stop_reason = "goal_reached"
                self.checkpoints["final"] = {"step": int(step), "arc_mm": float(arc_now),
                                             "goal_distance_mm": float(goal_dist),
                                             "frame": self._snapshot_frame()}
                print(f"[nav] 到达最终目标 step={step} gd={goal_dist:.3f}mm "
                      f"arc={arc_now:.3f}", flush=True)
                break
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                break
            if self.ctrl.stop_reason is not None:
                self.stop_reason = self.ctrl.stop_reason
                break
            step += 1
        if self.stop_reason is None:
            self.stop_reason = "max_nav_steps"
        return

    def _arrival_ok(self, rec) -> bool:
        crit = self.spec["arrival_criteria"]
        if float(rec["goal_distance_mm"]) > float(crit["radius_mm"]):
            return False
        if float(rec["arc_mm"]) < float(self.ref.length) - float(crit["arc_back_mm"]):
            return False
        if float(rec["lateral_mm"]) > float(crit["lateral_max_mm"]):
            return False
        if not bool(rec["safety"].get("ok", False)):
            return False
        return True

    # ------------------------------------------------------------------
    def run(self):
        self.t_start = time.time()
        self.preflight()
        if self.args.mode == "cold":
            print("[run] cold 模式：合法初始状态，无回放", flush=True)
            self.timing["replay_s"] = 0.0
            self.navigate()
        elif self.replay():
            self.timing["replay_s"] = time.time() - self.t_start
            self.navigate()
        self.timing["run_s"] = time.time() - self.t_start
        self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
        self._finalize()

    # ------------------------------------------------------------------
    def _junction_report(self) -> list:
        """分叉统计（与 analyze_run_v4 完全同一口径）。

        - 首次投影跨越 = 尖端参考弧长首次 >= 分叉弧长；
        - 真实持续进入 = 首次跨越之后，目标支比兄弟支近 >= 0.15 mm 连续 3 步。
        """
        recs = [r for r in self.records if r["step"] >= 0]
        out = []
        for jc in self.jchecks:
            a = float(jc["arc"])
            tgt, sib = jc["target"], jc["sibling"]
            first = next((r for r in recs if float(r["arc_mm"]) >= a), None)
            i0 = next((i for i, r in enumerate(recs)
                       if float(r["arc_mm"]) >= a - 0.5), len(recs))
            flags = []
            for r in recs[i0:]:
                d = (r.get("branch") or {}).get("distances_mm") or {}
                dt, ds = d.get(tgt), d.get(sib)
                flags.append(bool(dt is not None and ds is not None
                                  and float(dt) <= float(ds) - 0.15))
            sustained = None
            for i in range(max(0, len(flags) - 2)):
                if flags[i] and flags[i + 1] and flags[i + 2]:
                    j = i0 + i
                    dd = (recs[j].get("branch") or {}).get("distances_mm") or {}
                    sustained = {"index": int(j), "step": int(recs[j]["step"]),
                                 "arc_mm": float(recs[j]["arc_mm"]),
                                 "lateral_mm": float(recs[j]["lateral_mm"]),
                                 "d_target_mm": dd.get(tgt),
                                 "d_sibling_mm": dd.get(sib),
                                 "lead_mm": (float(dd[sib]) - float(dd[tgt])
                                             if tgt in dd and sib in dd else None),
                                 "consecutive_steps": 3,
                                 "criterion": "lead>=0.15mm x3, after first cross"}
                    break
            hold, max_in, left_after = 0, None, None
            if sustained is not None:
                for r in recs[sustained["index"]:]:
                    if (r.get("branch") or {}).get("nearest") == tgt:
                        hold += 1
                        max_in = max(max_in if max_in is not None else 0.0,
                                     float(r["arc_mm"]))
                    elif left_after is None:
                        left_after = {"step": int(r["step"]),
                                      "arc_mm": float(r["arc_mm"]),
                                      "nearest": (r.get("branch") or {}).get("nearest")}
            out.append({
                "name": jc["name"], "junction_arc_mm": a,
                "target": tgt, "sibling": sib,
                "first_projection_cross": None if first is None else {
                    "step": int(first["step"]), "arc_mm": float(first["arc_mm"]),
                    "lateral_mm": float(first["lateral_mm"]),
                    "nearest": (first.get("branch") or {}).get("nearest"),
                    "min_gap_mm": (first.get("safety") or {}).get("min_surface_gap")},
                "sustained_entry": sustained,
                "target_hold_steps": int(hold),
                "target_max_arc_mm": None if max_in is None else float(max_in),
                "left_target_after": left_after,
            })
        return out

    def _topology_route(self) -> list:
        recs = [r for r in self.records if r["step"] >= 0]
        route = []
        for r in recs:
            nb = (r.get("branch") or {}).get("nearest")
            if not route or route[-1]["branch"] != nb:
                route.append({"branch": nb, "n": 0, "step0": int(r["step"]),
                              "step1": int(r["step"]), "s0": float(r["arc_mm"]),
                              "s1": float(r["arc_mm"])})
            route[-1]["n"] += 1
            route[-1]["step1"] = int(r["step"])
            route[-1]["s1"] = float(r["arc_mm"])
        return route

    def _finalize(self):
        try:
            self._flush_safety()
            self._safety_fh.close()
        except Exception:
            pass
        gaps = [t.get("min_surface_gap") for t in self.safety_trace
                if isinstance(t.get("min_surface_gap"), (int, float))]
        gaps = [float(g) for g in gaps if np.isfinite(g)]
        caps = [(t.get("capsule_check") or {}).get("min_gap") for t in self.safety_trace]
        caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]
        refined = [t for t in self.safety_trace if t.get("continuous_refinement")]
        refined_pass = [t for t in refined if t.get("capsule_refined_pass")]
        last = self.records[-1] if self.records else {}
        # ---- 最大安全进度 vs 含失败子步的最大进度（两套口径分开） ----
        safe_recs = [r for r in self.records if r["step"] >= 0
                     and (r.get("safety") or {}).get("ok") is True]
        unsafe_recs = [r for r in self.records if r["step"] >= 0
                       and (r.get("safety") or {}).get("ok") is False]
        max_safe_arc = (max(float(r["arc_mm"]) for r in safe_recs)
                        if safe_recs else None)
        max_any_arc = float(self.max_arc)
        # ---- 符号修复审计累计（逐子步） ----
        sign_tot = {"n_calls": 0, "n_points": 0, "n_face": 0, "n_edge": 0,
                    "n_vertex": 0, "n_degenerate": 0, "n_ray_checked": 0,
                    "n_ray_inside": 0, "n_ray_outside": 0, "n_ray_undecided": 0,
                    "n_ambiguous": 0, "n_flipped_vs_face_normal": 0,
                    "elapsed_s": 0.0, "examples": []}
        for t in self.safety_trace:
            sa = t.get("sign_audit") or {}
            for k in ("n_calls", "n_points", "n_face", "n_edge", "n_vertex",
                      "n_degenerate", "n_ray_checked", "n_ray_inside", "n_ray_outside",
                      "n_ray_undecided", "n_ambiguous", "n_flipped_vs_face_normal"):
                sign_tot[k] += int(sa.get(k) or 0)
            sign_tot["elapsed_s"] += float(sa.get("elapsed_s") or 0.0)
            if len(sign_tot["examples"]) < 8:
                sign_tot["examples"].extend((sa.get("examples") or [])[:8])
        sign_tot["examples"] = sign_tot["examples"][:8]
        # ---- 全子步安全汇总（直接来自 safety_trace，不用环境步末采样） ----
        neg = [(i, g) for i, g in enumerate(gaps) if g < 0.0]
        worst_idx = int(np.argmin(gaps)) if gaps else None
        worst_sub = None
        if worst_idx is not None:
            tr = [t for t in self.safety_trace
                  if isinstance(t.get("min_surface_gap"), (int, float))
                  and np.isfinite(t.get("min_surface_gap"))]
            if worst_idx < len(tr):
                worst_sub = {"substep": tr[worst_idx].get("substep"),
                             "min_surface_gap": float(tr[worst_idx]["min_surface_gap"]),
                             "worst_material_mm": tr[worst_idx].get("worst_material_mm"),
                             "worst_point": tr[worst_idx].get("worst_point"),
                             "n_active": tr[worst_idx].get("n_active"),
                             "capsule_min_gap": (tr[worst_idx].get("capsule_check")
                                                 or {}).get("min_gap")}
        refined_fail = [t for t in refined if not t.get("capsule_refined_pass")]
        # ---- 最后完整构型（任何停止原因都保存；仅为构型快照，不是可恢复物理状态） ----
        if "final" not in self.checkpoints:
            try:
                self.checkpoints["final"] = {
                    "step": int(last.get("step", -1)),
                    "arc_mm": float(last.get("arc_mm", float("nan"))),
                    "goal_distance_mm": float(last.get("goal_distance_mm", float("nan"))),
                    "stop_reason": self.stop_reason,
                    "frame": self._snapshot_frame()}
            except Exception as exc:
                print(f"[finalize] final 快照失败: {exc}", flush=True)
        jreport = self._junction_report()
        route = self._topology_route()
        try:
            self.budget_audit = (self.safety_fn.take_budget_audit()
                                 if hasattr(self.safety_fn, "take_budget_audit") else {})
        except Exception as exc:
            self.budget_audit = {"error": f"{type(exc).__name__}: {exc}"}
        self.budget_audit["peak_capsule_samples"] = int(self._peak_capsule_samples)
        self.budget_audit["peak_capsule_segments_checked"] = int(self._peak_capsule_segments)
        summary = {
            "case": "long_range_dual_nav_v5",
            "tip": self.tip_name,
            "tip_cfg": self.tip_cfg,
            "mode": self.args.mode,
            "seed": self.args.seed,
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "wire_only": False,
            "args": vars(self.args),
            "endgame_cfg": {k: getattr(self.cfg, k) for k in (
                "endgame_from_s", "endgame_exposure_min_mm", "endgame_cath_max_v",
                "endgame_min_step_gain_mm", "ego_push_v", "ego_push_v_hi",
                "ego_success_mm", "ego_max_cycles", "ego_no_response_stop")},
            "n_env_steps": int(len([r for r in self.records if r["step"] >= 0])),
            "n_substeps": len(self.safety_trace),
            "stop_reason": self.stop_reason,
            "safety_stopped": bool(self.sim._safety_stopped),
            "arrived": bool(self.arrived),
            "arrival": self.arrival,
            "preflight": getattr(self, "preflight_info", None),
            "replay": {"last_step": int(self.args.replay_last_step),
                       "max_delta": getattr(self, "replay_max_delta", None),
                       "check": self.replay_check},
            "min_surface_gap_all_substeps_mm": float(min(gaps)) if gaps else None,
            "min_capsule_gap_all_substeps_mm": float(min(caps)) if caps else None,
            "n_substeps_below_minus_tol": int(sum(g < -self.args.tol for g in gaps)),
            "n_capsule_below_minus_tol": int(sum(g < -self.args.tol for g in caps)),
            "n_substeps_negative_gap": int(len(neg)),
            "n_substeps_total_for_gap": int(len(gaps)),
            "negative_gap_substeps": [{"i": int(i), "gap_mm": float(g)}
                                      for i, g in neg[:200]],
            "worst_substep": worst_sub,
            "n_refinement_substeps": int(len(refined)),
            "n_refinement_passed_substeps": int(len(refined_pass)),
            "n_refinement_failed_substeps": int(len(refined) - len(refined_pass)),
            "refinement_failed_substeps": [
                {"substep": t.get("substep"),
                 "capsule_min_gap": (t.get("capsule_check") or {}).get("min_gap"),
                 "min_surface_gap": t.get("min_surface_gap")} for t in refined_fail[:50]],
            "lcp_solver": getattr(self, "lcp_probe", None),
            "junctions": jreport,
            "topology_route": route,
            "max_arc_mm": self.max_arc,
            "max_safe_arc_mm": max_safe_arc,
            "max_arc_including_failing_substeps_mm": max_any_arc,
            "unsafe_env_steps": [{"step": int(r["step"]), "arc_mm": float(r["arc_mm"]),
                                  "reason": (r.get("safety") or {}).get("reason"),
                                  "min_gap_mm": (r.get("safety") or {}).get("min_surface_gap")}
                                 for r in unsafe_recs][:10],
            "sign_fix": sign_tot,
            "safety_layer": {
                "class": "VesselSafetyV4",
                "sign_rule": ("edge: equal-weight mean of two adjacent unit face normals; "
                              "vertex: angle-weighted; |ratio|<0.5 -> ray parity "
                              "(>=4 unanimous votes, 300 mm rays); "
                              "undecidable -> ambiguous -> fail-safe latch"),
                "unsigned_distance_source": "vtkStaticCellLocator (unchanged)",
                "tol_mm": float(self.args.tol),
                "capsule_refine": "unchanged (local_continuous_refine)",
                "ratio_threshold": 0.5,
                "capsule_budget": self.budget_cfg,
                "capsule_budget_audit": self.budget_audit,
            },
            "final_arc_mm": float(last.get("arc_mm", float("nan"))),
            "final_cath_arc_mm": float(last.get("cath_arc_mm", float("nan"))),
            "final_goal_distance_mm": float(last.get("goal_distance_mm", float("nan"))),
            "final_tip_mm": last.get("tip_pos_mm"),
            "final_cath_tip_mm": last.get("cath_tip_pos_mm"),
            "final_exposure_material_mm": last.get("exposure_material_mm"),
            "final_branch": last.get("branch"),
            "final_safety": last.get("safety"),
            "roll_total_rad": float(self.ctrl.cmd_roll),
            "roll_by_stage_rad": dict(self.ctrl.roll_by_stage),
            "stall_events": self.ctrl.stall_events,
            "recovery_events": self.ctrl.recovery_events,
            "controller_events": self.ctrl.events,
            "junction_retry_events": self.ctrl.jr_events,
            "endgame_events": self.ctrl.ego_events,
            "endgame_cycles": int(self.ctrl.ego_cycles),
            "cath_hold_steps": int(self.ctrl.cath_hold_count),
            "cath_follow_steps": int(self.ctrl.cath_follow_count),
            "fail_positions": self.ctrl.fail_positions,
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
            "health": self.health[-8:],
            "clearance_profile_mm": {"min": float(np.min(self.clearance_r)),
                                     "s": self.clearance_s.tolist(),
                                     "r": self.clearance_r.tolist()},
        }
        out = self.outdir
        (out / "run_nav.json").write_text(
            json.dumps(_jsonable({"summary": summary, "records": self.records}),
                       ensure_ascii=False, indent=1), encoding="utf-8")
        arrays = {
            "step": np.array([r["step"] for r in self.records], int),
            "step_arc_mm": np.array([r["arc_mm"] for r in self.records], float),
            "step_cath_arc_mm": np.array([r["cath_arc_mm"] for r in self.records], float),
            "step_tip_pos_mm": np.array([r["tip_pos_mm"] for r in self.records], float),
            "step_cath_tip_pos_mm": np.array([r["cath_tip_pos_mm"] for r in self.records], float),
            "step_xtips_mm": np.array([r["xtips_mm"] for r in self.records], float),
            "step_rotations_rad": np.array([r["rotations_rad"] for r in self.records], float),
            "step_action": np.array([r["action"] if r["action"] is not None
                                     else [0.0, 0.0, 0.0, 0.0] for r in self.records], float),
            "step_goal_distance_mm": np.array(
                [r["goal_distance_mm"] for r in self.records], float),
            "step_min_gap_mm": np.array(
                [r["safety"].get("min_surface_gap")
                 if r["safety"].get("min_surface_gap") is not None else np.nan
                 for r in self.records], float),
            "step_mode": np.array([r["mode"] for r in self.records]),
            "step_phase": np.array([r["phase"] for r in self.records]),
        }
        for key, cp in self.checkpoints.items():
            frame = cp.get("frame") if isinstance(cp, dict) else None
            if frame is None:
                continue
            for fk, fv in frame.items():
                if isinstance(fv, np.ndarray):
                    arrays[f"cp_{key}_{fk}"] = fv
                else:
                    arrays[f"cp_{key}_{fk}_json"] = np.array(json.dumps(_jsonable(fv)))
        np.savez_compressed(out / "run_nav.npz", **arrays)
        rows = []
        prev = None
        for r in self.records:
            if r["step"] < 0:
                continue
            before = prev if prev is not None else r
            a = r.get("action") or [None, None, None, None]
            rows.append({
                "step": r["step"], "phase": r["phase"], "mode": r["mode"],
                "v_w_cmd": a[0], "w_w_cmd": a[1], "v_c_cmd": a[2], "w_c_cmd": a[3],
                "xtip_w_before": float(before["material_mm"]),
                "xtip_w_after": float(r["material_mm"]),
                "d_xtip_w": float(r["material_mm"]) - float(before["material_mm"]),
                "xtip_c_before": float(before["cath_material_mm"]),
                "xtip_c_after": float(r["cath_material_mm"]),
                "d_xtip_c": float(r["cath_material_mm"]) - float(before["cath_material_mm"]),
                "arc_w_before": float(before["arc_mm"]),
                "arc_w_after": float(r["arc_mm"]),
                "response_ds_w": float(r["arc_mm"]) - float(before["arc_mm"]),
                "arc_c_before": float(before["cath_arc_mm"]),
                "arc_c_after": float(r["cath_arc_mm"]),
                "response_ds_c": float(r["cath_arc_mm"]) - float(before["cath_arc_mm"]),
                "lateral_mm": float(r["lateral_mm"]),
                "goal_distance_mm": float(r["goal_distance_mm"]),
                "min_gap_mm": r["safety"].get("min_surface_gap"),
                "action_efficiency_w": (float(r["arc_mm"]) - float(before["arc_mm"]))
                / float(r["material_mm"] - before["material_mm"])
                if abs(float(r["material_mm"] - before["material_mm"])) > 1e-12 else None,
            })
            prev = r
        with open(out / "actions.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()) if rows else [])
            w.writeheader()
            w.writerows(rows)
        (out / "checkpoints.json").write_text(
            json.dumps(_jsonable({k: {kk: vv for kk, vv in v.items() if kk != "frame"}
                                  for k, v in self.checkpoints.items()}),
                       ensure_ascii=False, indent=1), encoding="utf-8")
        (out / "timing.json").write_text(
            json.dumps(_jsonable(summary["timing"]), ensure_ascii=False, indent=1),
            encoding="utf-8")
        fail = getattr(self.sim, "_safety_failure", None)
        if fail:
            fa = {}
            for side in ("before", "after"):
                sn = fail.get(side)
                if not isinstance(sn, dict):
                    continue
                for kk in ("coll", "radii", "xtips", "dofs", "dof_velocity"):
                    v = sn.get(kk)
                    if isinstance(v, np.ndarray):
                        fa[f"{side}_{kk}"] = v
                mm = sn.get("mapping") or {}
                for kk in ("xPointList", "idInstrument", "activated"):
                    v = mm.get(kk)
                    if isinstance(v, np.ndarray):
                        fa[f"{side}_{kk}"] = v
            fa["info_json"] = np.array(json.dumps(_jsonable(fail.get("info"))))
            np.savez_compressed(out / "failure_frames.npz", **fa)
            print(f"[finalize] failure_frames.npz 已保存", flush=True)
        print(json.dumps({k: summary[k] for k in (
            "n_env_steps", "n_substeps", "stop_reason", "arrived",
            "max_arc_mm", "final_arc_mm", "final_cath_arc_mm",
            "final_goal_distance_mm", "min_surface_gap_all_substeps_mm",
            "n_substeps_below_minus_tol", "n_refinement_failed_substeps")},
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
    ap.add_argument("--track-window-mm", type=float, default=4.0)
    ap.add_argument("--round4-json",
                    default=str(_ENDO / "diagnostics/brain_first_bifurcation_navigation/"
                                       "results/round4_dual_support/run_round4.json"))
    ap.add_argument("--replay-last-step", type=int, default=65)
    ap.add_argument("--replay-max-mismatch-mm", type=float, default=0.30)
    ap.add_argument("--max-nav-steps", type=int, default=400)
    ap.add_argument("--max-wall-min", type=float, default=420.0)
    # branch_131 成功基线（run_goal）使用 B 型尖端（R1.0/72°）。
    # 默认值必须与已验证基线一致，避免不带 --tip 时静默退回 A 型（R2.0）。
    ap.add_argument("--tip", default="B", choices=["A", "B", "C"])
    ap.add_argument("--mode", default="replay", choices=["replay", "cold"],
                    help="replay=回放 Round4 0-65 后接管；cold=从合法初始状态直接由控制器驱动")
    ap.add_argument("--carina-roll", type=int, default=2)
    ap.add_argument("--carina-v", type=float, default=0.6)
    ap.add_argument("--creep-v", type=float, default=0.8)
    ap.add_argument("--v-open", type=float, default=8.0)
    ap.add_argument("--v-open-max-s", type=float, default=52.0)
    ap.add_argument("--v-open-kappa", type=float, default=0.45)
    ap.add_argument("--probe-arc-mm", type=float, default=8.0,
                    help="cold 模式下滚转方向标定弧长")
    # v4 末段参数
    ap.add_argument("--endgame-from", type=float, default=80.0,
                    help="s_w 超过该弧长才启用末段导管跟随与受阻协议")
    ap.add_argument("--endgame-exposure-min", type=float, default=10.0,
                    help="末段材料伸出量低于该值时不再前推导管（不追小伸出）")
    ap.add_argument("--endgame-cath-max-v", type=float, default=3.0,
                    help="末段导管跟随速度上限 mm/s")
    ap.add_argument("--ego-push-v", type=float, default=2.6)
    ap.add_argument("--ego-push-v-hi", type=float, default=2.8)
    ap.add_argument("--ego-max-cycles", type=int, default=16)
    args = ap.parse_args()
    LRNav(args).run()


if __name__ == "__main__":
    main()
