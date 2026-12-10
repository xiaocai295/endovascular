"""统一双器械长程闭环导航 runner（unified_long_range_navigation_v1）。

- 场景统一由 `resolve_research_config()` + `build_research_scene()` 构建；
- 不使用历史尖端几何运行时覆盖，不在运行时替换安全类；
- 控制器为 `controller_unified.UnifiedController`：所有分叉共享同一套
  几何触发/穿越/释放/重对齐策略；
- 其余观测、动作校验、安全记录、归档与 runner_mp 保持一致。

工程可靠性（v2，2026-12-07）
----------------------------
1. `main()` 具备 try/except/finally：任何异常都写入 `exception.json` + `traceback.txt`，
   并尽可能完成部分归档（`run_nav.json` 标记 `partial=true`），返回明确非零退出码；
2. SIGINT/SIGTERM/SIGQUIT 与 `STOP` 文件在同一心跳机制内生效，控制步内干净停止；
3. 每个控制步开始/完成各写一条心跳（`heartbeat.jsonl`），外部 watchdog 以心跳
   年龄、PID 启动时间、命令行三重校验身份后才会终止；
4. 单步墙钟超时、进程 RSS、线程数、系统可用内存、磁盘余量逐项守护，
   超限以明确 stop_reason 停止并保留证据；
5. **禁止覆盖已有输出目录**（目录非空即拒绝启动），历史运行证据不可被覆盖；
6. 严格区分：请求动作 / 校验动作 / 实际执行子步数 / 材料位移 / 旋转变化 / 尖端响应；
   `n_control_steps` 只统计真实下发过动作的控制周期，非动作记录不再计入；
7. 控制周期由物理配置唯一确定（dt×子步数），CLI 与之不一致时直接拒绝启动；
8. 归档完整 controller 继承链源码 SHA256、实际生效配置、policy_hash、
   task_hash、physical_config_hash、git_dirty。
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import hashlib
import json
import os
import signal
import subprocess
import sys
import time
import traceback
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

_HERE = Path(__file__).resolve().parent
_V3 = _HERE.parent / "long_range_dual_nav_v3"
_CAND = _HERE.parent / "brain_first_bifurcation_navigation/candidate_env"
_MP = _HERE.parent / "multi_path_long_range_validation_v1"
_PRAC1 = _HERE.parent / "practical_long_range_navigation_v1"
_PRAC3 = _HERE.parent / "practical_long_range_navigation_v3"
_ENDO = _HERE.parents[1]
for _p in (_V3, _CAND, _MP, _PRAC1, _PRAC3, _ENDO):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import math  # noqa: E402

from research_config import (  # noqa: E402
    build_research_scene, research_config_summary, resolve_research_config,
)
from reference_path import (  # noqa: E402
    BranchSet, PathTracker, Polyline, _arc_lengths, _curvature, _tangents,
)
from controller_v4 import LRConfig  # noqa: E402
from controller_unified import UnifiedController  # noqa: E402
from entry_eval import evaluate_entry_log  # noqa: E402
from branch_entry import (  # noqa: E402
    EntryLimits, JunctionEntryMonitor, build_junction_geoms,
)

# 统一研究入口只允许 B 型（由 research_config 静态解析，不做运行时覆盖）。
from interface import DURATION, TASK_SCHEMA, validate_action, classify_stop  # noqa: E402

# 统一通用控制参数：三条成功基线中共同冻结的数值；不读取 task["controller"]，
# 防止路径专用参数混入。
UNIFIED_CONTROLLER_DEFAULTS = {
    "v_open": 7.0,
    "v_open_max_s": 57.0,
    "v_open_kappa": 0.85,
    "creep_v": 1.2,
    "carina_roll": 0,
    "carina_v": 1.5,
    "endgame_exposure_min": 10.0,
    "endgame_cath_max_v": 3.0,
    "ego_push_v": 2.6,
    "ego_push_v_hi": 2.8,
    "ego_max_cycles": 16,
}

# 统一执行器与露出量（全部路径同一取值；B0/B1/B2/B3 消融只通过 CLI 覆盖）
UNIFIED_CONTROLLER_PARAMS = {
    "actuator": "both",
    "cath_exposure_mm": 2.5,
}

# controller 继承链（顺序即继承顺序），逐个计算 SHA256 并归档
CONTROLLER_CHAIN = (
    "controller_v4.py",
    "controller_mp.py",
    "branch_entry.py",
    "controller_practical.py",
    "controller_v3.py",
    "controller_unified.py",
)
CHAIN_DIRS = (
    "diagnostics/long_range_dual_nav_v3",
    "diagnostics/multi_path_long_range_validation_v1",
    "diagnostics/practical_long_range_navigation_v1",
    "diagnostics/practical_long_range_navigation_v3",
    "diagnostics/unified_long_range_navigation_v1",
)

# 退出码（非成功运行必须返回非零）
EXIT_CODES = {
    "PASS": 0,
    "FAIL": 10,
    "SAFETY_STOP": 11,
    "SIMULATION_ERROR": 12,
    "LIMIT": 13,
    "CANCELLED": 14,
    "INCOMPLETE": 15,
    "INFRA": 2,
}


def _sha_file(p) -> str:
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def _proc_start_ticks(pid: int):
    """进程启动时间（/proc/<pid>/stat 第 22 字段），用于 watchdog 身份校验。"""
    try:
        raw = Path(f"/proc/{pid}/stat").read_text()
        rp = raw.rindex(")")
        return int(raw[rp + 2:].split()[19])
    except Exception:  # noqa: BLE001
        return None


def _proc_threads(pid: int):
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("Threads:"):
                return int(line.split()[1])
    except Exception:  # noqa: BLE001
        return None
    return None


def _mem_available_mb():
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemAvailable:"):
                return float(line.split()[1]) / 1024.0
    except Exception:  # noqa: BLE001
        return None
    return None


def key_of(name: str) -> str:
    return name.replace("brain_branch_", "b")


def load_task(path) -> dict:
    t = json.loads(Path(path).read_text())
    if t.get("schema") != TASK_SCHEMA:
        raise ValueError(f"任务 schema 非法: {t.get('schema')} != {TASK_SCHEMA}")
    return t


def load_reference(task: dict, verify_sha: bool = True) -> Polyline:
    """按任务记录加载参考路径：只读、校验 SHA256 与形状、单位换算到 mm。"""
    rp = task["reference_path"]
    p = _ENDO / rp["file"]
    raw = p.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    if verify_sha and sha != rp["sha256"]:
        raise ValueError(f"参考路径 SHA256 不匹配: {p} {sha} != {rp['sha256']}")
    arr = np.load(p).astype(np.float64)
    if arr.ndim != 2 or arr.shape[1] != 3:
        raise ValueError(f"参考路径形状非法: {arr.shape}")
    units = rp.get("units")
    if units == "m":
        arr = arr * 1000.0
    elif units != "mm":
        raise ValueError(f"参考路径单位非法: {units!r}（只允许 mm 或 m）: {p}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"参考路径含 NaN/Inf: {p}")
    if len(arr) < 2:
        raise ValueError(f"参考路径点数不足: {arr.shape}")
    _seg = np.linalg.norm(np.diff(arr, axis=0), axis=1)
    if float(_seg.min()) <= 1e-9:
        raise ValueError(f"参考路径含重复点/零长度段: {p}")
    s = _arc_lengths(arr)
    if abs(float(s[-1]) - float(rp["length_mm"])) > 1e-6:
        raise ValueError(f"参考路径长度不匹配: {s[-1]} != {rp['length_mm']}")
    if float(np.linalg.norm(arr[0] - np.asarray(rp["start_mm"], float))) > 1e-6:
        raise ValueError("参考路径起点与任务记录不一致")
    if float(np.linalg.norm(arr[-1] - np.asarray(rp["end_mm"], float))) > 1e-6:
        raise ValueError("参考路径终点与任务记录不一致")
    return Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))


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
    try:
        st = os.times()
        out["cpu_user_s"] = round(float(st.user), 2)
        out["cpu_sys_s"] = round(float(st.system), 2)
    except Exception:
        pass
    return out


class MPNav:
    def __init__(self, args):
        self.args = args
        self.task_path = Path(args.task)
        self.task = load_task(self.task_path)
        self.task_sha = hashlib.sha256(self.task_path.read_bytes()).hexdigest()
        self.ref = load_reference(self.task)
        self.goal = np.asarray(self.task["reference_path"]["goal_mm"], float)
        self.outdir = Path(args.outdir)
        # ---- 禁止覆盖已有输出目录（历史运行证据不可覆盖）----
        if self.outdir.exists():
            existing = [p for p in self.outdir.iterdir()]
            if existing:
                raise SystemExit(
                    f"[infra] 输出目录非空，拒绝覆盖: {self.outdir} "
                    f"({len(existing)} 个条目)。请使用新的 --outdir。")
        self.outdir.mkdir(parents=True, exist_ok=True)
        self.records = []
        self.checkpoints = {}
        self.safety_trace = []
        self.stop_reason = None
        self.phase = "nav"
        self.timing = {"build_s": 0.0, "nav_s": 0.0, "step_wall_s": []}
        self.max_arc = 0.0
        self.health = []
        self.arrived = False
        self.arrival = None
        self.probe_done = False
        self.probe_pending = False
        self.probe_state = None
        self.probe_result = None
        self.tip_hist = []
        self.lcp_probe = {}
        self.lcp_config = {}
        self._peak_threads = 0
        self._peak_rss_mb = 0.0
        # ---- 可靠性状态 ----
        self.stop_requested = None            # 信号/STOP 文件请求
        self.started_at = time.time()
        self.t_start = None
        self.step_count = 0                   # 真实下发动作的控制周期数
        self.attempt_count = 0                # 控制器给出动作的次数（含被校验拒绝）
        self.rejected_actions = 0
        self.executed_substeps = 0
        self.step_substeps = []               # 每个控制周期实际执行的子步数
        self.guard_events = []                # 资源/超时守护事件
        self._last_heartbeat = 0.0
        self._hb_fh = None
        self._exc_info = None
        self.partial = False
        self.finished = False
        self.exit_code = EXIT_CODES["INCOMPLETE"]

        self.tip_name = "B"
        if str(getattr(args, "tip", "B")).upper() != "B":
            raise ValueError("统一研究基线只允许 B 型导丝（wire_tip_b_v1）")
        self.research_cfg = resolve_research_config(
            seed=args.seed, verify_assets=True)
        # ---- 控制周期与物理配置必须一致（禁止 CLI 与真实物理不一致）----
        _rs = research_config_summary(self.research_cfg)
        self.phys_summary = _rs
        _n_sub = int(_rs.get("n_substeps") or 0)
        _dt = float(_rs.get("dt_simulation_s") or 0.0)
        if _n_sub != 44 or abs(_dt - 0.003) > 1e-12:
            raise SystemExit(
                f"[infra] 物理配置与控制周期不一致: n_substeps={_n_sub} "
                f"dt={_dt}（冻结基线要求 44 × 0.003）")
        if abs(float(args.step_dt) - DURATION) > 1e-12:
            raise SystemExit(
                f"[infra] --step-dt={args.step_dt} 与接口周期 DURATION={DURATION} 不一致")
        if abs(DURATION - _n_sub * _dt) > 1e-12:
            raise SystemExit(
                f"[infra] DURATION={DURATION} != {_n_sub} × {_dt}")
        self.control_dt = float(DURATION)
        self.n_substeps_per_step = int(_n_sub)
        self.tip_cfg = dict(self.research_cfg["devices"]["micro_guidewire"])
        self._tip_radius = float(self.tip_cfg["tip_radius_mm"])
        self._tip_angle_deg = float(self.tip_cfg["tip_angle_deg"])
        t0 = time.time()
        self.scene = build_research_scene(self.research_cfg, seed=args.seed)
        self.sim = self.scene.sim
        self.timing["build_s"] = time.time() - t0
        self.initial_safety = self.scene.meta["initial_safety"]
        self.profiles = list(self.sim._radius_profiles)
        self.safety_fn = self.scene.safety
        self.budget_cfg = (self.safety_fn.config_summary()
                           if hasattr(self.safety_fn, "config_summary") else {})
        self.budget_audit = {}
        self._peak_capsule_samples = 0
        self._peak_capsule_segments = 0

        # ---- 任务拓扑：分支集合 / 分叉 / 检查 ----
        self.branch_names = list(self.task["branch_set"])
        self.branches = BranchSet(self.branch_names)
        self.attr_keys = [(key_of(n), n) for n in self.branch_names]
        self.junctions = [(j["name"], float(j["arc_on_reference_mm"]))
                          for j in self.task["junctions"]]
        self.jchecks = [dict(jc) for jc in self.task["junction_checks"]]
        self.arrival_cfg = dict(self.task["arrival"])
        self.arrival_cfg["target_key"] = key_of(self.arrival_cfg["target_branch"])
        self.goal_adjacent = [key_of(n) for n in self.task.get("goal_adjacent_branches", [])]
        self.checkpoint_arcs = [float(x) for x in
                                self.task["budget"]["checkpoint_arcs_mm"]]
        self.max_nav_steps = int(self.task["budget"]["max_nav_steps"])
        if args.max_nav_steps is not None:
            self.max_nav_steps = int(args.max_nav_steps)
        self.max_wall_min = float(self.task["budget"]["max_wall_min"])
        if args.max_wall_min is not None:
            self.max_wall_min = float(args.max_wall_min)
        # 显式预算：不允许 None / 非正数（本轮要求所有正式运行都有有限预算）
        if self.max_nav_steps is None or int(self.max_nav_steps) <= 0:
            raise ValueError(f"max_nav_steps 非法: {self.max_nav_steps}")
        if self.max_wall_min is None or not np.isfinite(self.max_wall_min) \
                or self.max_wall_min <= 0:
            raise ValueError(f"max_wall_min 非法: {self.max_wall_min}")

        ct = dict(UNIFIED_CONTROLLER_DEFAULTS)

        def _arg(name, task_key, default):
            v = getattr(args, name, None)
            if v is not None:
                return v
            return ct.get(task_key, default)

        self.tracker_w = PathTracker(self.ref, window_mm=args.track_window_mm)
        self.tracker_c = PathTracker(self.ref, window_mm=args.track_window_mm)
        self.tracker_w.reset(0)
        self.tracker_c.reset(0)
        self.cfg = LRConfig()
        self.cfg.carina_roll_max_steps = int(_arg("carina_roll", "carina_roll",
                                                  self.cfg.carina_roll_max_steps))
        self.cfg.carina_v = float(_arg("carina_v", "carina_v", self.cfg.carina_v))
        self.cfg.v_creep_junction = float(_arg("creep_v", "creep_v",
                                               self.cfg.v_creep_junction))
        self.cfg.v_open = float(_arg("v_open", "v_open", self.cfg.v_open))
        self.cfg.v_open_max_s = float(_arg("v_open_max_s", "v_open_max_s",
                                           self.cfg.v_open_max_s))
        self.cfg.v_open_kappa = float(_arg("v_open_kappa", "v_open_kappa",
                                           self.cfg.v_open_kappa))
        self.cfg.endgame_from_s = float(_arg(
            "endgame_from", "endgame_from",
            max(0.0, float(self.ref.length) - 8.0)))
        self.cfg.endgame_exposure_min_mm = float(_arg(
            "endgame_exposure_min", "endgame_exposure_min",
            self.cfg.endgame_exposure_min_mm))
        self.cfg.endgame_cath_max_v = float(_arg("endgame_cath_max_v",
                                                 "endgame_cath_max_v",
                                                 self.cfg.endgame_cath_max_v))
        self.cfg.ego_push_v = float(_arg("ego_push_v", "ego_push_v",
                                         self.cfg.ego_push_v))
        self.cfg.ego_push_v_hi = float(_arg("ego_push_v_hi", "ego_push_v_hi",
                                            self.cfg.ego_push_v_hi))
        self.cfg.ego_max_cycles = int(_arg("ego_max_cycles", "ego_max_cycles",
                                           self.cfg.ego_max_cycles))
        # ---- 分叉进入判定（连续投影 + 持续确认）与有限重试预算 ----
        lim = EntryLimits(
            enter_depth_mm=float(getattr(args, "enter_depth_mm", 0.50)),
            enter_steps=int(getattr(args, "enter_steps", 3)),
            max_jr_starts_per_junction=int(getattr(args, "max_jr_starts", 6)),
            max_jr_steps_per_junction=int(getattr(args, "max_jr_steps", 160)),
            no_progress_window=int(getattr(args, "no_progress_window", 80)),
            no_progress_gain_mm=float(getattr(args, "no_progress_gain", 0.50)),
            no_progress_min_events=int(getattr(args, "no_progress_min_events", 2)),
        )
        self.entry_limits = lim
        b_lines = {n: np.asarray(ln.points, float) for n, ln in self.branches.lines.items()}
        b_radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
                   for n, ln in self.branches.lines.items()}
        self.entry_monitors = {}
        for j in self.task["junctions"]:
            junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                    "point_mm": j["point_mm"],
                    "target": key_of(j["outgoing_branch"]),
                    "competitors": [key_of(c) for c in j.get("competitors") or []]}
            grp = build_junction_geoms(junc, b_lines, b_radii)
            self.entry_monitors[j["name"]] = JunctionEntryMonitor(junc, grp, lim)
        self.use_guard = True
        self.actuator = str(getattr(args, "actuator", None)
                            or UNIFIED_CONTROLLER_PARAMS["actuator"])
        _cx = getattr(args, "cath_exposure", None)
        self.cath_exposure_mm = float(
            UNIFIED_CONTROLLER_PARAMS["cath_exposure_mm"] if _cx is None else _cx)
        self.ctrl = UnifiedController(
            self.ref, self.junctions, self.goal,
            entry_monitors=self.entry_monitors, limits=lim,
            roll_sign=1.0, cfg=self.cfg, step_dt=args.step_dt,
            junction_checks=self.jchecks,
            actuator=self.actuator, cath_exposure_mm=self.cath_exposure_mm)
        self.clearance_s = np.asarray(self.ref.s, float)
        self.clearance_r = np.asarray(
            self.sim._safety_fn.query.signed_clearance_simple(self.ref.points), float)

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
        self._health_fh = open(self.outdir / "health.jsonl", "w", encoding="utf-8")
        self._hb_fh = open(self.outdir / "heartbeat.jsonl", "w", encoding="utf-8")
        self._write_run_meta()

    # ------------------------------------------------------------------
    def _write_run_meta(self):
        meta = {
            "pid": os.getpid(),
            "ppid": os.getppid(),
            "pgid": os.getpgid(os.getpid()),
            "proc_start_ticks": _proc_start_ticks(os.getpid()),
            "argv": sys.argv,
            "cwd": os.getcwd(),
            "hostname": os.uname().nodename,
            "n_cpu": os.cpu_count(),
            "seed": int(self.args.seed),
            "tip": self.tip_name,
            "task_file": str(self.task_path),
            "task_sha256": self.task_sha,
            "task_id": self.task["task_id"],
            "reference_path": self.task["reference_path"],
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "tol_mm": float(self.args.tol),
            "safety_step_mm": float(self.args.safety_step_mm),
            "step_dt": float(self.args.step_dt),
            "control_dt": float(self.control_dt),
            "n_substeps_per_step": int(self.n_substeps_per_step),
            "max_nav_steps": int(self.max_nav_steps),
            "max_wall_min": float(self.max_wall_min),
            "started_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "thread_env": {k: os.environ.get(k) for k in (
                "OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                "NUMEXPR_NUM_THREADS", "DISPLAY")},
            "controller_class": "UnifiedController",
            "controller_params": {
                "actuator": str(self.actuator),
                "cath_exposure_mm": float(self.cath_exposure_mm),
            },
            "research_config_summary": research_config_summary(self.research_cfg),
            "fingerprints": {
                "config_hash": self.research_cfg.get("config_hash"),
                "physical_config_hash": self.research_cfg.get("physical_config_hash"),
                "implementation_hash": self.research_cfg.get("implementation_hash"),
                "run_config_hash": self.research_cfg.get("run_config_hash"),
            },
        }
        (self.outdir / "run_meta.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
        (self.outdir / "task_used.json").write_text(
            self.task_path.read_text(encoding="utf-8"), encoding="utf-8")

        def _sha(p):
            return hashlib.sha256(Path(p).read_bytes()).hexdigest()

        endo = Path(__file__).resolve().parents[2]
        chain = {}
        for name in CONTROLLER_CHAIN:
            hit = None
            for d in CHAIN_DIRS:
                p = endo / d / name
                if p.is_file():
                    hit = p
                    break
            chain[name] = ({"path": str(hit.relative_to(endo)), "sha256": _sha(hit),
                            "bytes": hit.stat().st_size}
                           if hit is not None else {"path": None, "sha256": None})
        try:
            git_head = subprocess.check_output(
                ["git", "rev-parse", "HEAD"], text=True,
                stderr=subprocess.DEVNULL, cwd=str(endo)).strip()
        except Exception:  # noqa: BLE001
            git_head = None
        try:
            git_dirty = bool(subprocess.check_output(
                ["git", "status", "--porcelain"], text=True,
                stderr=subprocess.DEVNULL, cwd=str(endo)).strip())
        except Exception:  # noqa: BLE001
            git_dirty = None
        # ---- policy fingerprint：行为相关的**全部**配置 + 完整可检出源码 ----
        # 1) LRConfig 全部字段（速度调制/滚转/恢复/末端协议/导管跟随）
        lr_cfg = {k: _jsonable(v) for k, v in
                  sorted(dataclasses.asdict(self.cfg).items())}
        # 2) EntryLimits 全部字段（分岔进入与重试预算）
        entry_limits = {k: _jsonable(v)
                        for k, v in sorted(dataclasses.asdict(self.entry_limits).items())}
        # 3) Practical 预处理协议实际生效值（分叉前 settle/probe/measure/align/creep）
        _prac_keys = ("prac_on", "prep_mm", "prep_settle", "probe_omega",
                      "probe_steps", "align_tol", "align_max", "creep_v",
                      "creep_after_mm", "align_gain", "deadband", "err_pause",
                      "pause_max", "omega_max", "g_min", "creep_far_mm",
                      "creep_v_mid", "creep_v_near", "prac_max_steps", "servo",
                      "score_target", "score_deadband", "cf_cath_steps",
                      "cf_push_steps", "cf_push_v", "cf_release_steps",
                      "cf_retract_steps")
        practical = {k: _jsonable(getattr(self.ctrl, k, None)) for k in _prac_keys}
        crossing = _jsonable(self.task.get("controller") or {})
        # 4) 行为相关 CLI（守护/输出参数不参与策略）
        cli_policy = {
            k: _jsonable(v) for k, v in sorted(vars(self.args).items())
            if k not in ("outdir", "task", "step_timeout_s", "max_rss_mb",
                         "max_threads", "min_mem_avail_mb", "min_free_gb",
                         "max_nav_steps", "max_wall_min")
        }
        unified_defaults_effective = {
            k: _jsonable(v) for k, v in sorted(UNIFIED_CONTROLLER_DEFAULTS.items())}
        policy_cfg = {
            "controller_class": "UnifiedController",
            "controller_params": {
                "actuator": str(self.actuator),
                "cath_exposure_mm": float(self.cath_exposure_mm)},
            "lr_config": lr_cfg,
            "entry_limits": entry_limits,
            "recovery": _jsonable(dict(getattr(self.ctrl, "rec", {}) or {})),
            "j2": _jsonable(dict(getattr(self.ctrl, "j2p", {}) or {})),
            "practical": practical,
            "crossing": crossing,
            "unified_defaults": unified_defaults_effective,
            "cli_policy": cli_policy,
            "tip": self.tip_name,
            "device_profile": str(self.args.device_profile),
            "physics_profile": str(self.args.physics_profile),
            "physical_config_hash": self.research_cfg.get("physical_config_hash"),
        }
        policy_payload = {
            "schema": "unified_policy_v2",
            "chain": {k: v.get("sha256") for k, v in chain.items()},
            "runner_sha256": _sha(__file__),
            "interface_sha256": _sha(Path(__file__).resolve().parent / "interface.py"),
            "entry_eval_sha256": _sha(
                Path(__file__).resolve().parent / "entry_eval.py"),
            "policy_config": policy_cfg,
        }
        policy_hash = hashlib.sha256(json.dumps(
            policy_payload, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
        # v9 兼容口径：仅 chain + controller_params + recovery/j2（用于跨运行对账）
        legacy_payload = {
            "chain": {k: v.get("sha256") for k, v in chain.items()},
            "controller_params": meta["controller_params"],
            "controller_effective": {
                "recovery": dict(getattr(self.ctrl, "rec", {}) or {}),
                "j2": dict(getattr(self.ctrl, "j2p", {}) or {}),
            },
        }
        policy_hash_legacy = hashlib.sha256(json.dumps(
            legacy_payload, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
        # 配置指纹：只含行为配置（不含源码/任务/路径），用于不同路径/不同源码
        # 版本之间证明“参数完全一致”
        policy_config_hash = hashlib.sha256(json.dumps(
            policy_cfg, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
        self.policy_hash = policy_hash
        self.policy_hash_legacy = policy_hash_legacy
        self.policy_config_hash = policy_config_hash
        versions = {
            "git_head": git_head,
            "git_dirty": git_dirty,
            "runner": str(Path(__file__).resolve()),
            "runner_sha256": _sha(__file__),
            "controller_chain": chain,
            "controller_unified_sha256": _sha(
                Path(__file__).resolve().parent / "controller_unified.py"),
            "policy_hash": policy_hash,
            "policy_payload": policy_payload,
            "policy_hash_legacy": policy_hash_legacy,
            "policy_hash_legacy_payload": legacy_payload,
            "policy_config": policy_cfg,
            "policy_config_hash": policy_config_hash,
            "task_hash": self.task_sha,
            "physical_config_hash": self.research_cfg.get("physical_config_hash"),
            "implementation_sources": self.research_cfg.get(
                "implementation_sources"),
            "plugins": self.research_cfg.get("plugins"),
            "fingerprints": meta["fingerprints"],
            "written_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        }
        (self.outdir / "versions.json").write_text(
            json.dumps(versions, ensure_ascii=False, indent=1),
            encoding="utf-8")
        # ---- 完整可检出源码快照（git dirty 时仍可逐字节复原）----
        try:
            snap_files = [v["path"] for v in chain.values() if v.get("path")]
            snap_files += [
                "diagnostics/unified_long_range_navigation_v1/runner_unified.py",
                "diagnostics/unified_long_range_navigation_v1/entry_eval.py",
                "diagnostics/unified_long_range_navigation_v1/interface.py",
            ]
            snap_info = self._write_code_snapshot(endo, snap_files)
            versions["code_snapshot"] = snap_info
            (self.outdir / "versions.json").write_text(
                json.dumps(versions, ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception as exc:  # noqa: BLE001
            versions["code_snapshot"] = {
                "error": f"{type(exc).__name__}: {exc}"}
            (self.outdir / "versions.json").write_text(
                json.dumps(versions, ensure_ascii=False, indent=1),
                encoding="utf-8")

    def _write_code_snapshot(self, endo: Path, rel_files) -> dict:
        """把本次运行实际使用的源码打成确定性 tar.gz（mtime/uid/gid 归零）。"""
        import tarfile
        out = self.outdir / "code_snapshot.tar.gz"
        used = []
        with tarfile.open(out, "w:gz") as tf:
            for rel in rel_files:
                p = endo / rel
                if not p.is_file():
                    continue
                ti = tf.gettarinfo(str(p), arcname=rel)
                ti.mtime, ti.uid, ti.gid = 0, 0, 0
                ti.uname, ti.gname = "", ""
                with open(p, "rb") as fh:
                    tf.addfile(ti, fh)
                used.append(rel)
        return {"file": out.name, "sha256": _sha_file(out),
                "n_files": len(used), "files": used}

    def _log_health(self, kind: str, step: int):
        st = _proc_status()
        try:
            self._peak_threads = max(self._peak_threads,
                                     int(str(st.get("Threads", "0")).split()[0]))
            self._peak_rss_mb = max(self._peak_rss_mb,
                                    float(str(st.get("VmRSS", "0 kB")).split()[0]) / 1024.0)
        except Exception:
            pass
        rec = {"kind": kind, "step": int(step), "wall_s": time.time() - self.t_start,
               "proc": st}
        self.health.append(rec)
        try:
            self._health_fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
            self._health_fh.flush()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # 心跳 / 停止 / 资源守护
    # ------------------------------------------------------------------
    def _hb(self, kind: str, step: int, extra: dict = None) -> None:
        rec = {"t": round(time.time(), 3), "kind": kind, "step": int(step),
               "phase": self.phase, "pid": os.getpid(),
               "max_arc_mm": self.max_arc,
               "stop_reason": self.stop_reason}
        if extra:
            rec.update(extra)
        if self._hb_fh is not None:
            try:
                self._hb_fh.write(json.dumps(rec, ensure_ascii=False,
                                             default=float) + "\n")
                self._hb_fh.flush()
            except Exception:  # noqa: BLE001
                pass
        self._last_heartbeat = time.monotonic()

    def _check_stop(self):
        if self.stop_requested:
            return str(self.stop_requested)
        try:
            if (self.outdir / "STOP").exists():
                return "stop_file"
        except Exception:  # noqa: BLE001
            pass
        return None

    def _resource_guard(self, step: int):
        st = _proc_status()
        rss = None
        thr = None
        try:
            rss = float(str(st.get("VmRSS", "0 kB")).split()[0]) / 1024.0
            thr = int(str(st.get("Threads", "0")).split()[0])
        except Exception:  # noqa: BLE001
            pass
        avail = _mem_available_mb()
        free_gb = None
        try:
            import shutil as _sh
            free_gb = _sh.disk_usage(str(self.outdir)).free / (1024 ** 3)
        except Exception:  # noqa: BLE001
            pass
        self._peak_threads = max(self._peak_threads, int(thr or 0))
        self._peak_rss_mb = max(self._peak_rss_mb, float(rss or 0.0))
        ev = {"step": int(step), "rss_mb": rss, "threads": thr,
              "mem_available_mb": avail, "disk_free_gb": free_gb}
        reason = None
        if rss is not None and rss > float(self.args.max_rss_mb):
            reason = f"rss_limit:{rss:.0f}MB"
        elif thr is not None and thr > int(self.args.max_threads):
            reason = f"thread_limit:{thr}"
        elif avail is not None and avail < float(self.args.min_mem_avail_mb):
            reason = f"mem_available_low:{avail:.0f}MB"
        elif free_gb is not None and free_gb < float(self.args.min_free_gb):
            reason = f"disk_low:{free_gb:.1f}GB"
        if reason:
            ev["reason"] = reason
            self.guard_events.append(ev)
            self._hb("guard_trip", step, ev)
        return reason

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
            "step_cath_tip_pos_mm": np.array([r["cath_tip_pos_mm"] for r in self.records],
                                             float),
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
        expo = float(xtip_w - xtip_c)
        if expo < 2.0 or float(xtip_w) < expo + 5.0:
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
            "task_id": self.task["task_id"],
            "task_file": str(self.task_path),
            "task_sha256": self.task_sha,
            "n_devices": len(self.profiles),
            "initial_xtips_mm": np.asarray(snap["xtips"], float).tolist(),
            "initial_rotations_rad": np.asarray(self.sim._rotations, float).tolist(),
            "initial_tips": tips,
            "n_collision_points": int(len(coll)),
            "n_active": int(np.sum(np.asarray(m["activated"], bool))),
            "mapping_consistency": _jsonable(self.sim._mapping_consistency),
            "reference_path_length_mm": float(self.ref.length),
            "goal_mm": self.goal.tolist(),
            "route": self.task["route"],
            "junctions": [{"name": n, "arc_mm": a} for n, a in self.junctions],
            "junction_checks": self.jchecks,
            "branch_set": self.branch_names,
            "arrival_criteria": self.task["arrival"],
            "path_clearance_mm": {
                "min": float(np.min(self.clearance_r)),
                "at_arc_mm": float(self.clearance_s[int(np.argmin(self.clearance_r))]),
                "at_goal_mm": float(self.clearance_r[-1])},
            "physics": self.scene.meta["physics"],
        }
        prof0 = self.profiles[0]
        out["effective_tip_geometry"] = {
            "straight_length_mm": float(prof0.straight_length),
            "key_points": list(prof0.key_points),
            "num_edges_collis": list(prof0.num_edges_collis),
            "tip_length_mm_from_wire_rest_shape": float(prof0.length - prof0.straight_length),
            "tip_radius_mm": self._tip_radius,
            "tip_angle_deg": self._tip_angle_deg,
            "free_sagitta_mm": self._tip_radius * (1.0 - math.cos(
                math.radians(self._tip_angle_deg))),
            "rest_curvature_1_per_mm": 1.0 / self._tip_radius,
        }
        out["tip_variant"] = self.tip_name
        lcp = self.sim._lcp
        lcp_cfg = {}
        for name in ("tolerance", "maxIt", "mu", "build_lcp"):
            try:
                v = getattr(lcp, name)
                lcp_cfg[name] = v.value if hasattr(v, "value") else v
            except Exception:
                lcp_cfg[name] = None
        self.lcp_config = lcp_cfg
        self.lcp_probe = {
            "config": lcp_cfg,
            "note": ("SOFA v23.06 的 LCPConstraintSolver Python 绑定只暴露配置字段，"
                     "不提供逐次求解迭代数与残差；逐子步 iter/residual 记 null（不可取得≠0）。"),
        }
        out["lcp_solver"] = self.lcp_probe
        self.preflight_info = out
        (self.outdir / "preflight.json").write_text(
            json.dumps(_jsonable(out), ensure_ascii=False, indent=1), encoding="utf-8")
        route_str = "->".join(key_of(x) for x in self.task["route"])
        print(f"[preflight] task={self.task['task_id']} route={route_str} "
              f"L={self.ref.length:.3f} goal={np.round(self.goal, 3).tolist()} "
              f"junctions={[(n, round(a, 3)) for n, a in self.junctions]} "
              f"path_clear_min={out['path_clearance_mm']['min']:.3f}mm "
              f"init_rot={out['initial_rotations_rad']}", flush=True)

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
    def _attribution(self, p) -> dict:
        out = {}
        for key, name in self.attr_keys:
            _, d = self.branches.nearest(name, p)
            out[key] = round(float(d), 4)
        best = min(out, key=lambda k: out[k])
        srt = sorted(out.values())
        return {"distances_mm": out, "nearest": best,
                "margin_mm": round(float(srt[1] - srt[0]), 4) if len(srt) > 1 else None}

    def _record(self, step, mode, tips, proj, ctrl, action=None, step_wall=None,
                requested_action=None, executed_substeps=None):
        info = self._last_safety()
        tw, tc_ = tips[0], tips[1]
        xtips = np.asarray(self.sim._inserted_lengths, float)
        rots = np.asarray(self.sim._rotations, float)
        p_w = np.asarray(tw["tip_pos_mm"], float)
        p_c = np.asarray(tc_["tip_pos_mm"], float)
        goal_dist = float(np.linalg.norm(p_w - self.goal))
        entry = self._attribution(p_w)
        cap = info.get("capsule_check") or {}
        # 与上一条记录的增量（只在同一控制步序列内比较；-1/switch_nav 记 None）
        prev = None
        for r in reversed(self.records):
            if r.get("action") is not None:
                prev = r
                break
        d_mat = None
        d_rot = None
        d_arc = None
        d_tip_signed = None
        if prev is not None and action is not None:
            d_mat = (float(xtips[0] - prev["material_mm"]),
                     float(xtips[1] - prev["cath_material_mm"]))
            d_rot = (float(rots[0] - prev["rotation_rad"]),
                     float(rots[1] - prev["cath_rotation_rad"]))
            d_arc = (float(proj[0]["arc_mm"] - prev["arc_mm"]),
                     float(proj[1]["arc_mm"] - prev["cath_arc_mm"]))
            try:
                tan = np.asarray(self.tracker_w.at(
                    float(prev["arc_mm"]))["tangent"], float)
                d_tip_signed = float(np.dot(
                    p_w - np.asarray(prev["tip_pos_mm"], float), tan))
            except Exception:  # noqa: BLE001
                d_tip_signed = None
        try:
            dofs_now = self._dofs()
            free_seg = self._free_segment_metrics(float(xtips[0]), float(xtips[1]),
                                                  dofs_now)
        except Exception as exc:
            free_seg = {"error": f"{type(exc).__name__}: {exc}"}
        motion = self._tip_motion(p_w, float(proj[0]["arc_mm"]))
        act = None if action is None else np.asarray(action, float).reshape(-1).tolist()
        rec = {
            "step": int(step), "phase": self.phase, "mode": mode,
            "action": act,
            "requested_action": (None if requested_action is None
                                 else np.asarray(requested_action,
                                                 float).reshape(-1).tolist()),
            "action_validated": bool(action is not None),
            "executed_substeps": None if executed_substeps is None
            else int(executed_substeps),
            "material_delta_mm": None if d_mat is None else list(d_mat),
            "rotation_delta_rad": None if d_rot is None else list(d_rot),
            "arc_delta_mm": None if d_arc is None else list(d_arc),
            "tip_delta_tangential_mm": d_tip_signed,
            "nonfinite": bool(not (np.isfinite(p_w).all() and np.isfinite(p_c).all()
                                   and np.isfinite(float(proj[0]["arc_mm"]))
                                   and np.isfinite(float(proj[1]["arc_mm"]))
                                   and np.isfinite(goal_dist))),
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
            "lcp": {"iterations": None, "residual": None, "available": False,
                    "note": "SOFA v23.06 未暴露逐次迭代数/残差（null=不可取得，不是0）"},
            "controller": ctrl,
            "step_wall_s": step_wall,
            "safety_stopped": bool(self.sim._safety_stopped),
        }
        self.records.append(rec)
        if float(rec["arc_mm"]) > self.max_arc:
            self.max_arc = float(rec["arc_mm"])
        return rec

    def _projections(self, tips):
        return [self.tracker_w.project_continuous(
                    np.asarray(tips[0]["tip_pos_mm"], float)),
                self.tracker_c.project_continuous(
                    np.asarray(tips[1]["tip_pos_mm"], float))]

    def _exec_step(self, action):
        """执行一个控制周期并独立统计实际子步数（不把请求动作当执行量）。"""
        n0 = len(self.sim._safety_trace)
        t0 = time.time()
        self.sim.step(action, DURATION)
        wall = time.time() - t0
        sub = int(len(self.sim._safety_trace) - n0)
        self.timing["step_wall_s"].append(wall)
        self.step_substeps.append(sub)
        self.executed_substeps += sub
        self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
        self._flush_safety()
        return wall, sub

    # ------------------------------------------------------------------
    def navigate(self):
        self.phase = "nav"
        tips = self._tips_pair()
        proj = self._projections(tips)
        self._record(-1, "initial", tips, proj, None)
        # 与 v5 相同的接管记录：step 0 只记录状态、不下发动作，动作从 step 1 开始，
        # 保证与 v5 的步号逐位可比。
        self._record(len(self.records) - 1, "switch_nav", tips, proj, None)
        self.checkpoints["initial"] = {"step": -1, "arc_mm": float(proj[0]["arc_mm"]),
                                       "cath_arc_mm": float(proj[1]["arc_mm"])}
        step = int(self.records[-1]["step"]) + 1
        pure_roll_used = 0
        last_arc = float(proj[0]["arc_mm"])
        print(f"[nav] 冷启动 arc={proj[0]['arc_mm']:.3f} carc={proj[1]['arc_mm']:.3f} "
              f"goal_dist={np.linalg.norm(np.asarray(tips[0]['tip_pos_mm'], float)-self.goal):.3f} "
              f"max_steps={self.max_nav_steps} max_wall_min={self.max_wall_min}",
              flush=True)
        self._hb("nav_begin", step, {"n_substeps": len(self.safety_trace),
                                     "policy_hash": getattr(self, "policy_hash", None)})
        for _ in range(self.max_nav_steps):
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                break
            _sr = self._check_stop()
            if _sr:
                self.stop_requested = _sr
                self.stop_reason = "interrupted"
                self._hb("stop_requested", step, {"source": _sr})
                break
            _g = self._resource_guard(step)
            if _g:
                self.stop_reason = _g
                break
            if time.time() - self.t_start > self.max_wall_min * 60.0:
                self.stop_reason = "wall_budget"
                break
            self._hb("step_begin", step)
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
                "control_step": int(step),
            }
            # ---- 冷启动滚转方向标定（1 步纯滚转 + 1 步测量；与 v5 相同）----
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
                    self.probe_state = {
                        "axis": None if axis is None else list(map(float, axis)),
                        "bend": None if bend is None else list(map(float, bend))}
                    action = validate_action(
                        np.array([[0.0, 2.0], [0.0, 0.0]], float), DURATION)
                    wall, sub = self._exec_step(action)
                    tips = self._tips_pair()
                    proj = self._projections(tips)
                    self._record(step, "roll_probe", tips, proj,
                                 {"mode": "roll_probe", "omega_cmd_wire": 2.0},
                                 action=action, step_wall=wall,
                                 executed_substeps=sub)
                    self.step_count += 1
                    self.attempt_count += 1
                    self._hb("step_end", step, {"mode": "roll_probe",
                                                "wall_s": wall, "substeps": sub})
                    print(f"[probe] step={step} arc={proj[0]['arc_mm']:.2f} 纯滚转标定",
                          flush=True)
                    step += 1
                    continue
            _obs_before = int(self.executed_substeps)
            out = self.ctrl.step(st)
            # 编号口径：decision_step 是做出决策的控制步；观测在执行前采样，
            # 因此对应 decision_step−1 的后执行状态（由 entry_eval 按弧长验证）
            _elog = getattr(self.ctrl, "entry_log", None)
            _obs_ref = None
            if _elog:
                _last = _elog[-1]
                if _last.get("step") == getattr(self.ctrl, "_step_idx", None) \
                        and _last.get("decision_step") is None:
                    _last["decision_step"] = int(step)
                    _last["observation_id_before"] = _obs_before
                    _obs_ref = _last
            log = out["log"]
            self.attempt_count += 1
            log["tip_angle_vs_path_deg"] = tip_angle
            log["goal_distance_mm"] = float(np.linalg.norm(p_w - self.goal))
            if out.get("action") is None:
                self._record(step, "stopped", tips, proj, log, None, 0.0)
                self.stop_reason = out.get("stop", "stopped")
                self._hb("step_end", step, {"mode": "stopped",
                                          "stop_reason": self.stop_reason})
                break
            try:
                action = validate_action(out["action"], DURATION)
            except Exception as exc:  # noqa: BLE001
                self.rejected_actions += 1
                self._hb("action_rejected", step,
                         {"error": f"{type(exc).__name__}: {exc}"})
                raise
            requested = np.asarray(out["action"], float).reshape(2, 2).tolist()
            wall, sub = self._exec_step(action)
            if _obs_ref is not None:
                _obs_ref["observation_id_after"] = int(self.executed_substeps)
            tips = self._tips_pair()
            proj = self._projections(tips)
            arc_now = float(proj[0]["arc_mm"])
            rec = self._record(step, log.get("mode", "nav"), tips, proj, log,
                               action=action, step_wall=wall,
                               requested_action=requested,
                               executed_substeps=sub)
            self.step_count += 1
            self._hb("step_end", step, {
                "mode": log.get("mode"), "wall_s": wall, "substeps": sub,
                "arc_mm": arc_now, "action": requested,
                "safety_ok": bool(rec["safety"].get("ok")),
                "min_gap_mm": rec["safety"].get("min_surface_gap")})
            if sub != self.n_substeps_per_step:
                self.guard_events.append(
                    {"step": int(step), "event": "substep_count_mismatch",
                     "executed": int(sub), "expected": int(self.n_substeps_per_step)})
            if wall > float(self.args.step_timeout_s):
                self.stop_reason = f"step_timeout:{wall:.0f}s"
                self.guard_events.append(
                    {"step": int(step), "event": "step_timeout", "wall_s": wall})
                break
            self._dump_progress(step)
            if log.get("mode") == "pre_align_roll":
                pure_roll_used += 1
            elif float(action[0, 0]) > 0:
                pure_roll_used = 0
            if arc_now > last_arc + 0.02:
                pure_roll_used = 0
            last_arc = max(last_arc, arc_now)
            for ca in self.checkpoint_arcs:
                key = f"arc_{ca:.1f}mm"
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
                  f"xw={xtip_w:7.2f} xc={xtip_c:7.2f} "
                  f"gap={'None' if rec['safety'].get('min_surface_gap') is None else format(rec['safety']['min_surface_gap'], '.4f')} "
                  f"cap={None if rec['capsule'] is None else round(rec['capsule'], 3)} "
                  f"gd={goal_dist:6.3f} wall={wall:5.1f}s", flush=True)
            if (step + 1) % 5 == 0:
                self._log_health("nav", step)
            if self._arrival_ok(rec):
                self.arrived = True
                self.arrival = {
                    "step": int(step), "arc_mm": float(arc_now),
                    "goal_distance_mm": float(goal_dist),
                    "lateral_mm": float(rec["lateral_mm"]),
                    "branch": rec["branch"],
                    "topology_evidence": self._topology_evidence(rec),
                    "criteria": self.task["arrival"]}
                self.stop_reason = "goal_reached"
                self.checkpoints["final"] = {
                    "step": int(step), "arc_mm": float(arc_now),
                    "goal_distance_mm": float(goal_dist),
                    "frame": self._snapshot_frame()}
                print(f"[nav] 到达固定目标 step={step} gd={goal_dist:.3f}mm "
                      f"arc={arc_now:.3f} branch={rec['branch']['nearest']}", flush=True)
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

    # ------------------------------------------------------------------
    def _topology_evidence(self, rec) -> dict:
        d = (rec.get("branch") or {}).get("distances_mm") or {}
        tgt = self.arrival_cfg["target_key"]
        dt = d.get(tgt)
        others = {k: v for k, v in d.items() if k != tgt}
        nearest_other = min(others, key=lambda k: others[k]) if others else None
        return {
            "target_branch": tgt,
            "d_target_mm": dt,
            "nearest": (rec.get("branch") or {}).get("nearest"),
            "nearest_other": nearest_other,
            "d_nearest_other_mm": (others[nearest_other] if nearest_other else None),
            "margin_mm": (float(others[nearest_other]) - float(dt)
                          if (nearest_other and dt is not None) else None),
            "goal_adjacent_branches": self.goal_adjacent,
            "all_distances_mm": d,
        }

    def _arrival_ok(self, rec) -> bool:
        crit = self.task["arrival"]
        vals = [rec["goal_distance_mm"], rec["arc_mm"], rec["lateral_mm"]]
        if not all(np.isfinite(v) for v in vals):
            return False
        if not np.all(np.isfinite(np.asarray(rec["tip_pos_mm"], float))):
            return False
        if float(rec["goal_distance_mm"]) > float(crit["radius_mm"]):
            return False
        if float(rec["arc_mm"]) < float(self.ref.length) - float(crit["arc_back_mm"]):
            return False
        if float(rec["lateral_mm"]) > float(crit["lateral_max_mm"]):
            return False
        if not bool(rec["safety"].get("ok", False)):
            return False
        if bool(rec["safety_stopped"]):
            return False
        if crit.get("topology_required", True):
            ev = self._topology_evidence(rec)
            if ev["nearest"] != self.arrival_cfg["target_key"]:
                return False
            if ev["d_target_mm"] is None or ev["d_nearest_other_mm"] is None:
                return False
            if float(ev["d_nearest_other_mm"]) - float(ev["d_target_mm"]) < 0.20:
                return False
        return True

    # ------------------------------------------------------------------
    def run(self):
        self.t_start = time.time()
        exc = None
        try:
            self.preflight()
            self._log_health("start", -1)
            self.navigate()
        except BaseException as e:  # noqa: BLE001
            exc = e
            self.partial = True
            tb = traceback.format_exc()
            self._exc_info = {"type": type(e).__name__, "msg": str(e),
                              "step": int(self.step_count), "traceback": tb}
            if self.stop_reason is None:
                self.stop_reason = f"exception:{type(e).__name__}: {e}"
            for name, payload in (
                    ("traceback.txt", tb),
                    ("exception.json", json.dumps(
                        _jsonable(self._exc_info), ensure_ascii=False, indent=1))):
                try:
                    (self.outdir / name).write_text(payload, encoding="utf-8")
                except Exception:  # noqa: BLE001
                    pass
            print(f"[run] 异常中止: {type(e).__name__}: {e}", flush=True)
        finally:
            try:
                self.timing["run_s"] = time.time() - self.t_start
                self.safety_trace.extend(
                    self.sim._safety_trace[len(self.safety_trace):])
            except Exception:  # noqa: BLE001
                pass
            try:
                self._finalize()
            except Exception as fe:  # noqa: BLE001
                print(f"[run] finalize 失败，改存部分归档: {fe}", flush=True)
                try:
                    self._emergency_dump(fe)
                except Exception:  # noqa: BLE001
                    pass
            self.finished = True
            try:
                if self._hb_fh is not None:
                    self._hb("run_end", self.step_count,
                             {"stop_reason": self.stop_reason,
                              "arrived": bool(self.arrived)})
                    self._hb_fh.close()
            except Exception:  # noqa: BLE001
                pass
        if exc is not None:
            return
        return

    def _emergency_dump(self, err) -> None:
        payload = {
            "summary": {
                "case": "unified_long_range_navigation_v1",
                "partial": True,
                "finalize_error": f"{type(err).__name__}: {err}",
                "task_id": self.task.get("task_id"),
                "stop_reason": self.stop_reason,
                "arrived": bool(self.arrived),
                "n_control_steps": int(self.step_count),
                "executed_substeps": int(self.executed_substeps),
                "exception": self._exc_info,
                "policy_hash": getattr(self, "policy_hash", None),
            },
            "records": self.records,
        }
        (self.outdir / "run_nav.partial.json").write_text(
            json.dumps(_jsonable(payload), ensure_ascii=False, indent=1),
            encoding="utf-8")
        with open(self.outdir / "actions.partial.csv", "w", newline="",
                  encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["step", "mode", "v_w_cmd", "w_w_cmd", "v_c_cmd",
                        "w_c_cmd", "executed_substeps"])
            for r in self.records:
                a = r.get("action") or [None, None, None, None]
                w.writerow([r.get("step"), r.get("mode"), a[0], a[1], a[2], a[3],
                            r.get("executed_substeps")])

    # ------------------------------------------------------------------
    def _junction_report(self) -> list:
        recs = [r for r in self.records if r["step"] >= 0]
        # 严格进入口径：与 JunctionEntryMonitor 状态机一致（走廊内 + 深度阈值 +
        # 连续帧）。历史 `_junction_report` 的 lead>=0.15mm 只是投影领先，
        # 不能作为“已进入目标支”的认证（b131_v8 的 J3 即反例）。
        ev = self._entry_eval()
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
            jev = (ev.get("junctions") or {}).get(jc["name"]) or {}
            out.append({
                "name": jc["name"], "junction_arc_mm": a,
                "target": tgt, "sibling": sib,
                "competitors": jc.get("competitors", []),
                "first_projection_cross": None if first is None else {
                    "step": int(first["step"]), "arc_mm": float(first["arc_mm"]),
                    "lateral_mm": float(first["lateral_mm"]),
                    "nearest": (first.get("branch") or {}).get("nearest"),
                    "min_gap_mm": (first.get("safety") or {}).get("min_surface_gap")},
                # 投影领先（旧判据）：只说明尖端更靠近目标支中心线
                "sustained_entry": sustained,
                "projection_lead_entry": sustained,
                # 严格进入（权威判据）：来自分岔进入监测器状态机
                "strict_entry": {
                    "entry_class": jev.get("entry_class"),
                    "n_obs": jev.get("n_obs"),
                    "n_entered_target": jev.get("n_entered_target"),
                    "n_entered_competitor": jev.get("n_entered_competitor"),
                    "n_transition": jev.get("n_transition"),
                    "first_entered_target_step": jev.get("first_entered_target_step"),
                    "first_entered_competitor_step":
                        jev.get("first_entered_competitor_step"),
                    "last_entered_competitor_step":
                        jev.get("last_entered_competitor_step"),
                    "max_target_depth_mm": jev.get("max_target_depth_mm"),
                    "max_competitor_depth_mm": jev.get("max_competitor_depth_mm"),
                    "n_target_inside": jev.get("n_target_inside"),
                    "n_depth_ge_enter": jev.get("n_depth_ge_enter"),
                    "max_run_target_inside_depth":
                        jev.get("max_run_target_inside_depth"),
                    "exit_recovery": jev.get("exit_recovery"),
                },
                "entry_class": jev.get("entry_class"),
                "target_hold_steps": int(hold),
                "target_max_arc_mm": None if max_in is None else float(max_in),
                "left_target_after": left_after,
            })
        return out

    def _entry_eval(self) -> dict:
        """分岔进入的统一评价（监测器严格进入 + 快速穿越证据；只读 entry_log）。"""
        rec = getattr(self.ctrl, "rec", {}) or {}
        return evaluate_entry_log(
            list(getattr(self.ctrl, "entry_log", []) or []),
            [(n, float(a)) for n, a in self.junctions],
            enter_depth_mm=float(self.entry_limits.enter_depth_mm),
            enter_steps=int(self.entry_limits.enter_steps),
            exit_depth_mm=float(rec["sib_exit_depth_mm"]),
            deep_depth_mm=float(rec.get("deep_enter_depth", 2.0)),
            records=[r for r in self.records
                     if int(r.get("step", -1)) >= 0])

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
            self._health_fh.close()
        except Exception:
            pass
        gaps = [t.get("min_surface_gap") for t in self.safety_trace
                if isinstance(t.get("min_surface_gap"), (int, float))]
        gaps = [float(g) for g in gaps if np.isfinite(g)]
        caps = [(t.get("capsule_check") or {}).get("min_gap") for t in self.safety_trace]
        caps = [float(g) for g in caps if isinstance(g, (int, float)) and np.isfinite(g)]
        refined = [t for t in self.safety_trace if t.get("continuous_refinement")]
        refined_pass = [t for t in refined if t.get("capsule_refined_pass")]
        refined_fail = [t for t in refined if not t.get("capsule_refined_pass")]
        last = self.records[-1] if self.records else {}
        safe_recs = [r for r in self.records if r["step"] >= 0
                     and (r.get("safety") or {}).get("ok") is True]
        unsafe_recs = [r for r in self.records if r["step"] >= 0
                       and (r.get("safety") or {}).get("ok") is False]
        max_safe_arc = (max(float(r["arc_mm"]) for r in safe_recs)
                        if safe_recs else None)
        sign_tot = {"n_calls": 0, "n_points": 0, "n_face": 0, "n_edge": 0,
                    "n_vertex": 0, "n_degenerate": 0, "n_ray_checked": 0,
                    "n_ray_inside": 0, "n_ray_outside": 0, "n_ray_undecided": 0,
                    "n_ambiguous": 0, "n_flipped_vs_face_normal": 0,
                    "elapsed_s": 0.0}
        for t in self.safety_trace:
            sa = t.get("sign_audit") or {}
            for k in ("n_calls", "n_points", "n_face", "n_edge", "n_vertex",
                      "n_degenerate", "n_ray_checked", "n_ray_inside", "n_ray_outside",
                      "n_ray_undecided", "n_ambiguous", "n_flipped_vs_face_normal"):
                sign_tot[k] += int(sa.get(k) or 0)
            sign_tot["elapsed_s"] += float(sa.get("elapsed_s") or 0.0)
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
        entry_eval = self._entry_eval()
        route = self._topology_route()
        try:
            self.budget_audit = (self.safety_fn.take_budget_audit()
                                 if hasattr(self.safety_fn, "take_budget_audit") else {})
        except Exception as exc:
            self.budget_audit = {"error": f"{type(exc).__name__}: {exc}"}
        self.budget_audit["peak_capsule_samples"] = int(self._peak_capsule_samples)
        self.budget_audit["peak_capsule_segments_checked"] = int(self._peak_capsule_segments)
        summary = {
            "case": "unified_long_range_navigation_v1",
            "controller_class": "UnifiedController",
            "controller_defaults": dict(UNIFIED_CONTROLLER_DEFAULTS),
            "crossing_policy": {
                "names": [n for n, _ in self.junctions],
                "trigger": "geometric_junction_window+jam",
                "handover": "jam",
            },
            "research_config_summary": research_config_summary(
                self.research_cfg),
            "research_fingerprints": {
                "config_hash": self.research_cfg.get("config_hash"),
                "physical_config_hash": self.research_cfg.get(
                    "physical_config_hash"),
                "implementation_hash": self.research_cfg.get(
                    "implementation_hash"),
                "run_config_hash": self.research_cfg.get("run_config_hash"),
            },
            "state_counts": {
                st: sum(1 for r in self.records
                        if (r.get("controller") or {}).get("state") == st)
                for st in ("NORMAL", "APPROACH", "CROSSING", "RELEASE",
                           "REALIGN")
            },
            "task_id": self.task["task_id"],
            "task_file": str(self.task_path),
            "task_sha256": self.task_sha,
            "role": self.task.get("role"),
            "route_declared": self.task["route"],
            "tip": self.tip_name,
            "mode": "cold",
            "seed": self.args.seed,
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "wire_only": False,
            "args": vars(self.args),
            "controller_cfg": {k: getattr(self.cfg, k) for k in (
                "v_open", "v_open_max_s", "v_open_kappa", "v_creep_junction",
                "carina_roll_max_steps", "carina_v", "endgame_from_s",
                "endgame_exposure_min_mm", "endgame_cath_max_v",
                "endgame_min_step_gain_mm", "ego_push_v", "ego_push_v_hi",
                "ego_success_mm", "ego_max_cycles", "ego_no_response_stop")},
            "n_control_steps": int(self.step_count),
            "n_env_steps": int(self.step_count),
            "n_records": int(len([r for r in self.records if r["step"] >= 0])),
            "n_non_action_records": int(len([r for r in self.records
                                             if r["step"] >= 0
                                             and r["action"] is None])),
            "n_attempts": int(self.attempt_count),
            "n_rejected_actions": int(self.rejected_actions),
            "executed_substeps": int(self.executed_substeps),
            "step_substeps_summary": {
                "n": len(self.step_substeps),
                "min": int(min(self.step_substeps)) if self.step_substeps else None,
                "max": int(max(self.step_substeps)) if self.step_substeps else None,
                "n_expected": int(self.n_substeps_per_step),
                "n_deviating": int(sum(1 for s in self.step_substeps
                                       if s != self.n_substeps_per_step)),
            },
            "n_substeps": len(self.safety_trace),
            "partial": bool(self.partial),
            "guard_events": self.guard_events,
            "exception": self._exc_info,
            "controller_params": {"actuator": str(self.actuator),
                                  "cath_exposure_mm": float(self.cath_exposure_mm)},
            "controller_effective": {
                "recovery": dict(getattr(self.ctrl, "rec", {}) or {}),
                "j2": dict(getattr(self.ctrl, "j2p", {}) or {}),
            },
            "policy_hash": getattr(self, "policy_hash", None),
            "policy_hash_legacy": getattr(self, "policy_hash_legacy", None),
            "policy_config_hash": getattr(self, "policy_config_hash", None),
            "stop_reason": self.stop_reason,
            "safety_stopped": bool(self.sim._safety_stopped),
            "arrived": bool(self.arrived),
            "arrival": self.arrival,
            "arrival_criteria": self.task["arrival"],
            "preflight": getattr(self, "preflight_info", None),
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
            "entry_eval": entry_eval,
            "topology_route": route,
            "max_arc_mm": self.max_arc,
            "max_safe_arc_mm": max_safe_arc,
            "max_arc_including_failing_substeps_mm": float(self.max_arc),
            "unsafe_env_steps": [{"step": int(r["step"]), "arc_mm": float(r["arc_mm"]),
                                  "reason": (r.get("safety") or {}).get("reason"),
                                  "min_gap_mm": (r.get("safety") or {}).get("min_surface_gap")}
                                 for r in unsafe_recs][:10],
            "sign_fix": sign_tot,
            "safety_layer": {
                "class": "VesselSafetyV4",
                "sign_rule": ("edge: equal-weight mean of two adjacent unit face normals; "
                              "vertex: angle-weighted; |ratio|<0.5 -> ray parity "
                              "(>=4 unanimous votes, 300 mm rays); undecidable -> fail-safe"),
                "tol_mm": float(self.args.tol),
                "capsule_refine": "unchanged (local_continuous_refine)",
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
            "entry_guard": ({
                "enabled": True,
                "limits": {
                    "enter_depth_mm": self.entry_limits.enter_depth_mm,
                    "enter_steps": self.entry_limits.enter_steps,
                    "max_jr_starts_per_junction":
                        self.entry_limits.max_jr_starts_per_junction,
                    "max_jr_steps_per_junction":
                        self.entry_limits.max_jr_steps_per_junction,
                    "no_progress_window": self.entry_limits.no_progress_window,
                    "no_progress_gain_mm": self.entry_limits.no_progress_gain_mm,
                    "no_progress_min_events": self.entry_limits.no_progress_min_events,
                },
                "confirmed_junctions": list(getattr(self.ctrl, "entry_confirmed", [])),
                "jr_starts": dict(getattr(getattr(self.ctrl, "budget", None), "starts", {})),
                "jr_steps": dict(getattr(getattr(self.ctrl, "budget", None), "steps", {})),
                "budget_stop_reason": getattr(
                    getattr(self.ctrl, "budget", None), "stop_reason", None),
                "monitor_final": {
                    n: {"state": m.state, "cnt_target": m.cnt_target,
                        "cnt_comp": m.cnt_comp, "arc": m.arc,
                        "target": m.target, "competitors": m.competitors}
                    for n, m in self.entry_monitors.items()},
                "n_entry_states": len(getattr(self.ctrl, "entry_log", [])),
            } if self.use_guard else {"enabled": False,
                                      "reason": "--no-entry-guard (复现 A/B 旧路径)"}),
            "cath_hold_steps": int(self.ctrl.cath_hold_count),
            "cath_follow_steps": int(self.ctrl.cath_follow_count),
            "fail_positions": self.ctrl.fail_positions,
            "timing": {
                "build_s": self.timing["build_s"],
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
            "resources": {"pid": os.getpid(),
                          "peak_threads": int(self._peak_threads),
                          "peak_rss_mb": float(self._peak_rss_mb),
                          "n_cpu": os.cpu_count()},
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
            "step_cath_tip_pos_mm": np.array([r["cath_tip_pos_mm"] for r in self.records],
                                             float),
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
        (out / "entry_eval.json").write_text(
            json.dumps(_jsonable(entry_eval), ensure_ascii=False, indent=1),
            encoding="utf-8")
        try:
            with open(out / "entry_states.jsonl", "w", encoding="utf-8") as fh:
                for es in getattr(self.ctrl, "entry_log", []):
                    fh.write(json.dumps(_jsonable(es), ensure_ascii=False) + "\n")
        except Exception as exc:
            print(f"[finalize] entry_states 写出失败: {exc}", flush=True)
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
            print("[finalize] failure_frames.npz 已保存", flush=True)
        print(json.dumps({k: summary[k] for k in (
            "task_id", "n_env_steps", "n_substeps", "stop_reason", "arrived",
            "max_arc_mm", "final_arc_mm", "final_cath_arc_mm",
            "final_goal_distance_mm", "min_surface_gap_all_substeps_mm",
            "n_substeps_below_minus_tol", "n_refinement_failed_substeps")},
            ensure_ascii=False), flush=True)
        try:
            self.sim.close()
        except Exception:
            pass


def _install_signal_handlers(nav: "MPNav"):
    """SIGINT/SIGTERM/SIGQUIT → 写 STOP 文件 + 置位；控制步内干净停止。

    SOFA 可能在场景构建时覆盖 SIGINT，构建完成后再次安装（best effort）。
    """
    def _handler(signum, _frame):
        name = {signal.SIGINT: "sigint", signal.SIGTERM: "sigterm",
                getattr(signal, "SIGQUIT", None): "sigquit"}.get(signum,
                                                                 str(signum))
        nav.stop_requested = name
        try:
            (nav.outdir / "STOP").write_text(name, encoding="utf-8")
        except Exception:  # noqa: BLE001
            pass

    for sig in (signal.SIGINT, signal.SIGTERM,
                getattr(signal, "SIGQUIT", None)):
        if sig is None:
            continue
        try:
            signal.signal(sig, _handler)
        except Exception:  # noqa: BLE001
            pass


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True, help="任务配置 JSON（select_paths.py 生成）")
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device-profile", default="simplified_research_v1")
    ap.add_argument("--physics-profile", default="simplified_sphere_line_v1")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--step-dt", type=float, default=44 * 0.003)
    ap.add_argument("--track-window-mm", type=float, default=4.0)
    ap.add_argument("--tip", default="B", choices=["A", "B", "C"])
    ap.add_argument("--probe-arc-mm", type=float, default=8.0)
    ap.add_argument("--max-nav-steps", type=int, default=None)
    ap.add_argument("--max-wall-min", type=float, default=None)
    # 统一执行器与露出量（B0/B1/B2/B3 控制变量实验唯一允许的差异项）
    ap.add_argument("--actuator", default=None, choices=["wire", "both"])
    ap.add_argument("--cath-exposure", type=float, default=None)
    # 工程守护（不影响物理与控制动作）
    ap.add_argument("--step-timeout-s", type=float, default=600.0)
    ap.add_argument("--max-rss-mb", type=float, default=4096.0)
    ap.add_argument("--max-threads", type=int, default=32)
    ap.add_argument("--min-mem-avail-mb", type=float, default=2048.0)
    ap.add_argument("--min-free-gb", type=float, default=5.0)
    # 控制器参数默认取任务配置（与 v5 实际生效值一致），命令行仅用于消融
    ap.add_argument("--carina-roll", type=int, default=None)
    ap.add_argument("--carina-v", type=float, default=None)
    ap.add_argument("--creep-v", type=float, default=None)
    ap.add_argument("--v-open", type=float, default=None)
    ap.add_argument("--v-open-max-s", type=float, default=None)
    ap.add_argument("--v-open-kappa", type=float, default=None)
    ap.add_argument("--endgame-from", type=float, default=None)
    ap.add_argument("--endgame-exposure-min", type=float, default=None)
    ap.add_argument("--endgame-cath-max-v", type=float, default=None)
    ap.add_argument("--ego-push-v", type=float, default=None)
    ap.add_argument("--ego-push-v-hi", type=float, default=None)
    ap.add_argument("--ego-max-cycles", type=int, default=None)
    # 分叉进入判定与有限重试预算（默认值与 branch_entry.EntryLimits 一致）
    ap.add_argument("--enter-depth-mm", type=float, default=0.50)
    ap.add_argument("--enter-steps", type=int, default=3)
    ap.add_argument("--max-jr-starts", type=int, default=6)
    ap.add_argument("--max-jr-steps", type=int, default=160)
    ap.add_argument("--no-progress-window", type=int, default=80)
    ap.add_argument("--no-progress-gain", type=float, default=0.50)
    ap.add_argument("--no-progress-min-events", type=int, default=2)
    ap.add_argument("--no-entry-guard", action="store_true",
                    help="复现 A/B 旧路径：使用 controller_v4 原版分叉判定与重试（无预算保护）")
    args = ap.parse_args(argv)

    try:
        nav = MPNav(args)
    except SystemExit as se:
        print(str(se), flush=True)
        return EXIT_CODES["INFRA"]
    _install_signal_handlers(nav)
    try:
        nav.run()
    finally:
        _install_signal_handlers(nav)
    sim = getattr(nav, "sim", None)
    safety_stopped = bool(getattr(sim, "_safety_stopped", False))
    sim_error = bool(getattr(sim, "simulation_error", False))
    status = classify_stop(nav.stop_reason, arrived=bool(nav.arrived),
                           safety_stopped=safety_stopped,
                           simulation_error=sim_error)
    if nav._exc_info is not None and status == "FAIL":
        status = "INCOMPLETE"
    if nav.partial and status == "PASS":
        status = "INCOMPLETE"
    code = EXIT_CODES.get(status, EXIT_CODES["FAIL"])
    print(json.dumps({"status": status, "exit_code": int(code),
                      "stop_reason": nav.stop_reason,
                      "arrived": bool(nav.arrived),
                      "n_control_steps": int(nav.step_count),
                      "executed_substeps": int(nav.executed_substeps),
                      "policy_hash": getattr(nav, "policy_hash", None)},
                     ensure_ascii=False), flush=True)
    return int(code)


if __name__ == "__main__":
    raise SystemExit(main())
