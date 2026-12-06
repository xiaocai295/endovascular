"""研究物理后端的显式接入入口（默认只解析配置，不跑长程物理）。

用法（离线，不启动 SOFA）：
    python research_entry.py --outdir ../results/research_entry
    python research_entry.py --verify-assets --outdir ../results/run_A

真实物理短步进（需显式确认）：
    python research_entry.py --build-scene --confirm-physics --steps 5 \
        --task-json diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json \
        --outdir ../results/run_B

与历史 runner 的区别：
- 不使用 `apply_tip()` 覆盖 `resolve_devices`；
- 不使用 `scene.VesselSafetyV2 = VesselSafetyV4`；
- 全部生效参数在建场景之前由 `resolve_research_config()` 解析并写入 manifest；
- manifest 在初始化前即创建；初始化/运行失败也会记录失败原因与状态。

退出码 / outcome 语义（固定，不因调用方式变化）
------------------------------------------------
0    `config_checked`                 配置解析与资产校验完成（未建物理场景）
0    `scene_smoke_completed`          物理场景建成且初始安全检查通过（0 步）
0    `target_reached`                 由闭环控制器判定目标到达（保留；本入口不产生）
3    `configuration_error`            配置/任务/路径/单位/资产校验失败
                                     （含 `refused_without_confirm_physics`、
                                      `output_already_exists`）
5    `not_reached`                    正常任务结束但到达判据为假（保留；本入口不产生）
6    `safety_stopped`                 初始安全检查失败或运行中安全锁存
7    `simulation_error`               物理后端故障（simulation_error / 求解异常）
8    `infrastructure_error`           场景构建、进程、文件系统等基础设施异常
9    `steps_completed_arrival_unverified`
                                     完成指定步数，但本入口没有闭环控制器，
                                     未做到达评估；不得视为任务成功
130  `cancelled`                      人工中断（Ctrl-C / KeyboardInterrupt）

本入口只做"配置解析 + 零动作场景冒烟"，**不**执行 `--controller-class`
所指的控制器，也**不**回放 `--action-csv`；这两者只记录哈希。manifest 的
`execution_scope` 会显式标注该能力边界。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
import traceback
from pathlib import Path
from typing import Any, Dict, Optional

_HERE = Path(__file__).resolve().parent
_ENDO = _HERE.parents[2]
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench",
           _HERE):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from research_config import (  # noqa: E402
    DEVICE_PROFILE,
    DEVICE_VARIANT,
    PHYSICS_PROFILE,
    SAFETY_BACKEND,
    ResearchConfigError,
    build_research_scene,
    describe_research_devices,
    research_config_summary,
    resolve_research_config,
    run_config_payload,
    task_config_hash,
)
from eve_bench.run_manifest import (  # noqa: E402
    build_run_manifest,
    canonical_hash,
    write_run_manifest,
)

EXIT_OK = 0
EXIT_CONFIG_ERROR = 3
EXIT_NOT_REACHED = 5
EXIT_SAFETY_STOP = 6
EXIT_SIMULATION_ERROR = 7
EXIT_INFRASTRUCTURE_ERROR = 8
EXIT_ARRIVAL_UNVERIFIED = 9
EXIT_CANCELLED = 130

# 固定的 outcome → 退出码映射（含本入口暂不产生的保留语义）
OUTCOME_EXIT_CODES = {
    "config_checked": EXIT_OK,
    "scene_smoke_completed": EXIT_OK,
    "target_reached": EXIT_OK,
    "configuration_error": EXIT_CONFIG_ERROR,
    "refused_without_confirm_physics": EXIT_CONFIG_ERROR,
    "output_already_exists": EXIT_CONFIG_ERROR,
    "not_reached": EXIT_NOT_REACHED,
    "safety_stopped": EXIT_SAFETY_STOP,
    "simulation_error": EXIT_SIMULATION_ERROR,
    "infrastructure_error": EXIT_INFRASTRUCTURE_ERROR,
    "steps_completed_arrival_unverified": EXIT_ARRIVAL_UNVERIFIED,
    "cancelled": EXIT_CANCELLED,
}


def outcome_exit_code(outcome: str) -> int:
    if outcome not in OUTCOME_EXIT_CODES:
        raise KeyError(f"未登记的 outcome: {outcome!r}")
    return OUTCOME_EXIT_CODES[outcome]


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _atomic_write_json(path: Path, obj: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    os.replace(tmp, path)


def _coords3(value, name: str):
    import numpy as np
    arr = np.asarray(value, dtype=float)
    if arr.shape != (3,):
        raise ValueError(f"{name} 形状非法: {arr.shape}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} 含 NaN/Inf")
    return arr


def _finite_number(value, name: str) -> float:
    import math
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} 不是数值: {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{name} 非有限: {value!r}")
    return out


def _validate_reference_path(raw_task: Dict[str, Any]) -> Dict[str, Any]:
    """严格校验任务指定的参考路径：单位/形状/有限性/重复点/长度/端点/SHA256。"""
    import numpy as np

    rp = raw_task.get("reference_path")
    if not isinstance(rp, dict):
        raise ValueError("任务缺少 reference_path")
    units = rp.get("units")
    if units not in ("mm", "m"):
        raise ValueError(f"参考路径单位非法: {units!r}（只允许 mm 或 m）")
    branch = rp.get("branch")
    if not isinstance(branch, str) or not branch.strip():
        raise ValueError("参考路径 branch 为空")
    ref_file = rp.get("file")
    if not isinstance(ref_file, str) or not ref_file.strip():
        raise ValueError("参考路径 file 为空")
    fp = _ENDO / ref_file
    if not fp.is_file():
        raise FileNotFoundError(f"参考路径不存在: {fp}")
    sha = _sha256_file(fp)
    recorded = rp.get("sha256")
    if not isinstance(recorded, str) or len(recorded) != 64:
        raise ValueError("参考路径缺少合法 sha256")
    if sha != recorded:
        raise ValueError(f"参考路径 SHA256 不匹配: {fp}")
    arr = np.load(fp).astype(np.float64)
    if arr.ndim != 2 or arr.shape[1] != 3:
        raise ValueError(f"参考路径形状非法: {arr.shape}")
    if arr.shape[0] < 2:
        raise ValueError(f"参考路径点数不足: {arr.shape}")
    if not np.all(np.isfinite(arr)):
        raise ValueError("参考路径含 NaN/Inf")
    if units == "m":
        arr = arr * 1000.0
    seg = np.linalg.norm(np.diff(arr, axis=0), axis=1)
    if seg.size == 0 or float(seg.min()) <= 1e-9:
        raise ValueError("参考路径含重复点/零长度段")
    length = float(seg.sum())
    rec_len = _finite_number(rp.get("length_mm"), "length_mm")
    if rec_len <= 0:
        raise ValueError("参考路径 length_mm 必须为正")
    if abs(length - rec_len) > 1e-6:
        raise ValueError(f"参考路径长度不匹配: {length} != {rec_len}")
    for key, value in (("start_mm", arr[0]), ("end_mm", arr[-1])):
        rec = _coords3(rp.get(key), key)
        if float(np.linalg.norm(rec - value)) > 1e-6:
            raise ValueError(f"参考路径 {key} 与任务记录不一致")
    goal = rp.get("goal_mm")
    if goal is not None:
        _coords3(goal, "goal_mm")
    n_points = rp.get("n_points")
    if n_points is not None and int(n_points) != int(arr.shape[0]):
        raise ValueError(f"参考路径点数不匹配: {n_points} != {arr.shape[0]}")
    return {
        "file": ref_file,
        "sha256_recorded": recorded,
        "sha256_actual": sha,
        "sha_matches": True,
        "units": units,
        "length_mm": rec_len,
        "length_actual_mm": length,
        "n_points": int(arr.shape[0]),
        "branch": branch,
        "start_mm": list(map(float, rp["start_mm"])),
        "end_mm": list(map(float, rp["end_mm"])),
        "goal_mm": (None if goal is None else list(map(float, goal))),
    }


def _validate_branch_metadata(raw_task: Dict[str, Any]) -> Dict[str, Any]:
    branch_set = raw_task.get("branch_set")
    route = raw_task.get("route")
    out: Dict[str, Any] = {}
    if branch_set is not None:
        if not isinstance(branch_set, list) or not branch_set:
            raise ValueError("branch_set 必须是非空列表")
        names = []
        for b in branch_set:
            if not isinstance(b, str) or not b.strip():
                raise ValueError(f"branch_set 含非法分支 ID: {b!r}")
            names.append(b)
        if len(set(names)) != len(names):
            raise ValueError("branch_set 含重复分支 ID")
        out["branch_set"] = names
    if route is not None:
        if not isinstance(route, list) or not route:
            raise ValueError("route 必须是非空列表")
        route_names = []
        for b in route:
            if not isinstance(b, str) or not b.strip():
                raise ValueError(f"route 含非法分支 ID: {b!r}")
            route_names.append(b)
        if len(set(route_names)) != len(route_names):
            raise ValueError("route 含重复分支 ID")
        if isinstance(branch_set, list) and any(
                b not in branch_set for b in route_names):
            raise ValueError("route 含不属于 branch_set 的分支")
        out["route"] = route_names
    return out


def _task_info(path: str) -> Dict[str, Any]:
    p = Path(path)
    raw = json.loads(p.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ValueError(f"任务 JSON 顶层必须是对象: {p}")
    task_id = raw.get("task_id")
    if not isinstance(task_id, str) or not task_id.strip():
        raise ValueError("任务缺少 task_id")
    ref = _validate_reference_path(raw)
    meta = _validate_branch_metadata(raw)
    return {
        "file": str(p),
        "sha256": _sha256_file(p),
        "config_hash": task_config_hash(raw),
        "task_id": task_id,
        "reference_path": ref,
        "arrival": raw.get("arrival"),
        "budget": raw.get("budget"),
        "branch_metadata": meta,
    }


def _initial_state(scene) -> Dict[str, Any]:
    sim = scene.sim
    ctrl = sim._instruments_combined.m_ircontroller
    tips = sim.instrument_tips()
    safety = getattr(sim, "_initial_safety_info", None) or {}
    return {
        "initial_xtips_mm": [float(x) for x in ctrl.xtip.value],
        "initial_rotations_rad": [float(x) for x in ctrl.rotationInstrument.value],
        "initial_tips": tips,
        "initial_safety_ok": bool(safety.get("ok", False)),
        "initial_min_surface_gap_mm": safety.get("min_surface_gap"),
        "n_collision_points": int(getattr(sim, "_num_collis_points", -1)),
    }


def _build_manifest(args, cfg: Optional[Dict[str, Any]],
                    task: Optional[Dict[str, Any]], status: str,
                    stop_reason: Optional[str], extra: Optional[Dict] = None):
    manifest = build_run_manifest(
        project_root=_ENDO,
        run_id=args.run_id or f"research_entry_seed{args.seed}",
        source_files=(cfg["sources"].keys() if cfg else ()),
        resolved_config=cfg,
        asset_hashes={k: v for k, v in ((cfg or {}).get("assets", {})
                                        .get("sha256", {}) or {}).items()},
        controller_class=args.controller_class,
        controller_version=args.controller_version,
        physics_backend=(cfg["physics"]["profile"] if cfg else None),
        safety_backend=(cfg["safety"]["backend"] if cfg else None),
        device_configuration=({
            "profile": cfg["device"]["profile"],
            "variant": cfg["device"]["variant"],
            "devices": cfg["devices"],
        } if cfg else None),
        seed=args.seed,
        initial_rotation=None,
        task_id=(task or {}).get("task_id"),
        stop_reason=stop_reason,
        extra={"status": status, "mode": args.mode},
    )
    if task is not None:
        manifest["task"] = task
    if args.controller_source:
        manifest["controller_sources"] = {
            p: (_sha256_file(Path(p)) if Path(p).is_file() else None)
            for p in args.controller_source}
    if args.controller_config:
        cp = Path(args.controller_config)
        manifest["controller_config"] = {
            "path": str(cp),
            "sha256": _sha256_file(cp) if cp.is_file() else None,
        }
    if args.action_csv:
        ap_ = Path(args.action_csv)
        manifest["action_sequence"] = {
            "path": str(ap_),
            "sha256": _sha256_file(ap_) if ap_.is_file() else None,
        }
    manifest["execution_scope"] = {
        "physics_scene_built": False,
        "physics_steps_executed": 0,
        "closed_loop_controller_executed": False,
        "controller_class_recorded_only": True,
        "controller_sources_recorded_only": bool(args.controller_source),
        "controller_config_recorded_only": bool(args.controller_config),
        "action_sequence_executed": False,
        "action_sequence_recorded_only": bool(args.action_csv),
        "arrival_evaluated": False,
        "action_source": None,
        "note": ("本入口只做配置解析与零动作场景冒烟；controller_class/"
                 "controller_config/action_csv 仅记录路径与 SHA256，未执行。"),
    }
    fingerprints = {
        "config_hash": None,
        "physical_config_hash": None,
        "implementation_hash": None,
        "task_hash": ((task or {}).get("config_hash")),
        "run_config_hash": None,
    }
    if cfg:
        fingerprints.update({
            "config_hash": cfg.get("config_hash"),
            "physical_config_hash": cfg.get("physical_config_hash"),
            "implementation_hash": cfg.get("implementation_hash"),
        })
        fingerprints["run_config_hash"] = canonical_hash(run_config_payload(
            cfg,
            controller_class=args.controller_class,
            controller_version=args.controller_version,
            mode=args.mode,
            steps=int(args.steps),
            build_scene=bool(args.build_scene),
        ))
    manifest["fingerprints"] = fingerprints
    if extra:
        manifest.update(extra)
    return manifest


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--device-profile", default=DEVICE_PROFILE)
    ap.add_argument("--device-variant", default=DEVICE_VARIANT)
    ap.add_argument("--physics-profile", default=PHYSICS_PROFILE)
    ap.add_argument("--safety-backend", default=SAFETY_BACKEND)
    ap.add_argument("--tol-mm", type=float, default=0.02)
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--wire-only", action="store_true")
    ap.add_argument("--verify-assets", dest="verify_assets", action="store_true",
                    default=True, help="校验并记录资产 SHA256（默认开启）")
    ap.add_argument("--no-verify-assets", dest="verify_assets",
                    action="store_false")
    ap.add_argument("--outdir", default=str(_ENDO / "results/research_entry"))
    ap.add_argument("--write-manifest", default=None)
    ap.add_argument("--task-json", default=None)
    ap.add_argument("--run-id", default=None)
    ap.add_argument("--mode", default="config_only",
                    choices=["config_only", "scene_smoke", "prefix_regression"])
    ap.add_argument("--controller-class", default="RULE_BASED_NOT_SELECTED")
    ap.add_argument("--controller-version", default=None)
    ap.add_argument("--controller-source", action="append", default=[],
                    help="控制器源码路径（可重复），写入 manifest SHA256")
    ap.add_argument("--controller-config", default=None)
    ap.add_argument("--action-csv", default=None,
                    help="固定动作序列（前缀回归），写入 manifest SHA256")
    # 真实物理入口：需显式确认
    ap.add_argument("--build-scene", action="store_true",
                    help="构建真实 SOFA 场景（需同时给 --confirm-physics）")
    ap.add_argument("--confirm-physics", action="store_true")
    ap.add_argument("--steps", type=int, default=0)
    args = ap.parse_args(argv)

    out = Path(args.outdir)
    # 默认 manifest 必须落在本次唯一运行输出目录下；不再出现 Path(None)。
    manifest_path = (Path(args.write_manifest) if args.write_manifest
                     else out / "run_manifest.json")
    # 禁止覆盖历史运行目录与历史 manifest：同一路径只允许一个 run。
    for existing in (manifest_path, out / "run_manifest.json"):
        if existing.exists():
            print(f"[refused] 目标已存在历史运行产物，拒绝覆盖: {existing}",
                  file=sys.stderr)
            return EXIT_CONFIG_ERROR
    try:
        out.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        print(f"[error] 无法创建输出目录 {out}: {exc}", file=sys.stderr)
        return EXIT_INFRASTRUCTURE_ERROR

    manifest: Optional[Dict[str, Any]] = None
    scene = None
    cfg: Optional[Dict[str, Any]] = None
    phase = "init"

    def _now() -> str:
        return time.strftime("%Y-%m-%dT%H:%M:%S%z")

    def _write(**updates):
        nonlocal manifest
        if manifest is None:
            return
        manifest.update(updates)
        manifest["last_update_at"] = _now()
        write_run_manifest(manifest_path, manifest)

    def _finish(outcome: str, status: str, stop_reason: str, success,
                code: int, **extra) -> int:
        assert outcome_exit_code(outcome) == code, (outcome, code)
        _write(status=status, outcome=outcome, exit_code=code,
               stop_reason=stop_reason, success=success,
               arrival_evaluated=False, finished_at=_now(), **extra)
        return code

    def _fail(outcome: str, status: str, reason: str, code: int,
              exc: Optional[BaseException] = None, **extra) -> int:
        payload = dict(extra)
        if exc is not None:
            payload["error"] = {
                "type": type(exc).__name__,
                "message": str(exc),
                "traceback_tail": traceback.format_exc()[-4000:],
            }
        try:
            _write(status=status, outcome=outcome, exit_code=code,
                   stop_reason=reason, success=False,
                   arrival_evaluated=False, finished_at=_now(), **payload)
        except Exception as write_exc:  # noqa: BLE001
            # 记录失败不能掩盖真正的失败原因。
            print(f"[warn] 失败状态写入 manifest 失败: {write_exc}",
                  file=sys.stderr)
        return code

    try:
        phase = "config"
        manifest = _build_manifest(
            args, None, None, "initializing", None,
            {"result_paths": {"outdir": str(out),
                              "run_manifest": str(manifest_path)}})
        _write(outcome="initializing", exit_code=None, success=None,
               arrival_evaluated=False)
        task = _task_info(args.task_json) if args.task_json else None
        if task is not None:
            manifest["task"] = task
            _write()
            print(f"[task] sha256={task['sha256'][:12]} "
                  f"ref_sha_match={task['reference_path']['sha_matches']}")

        cfg = resolve_research_config(
            device_profile=args.device_profile,
            device_variant=(args.device_variant or None),
            physics_profile=args.physics_profile,
            safety_backend=args.safety_backend,
            tol_mm=args.tol_mm,
            safety_step_mm=args.safety_step_mm,
            wire_only=args.wire_only,
            seed=args.seed,
            verify_assets=args.verify_assets,
        )
        _atomic_write_json(out / "resolved_config.json", cfg)
        manifest = _build_manifest(args, cfg, task, "config_resolved", None,
                                   {"result_paths": {
                                       "outdir": str(out),
                                       "run_manifest": str(manifest_path),
                                       "resolved_config": str(out / "resolved_config.json")}})
        try:
            device_actual = describe_research_devices(cfg)
            manifest["device_actual"] = device_actual
        except Exception as exc:  # noqa: BLE001
            manifest["device_actual_error"] = f"{type(exc).__name__}: {exc}"
        manifest["research_config_summary"] = research_config_summary(cfg)
        _write(outcome="config_resolved", success=None, arrival_evaluated=False)

        print(json.dumps(manifest["research_config_summary"],
                         ensure_ascii=False, indent=1))
        print(f"[config] {out / 'resolved_config.json'}")

        if not args.build_scene:
            print("[info] 未构建物理场景（离线配置入口）。")
            return _finish(
                "config_checked", "config_checked", "config_only", None,
                EXIT_OK,
                result_paths=dict(manifest.get("result_paths") or {}))

        if not args.confirm_physics:
            print("拒绝构建真实 SOFA 场景：需要显式 --confirm-physics。",
                  file=sys.stderr)
            return _finish(
                "refused_without_confirm_physics", "failed",
                "refused_without_confirm_physics", False, EXIT_CONFIG_ERROR)

        phase = "scene"
        scene = build_research_scene(cfg, seed=args.seed)
        init = _initial_state(scene)
        manifest["scene_meta"] = scene.meta
        manifest["initial_state"] = init
        manifest["initial_rotation"] = init["initial_rotations_rad"]
        if not init["initial_safety_ok"]:
            # 初始状态不是安全有效：不得继续步进，更不得返回成功。
            print(f"[safety] 初始安全检查未通过: {init}", file=sys.stderr)
            return _finish(
                "safety_stopped", "safety_stopped", "initial_safety_not_ok",
                False, EXIT_SAFETY_STOP, safety_stopped=True,
                initial_state=init,
                initial_rotation=init["initial_rotations_rad"])
        _write(status="scene_built", outcome="scene_built", stop_reason=None,
               success=None, safety_stopped=False, initial_state=init,
               initial_rotation=init["initial_rotations_rad"])

        if args.steps <= 0:
            scope = dict(manifest.get("execution_scope") or {})
            scope.update({"physics_scene_built": True,
                          "physics_steps_executed": 0,
                          "action_source": None})
            print("[scene] built; steps=0")
            return _finish(
                "scene_smoke_completed", "scene_smoke_completed", "scene_built",
                None, EXIT_OK, safety_stopped=False, execution_scope=scope)

        phase = "steps"
        import numpy as np
        action = np.zeros((len(scene.devices), 2), float)
        trace: list = []
        for i in range(int(args.steps)):
            n_before = len(getattr(scene.sim, "_safety_trace", None) or [])
            scene.sim.step(action, cfg["action"]["duration_requested_s"])
            safety_trace = getattr(scene.sim, "_safety_trace", None) or []
            step_slice = safety_trace[n_before:]
            last = step_slice[-1] if step_slice else (
                safety_trace[-1] if safety_trace else {})
            trace.append({
                "i": i,
                "xtips_mm": [float(x) for x in
                             scene.sim._instruments_combined
                             .m_ircontroller.xtip.value],
                "n_substeps": len(step_slice),
                "safety_ok": bool(last.get("ok", False)),
                "all_substeps_safety_ok": bool(step_slice) and all(
                    bool(x.get("ok", False)) for x in step_slice),
                "min_surface_gap": last.get("min_surface_gap"),
                "simulation_error": bool(
                    getattr(scene.sim, "simulation_error", False)),
                "safety_stopped": bool(scene.sim._safety_stopped),
            })
            manifest["step_trace"] = trace
            if trace[-1]["simulation_error"]:
                return _finish(
                    "simulation_error", "simulation_error", "simulation_error",
                    False, EXIT_SIMULATION_ERROR, safety_stopped=False,
                    step_trace=trace)
            if scene.sim._safety_stopped:
                return _finish(
                    "safety_stopped", "safety_stopped", "safety_latch", False,
                    EXIT_SAFETY_STOP, safety_stopped=True, step_trace=trace)
        scope = dict(manifest.get("execution_scope") or {})
        scope.update({
            "physics_scene_built": True,
            "physics_steps_executed": len(trace),
            "action_source": "zero_action_smoke",
            "action_sequence_executed": False,
            "closed_loop_controller_executed": False,
        })
        print(f"[scene] built; steps={len(trace)} arrival_evaluated=False")
        return _finish(
            "steps_completed_arrival_unverified", "steps_completed",
            "steps_completed_arrival_unverified", None,
            EXIT_ARRIVAL_UNVERIFIED, safety_stopped=False,
            step_trace=trace, execution_scope=scope)
    except KeyboardInterrupt:
        print("[cancelled] 人工中断（KeyboardInterrupt）", file=sys.stderr)
        return _fail("cancelled", "cancelled", "keyboard_interrupt",
                     EXIT_CANCELLED)
    except Exception as exc:  # noqa: BLE001
        tb = traceback.format_exc()
        print(f"[error] {type(exc).__name__}: {exc}", file=sys.stderr)
        print(tb, file=sys.stderr)
        if isinstance(exc, ResearchConfigError) or phase == "config":
            outcome, code = "configuration_error", EXIT_CONFIG_ERROR
        elif phase == "steps":
            sim = getattr(scene, "sim", None)
            if getattr(sim, "_safety_stopped", False):
                outcome, code = "safety_stopped", EXIT_SAFETY_STOP
            elif getattr(sim, "simulation_error", False):
                outcome, code = "simulation_error", EXIT_SIMULATION_ERROR
            else:
                outcome, code = "infrastructure_error", EXIT_INFRASTRUCTURE_ERROR
        elif phase == "scene" and ("安全检查" in str(exc)
                                   or "安全锁存" in str(exc)):
            outcome, code = "safety_stopped", EXIT_SAFETY_STOP
        else:
            outcome, code = "infrastructure_error", EXIT_INFRASTRUCTURE_ERROR
        return _fail(
            outcome,
            "safety_stopped" if code == EXIT_SAFETY_STOP else "failed",
            f"exception:{type(exc).__name__}", code, exc=exc,
            safety_stopped=(code == EXIT_SAFETY_STOP))
    finally:
        if scene is not None:
            try:
                scene.sim.close()
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
