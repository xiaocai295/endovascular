"""研究物理后端的显式接入入口（默认只解析配置，不跑长程物理）。

用法（离线，不启动 SOFA）：
    python research_entry.py --outdir ../results/research_entry
    python research_entry.py --verify-assets --write-manifest ../results/run_manifest.json

真实物理短步进（需显式确认）：
    python research_entry.py --build-scene --confirm-physics --steps 5 \
        --task diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json \
        --write-manifest ../results/run_manifest.json

与历史 runner 的区别：
- 不使用 `apply_tip()` 覆盖 `resolve_devices`；
- 不使用 `scene.VesselSafetyV2 = VesselSafetyV4`；
- 全部生效参数在建场景之前由 `resolve_research_config()` 解析并写入 manifest；
- manifest 在初始化前即创建；初始化/运行失败也会记录失败原因与状态。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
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
    build_research_scene,
    describe_research_devices,
    research_config_summary,
    resolve_research_config,
)
from eve_bench.run_manifest import (  # noqa: E402
    build_run_manifest,
    write_run_manifest,
)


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


def _task_info(path: str) -> Dict[str, Any]:
    p = Path(path)
    raw = json.loads(p.read_text(encoding="utf-8"))
    rp = raw.get("reference_path") or {}
    ref_file = rp.get("file")
    ref_sha = None
    if ref_file:
        fp = _ENDO / ref_file
        if fp.is_file():
            ref_sha = _sha256_file(fp)
    return {
        "file": str(p),
        "sha256": _sha256_file(p),
        "task_id": raw.get("task_id"),
        "reference_path": {
            "file": ref_file,
            "sha256_recorded": rp.get("sha256"),
            "sha256_actual": ref_sha,
            "units": rp.get("units"),
            "length_mm": rp.get("length_mm"),
            "start_mm": rp.get("start_mm"),
            "end_mm": rp.get("end_mm"),
            "goal_mm": rp.get("goal_mm"),
            "sha_matches": (None if ref_sha is None or rp.get("sha256") is None
                            else ref_sha == rp.get("sha256")),
        },
        "arrival": raw.get("arrival"),
        "budget": raw.get("budget"),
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
    out.mkdir(parents=True, exist_ok=True)
    manifest_path = Path(args.write_manifest) if args.write_manifest else None
    manifest: Optional[Dict[str, Any]] = None
    scene = None
    cfg: Optional[Dict[str, Any]] = None

    def _write(**updates):
        nonlocal manifest
        if manifest is None:
            return
        manifest.update(updates)
        write_run_manifest(manifest_path, manifest)

    try:
        task = _task_info(args.task_json) if args.task_json else None
        manifest = _build_manifest(args, None, task, "initializing", None,
                                   {"result_paths": {"outdir": str(out)}})
        _write()
        if task is not None:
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
                                       "resolved_config": str(out / "resolved_config.json")}})
        try:
            device_actual = describe_research_devices(cfg)
            manifest["device_actual"] = device_actual
        except Exception as exc:  # noqa: BLE001
            manifest["device_actual_error"] = f"{type(exc).__name__}: {exc}"
        manifest["research_config_summary"] = research_config_summary(cfg)
        _write()

        print(json.dumps(manifest["research_config_summary"],
                         ensure_ascii=False, indent=1))
        print(f"[config] {out / 'resolved_config.json'}")

        if args.build_scene:
            if not args.confirm_physics:
                _write(status="failed", stop_reason="refused_without_confirm_physics",
                       success=False)
                print("拒绝构建真实 SOFA 场景：需要显式 --confirm-physics。",
                      file=sys.stderr)
                return 3
            scene = build_research_scene(cfg, seed=args.seed)
            init = _initial_state(scene)
            manifest["scene_meta"] = scene.meta
            manifest["initial_state"] = init
            manifest["initial_rotation"] = init["initial_rotations_rad"]
            _write(status="scene_built", stop_reason=None, success=None,
                   safety_stopped=False, initial_state=init,
                   initial_rotation=init["initial_rotations_rad"])

            trace = []
            if args.steps > 0:
                import numpy as np
                action = np.zeros((len(scene.devices), 2), float)
                for i in range(int(args.steps)):
                    scene.sim.step(action, cfg["action"]["duration_requested_s"])
                    last = (scene.sim._safety_trace[-1]
                            if scene.sim._safety_trace else {})
                    trace.append({
                        "i": i,
                        "xtips_mm": [float(x) for x in
                                     scene.sim._instruments_combined
                                     .m_ircontroller.xtip.value],
                        "safety_ok": bool(last.get("ok", False)),
                        "min_surface_gap": last.get("min_surface_gap"),
                        "safety_stopped": bool(scene.sim._safety_stopped),
                    })
                    if scene.sim._safety_stopped:
                        break
                manifest["step_trace"] = trace
            latched = bool(scene.sim._safety_stopped)
            _write(status="ok",
                   stop_reason=("safety_latch" if latched
                                else ("steps_completed" if args.steps > 0
                                      else "scene_built")),
                   success=None, safety_stopped=latched)
            print(f"[scene] built; steps={len(trace)} latched={latched}")
        else:
            manifest["result_paths"]["resolved_config"] = str(
                out / "resolved_config.json")
            _write(status="ok", stop_reason="config_only", success=None,
                   safety_stopped=None)
            print("[info] 未构建物理场景（离线配置入口）。")
        return 0
    except Exception as exc:  # noqa: BLE001
        tb = traceback.format_exc()
        print(f"[error] {type(exc).__name__}: {exc}", file=sys.stderr)
        print(tb, file=sys.stderr)
        if manifest_path is not None:
            if manifest is None:
                manifest = _build_manifest(args, cfg, None, "failed",
                                           f"exception:{type(exc).__name__}",
                                           {"success": False})
            _write(status="failed",
                   stop_reason=f"exception:{type(exc).__name__}",
                   success=False,
                   error={"type": type(exc).__name__, "message": str(exc),
                          "traceback_tail": tb[-4000:]})
        return 4
    finally:
        if scene is not None:
            try:
                scene.sim.close()
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
