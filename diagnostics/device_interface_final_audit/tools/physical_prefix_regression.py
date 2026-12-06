"""branch_137 v3/D2 成功前缀的真实 SOFA 回归（仅前缀，不重跑长程）。

原则：
- 使用历史 task_used.json、actions.csv、preflight.json 与 run_nav.json；
- 使用当前显式研究配置（B 型 + VesselSafetyV4），不启用任何历史 monkey patch；
- 不重新搜索控制参数、不修改初始相位、不放宽判据；
- 容差在运行前固定（见常量），运行后不得修改；
- 任何安全锁存立即停止并记录。

用法：
    source activate.sh
    DISPLAY=:99 python physical_prefix_regression.py --steps 10
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path
from typing import Any, Dict, List

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

HERE = Path(__file__).resolve().parent
AUDIT = HERE.parent
ROOT = AUDIT.parents[1]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
MPD = ROOT / "diagnostics/multi_path_long_range_validation_v1"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT, CAND, MPD,
           ROOT / "diagnostics/long_range_dual_nav_v3"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# ---- 运行前固定的容差（不得在运行后放宽）----
XTIPS_TOL_MM = 1e-6
TIP_POS_TOL_MM = 1e-3
TANGENT_TOL = 1e-3
ARC_TOL_MM = 1e-3
LATERAL_TOL_MM = 1e-3
INITIAL_ROT_TOL_RAD = 1e-12
SAFETY_GAP_TOL_MM = 1e-3


def _load_json(p: Path) -> Any:
    return json.loads(p.read_text(encoding="utf-8"))


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _atomic_write(p: Path, obj: Any) -> None:
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, p)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", default=str(
        ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal"))
    ap.add_argument("--steps", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-step-s", type=float, default=180.0)
    ap.add_argument("--max-total-min", type=float, default=25.0)
    ap.add_argument("--out", default=str(AUDIT / "PHYSICAL_PREFIX_RESULT.json"))
    args = ap.parse_args(argv)

    run_dir = Path(args.run_dir)
    result: Dict[str, Any] = {
        "schema": "physical_prefix_regression_v1",
        "run_dir": str(run_dir),
        "steps_requested": int(args.steps),
        "seed": int(args.seed),
        "tolerances": {
            "xtips_mm": XTIPS_TOL_MM, "tip_pos_mm": TIP_POS_TOL_MM,
            "tangent": TANGENT_TOL, "arc_mm": ARC_TOL_MM,
            "lateral_mm": LATERAL_TOL_MM,
            "initial_rotation_rad": INITIAL_ROT_TOL_RAD,
            "safety_gap_mm": SAFETY_GAP_TOL_MM,
        },
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "status": "initializing",
        "error": None,
        "steps": [],
        "pass": 0, "fail": 0,
    }
    out = Path(args.out)
    scene = None
    t0 = time.time()
    try:
        pre = _load_json(run_dir / "preflight.json")
        task = _load_json(run_dir / "task_used.json")
        nav = _load_json(run_dir / "run_nav.json")
        result["artifact_hashes"] = {
            "preflight.json": sha(run_dir / "preflight.json"),
            "task_used.json": sha(run_dir / "task_used.json"),
            "run_nav.json": sha(run_dir / "run_nav.json"),
            "actions.csv": sha(run_dir / "actions.csv"),
        }
        records = {int(r["step"]): r for r in nav["records"]}
        with open(run_dir / "actions.csv", encoding="utf-8") as f:
            import csv
            actions = list(csv.DictReader(f))

        from research_config import (describe_research_devices,
                                     resolve_research_config,
                                     research_config_summary)
        import research_config as RC
        cfg = resolve_research_config(seed=args.seed)
        result["resolved_config_summary"] = research_config_summary(cfg)
        result["device_actual"] = describe_research_devices(cfg)

        t_build = time.time()
        scene = RC.build_research_scene(cfg, seed=args.seed)
        result["build_s"] = round(time.time() - t_build, 2)
        sim = scene.sim
        ctrl = sim._instruments_combined.m_ircontroller
        xtips0 = [float(x) for x in ctrl.xtip.value]
        rots0 = [float(x) for x in ctrl.rotationInstrument.value]
        tips0 = sim.instrument_tips()
        result["initial"] = {
            "xtips_mm": xtips0, "rotations_rad": rots0,
            "tip_pos_mm": [t["tip_pos_mm"] for t in tips0],
            "expected": {
                "xtips_mm": pre["initial_xtips_mm"],
                "rotations_rad": pre["initial_rotations_rad"],
                "tip_pos_mm": [t["tip_pos_mm"] for t in pre["initial_tips"]],
            },
            "safety": getattr(sim, "_initial_safety_info", None),
        }
        init_ok = (
            max(abs(a - b) for a, b in zip(xtips0, pre["initial_xtips_mm"])) <= XTIPS_TOL_MM
            and max(abs(a - b) for a, b in zip(rots0, pre["initial_rotations_rad"]))
            <= INITIAL_ROT_TOL_RAD
            and max(float(np.linalg.norm(
                np.asarray(a, float) - np.asarray(b, float)))
                for a, b in zip(result["initial"]["tip_pos_mm"],
                                result["initial"]["expected"]["tip_pos_mm"]))
            <= TIP_POS_TOL_MM)
        result["initial"]["match"] = bool(init_ok)
        result["pass" if init_ok else "fail"] += 1
        if not init_ok:
            raise RuntimeError("initial_state_mismatch")

        # 参考路径投影（与历史 runner 相同实现）
        import runner_mp as R
        from reference_path import PathTracker
        ref = R.load_reference(task)
        # 与 runner_mp 一致：导丝/导管各自一个连续投影 tracker；
        # 不能共用，否则第二个器械会把第一个的窗口状态重置。
        tracker_w = PathTracker(ref, window_mm=4.0)
        tracker_c = PathTracker(ref, window_mm=4.0)
        tracker_w.reset(0)
        tracker_c.reset(0)
        result["reference_path"] = {
            "file": task["reference_path"]["file"],
            "sha256": task["reference_path"]["sha256"],
            "length_mm": ref.length,
        }

        # actions.csv 第 0 行为 switch_nav（无动作），从 step=1 开始回放
        todo = [r for r in actions if str(r.get("v_w_cmd", "")).strip() != ""]
        todo = todo[: int(args.steps)]
        result["steps_requested"] = len(todo)
        result["status"] = "running"
        _atomic_write(out, result)

        for row in todo:
            step = int(row["step"])
            action = np.array([
                [float(row["v_w_cmd"]), float(row["w_w_cmd"] or 0.0)],
                [float(row["v_c_cmd"] or 0.0), float(row["w_c_cmd"] or 0.0)],
            ], float)
            rec = records.get(step)
            if rec is None:
                raise RuntimeError(f"run_nav 缺少 step={step} 记录")
            ts = time.time()
            sim.step(action, cfg["action"]["duration_requested_s"])
            wall = time.time() - ts
            xt = [float(x) for x in ctrl.xtip.value]
            rots = [float(x) for x in ctrl.rotationInstrument.value]
            tips = sim.instrument_tips()
            tip_pos = [t["tip_pos_mm"] for t in tips]
            tip_tan = [t["tip_tangent"] for t in tips]
            # 历史 run_nav 的 tip_pos_mm/tip_tangent 只记录导丝，
            # 导管在 cath_tip_pos_mm/cath_tip_tangent；必须按器械逐项比较。
            exp_pos = [rec["tip_pos_mm"], rec.get("cath_tip_pos_mm")]
            exp_tan = [rec["tip_tangent"], rec.get("cath_tip_tangent")]
            projs = [
                tracker_w.project_continuous(np.asarray(tip_pos[0], float)),
                tracker_c.project_continuous(np.asarray(tip_pos[1], float)),
            ]
            last_safety = sim._safety_trace[-1] if sim._safety_trace else {}
            d = {
                "step": step,
                "wall_s": round(wall, 2),
                "action": action.tolist(),
                "xtips_mm": xt,
                "expected_xtips_mm": [float(x) for x in rec["xtips_mm"]],
                "xtips_abs_diff_mm": [abs(a - b) for a, b in
                                      zip(xt, [float(x) for x in rec["xtips_mm"]])],
                "rotations_rad": rots,
                "expected_rotations_rad": [float(x) for x in rec["rotations_rad"]],
                "tip_pos_mm": tip_pos,
                "expected_tip_pos_mm": exp_pos,
                "tip_pos_diff_mm": [
                    (None if b is None else
                     float(np.linalg.norm(np.asarray(a, float)
                                          - np.asarray(b, float))))
                    for a, b in zip(tip_pos, exp_pos)],
                "tip_tangent": tip_tan,
                "expected_tip_tangent": exp_tan,
                "tangent_abs_diff": [
                    (None if b is None else
                     float(np.max(np.abs(np.asarray(a, float)
                                         - np.asarray(b, float)))))
                    for a, b in zip(tip_tan, exp_tan)],
                "arc_mm": [float(p["arc_mm"]) for p in projs],
                "expected_arc_mm": [float(rec["arc_mm"]), float(rec["cath_arc_mm"])],
                "lateral_mm": [float(p["lateral_mm"]) for p in projs],
                "expected_lateral_mm": [float(rec["lateral_mm"]),
                                        float(rec["cath_lateral_mm"])],
                "safety_ok": bool(last_safety.get("ok", False)),
                "min_surface_gap_mm": last_safety.get("min_surface_gap"),
                "expected_min_surface_gap_mm": (rec.get("safety") or {}).get(
                    "min_surface_gap"),
                "safety_stopped": bool(sim._safety_stopped),
            }
            def _max_known(vals):
                known = [float(v) for v in vals if v is not None]
                return max(known) if known else 0.0

            step_ok = (
                max(d["xtips_abs_diff_mm"]) <= XTIPS_TOL_MM
                and max(abs(a - b) for a, b in zip(d["rotations_rad"],
                                                   d["expected_rotations_rad"]))
                <= INITIAL_ROT_TOL_RAD
                and _max_known(d["tip_pos_diff_mm"]) <= TIP_POS_TOL_MM
                and _max_known(d["tangent_abs_diff"]) <= TANGENT_TOL
                and max(abs(a - b) for a, b in zip(d["arc_mm"], d["expected_arc_mm"]))
                <= ARC_TOL_MM
                and max(abs(a - b) for a, b in zip(d["lateral_mm"],
                                                   d["expected_lateral_mm"]))
                <= LATERAL_TOL_MM
                and (d["expected_min_surface_gap_mm"] is None
                     or abs(float(d["min_surface_gap_mm"])
                            - float(d["expected_min_surface_gap_mm"]))
                     <= SAFETY_GAP_TOL_MM)
            )
            d["match"] = bool(step_ok)
            result["pass" if step_ok else "fail"] += 1
            result["steps"].append(d)
            print(f"[step {step:03d}] xtip_diff={max(d['xtips_abs_diff_mm']):.2e} "
                  f"tip_diff={max(d['tip_pos_diff_mm']):.2e} "
                  f"arc_diff={max(abs(a-b) for a,b in zip(d['arc_mm'], d['expected_arc_mm'])):.2e} "
                  f"match={step_ok} wall={wall:.1f}s", flush=True)
            _atomic_write(out, result)
            if sim._safety_stopped:
                result["stop_reason"] = "safety_latch"
                break
            if wall > args.max_step_s:
                result["stop_reason"] = "step_timeout"
                result["fail"] += 1
                break
            if time.time() - t0 > args.max_total_min * 60.0:
                result["stop_reason"] = "total_budget"
                result["fail"] += 1
                break
        if "stop_reason" not in result:
            result["stop_reason"] = "steps_completed"
        result["status"] = "ok" if result["fail"] == 0 else "failed"
        return 0 if result["fail"] == 0 else 1
    except Exception as exc:  # noqa: BLE001
        import traceback
        result["status"] = "failed"
        result["error"] = {"type": type(exc).__name__, "message": str(exc),
                           "traceback_tail": traceback.format_exc()[-4000:]}
        result["fail"] += 1
        print(f"[error] {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    finally:
        result["finished_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        result["total_s"] = round(time.time() - t0, 1)
        _atomic_write(out, result)
        if scene is not None:
            try:
                scene.sim.close()
            except Exception:
                pass
        print(f"[out] {out}")


if __name__ == "__main__":
    raise SystemExit(main())
