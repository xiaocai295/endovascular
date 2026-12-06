"""真实物理基础动作能力测试（统一入口）。

用途
----
在真实 SOFA 场景中执行一段脚本化动作，记录：
指令、实际材料位移、真实尖端位移、弧长进度、安全间隙、子步数与安全状态。

区分四类结果：
- response_ok：材料与尖端均按预期响应；
- no_material_response：指令已下发但材料位移≈0（动作未正确传递）；
- material_moved_tip_blocked：材料前进但尖端位移很小（机械受阻）；
- safety_or_sim_error：安全锁存/仿真异常（直接停止）。

本工具不修改控制器、不写 DOF、不搬尖端。
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
UNIFIED = HERE.parent
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT, CAND, UNIFIED,
           ROOT / "diagnostics/long_range_dual_nav_v3"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from interface import DURATION, validate_action  # noqa: E402
from research_config import (  # noqa: E402
    build_research_scene, research_config_summary, resolve_research_config,
)

DEFAULT_SCRIPT = [
    {"name": "zero_hold", "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 2},
    {"name": "wire_push", "v_w": 3.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 3},
    {"name": "wire_retract", "v_w": -2.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 2},
    {"name": "wire_roll_pos", "v_w": 0.0, "w_w": 2.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 2},
    {"name": "wire_roll_neg", "v_w": 0.0, "w_w": -2.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 2},
    {"name": "cath_push", "v_w": 0.0, "w_w": 0.0, "v_c": 10.0, "w_c": 0.0,
     "steps": 2},
    {"name": "both_push", "v_w": 3.0, "w_w": 0.0, "v_c": 10.0, "w_c": 0.0,
     "steps": 2},
    {"name": "both_retract", "v_w": -2.0, "w_w": 0.0, "v_c": -10.0, "w_c": 0.0,
     "steps": 2},
    {"name": "repush", "v_w": 3.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 3},
]


def _load_script(path):
    if path is None:
        return DEFAULT_SCRIPT
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(d, list) or not d:
        raise ValueError("script 必须是非空列表")
    return d


def _state(sim, task, trackers):
    tips = sim.instrument_tips()
    xt = np.asarray(sim._inserted_lengths, float)
    rots = np.asarray(sim._rotations, float)
    projs = [tr.project_continuous(np.asarray(t["tip_pos_mm"], float))
             for tr, t in zip(trackers, tips)]
    last = sim._safety_trace[-1] if sim._safety_trace else {}
    return {
        "tips": tips,
        "xtips_mm": xt.tolist(),
        "rotations_rad": rots.tolist(),
        "tip_pos_mm": [t["tip_pos_mm"] for t in tips],
        "arc_mm": [float(p["arc_mm"]) for p in projs],
        "lateral_mm": [float(p["lateral_mm"]) for p in projs],
        "safety_ok": bool(last.get("ok", False)),
        "min_surface_gap_mm": last.get("min_surface_gap"),
        "safety_stopped": bool(sim._safety_stopped),
        "simulation_error": bool(getattr(sim, "simulation_error", False)),
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", default=str(
        UNIFIED / "tasks/task_branch_137.json"))
    ap.add_argument("--outdir", default=str(
        UNIFIED / "results/action_capability_entry"))
    ap.add_argument("--script", default=None)
    ap.add_argument("--prefix-actions", default=None,
                    help="可选：先连续回放的历史 actions.csv 前缀")
    ap.add_argument("--prefix-steps", type=int, default=0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-total-s", type=float, default=1500.0)
    args = ap.parse_args(argv)

    out = Path(args.outdir)
    out.mkdir(parents=True, exist_ok=True)
    cfg = resolve_research_config(seed=args.seed, verify_assets=True)
    scene = build_research_scene(cfg, seed=args.seed)
    sim = scene.sim
    from reference_path import PathTracker
    task = json.loads(Path(args.task).read_text(encoding="utf-8"))
    ref_rel = task["reference_path"]["file"]
    ref = np.load(ROOT / ref_rel).astype(float)
    if task["reference_path"].get("units") == "m":
        ref *= 1000.0
    from reference_path import Polyline, _arc_lengths, _curvature, _tangents
    s = _arc_lengths(ref)
    line = Polyline(task["reference_path"].get("branch", ""), ref, s,
                    _tangents(ref), _curvature(ref, s))
    trackers = [PathTracker(line, window_mm=4.0) for _ in range(2)]
    for tr in trackers:
        tr.reset(0)

    rows = []
    segments = []
    t0 = time.time()
    status = "ok"
    stop_reason = "script_completed"
    try:
        # 1) 可选历史前缀（连续真实执行，不写状态）
        prefix_rows = []
        if args.prefix_actions and args.prefix_steps > 0:
            with open(args.prefix_actions, encoding="utf-8") as f:
                data = [r for r in csv.DictReader(f)
                        if str(r.get("v_w_cmd", "")).strip() != ""]
            for row in data[: int(args.prefix_steps)]:
                a = validate_action(np.array([
                    [float(row["v_w_cmd"]), float(row.get("w_w_cmd") or 0.0)],
                    [float(row.get("v_c_cmd") or 0.0),
                     float(row.get("w_c_cmd") or 0.0)]]), DURATION)
                before = _state(sim, task, trackers)
                sim.step(a, DURATION)
                after = _state(sim, task, trackers)
                prefix_rows.append({
                    "step": int(row["step"]), "action": a.tolist(),
                    "before": before, "after": after})
                if after["safety_stopped"] or after["simulation_error"]:
                    status = "safety_stop"
                    stop_reason = "prefix_safety_stop"
                    break
            segments.append({"name": "historical_prefix",
                             "n_steps": len(prefix_rows)})

        # 2) 脚本动作
        for seg in (_load_script(args.script) if status == "ok" else []):
            if seg["name"].startswith("prefix"):
                continue
            before = _state(sim, task, trackers)
            n_sub_before = len(sim._safety_trace)
            n = 0
            for _ in range(int(seg["steps"])):
                a = validate_action(np.array([
                    [float(seg.get("v_w", 0.0)), float(seg.get("w_w", 0.0))],
                    [float(seg.get("v_c", 0.0)), float(seg.get("w_c", 0.0))]],
                    float), DURATION)
                sim.step(a, DURATION)
                n += 1
                cur = _state(sim, task, trackers)
                rows.append({"segment": seg["name"], "action": a.tolist(),
                             "state": cur})
                if cur["safety_stopped"] or cur["simulation_error"]:
                    status = ("safety_stop" if cur["safety_stopped"]
                              else "simulation_error")
                    stop_reason = ("safety_latch" if cur["safety_stopped"]
                                   else "simulation_error")
                    break
                if time.time() - t0 > args.max_total_s:
                    status, stop_reason = "limit", "max_total_s"
                    break
            after = _state(sim, task, trackers)
            trace = sim._safety_trace[n_sub_before:]
            d_mat = [float(after["xtips_mm"][i] - before["xtips_mm"][i])
                     for i in range(2)]
            d_tip = [float(np.linalg.norm(
                np.asarray(after["tip_pos_mm"][i], float)
                - np.asarray(before["tip_pos_mm"][i], float)))
                for i in range(2)]
            d_arc = [float(after["arc_mm"][i] - before["arc_mm"][i])
                     for i in range(2)]
            cmd = [float(seg.get("v_w", 0.0)), float(seg.get("v_c", 0.0))]
            if status != "ok":
                cls = "safety_or_sim_error"
            elif abs(cmd[0]) > 0.5 and abs(d_mat[0]) < 1e-6:
                cls = "no_material_response"
            elif abs(cmd[0]) > 0.5 and d_tip[0] < 0.01:
                cls = "material_moved_tip_blocked"
            else:
                cls = "response_ok"
            segments.append({
                "name": seg["name"], "n_steps": n, "command": cmd,
                "material_delta_mm": d_mat, "tip_delta_mm": d_tip,
                "arc_delta_mm": d_arc,
                "n_substeps": len(trace),
                "all_substeps_safe": bool(trace) and all(
                    bool(x.get("ok", False)) for x in trace),
                "min_surface_gap_mm": after["min_surface_gap_mm"],
                "classification": cls,
            })
            if status != "ok":
                break
    except Exception as exc:  # noqa: BLE001
        import traceback
        status = "exception"
        stop_reason = f"{type(exc).__name__}: {exc}"
        (out / "traceback.txt").write_text(traceback.format_exc(),
                                           encoding="utf-8")
    finally:
        try:
            sim.close()
        except Exception:  # noqa: BLE001
            pass

    result = {
        "schema": "action_capability_v1",
        "task_id": task.get("task_id"),
        "seed": int(args.seed),
        "config_summary": research_config_summary(cfg),
        "fingerprints": {k: cfg.get(k) for k in (
            "config_hash", "physical_config_hash", "implementation_hash")},
        "status": status,
        "stop_reason": stop_reason,
        "total_s": round(time.time() - t0, 1),
        "n_control_steps": len(rows) + sum(
            s["n_steps"] for s in segments if s["name"] == "historical_prefix"),
        "n_substeps": len(sim._safety_trace) if "sim" in dir() else None,
        "segments": segments,
        "rows": rows,
    }
    (out / "action_capability.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=1, default=float),
        encoding="utf-8")
    print(json.dumps({"status": status, "stop": stop_reason,
                      "steps": result["n_control_steps"],
                      "segments": [(s["name"], s.get("classification"),
                                    s.get("material_delta_mm"),
                                    s.get("tip_delta_mm"))
                                   for s in segments]},
                     ensure_ascii=False, default=float))
    return 0 if status == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
