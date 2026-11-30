"""v3 前置探针：冷启动可重复性 + LCP 求解信息可得性 + 前 4 步逐位对照 runC。

只读：不写任何历史结果，仅在 v3 目录输出 probe_repro.json。
"""
from __future__ import annotations

import json
import math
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

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
V2 = ENDO / "diagnostics/long_range_dual_nav_v2"
for p in (CAND, ENDO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import scene as _scene  # noqa: E402
from scene import build_scene  # noqa: E402
from reference_path import PathTracker, load_path  # noqa: E402

DURATION = 1.0 / 7.5


def apply_tip_B():
    orig = _scene.resolve_devices

    def _patched(profile, _o=orig):
        d = _o(profile)
        g = d["micro_guidewire"]
        g["tip_radius"] = 1.0
        g["tip_angle_rad"] = math.radians(72.0)
        g["tip_length"] = g["tip_radius"] * g["tip_angle_rad"]
        g["straight_tip_length"] = g["tip_length"]
        return d

    _scene.resolve_devices = _patched


def main():
    out = {}
    t0 = time.time()
    apply_tip_B()
    scene = build_scene("simplified_research_v1", "simplified_sphere_line_v1",
                        wire_only=False, seed=0, tol_mm=0.02, safety_step_mm=0.02)
    sim = scene.sim
    out["build_s"] = time.time() - t0
    snap = sim._mapping_snapshots[-1]
    out["initial_xtips_mm"] = np.asarray(snap["xtips"], float).tolist()
    out["initial_rotations_rad"] = np.asarray(sim._rotations, float).tolist()
    out["initial_tips"] = sim.instrument_tips()
    out["n_collision_points"] = int(len(np.asarray(snap["coll"], float)))
    out["runC_initial_rotations_rad"] = [4.002148315014479, 1.6951199159934145]

    # ---- LCP 求解信息可得性 ----
    lcp = sim._lcp
    lcp_probe = {}
    for name in ("iterations", "toleranceThreshold", "maxIterations", "mu"):
        try:
            v = getattr(lcp, name)
            lcp_probe[name] = {"exists": True, "value": v.value if hasattr(v, "value") else v}
        except Exception as exc:
            lcp_probe[name] = {"exists": False, "error": f"{type(exc).__name__}: {exc}"}
    try:
        lcp_probe["python_attrs"] = [a for a in dir(lcp) if not a.startswith("_")][:40]
    except Exception:
        pass
    out["lcp_probe_initial"] = lcp_probe

    # ---- 前 4 步逐位对照 runC ----
    ref = load_path("brain_branch_131")
    tracker = PathTracker(ref, window_mm=4.0)
    tracker.reset(0)
    runC = json.loads((V2 / "runC/run_nav.json").read_text())
    recs = {int(r["step"]): r for r in runC["records"] if int(r["step"]) >= 0}
    acts = [[7.0, 0.0], [0.0, 0.0]]
    steps = []
    tips = sim.instrument_tips()
    proj = tracker.project_continuous(np.asarray(tips[0]["tip_pos_mm"], float))
    steps.append({"step": 0, "arc_mm": proj["arc_mm"],
                  "runC_arc_mm": recs[0]["arc_mm"],
                  "d_arc_mm": proj["arc_mm"] - recs[0]["arc_mm"],
                  "tip": tips[0]["tip_pos_mm"], "runC_tip": recs[0]["tip_pos_mm"]})
    for k in (1, 2, 3):
        tw = time.time()
        sim.step(np.asarray(acts, float), DURATION)
        wall = time.time() - tw
        tips = sim.instrument_tips()
        proj = tracker.project_continuous(np.asarray(tips[0]["tip_pos_mm"], float))
        d_tip = float(np.linalg.norm(np.asarray(tips[0]["tip_pos_mm"], float)
                                     - np.asarray(recs[k]["tip_pos_mm"], float)))
        steps.append({"step": k, "arc_mm": proj["arc_mm"],
                      "runC_arc_mm": recs[k]["arc_mm"],
                      "d_arc_mm": proj["arc_mm"] - recs[k]["arc_mm"],
                      "d_tip_mm": d_tip, "wall_s": wall,
                      "gap": sim._safety_trace[-1].get("min_surface_gap"),
                      "tip": tips[0]["tip_pos_mm"],
                      "runC_tip": recs[k]["tip_pos_mm"]})
    out["first_steps_vs_runC"] = steps
    # LCP 求解后可得性
    lcp_after = {}
    for name in ("iterations", "toleranceThreshold"):
        try:
            v = getattr(lcp, name)
            lcp_after[name] = v.value if hasattr(v, "value") else v
        except Exception as exc:
            lcp_after[name] = f"unavailable: {type(exc).__name__}"
    out["lcp_probe_after_steps"] = lcp_after
    # 安全轨迹字段
    st = sim._safety_trace[-1]
    out["safety_trace_keys"] = sorted(st.keys())
    out["capsule_keys"] = sorted((st.get("capsule_check") or {}).keys())
    out["last_capsule"] = {k: (st.get("capsule_check") or {}).get(k)
                           for k in ("min_gap", "max_slack_mm", "curve_stretch",
                                     "n_segments_checked", "n_samples")}
    # 局部屈曲诊断可得性
    try:
        dofs = np.array(sim._instruments_combined.DOFs.position.value, float)
        wb = sim._kinematics.worst_beam_stretch(0, dofs)
        out["worst_beam_stretch_wire"] = {
            k: wb[k] for k in ("beam", "stretch", "curv_abs_mm", "rest_length_mm",
                               "control_polygon_mm", "polyline_arc_mm")
            if k in wb} if wb else None
    except Exception as exc:
        out["worst_beam_stretch_wire"] = f"unavailable: {type(exc).__name__}: {exc}"
    out["total_s"] = time.time() - t0
    (HERE / "probe_repro.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: out[k] for k in ("initial_rotations_rad",
                                          "runC_initial_rotations_rad",
                                          "first_steps_vs_runC", "lcp_probe_initial",
                                          "lcp_probe_after_steps", "last_capsule",
                                          "worst_beam_stretch_wire", "total_s")},
                     ensure_ascii=False, indent=1)[:6000])
    try:
        sim.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
