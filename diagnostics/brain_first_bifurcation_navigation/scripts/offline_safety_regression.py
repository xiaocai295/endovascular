"""已保存构型的离线安全检查回归（对比上一轮实现与本轮严格实现）。

目的：
1. 用上一轮保存的 25/40/55/63 mm 检查点（真实 DOF / 碰撞点 / 半径 / 材料坐标）
   在**不推进物理**的前提下重建同一 xtip 下的 BeamInterpolation 梁表；
2. 用完全相同的输入分别运行旧的安全实现与本轮严格实现，比较：
   - 最小球间隙、最小连续间隙、检查段数/采样点数；
   - 预筛严格化与严格局部弧长余量带来的差异（含不同细分步长）；
   - 单次检查耗时（性能回归）。
"""
from __future__ import annotations

import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parent
_ENDO = _ROOT.parents[2]
_CAND = _ROOT / "candidate_env"
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench", _CAND):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from scene import build_scene                      # noqa: E402
import vessel_safety_v2 as new_safety              # noqa: E402


def _load_old():
    path = _ROOT / "src_snapshot" / "vessel_safety_v2.py"
    spec = importlib.util.spec_from_file_location("old_vessel_safety", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _set_xtips_and_refresh(sim, xtips, rotations):
    ctrl = sim._instruments_combined.m_ircontroller
    ctrl.xtip.value = [float(x) for x in xtips]
    ctrl.rotationInstrument.value = [float(x) for x in rotations]
    kin = sim._kinematics
    info = {"animate_dt": None, "error": None, "table_ok": False}
    for dt in (0.0, 1e-12, 1e-9):
        try:
            sim._sofa.Simulation.animate(sim.root, dt)
            kin.refresh()
            info["animate_dt"] = dt
            break
        except Exception as exc:
            info["error"] = f"dt={dt}: {type(exc).__name__}: {exc}"
    t = kin.tables[0]
    if t.n_beams > 0 and abs(float(t.curv_abs[-1, 1]) - float(xtips[0])) < 1e-3:
        info["table_ok"] = True
    else:
        info["table_tip_coord"] = (float(t.curv_abs[-1, 1]) if t.n_beams else None)
        info["xtip"] = float(xtips[0])
    return kin, info


def main():
    npz = np.load(_ROOT / "results/main_R1R2/run_R1R2.npz")
    keys = [k for k in npz.files if k.startswith("cp_arc_") and k.endswith("_dofs")]
    keys = sorted({k[len("cp_"):-len("_dofs")] for k in keys},
                  key=lambda s: float(s.split("_")[1].replace("mm", "")))
    print("checkpoints:", keys)

    built = build_scene("simplified_research_v1", "simplified_sphere_line_v1",
                        wire_only=True, seed=0, safety_step_mm=0.02)
    sim = built.sim
    safety = built.safety
    old_mod = _load_old()
    old_safety = old_mod.VesselSafetyV2(sim._mesh_path, tol=0.02,
                                        require_curve_bound=True)
    profiles = sim._radius_profiles

    out = {"checkpoints": {}, "note": "离线重建梁表，不推进物理"}
    for key in keys:
        xtips = np.asarray(npz[f"cp_{key}_xtips"], float)
        rot = np.asarray(npz[f"cp_{key}_rotations"], float)
        kin, info = _set_xtips_and_refresh(sim, xtips, rot)
        dofs = np.asarray(npz[f"cp_{key}_dofs"], float)
        coll = np.asarray(npz[f"cp_{key}_coll"], float)
        radii = np.asarray(npz[f"cp_{key}_radii"], float)
        active = np.asarray(npz[f"cp_{key}_active"], bool)
        xpl = np.asarray(npz[f"cp_{key}_xpl"], float)
        ids = np.asarray(npz[f"cp_{key}_ids"], int)
        mapping = {"activated": active, "xPointList": xpl, "idInstrument": ids}
        # 与运行时一致：子步开始时缓存 Bezier 控制点（离线回归必须同样建立缓存）
        try:
            kin.begin_substep(dofs)
            rec_cache = "ok"
        except Exception as exc:
            rec_cache = f"{type(exc).__name__}: {exc}"
        ctx = {"profiles": profiles, "dofs": dofs, "kinematics": kin}

        rec = {"rebuild": info, "cache": rec_cache, "n_active": int(active.sum()),
               "n_beams": int(kin.tables[0].n_beams),
               "curv_last": (kin.tables[0].curv_abs[-2:].tolist()
                             if kin.tables[0].n_beams else None)}
        for step_mm in (0.04, 0.02, 0.012):
            safety.step_mm = float(step_mm)
            t0 = time.time()
            i_new = safety(coll, radii, xtips, mapping, ctx)
            rec[f"new_step_{step_mm}"] = {
                "min_sphere_gap": i_new.get("min_surface_gap"),
                "min_capsule_gap": (i_new.get("capsule_check") or {}).get("min_gap"),
                "old_slack": (i_new.get("capsule_check") or {}).get("min_gap_old_slack"),
                "near_segments": i_new.get("near_wall_segments"),
                "segments": (i_new.get("capsule_check") or {}).get("segment_total"),
                "n_samples": (i_new.get("capsule_check") or {}).get("n_samples"),
                "stretch": (i_new.get("capsule_check") or {}).get("curve_stretch"),
                "max_slack": (i_new.get("capsule_check") or {}).get("max_slack_mm"),
                "ok": i_new.get("ok"), "reason": i_new.get("reason"),
                "time_s": time.time() - t0,
            }
        t0 = time.time()
        i_old = old_safety(coll, radii, xtips, mapping, ctx)
        rec["old_impl"] = {
            "min_sphere_gap": i_old.get("min_surface_gap"),
            "min_capsule_gap": (i_old.get("capsule_check") or {}).get("min_gap"),
            "n_samples": (i_old.get("capsule_check") or {}).get("n_samples"),
            "ok": i_old.get("ok"), "reason": i_old.get("reason"),
            "time_s": time.time() - t0,
        }
        out["checkpoints"][key] = rec
        print(f"\n[{key}] beams={rec['n_beams']} active={rec['n_active']} "
              f"cache={rec_cache} rebuild={info}")
        for k, v in rec.items():
            if isinstance(v, dict) and "min_capsule_gap" in v:
                print(f"  {k:16s} sphere={v['min_sphere_gap']:.5f} "
                      f"cap={v['min_capsule_gap']} old_slack={v.get('old_slack')} "
                      f"near={v.get('near_segments')}/{v.get('segments')} "
                      f"samples={v.get('n_samples')} slack={v.get('max_slack')} "
                      f"stretch={v.get('stretch')} ok={v['ok']} "
                      f"t={v['time_s']:.3f}s")

    (_ROOT / "results/round2_bifurcation/offline_safety_regression.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    sim.close()
    print("\nwritten offline_safety_regression.json")


if __name__ == "__main__":
    main()
