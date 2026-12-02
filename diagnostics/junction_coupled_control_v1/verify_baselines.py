"""核查两条历史成功基线的原始记录（不引用报告，只读 run 产物）。

- v5 `branch_131`：diagnostics/long_range_dual_nav_v5/run_goal
- 多路径 C `branch_75`：diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75

输出 `baseline_verification.json`：到达判据、真实尖端坐标、目标支归属、分叉通过、
全子步安全、精化、采样预算、实际生效物理与器械配置、连续构型末端状态。
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
CASES = {
    "v5_branch_131": HERE.parent / "long_range_dual_nav_v5/run_goal",
    "C_branch_75": HERE.parent / "multi_path_long_range_validation_v1/runs/C_branch_75",
}


def safety(path: Path):
    gaps, caps, ok, refined, rpass = [], [], 0, 0, 0
    with open(path, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            ok += 1
            if r["ok"] != "True":
                ok = ok  # 计数在下面单独处理
            try:
                if r["min_surface_gap"] not in ("", "None", "nan"):
                    gaps.append(float(r["min_surface_gap"]))
                if r["capsule_min_gap"] not in ("", "None", "nan"):
                    caps.append(float(r["capsule_min_gap"]))
            except ValueError:
                pass
            if r["refined_pass"] in ("True", "False"):
                refined += 1
                if r["refined_pass"] == "True":
                    rpass += 1
    n_ok = 0
    with open(path, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            if r["ok"] == "True":
                n_ok += 1
    return {"n_substeps": ok, "n_ok": n_ok,
            "min_gap_mm": min(gaps) if gaps else None,
            "n_gap_below_minus_0p02": sum(1 for g in gaps if g < -0.02),
            "n_gap_negative": sum(1 for g in gaps if g < 0),
            "capsule_min_gap_mm": min(caps) if caps else None,
            "n_refined": refined, "n_refined_pass": rpass}


def main():
    out = {}
    for name, d in CASES.items():
        s = json.loads((d / "run_nav.json").read_text())["summary"]
        pf = json.loads((d / "preflight.json").read_text())
        arr = s.get("arrival") or {}
        out[name] = {
            "dir": str(d),
            "stop_reason": s.get("stop_reason"),
            "arrived": s.get("arrived"),
            "n_env_steps": s.get("n_env_steps"),
            "n_substeps": s.get("n_substeps"),
            "final_arc_mm": s.get("final_arc_mm"),
            "reference_length_mm": pf.get("reference_path_length_mm"),
            "final_goal_distance_mm": s.get("final_goal_distance_mm"),
            "final_tip_mm": s.get("final_tip_mm"),
            "final_cath_tip_mm": s.get("final_cath_tip_mm"),
            "final_lateral_mm": (arr.get("lateral_mm") if arr
                                 else s.get("final_lateral_mm")),
            "final_branch": s.get("final_branch") or (arr.get("branch") if arr else None),
            "arrival": arr,
            "topology_route": s.get("topology_route"),
            "junctions": s.get("junctions"),
            "final_exposure_material_mm": s.get("final_exposure_material_mm"),
            "min_surface_gap_all_substeps_mm": s.get("min_surface_gap_all_substeps_mm"),
            "n_substeps_below_minus_tol": s.get("n_substeps_below_minus_tol"),
            "n_refinement_failed_substeps": s.get("n_refinement_failed_substeps"),
            "sign_fix": s.get("sign_fix"),
            "safety_layer": s.get("safety_layer"),
            "physics": (s.get("meta") or {}).get("physics") or pf.get("physics"),
            "devices": ((s.get("meta") or {}).get("devices")),
            "collision_mesh_faces": ((s.get("meta") or {}).get("assets") or {}).get(
                "collision_mesh_faces"),
            "n_collision_points": pf.get("n_collision_points"),
            "safety_trace": safety(d / "safety_trace.csv"),
            "timing": s.get("timing"),
            "resources": s.get("resources"),
        }
    (HERE / "baseline_verification.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    for k, v in out.items():
        st = v["safety_trace"]
        print(f"{k}: stop={v['stop_reason']} arrived={v['arrived']} "
              f"arc={v['final_arc_mm']:.3f}/{v['reference_length_mm']:.3f} "
              f"gd={v['final_goal_distance_mm']:.4f} lat={v['final_lateral_mm']:.4f} "
              f"nearest={(v['final_branch'] or {}).get('nearest')} "
              f"margin={(v['final_branch'] or {}).get('margin_mm')} "
              f"substeps={st['n_substeps']} min_gap={st['min_gap_mm']:.5f} "
              f"below_tol={st['n_gap_below_minus_0p02']} refined={st['n_refined']}/{st['n_refined_pass']} "
              f"faces={v['collision_mesh_faces']} coll_pts={v['n_collision_points']}")


if __name__ == "__main__":
    main()
