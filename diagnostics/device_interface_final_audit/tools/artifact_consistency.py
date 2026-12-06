"""生成成功基线/当前配置/资产/物理回归的一致性报告（只读）。"""
from __future__ import annotations

import hashlib
import json
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
AUDIT = Path(__file__).resolve().parents[1]
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    import sys
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    from research_config import (describe_research_devices, resolve_research_config,
                                 research_config_summary)
    runs = {
        "branch_131": ROOT / "diagnostics/long_range_dual_nav_v5/run_goal",
        "branch_75": ROOT / "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75",
        "branch_137_D2": ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal",
    }
    baselines = {}
    metas = {}
    for tag, d in runs.items():
        files = {}
        for name in ("run_nav.json", "preflight.json", "actions.csv",
                     "task_used.json", "run_meta.json"):
            p = d / name
            files[name] = {"exists": p.is_file(),
                           "sha256": sha(p) if p.is_file() else None}
        nav = json.loads((d / "run_nav.json").read_text(encoding="utf-8"))
        pre = json.loads((d / "preflight.json").read_text(encoding="utf-8"))
        metas[tag] = nav["summary"]["meta"]["devices"]
        baselines[tag] = {
            "dir": str(d.relative_to(ROOT)),
            "files": files,
            "arrived": nav["summary"].get("arrived"),
            "stop_reason": nav["summary"].get("stop_reason"),
            "n_env_steps": nav["summary"].get("n_env_steps"),
            "initial_xtips_mm": pre.get("initial_xtips_mm"),
            "initial_rotations_rad": pre.get("initial_rotations_rad"),
            "effective_tip_geometry": pre.get("effective_tip_geometry"),
            "physics": pre.get("physics"),
            "tip_variant": pre.get("tip_variant"),
        }

    cfg = resolve_research_config(seed=0, verify_assets=True)
    actual = {d["name"]: d for d in describe_research_devices(cfg)}
    dev_equal = {}
    for tag, meta in metas.items():
        eq = True
        for n in ("micro_guidewire", "micro_catheter"):
            bend = actual[n]["spire_diameter_mm"] / 2.0
            tip = actual[n]["tip_length_from_rest_shape_mm"]
            for k, v in (("length", actual[n]["length_mm"]),
                         ("tip_radius", bend),
                         ("tip_length", tip),
                         ("tip_angle_rad", tip / bend),
                         ("tip_outer_diameter", actual[n]["tip_outer_diameter_mm"]),
                         ("straight_outer_diameter",
                          actual[n]["straight_outer_diameter_mm"]),
                         ("young_modulus_tip", actual[n]["young_modulus_extremity_kpa"]),
                         ("young_modulus_straight", actual[n]["young_modulus_kpa"])):
                if abs(float(meta[n][k]) - float(v)) > 1e-6:
                    eq = False
            # 碰撞/梁是 ceil(density*length)，用绝对计数反推
            straight = actual[n]["straight_length_mm"]
            for dens_key, cnt, seg_len in (
                ("collis_edges_per_mm_tip", actual[n]["num_edges_collis"][-1], tip),
                ("collis_edges_per_mm_straight",
                 actual[n]["num_edges_collis"][0], straight),
                ("beams_per_mm_tip", actual[n]["density_of_beams"][-1], tip),
                ("beams_per_mm_straight",
                 actual[n]["density_of_beams"][0], straight),
            ):
                need = float(meta[n][dens_key]) * seg_len
                if not (cnt + 1e-9 >= need and cnt - need < 1.0):
                    eq = False
        dev_equal[tag] = eq

    phys_result = AUDIT / "PHYSICAL_PREFIX_RESULT.json"
    physical = None
    if phys_result.is_file():
        physical = json.loads(phys_result.read_text(encoding="utf-8"))
        # 只保留摘要，避免把 10 步全部塞进一致性文件
        physical = {
            "status": physical.get("status"),
            "pass": physical.get("pass"),
            "fail": physical.get("fail"),
            "steps": len(physical.get("steps", [])),
            "stop_reason": physical.get("stop_reason"),
            "total_s": physical.get("total_s"),
            "initial_match": (physical.get("initial") or {}).get("match"),
            "max_xtips_diff_mm": max(
                [max(s["xtips_abs_diff_mm"]) for s in physical.get("steps", [])]
                or [None]) if physical.get("steps") else None,
            "max_rotation_diff_rad": max(
                [max(abs(a - b) for a, b in zip(s["rotations_rad"],
                                                s["expected_rotations_rad"]))
                 for s in physical.get("steps", [])] or [None])
            if physical.get("steps") else None,
            "max_tip_pos_diff_mm": max(
                [max(v for v in s["tip_pos_diff_mm"] if v is not None)
                 for s in physical.get("steps", [])]
                or [None]) if physical.get("steps") else None,
            "max_arc_diff_mm": max(
                [max(abs(a - b) for a, b in zip(s["arc_mm"], s["expected_arc_mm"]))
                 for s in physical.get("steps", [])] or [None])
            if physical.get("steps") else None,
            "max_safety_gap_diff_mm": max(
                [abs(float(s["min_surface_gap_mm"])
                     - float(s["expected_min_surface_gap_mm"]))
                 for s in physical.get("steps", [])
                 if s.get("expected_min_surface_gap_mm") is not None] or [None])
            if physical.get("steps") else None,
        }

    dirty = subprocess.run(["git", "diff", "--name-only"], cwd=ROOT,
                           stdout=subprocess.PIPE).stdout.decode().splitlines()
    hist_touched = [x for x in dirty if "/runs/" in x or x.startswith("data/")]
    out = {
        "schema": "artifact_consistency_v1",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "git_head": subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT,
                                   stdout=subprocess.PIPE).stdout.decode().strip(),
        "current_formal_config": research_config_summary(cfg),
        "current_formal_devices": actual,
        "success_baselines": baselines,
        "device_meta_equal_to_current": dev_equal,
        "physics_equal_across_success": len({
            json.dumps(b["physics"], sort_keys=True) for b in baselines.values()}) == 1,
        "initial_state_equal_across_success": len({
            json.dumps([b["initial_xtips_mm"], b["initial_rotations_rad"]],
                       sort_keys=True) for b in baselines.values()}) == 1,
        "assets": cfg.get("assets"),
        "physical_prefix": physical,
        "historical_artifacts_modified_this_round": hist_touched,
        "verdict": {
            "device_consistency_offline": ("PASS" if all(dev_equal.values())
                                           else "FAIL"),
            "physical_prefix": ("PASS" if physical and physical["status"] == "ok"
                                and physical["fail"] == 0 else
                                ("FAIL" if physical and physical["status"] == "failed"
                                 else "NOT_RUN")),
            "historical_artifacts_untouched": ("PASS" if not hist_touched
                                               else "FAIL"),
        },
    }
    (AUDIT / "artifact_consistency.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(out["verdict"], ensure_ascii=False))
    print("[out]", AUDIT / "artifact_consistency.json")


if __name__ == "__main__":
    main()
