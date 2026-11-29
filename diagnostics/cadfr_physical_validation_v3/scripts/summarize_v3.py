"""V3 汇总：物理执行汇总、配对差值、几何-物理一致性、论文表与运行追溯。

输入：query_manifest.json、results/formal_geometry.csv、results/geometry_exploratory.csv、
      results/<qid>_<arm>_seed0.json
输出（results/ 与 deliverables 目录）：
      physical_summary.csv
      paired_deltas.csv
      geometry_physics_agreement.csv
      paper_summary_table.csv
      run_manifest.csv
"""
from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results"
DELIV = Path("/data1/wangtao/lerobot_training/deliverables/cadfr_physical_validation_v3")
ARMS = ("coarse", "fixed", "rule", "cadfr")


def sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def pb(v) -> bool:
    """解析 CSV 中写出的布尔值（避免 bool('False') == True 的错误）。"""
    return str(v).strip().lower() in ("true", "1", "yes")


def load_geo():
    geo = {}
    for r in csv.DictReader(open(RES / "formal_geometry.csv", encoding="utf-8")):
        geo[(r["group"], r["arm"])] = r
    ex = {}
    for r in csv.DictReader(open(RES / "geometry_exploratory.csv", encoding="utf-8")):
        ex[(r["query_id"], r["arm"])] = r
    return geo, ex


def common_limit(runs):
    """共同可达的解剖进度上界（最小 max_frac_common）。"""
    vals = [r["summary"].get("max_frac_common") or 0.0 for r in runs if r["summary"].get("steps_run")]
    return float(min(vals)) if vals else 0.0


def restricted_stats(run, limit_frac):
    """只在共同到达的解剖区间内统计接触/载荷/间隙。"""
    steps = run["steps"]
    subs = run["substeps"]
    keep_steps = [s for s in steps if s["frac_common"] <= limit_frac + 1e-9]
    n_steps_sub = sum(s["n_substeps"] for s in keep_steps)
    subs_keep = subs[:n_steps_sub]
    if not subs_keep:
        return dict(contact_ratio_common=None, load_mean_common=None,
                    min_gap_common=None, n_substeps_common=0)
    contact = sum(1 for r in subs_keep if r["n_normal"] > 0)
    loads = [r["impulse_sum"] / 0.003 for r in subs_keep if r["n_normal"] > 0]
    gaps = [r["gap_mm"] for r in subs_keep if np.isfinite(r["gap_mm"])]
    return dict(
        contact_ratio_common=round(contact / len(subs_keep), 4),
        load_mean_common=round(float(np.mean(loads)), 4) if loads else 0.0,
        min_gap_common=round(float(min(gaps)), 5) if gaps else None,
        n_substeps_common=int(len(subs_keep)),
    )


def main() -> int:
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    qids = [q["query_id"] for q in man["queries"]]
    geo, ex = load_geo()

    runs = {}
    missing = []
    for qid in qids:
        for arm in ARMS:
            f = RES / f"{qid}_{arm}_seed0.json"
            if not f.is_file():
                missing.append(f"{qid}/{arm}")
                continue
            runs[(qid, arm)] = json.load(open(f, encoding="utf-8"))
    if missing:
        print(f"[warn] missing runs: {missing}")

    # ---------- physical_summary ----------
    rows = []
    for qid in qids:
        q = next(x for x in man["queries"] if x["query_id"] == qid)
        qruns = [runs[(qid, a)] for a in ARMS if (qid, a) in runs]
        lim = common_limit(qruns)
        for arm in ARMS:
            if (qid, arm) not in runs:
                continue
            r = runs[(qid, arm)]
            s = r["summary"]
            rr = restricted_stats(r, lim)
            g = geo.get((qid, arm), {})
            e = ex.get((qid, arm), {})
            rows.append({
                "query_id": qid, "arm": arm,
                "route_length_mm": q["centerline_length_mm"],
                "path_length_mm": s.get("arm_path_length_mm"),
                "n_points": g.get("n_points_raw"),
                "geom_formal_pass": pb(g.get("formal_pass", False)) if g else None,
                "geom_kappa_max": float(g["kappa_max"]) if g else None,
                "geom_kappa_p95": float(g["kappa_p95"]) if g else None,
                "geom_kappa_win5_max": float(e["kappa_win5_max"]) if e else None,
                "geom_wall_min_esdf_mm": float(g["wall_min_esdf_mm"]) if g else None,
                "geom_collision_min_mm": float(g["collision_min_mm"]) if g else None,
                "geom_max_lateral_dev_from_route_mm": float(g["max_lateral_dev_from_route_mm"]) if g.get("max_lateral_dev_from_route_mm") else None,
                "steps_run": s.get("steps_run"),
                "stop_reason": s.get("stop_reason"),
                "arrived": bool(s.get("arrived")),
                "final_dist_goal_mm": s.get("final_dist_goal_mm"),
                "min_dist_goal_mm": s.get("min_dist_goal_mm"),
                "max_frac_common": s.get("max_frac_common"),
                "max_frac_arm": s.get("max_frac_arm"),
                "traversal_time_s": round(float(s.get("run_wall_s", float("nan"))), 1),
                "tracking_err_mean_mm": s.get("tracking_err_mean_mm"),
                "tracking_err_max_mm": s.get("tracking_err_max_mm"),
                "contact_time_ratio": s.get("contact_time_ratio"),
                "proximity_time_ratio": s.get("proximity_time_ratio"),
                "min_gap_mm": s.get("min_gap_mm"),
                "mean_gap_mm": s.get("mean_gap_mm"),
                "load_mean_mN": s.get("load_mean_mN"),
                "load_p95_mN": s.get("load_p95_mN"),
                "load_peak_mN": s.get("load_peak_mN"),
                "load_cum_mN_s": s.get("load_cum_mN_s"),
                "load_attribution_ok": s.get("load_attribution_ok"),
                "numerical_valid": bool(s.get("numerical_valid")),
                "safety_latched": bool(s.get("safety_latched")),
                "error": s.get("error") or "",
                "common_interval_limit_frac": round(lim, 4),
                **rr,
            })

    def write(name, data, dest=None):
        if not data:
            print(f"[skip] {name} empty")
            return
        for d in (RES, DELIV / "tables"):
            d.mkdir(parents=True, exist_ok=True)
            with open(d / name, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
                w.writeheader()
                w.writerows(data)
        print(f"wrote {name} ({len(data)} rows)")

    write("physical_summary.csv", rows)
    psm = {(r["query_id"], r["arm"]): r for r in rows}

    # ---------- paired_deltas ----------
    pd_rows = []
    for qid in qids:
        base = psm.get((qid, "coarse"))
        if not base:
            continue
        for arm in ("fixed", "rule", "cadfr"):
            x = psm.get((qid, arm))
            if not x:
                continue

            def d(key):
                a, b = base.get(key), x.get(key)
                if a is None or b is None or a == "" or b == "":
                    return None
                return round(float(b) - float(a), 5)

            pd_rows.append({
                "query_id": qid, "arm": arm,
                "d_max_frac_common": d("max_frac_common"),
                "d_final_dist_goal_mm": d("final_dist_goal_mm"),
                "d_contact_time_ratio": d("contact_time_ratio"),
                "d_min_gap_mm": d("min_gap_mm"),
                "d_mean_gap_mm": d("mean_gap_mm"),
                "d_load_mean_mN": d("load_mean_mN"),
                "d_load_p95_mN": d("load_p95_mN"),
                "d_kappa_max": d("geom_kappa_max"),
                "d_kappa_p95": d("geom_kappa_p95"),
                "d_kappa_win5_max": d("geom_kappa_win5_max"),
                "d_wall_min_esdf_mm": d("geom_wall_min_esdf_mm"),
                "d_tracking_err_mean_mm": d("tracking_err_mean_mm"),
                "d_steps": (x["steps_run"] - base["steps_run"]) if (base["steps_run"] is not None and x["steps_run"] is not None) else None,
                "arrived_changed": (bool(x["arrived"]) != bool(base["arrived"])),
            })
    write("paired_deltas.csv", pd_rows)

    # ---------- geometry_physics_agreement ----------
    ag_rows = []
    for qid in qids:
        for arm in ARMS:
            r = psm.get((qid, arm))
            if not r:
                continue
            g = geo.get((qid, arm), {})
            feasible = pb(g.get("formal_pass", False)) if g else None
            # 诊断口径（探索性，非论文判据）：κ_p95 ≤ 1.5 且 ESDF ≥ 0.2
            feasible_p95 = None
            if g:
                feasible_p95 = bool(float(g["kappa_p95"]) <= 1.5 and float(g["wall_min_esdf_mm"]) >= 0.2)
            valid = bool(r["numerical_valid"])
            arrived = bool(r["arrived"])
            cls = ""
            if feasible is not None and valid:
                cls = ("1_feasible_arrived" if (feasible and arrived) else
                       "2_feasible_not_arrived" if feasible else
                       "3_infeasible_arrived" if arrived else
                       "4_infeasible_not_arrived")
            ag_rows.append({
                "query_id": qid, "arm": arm,
                "geom_feasible_strict": feasible,
                "geom_feasible_p95_diagnostic": feasible_p95,
                "numerical_valid": valid,
                "phys_arrived": arrived,
                "class_strict": cls,
                "class_p95_diagnostic": ("1_feasible_arrived" if (feasible_p95 and arrived) else
                                         "2_feasible_not_arrived" if feasible_p95 else
                                         "3_infeasible_arrived" if arrived else
                                         "4_infeasible_not_arrived") if feasible_p95 is not None else "",
                "max_frac_common": r["max_frac_common"],
                "failure_flags": g.get("failure_flags", ""),
            })
    write("geometry_physics_agreement.csv", ag_rows)

    # ---------- paper_summary_table ----------
    pap = []
    for arm in ARMS:
        sub = [r for r in rows if r["arm"] == arm]
        if not sub:
            continue
        arr = [r for r in sub if r["arrived"]]
        pap.append({
            "arm": arm, "n_runs": len(sub),
            "n_geom_formal_pass": int(sum(bool(r["geom_formal_pass"]) for r in sub)),
            "n_arrived": len(arr),
            "arrival_rate": round(len(arr) / len(sub), 4),
            "n_numerical_valid": int(sum(bool(r["numerical_valid"]) for r in sub)),
            "median_max_frac_common": round(float(np.median([r["max_frac_common"] for r in sub])), 4),
            "median_final_dist_goal_mm": round(float(np.median([r["final_dist_goal_mm"] for r in sub])), 3),
            "median_contact_time_ratio": round(float(np.median([r["contact_time_ratio"] for r in sub])), 4),
            "median_min_gap_mm": round(float(np.median([r["min_gap_mm"] for r in sub])), 4),
            "median_load_mean_mN": round(float(np.median([r["load_mean_mN"] for r in sub])), 4),
            "median_kappa_max": round(float(np.median([r["geom_kappa_max"] for r in sub])), 4),
            "median_kappa_win5_max": round(float(np.median([r["geom_kappa_win5_max"] for r in sub])), 4),
            "median_wall_min_esdf_mm": round(float(np.median([r["geom_wall_min_esdf_mm"] for r in sub])), 4),
            "median_traversal_time_s": round(float(np.median([r["traversal_time_s"] for r in sub])), 1),
        })
    write("paper_summary_table.csv", pap)

    # ---------- run_manifest ----------
    rm = []
    for qid in qids:
        for arm in ARMS:
            f = RES / f"{qid}_{arm}_seed0.json"
            if not f.is_file():
                rm.append({"query_id": qid, "arm": arm, "status": "missing"})
                continue
            r = runs[(qid, arm)]
            s = r["summary"]
            rm.append({
                "query_id": qid, "arm": arm, "status": "ok",
                "arm_path": s.get("arm_path_file"),
                "arm_path_sha256": sha(OUT / s["arm_path_file"])[:16],
                "arm_path_length_mm": s.get("arm_path_length_mm"),
                "route_file": next(x["route_file"] for x in man["queries"] if x["query_id"] == qid),
                "seed": s.get("seed"),
                "insertion_mm": json.dumps(s.get("insertion_mm")),
                "goal_mm": json.dumps(s.get("goal_mm")),
                "result_json": f"results/{qid}_{arm}_seed0.json",
                "log": f"logs/{qid}_{arm}_seed0.log",
                "steps_run": s.get("steps_run"), "stop_reason": s.get("stop_reason"),
                "numerical_valid": bool(s.get("numerical_valid")),
                "safety_latched": bool(s.get("safety_latched")),
                "load_attribution_ok": s.get("load_attribution_ok"),
                "run_wall_s": round(float(s.get("run_wall_s", float("nan"))), 1),
                "scene_physics": json.dumps({k: s["scene_meta"]["physics"][k] for k in
                                             ("collision_model", "contact_distance_mm", "alarm_distance_mm",
                                              "dt_simulation_s", "friction", "lcp_build", "lcp_max_iterations")}),
                "device_profile": s["scene_meta"]["device_profile"],
                "physics_profile": s["scene_meta"]["physics_profile"],
                "config_sha256": sha(OUT / "query_manifest.json")[:16],
            })
    write("run_manifest.csv", rm)

    # ---------- robustness_seeds（仅 Q2：初始 J-tip 滚转相位敏感性） ----------
    rb = []
    for seed in (0, 1, 2, 3):
        for arm in ARMS:
            f = RES / f"Q2_b156_18_{arm}_seed{seed}.json"
            if not f.is_file():
                continue
            s = json.load(open(f, encoding="utf-8"))["summary"]
            rb.append({
                "query_id": "Q2_b156_18", "seed": seed, "arm": arm,
                "steps_run": s.get("steps_run"), "stop_reason": s.get("stop_reason"),
                "arrived": bool(s.get("arrived")),
                "max_frac_common": round(float(s.get("max_frac_common") or 0.0), 4),
                "final_dist_goal_mm": round(float(s.get("final_dist_goal_mm") or 0.0), 3),
                "min_gap_mm": round(float(s.get("min_gap_mm") or 0.0), 5),
                "load_mean_mN": round(float(s.get("load_mean_mN") or 0.0), 4),
                "numerical_valid": bool(s.get("numerical_valid")),
            })
    if rb:
        write("robustness_seeds.csv", rb)
        for arm in ARMS:
            sub = [r for r in rb if r["arm"] == arm]
            print(f"  seed ensemble {arm:6s} arrived {sum(r['arrived'] for r in sub)}/{len(sub)} "
                  f"frac={[r['max_frac_common'] for r in sub]}")

    print(f"\nqueries={len(qids)} runs={len(runs)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
