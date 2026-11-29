"""V4 汇总：物理指标（复用 V3 采集口径）、共同区间受限统计、几何-物理对照表、失败模式。

输出：
  results/physical_summary_v4.csv
  results/common_interval_v4.csv
  results/geometry_physics_v4.csv
  results/failure_classification_v4.csv
  results/paper_geometry_physics_v3_v4.csv   （V3/V4 并列，不合并成功率）
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results"
V3 = Path("/data1/wangtao/lerobot_training/endovascular/diagnostics/cadfr_physical_validation_v3")
ARMS = ("coarse", "fixed", "rule", "cadfr")
SEEDS = (0, 1)


def load_runs():
    runs = {}
    for q in json.load(open(OUT / "query_manifest.json", encoding="utf-8"))["queries"]:
        qid = q["query_id"]
        for arm in ARMS:
            for s in SEEDS:
                f = RES / f"{qid}_{arm}_seed{s}.json"
                if f.is_file():
                    runs[(qid, arm, s)] = json.load(open(f, encoding="utf-8"))
    return runs


def restricted(run, limit):
    steps, subs = run["steps"], run["substeps"]
    keep = [s for s in steps if s["frac_common"] <= limit + 1e-9]
    n = sum(s["n_substeps"] for s in keep)
    sk = subs[:n]
    if not sk:
        return dict(contact_ratio_common=None, load_mean_common=None,
                    load_p95_common=None, cum_impulse_common=None,
                    min_gap_common=None, mean_gap_common=None, n_substeps_common=0)
    contact = sum(1 for r in sk if r["n_normal"] > 0)
    loads = [r["impulse_sum"] / 0.003 for r in sk if r["n_normal"] > 0]
    gaps = [r["gap_mm"] for r in sk if np.isfinite(r["gap_mm"])]
    return dict(
        contact_ratio_common=round(contact / len(sk), 4),
        load_mean_common=round(float(np.mean(loads)), 4) if loads else 0.0,
        load_p95_common=round(float(np.percentile(loads, 95)), 4) if loads else 0.0,
        cum_impulse_common=round(float(sum(r["impulse_sum"] for r in sk)), 5),
        min_gap_common=round(float(min(gaps)), 5) if gaps else None,
        mean_gap_common=round(float(np.mean(gaps)), 5) if gaps else None,
        n_substeps_common=int(len(sk)),
    )


def main() -> int:
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    qids = [q["query_id"] for q in man["queries"]]
    runs = load_runs()
    geo = {}
    for r in csv.DictReader(open(RES / "formal_geometry_v4.csv", encoding="utf-8")):
        geo[(r["query_id"], r["arm"], r["protocol"])] = r

    rows, commons = [], []
    for qid in qids:
        for arm in ARMS:
            group = [runs[(qid, arm, s)] for s in SEEDS if (qid, arm, s) in runs]
            if not group:
                continue
            lim = min((r["summary"].get("max_frac_common") or 0.0) for r in group)
            for s in SEEDS:
                if (qid, arm, s) not in runs:
                    continue
                r = runs[(qid, arm, s)]
                su = r["summary"]
                g = geo.get((qid, arm, "P_s"), {})
                gr = geo.get((qid, arm, "raw"), {})
                rows.append({
                    "query_id": qid, "branch": man["queries"][qids.index(qid)]["branch"],
                    "arm": arm, "seed": s,
                    "route_length_mm": man["queries"][qids.index(qid)]["centerline_length_mm"],
                    "path_length_mm": su.get("arm_path_length_mm"),
                    "geom_kappa_max": float(g.get("kappa_max", np.nan)),
                    "geom_kappa_p99": float(g.get("kappa_p99", np.nan)),
                    "geom_wall_min_esdf_mm": float(g.get("wall_min_esdf_mm", np.nan)),
                    "geom_formal_pass": str(g.get("formal_pass", "")).lower() == "true",
                    "geom_kappa_max_raw": float(gr.get("kappa_max", np.nan)),
                    "steps_run": su.get("steps_run"), "stop_reason": su.get("stop_reason"),
                    "arrived": bool(su.get("arrived")),
                    "final_dist_goal_mm": su.get("final_dist_goal_mm"),
                    "max_frac_common": su.get("max_frac_common"),
                    "max_frac_arm": su.get("max_frac_arm"),
                    "tracking_err_mean_mm": su.get("tracking_err_mean_mm"),
                    "tracking_err_max_mm": su.get("tracking_err_max_mm"),
                    "contact_time_ratio": su.get("contact_time_ratio"),
                    "proximity_time_ratio": su.get("proximity_time_ratio"),
                    "min_gap_mm": su.get("min_gap_mm"), "mean_gap_mm": su.get("mean_gap_mm"),
                    "load_mean_mN": su.get("load_mean_mN"), "load_p95_mN": su.get("load_p95_mN"),
                    "load_peak_mN": su.get("load_peak_mN"), "load_cum_mN_s": su.get("load_cum_mN_s"),
                    "load_attribution_ok": su.get("load_attribution_ok"),
                    "numerical_valid": bool(su.get("numerical_valid")),
                    "run_wall_s": round(float(su.get("run_wall_s", np.nan)), 1),
                })
                commons.append({"query_id": qid, "arm": arm, "seed": s,
                                "common_limit_frac": round(lim, 4), **restricted(r, lim)})

    def write(name, data):
        if not data:
            print(f"[skip] {name}")
            return
        for d in (RES, Path("/data1/wangtao/lerobot_training/deliverables/cadfr_physical_validation_v4/tables")):
            d.mkdir(parents=True, exist_ok=True)
            with open(d / name, "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(data[0].keys()))
                w.writeheader()
                w.writerows(data)
        print(f"wrote {name} ({len(data)})")

    write("physical_summary_v4.csv", rows)
    write("common_interval_v4.csv", commons)

    # 失败模式：以共同路线偏离 >3mm 判定误入分支，否则为停滞
    fail = []
    for r in rows:
        if not r["numerical_valid"]:
            cls = "numerical"
        elif r["arrived"]:
            cls = "arrived"
        elif (r["tracking_err_max_mm"] or 0) > 3.0:
            cls = "wrong_branch"
        else:
            cls = "stalled_proximal"
        fail.append({"query_id": r["query_id"], "arm": r["arm"], "seed": r["seed"],
                     "class": cls, "max_frac_common": r["max_frac_common"],
                     "final_dist_goal_mm": r["final_dist_goal_mm"],
                     "tracking_err_max_mm": r["tracking_err_max_mm"],
                     "min_gap_mm": r["min_gap_mm"], "load_mean_mN": r["load_mean_mN"]})
    write("failure_classification_v4.csv", fail)

    # 几何-物理对照（P_s 几何 + 物理中位）
    gp = []
    for qid in qids:
        for arm in ARMS:
            sub = [r for r in rows if r["query_id"] == qid and r["arm"] == arm]
            if not sub:
                continue
            g = geo[(qid, arm, "P_s")]
            gp.append({
                "cohort": "V4", "query_id": qid, "arm": arm, "n_runs": len(sub),
                "kappa_max": g["kappa_max"], "kappa_p99": g["kappa_p99"],
                "wall_min_esdf_mm": g["wall_min_esdf_mm"],
                "formal_pass": g["formal_pass"],
                "arrived": sum(1 for r in sub if r["arrived"]),
                "median_max_frac_common": round(float(np.median([r["max_frac_common"] for r in sub])), 4),
                "median_tracking_err_mm": round(float(np.median([r["tracking_err_mean_mm"] for r in sub])), 4),
                "median_contact_time_ratio": round(float(np.median([r["contact_time_ratio"] for r in sub])), 4),
                "median_load_mean_mN": round(float(np.median([r["load_mean_mN"] for r in sub])), 4),
                "median_load_p95_mN": round(float(np.median([r["load_p95_mN"] for r in sub])), 4),
            })
    # V3 对照（读取 V3 汇总，不改写）
    v3ps = list(csv.DictReader(open(V3 / "results/physical_summary.csv", encoding="utf-8")))
    v3geo = {(r["group"], r["arm"]): r for r in
             csv.DictReader(open(V3 / "results/formal_geometry.csv", encoding="utf-8"))}
    for qid in sorted({r["query_id"] for r in v3ps}):
        for arm in ARMS:
            sub = [r for r in v3ps if r["query_id"] == qid and r["arm"] == arm]
            if not sub:
                continue
            gp.append({
                "cohort": "V3", "query_id": qid, "arm": arm, "n_runs": len(sub),
                "kappa_max": round(float(sub[0]["geom_kappa_max"]), 4),
                "kappa_p99": v3geo[(qid, arm)]["kappa_p99"] if (qid, arm) in v3geo else "",
                "wall_min_esdf_mm": round(float(sub[0]["geom_wall_min_esdf_mm"]), 4),
                "formal_pass": sub[0]["geom_formal_pass"],
                "arrived": sum(1 for r in sub if r["arrived"] == "True"),
                "median_max_frac_common": round(float(np.median([float(r["max_frac_common"]) for r in sub])), 4),
                "median_tracking_err_mm": round(float(np.median([float(r["tracking_err_mean_mm"]) for r in sub])), 4),
                "median_contact_time_ratio": round(float(np.median([float(r["contact_time_ratio"]) for r in sub])), 4),
                "median_load_mean_mN": round(float(np.median([float(r["load_mean_mN"]) for r in sub])), 4),
                "median_load_p95_mN": round(float(np.median([float(r["load_p95_mN"]) for r in sub])), 4),
            })
    write("geometry_physics_v4.csv", [r for r in gp if r["cohort"] == "V4"])
    write("paper_geometry_physics_v3_v4.csv", gp)
    print(f"runs={len(rows)}  V4 geometry-physics rows={sum(1 for r in gp if r['cohort']=='V4')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
