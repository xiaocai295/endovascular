"""投稿前最终数据整理（只读归档 + 重新统计，不启动新仿真）。

输出（写入 deliverables/cadfr_final_paper_tables/tables/）：
  table_v4_full_metrics.csv        4 方法 × 3 查询 × 2 seed 的全部几何/物理指标
  table_v4_common_interval.csv     查询内共同解剖推进区间的重新统计（含配对差值）
  table_v3_short_traversability.csv V3 短距离通过性表
  load_definition_check.csv        载荷定义/子步/归属/汇总方式的核查记录
  budget_check.csv                 60 步预算、基端推进量、路径长度关系
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

V3 = Path("/data1/wangtao/lerobot_training/endovascular/diagnostics/cadfr_physical_validation_v3")
V4 = Path("/data1/wangtao/lerobot_training/endovascular/diagnostics/cadfr_physical_validation_v4")
OUT = Path("/data1/wangtao/lerobot_training/deliverables/cadfr_final_paper_tables/tables")
ARMS = ("coarse", "fixed", "rule", "cadfr")
QIDS = ("V4_b22", "V4_b131", "V4_b126")
SEEDS = (0, 1)
DT = 0.003


def write(name, rows):
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / name, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {name} ({len(rows)})")


def main() -> int:
    man = json.load(open(V4 / "query_manifest.json", encoding="utf-8"))
    qlen = {q["query_id"]: q["centerline_length_mm"] for q in man["queries"]}
    geo = {}
    for r in csv.DictReader(open(V4 / "results/formal_geometry_v4.csv", encoding="utf-8")):
        geo[(r["query_id"], r["arm"], r["protocol"])] = r

    runs = {}
    for qid in QIDS:
        for arm in ARMS:
            for s in SEEDS:
                f = V4 / "results" / f"{qid}_{arm}_seed{s}.json"
                if f.is_file():
                    runs[(qid, arm, s)] = json.load(open(f, encoding="utf-8"))

    # ---------- 1) 全部指标 ----------
    rows = []
    for (qid, arm, s), d in runs.items():
        su = d["summary"]
        g = geo.get((qid, arm, "P_s"), {})
        gr = geo.get((qid, arm, "raw"), {})
        steps = d["steps"]
        xtip = max((st.get("xtip_mm") or 0.0) for st in steps) if steps else 0.0
        rows.append({
            "cohort": "V4", "query_id": qid, "arm": arm, "seed": s,
            "route_length_mm": qlen[qid],
            "path_length_mm": round(float(su["arm_path_length_mm"]), 3),
            "kappa_max_Ps": g.get("kappa_max"), "kappa_p99_Ps": g.get("kappa_p99"),
            "kappa_max_raw": gr.get("kappa_max"), "kappa_p99_raw": gr.get("kappa_p99"),
            "wall_min_esdf_mm": g.get("wall_min_esdf_mm"),
            "geom_formal_pass": g.get("formal_pass"),
            "steps_run": su["steps_run"], "stop_reason": su["stop_reason"],
            "arrived": su["arrived"],
            "progress_mm": round(float(su["max_frac_common"]) * float(qlen[qid]), 3),
            "progress_ratio": round(float(su["max_frac_common"]), 4),
            "final_target_dist_mm": round(float(su["final_dist_goal_mm"]), 3),
            "tracking_err_mean_mm": round(float(su["tracking_err_mean_mm"]), 4),
            "contact_ratio": round(float(su["contact_time_ratio"]), 4),
            "proximity_ratio": round(float(su["proximity_time_ratio"]), 4),
            "load_mean_mN": round(float(su["load_mean_mN"]), 4),
            "load_p95_mN": round(float(su["load_p95_mN"]), 4),
            "load_peak_mN": round(float(su["load_peak_mN"]), 4),
            "load_cum_mN_s": round(float(su["load_cum_mN_s"]), 4),
            "min_gap_mm": round(float(su["min_gap_mm"]), 5),
            "mean_gap_mm": round(float(su["mean_gap_mm"]), 5),
            "max_base_advance_mm": round(float(xtip), 3),
            "numerical_valid": su["numerical_valid"],
            "load_attribution_ok": su["load_attribution_ok"],
            "failure_reason": ("arrived" if su["arrived"] else
                               f"budget_exhausted_after_{su['steps_run']}steps"),
        })
    write("table_v4_full_metrics.csv", rows)

    # ---------- 2) 共同区间重统计 ----------
    common_rows, pairs = [], []
    for qid in QIDS:
        lim_frac = min(runs[(qid, a, s)]["summary"]["max_frac_common"]
                       for a in ARMS for s in SEEDS if (qid, a, s) in runs)
        lim_mm = lim_frac * qlen[qid]
        vals = {}
        for arm in ARMS:
            for s in SEEDS:
                if (qid, arm, s) not in runs:
                    continue
                d = runs[(qid, arm, s)]
                n = sum(st["n_substeps"] for st in d["steps"]
                        if st["frac_common"] <= lim_frac + 1e-9)
                subs = d["substeps"][:n]
                if not subs:
                    continue
                contact = [r for r in subs if r["n_normal"] > 0]
                loads = [r["impulse_sum"] / DT for r in contact]
                gaps = [r["gap_mm"] for r in subs if np.isfinite(r["gap_mm"])]
                row = {
                    "query_id": qid, "arm": arm, "seed": s,
                    "common_interval_ratio": round(lim_frac, 4),
                    "common_interval_mm": round(lim_mm, 3),
                    "n_substeps": len(subs), "n_contact_substeps": len(contact),
                    "contact_ratio_common": round(len(contact) / len(subs), 4),
                    "load_mean_mN_common": round(float(np.mean(loads)), 4) if loads else 0.0,
                    "load_p95_mN_common": round(float(np.percentile(loads, 95)), 4) if loads else 0.0,
                    "load_cum_mN_s_common": round(float(sum(r["impulse_sum"] for r in subs)), 4),
                    "min_gap_mm_common": round(float(min(gaps)), 5) if gaps else None,
                    "mean_gap_mm_common": round(float(np.mean(gaps)), 5) if gaps else None,
                }
                common_rows.append(row)
                vals[(arm, s)] = row["load_mean_mN_common"]
        for s in SEEDS:
            if ("cadfr", s) not in vals:
                continue
            for arm in ("coarse", "fixed", "rule"):
                if (arm, s) in vals:
                    pairs.append({"query_id": qid, "seed": s, "arm": arm,
                                  "d_load_cadfr_minus_arm_mN": round(vals[("cadfr", s)] - vals[(arm, s)], 4)})
    write("table_v4_common_interval.csv", common_rows)
    write("table_v4_common_interval_paired.csv", pairs)

    # ---------- 3) V3 短距离表 ----------
    v3ps = list(csv.DictReader(open(V3 / "results/physical_summary.csv", encoding="utf-8")))
    v3g = {(r["group"], r["arm"]): r for r in
           csv.DictReader(open(V3 / "results/formal_geometry.csv", encoding="utf-8"))}
    v3f = {(r["query_id"], r["arm"]): r for r in
           csv.DictReader(open(V3 / "results/failure_classification.csv", encoding="utf-8"))}
    v3rows = []
    for r in v3ps:
        g = v3g.get((r["query_id"], r["arm"]), {})
        ff = v3f.get((r["query_id"], r["arm"]), {})
        v3rows.append({
            "cohort": "V3", "query_id": r["query_id"], "arm": r["arm"], "seed": 0,
            "route_length_mm": r["route_length_mm"],
            "path_length_mm": round(float(r["path_length_mm"]), 3),
            "kappa_max_Ps": round(float(r["geom_kappa_max"]), 4),
            "kappa_p99_Ps": g.get("kappa_p99", ""),
            "wall_min_esdf_mm": round(float(r["geom_wall_min_esdf_mm"]), 4),
            "geom_formal_pass": r["geom_formal_pass"],
            "arrived": r["arrived"],
            "progress_mm": round(float(r["max_frac_common"]) * float(r["route_length_mm"]), 3),
            "progress_ratio": round(float(r["max_frac_common"]), 4),
            "final_target_dist_mm": round(float(r["final_dist_goal_mm"]), 3),
            "tracking_err_mean_mm": round(float(r["tracking_err_mean_mm"]), 4),
            "contact_ratio": round(float(r["contact_time_ratio"]), 4),
            "load_mean_mN": round(float(r["load_mean_mN"]), 4),
            "load_p95_mN": round(float(r["load_p95_mN"]), 4),
            "load_peak_mN": round(float(r["load_peak_mN"]), 4),
            "min_gap_mm": round(float(r["min_gap_mm"]), 5),
            "failure_reason": ff.get("failure_class", r["stop_reason"]),
        })
    write("table_v3_short_traversability.csv", v3rows)

    # ---------- 4) 载荷定义与预算核查 ----------
    ld, bd = [], []
    for (qid, arm, s), d in runs.items():
        su = d["summary"]
        subs = d["substeps"]
        neg = sum(1 for r in subs if r["impulse_neg_any"])
        bad = sum(1 for r in subs if r["n_values"] % 3 != 0)
        nonzero_nocontact = sum(1 for r in subs if (r["n_normal"] > 0) != (r["n_values"] > 0))
        ld.append({"query_id": qid, "arm": arm, "seed": s,
                   "dt_sub_s": su["dt_sub_s"], "n_substeps": len(subs),
                   "n_negative_normal": neg, "n_blocks_not_multiple_of_3": bad,
                   "n_impulse_contact_mismatch": nonzero_nocontact,
                   "attribution_ok": bool(su["load_attribution_ok"] and neg == 0 and bad == 0
                                          and nonzero_nocontact == 0),
                   "load_definition": "sum(normal constraint impulse)/dt_sub; mN = mN*s / 0.003 s",
                   "label": "constraint-derived contact load"})
        steps = d["steps"]
        xtip = max((st.get("xtip_mm") or 0.0) for st in steps) if steps else 0.0
        s_last = steps[-1]["s_common_mm"] if steps else 0.0
        bd.append({"query_id": qid, "arm": arm, "seed": s,
                   "budget_steps": 60, "steps_run": su["steps_run"],
                   "budget_exhausted": su["stop_reason"] == "max_steps",
                   "route_length_mm": round(qlen[qid], 2),
                   "path_length_mm": round(float(su["arm_path_length_mm"]), 2),
                   "progress_mm": round(float(s_last), 2),
                   "progress_ratio": round(float(s_last) / qlen[qid], 4),
                   "max_base_advance_mm": round(float(xtip), 2),
                   "base_advance_over_path": round(float(xtip) / float(su["arm_path_length_mm"]), 3),
                   "theoretical_max_advance_mm": round(60 * (1 / 7.5) * 15.0, 1),
                   "interpretation": "not arrived within budget (not evidence of impassability)"})
    write("load_definition_check.csv", ld)
    write("budget_check.csv", bd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
