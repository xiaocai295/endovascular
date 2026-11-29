"""V3 关联分析：跨运行描述性相关 + 查询内配对差值相关 + 汇总统计。

说明：查询共享解剖结构，物理子步不独立，故只做描述性/探索性分析，不宣称显著性
或患者级泛化。输出 results/analysis_v3.json 与 results/correlation_summary.csv。
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

RES = Path(__file__).resolve().parent.parent / "results"
ARMS = ("coarse", "fixed", "rule", "cadfr")


def spearman(x, y):
    x = np.asarray(x, float); y = np.asarray(y, float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    if x.size < 4:
        return None
    rx = np.argsort(np.argsort(x)).astype(float)
    ry = np.argsort(np.argsort(y)).astype(float)
    rx -= rx.mean(); ry -= ry.mean()
    den = float(np.sqrt((rx ** 2).sum() * (ry ** 2).sum()))
    return float((rx * ry).sum() / den) if den > 0 else None


def pearson(x, y):
    x = np.asarray(x, float); y = np.asarray(y, float)
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    if x.size < 4 or x.std() == 0 or y.std() == 0:
        return None
    return float(np.corrcoef(x, y)[0, 1])


def main() -> int:
    ps = list(csv.DictReader(open(RES / "physical_summary.csv", encoding="utf-8")))
    pd = list(csv.DictReader(open(RES / "paired_deltas.csv", encoding="utf-8")))
    ag = list(csv.DictReader(open(RES / "geometry_physics_agreement.csv", encoding="utf-8")))

    def col(rows, k):
        out = []
        for r in rows:
            v = r.get(k)
            try:
                out.append(float(v))
            except (TypeError, ValueError):
                out.append(np.nan)
        return np.asarray(out, float)

    corr_pairs = [
        ("geom_kappa_max", "max_frac_common", "point-wise kappa_max vs max progression"),
        ("geom_kappa_p95", "max_frac_common", "kappa_p95 vs max progression"),
        ("geom_kappa_win5_max", "max_frac_common", "device-scale kappa(5mm) vs max progression"),
        ("geom_wall_min_esdf_mm", "contact_time_ratio", "path ESDF clearance vs wall-interaction ratio"),
        ("geom_wall_min_esdf_mm", "load_mean_mN", "path ESDF clearance vs mean load"),
        ("min_gap_mm", "load_mean_mN", "executed min gap vs mean load"),
        ("geom_kappa_max", "contact_time_ratio", "point-wise kappa_max vs wall-interaction ratio"),
        ("geom_kappa_win5_max", "contact_time_ratio", "device-scale kappa vs wall-interaction ratio"),
        ("geom_max_lateral_dev_from_route_mm", "max_frac_common", "path offset from centerline route vs progression"),
    ]
    cross = []
    for xk, yk, name in corr_pairs:
        x, y = col(ps, xk), col(ps, yk)
        cross.append({"pair": name, "x": xk, "y": yk, "n": int(np.sum(np.isfinite(x) & np.isfinite(y))),
                      "pearson": pearson(x, y), "spearman": spearman(x, y)})

    pair_pairs = [
        ("d_kappa_max", "d_max_frac_common", "Δ kappa_max vs Δ max progression"),
        ("d_kappa_p95", "d_max_frac_common", "Δ kappa_p95 vs Δ max progression"),
        ("d_kappa_win5_max", "d_max_frac_common", "Δ device-scale kappa vs Δ max progression"),
        ("d_kappa_max", "d_contact_time_ratio", "Δ kappa_max vs Δ wall-interaction"),
        ("d_kappa_win5_max", "d_contact_time_ratio", "Δ device-scale kappa vs Δ wall-interaction"),
        ("d_wall_min_esdf_mm", "d_contact_time_ratio", "Δ path ESDF clearance vs Δ wall-interaction"),
        ("d_wall_min_esdf_mm", "d_min_gap_mm", "Δ path ESDF clearance vs Δ executed min gap"),
        ("d_mean_gap_mm", "d_load_mean_mN", "Δ executed mean gap vs Δ mean load"),
        ("d_tracking_err_mean_mm", "d_max_frac_common", "Δ tracking error vs Δ max progression"),
    ]
    within = []
    for xk, yk, name in pair_pairs:
        x, y = col(pd, xk), col(pd, yk)
        within.append({"pair": name, "x": xk, "y": yk, "n": int(np.sum(np.isfinite(x) & np.isfinite(y))),
                       "pearson": pearson(x, y), "spearman": spearman(x, y)})

    # 配对差值汇总（相对 coarse）
    delta_summary = []
    for arm in ("fixed", "rule", "cadfr"):
        sub = [r for r in pd if r["arm"] == arm]
        row = {"arm": arm, "n_pairs": len(sub)}
        for k in ("d_max_frac_common", "d_final_dist_goal_mm", "d_contact_time_ratio",
                  "d_min_gap_mm", "d_mean_gap_mm", "d_load_mean_mN", "d_load_p95_mN",
                  "d_kappa_max", "d_kappa_p95", "d_kappa_win5_max", "d_wall_min_esdf_mm",
                  "d_tracking_err_mean_mm", "d_steps"):
            v = col(sub, k)
            v = v[np.isfinite(v)]
            row[f"{k}_median"] = float(np.median(v)) if v.size else None
            row[f"{k}_n_pos"] = int(np.sum(v > 0)) if v.size else 0
            row[f"{k}_n_neg"] = int(np.sum(v < 0)) if v.size else 0
        row["n_differing_outcome"] = int(sum(1 for r in sub if str(r["arrived_changed"]).lower() == "true"))
        delta_summary.append(row)

    # 失败运行 vs 成功运行的指标对照
    ok = [r for r in ps if str(r["arrived"]).lower() == "true"]
    no = [r for r in ps if str(r["arrived"]).lower() != "true"]
    contrast = {}
    keys = ("min_gap_mm", "mean_gap_mm", "contact_time_ratio",
            "load_mean_mN", "load_p95_mN", "steps_run",
            "geom_kappa_max", "geom_kappa_p95", "geom_wall_min_esdf_mm")
    contrast = {
        "n_arrived": len(ok), "n_not_arrived": len(no),
        "arrived_median": {k: float(np.nanmedian(col(ok, k))) for k in keys},
        "not_arrived_median": {k: float(np.nanmedian(col(no, k))) for k in keys},
    }

    out = {"cross_run_descriptive": cross, "within_query_paired": within,
           "paired_delta_summary": delta_summary, "arrival_contrast": contrast,
           "note": "descriptive only; runs share anatomy; physical substeps are not independent samples"}
    json.dump(out, open(RES / "analysis_v3.json", "w"), indent=1, ensure_ascii=False)

    rows = ([{"scope": "cross_run", **{k: c[k] for k in ("pair", "n", "pearson", "spearman")}} for c in cross]
            + [{"scope": "within_query", **{k: c[k] for k in ("pair", "n", "pearson", "spearman")}} for c in within])
    with open(RES / "correlation_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    print(f"{'scope':13s} {'pair':52s} {'n':>3} {'pearson':>8} {'spearman':>9}")
    for r in rows:
        print(f"{r['scope']:13s} {r['pair']:52s} {r['n']:3d} "
              f"{(r['pearson'] if r['pearson'] is not None else float('nan')):8.3f} "
              f"{(r['spearman'] if r['spearman'] is not None else float('nan')):9.3f}")
    print()
    for d in delta_summary:
        print(f"{d['arm']:6s} n={d['n_pairs']} d_frac_med={d['d_max_frac_common_median']:+.3f} "
              f"(+{d['d_max_frac_common_n_pos']}/-{d['d_max_frac_common_n_neg']}) "
              f"d_dist_med={d['d_final_dist_goal_mm_median']:+.2f} "
              f"d_kmax_med={d['d_kappa_max_median']:+.2f} d_k95_med={d['d_kappa_p95_median']:+.2f} "
              f"d_load_med={d['d_load_mean_mN_median']:+.3f} "
              f"d_contact_med={d['d_contact_time_ratio_median']:+.3f} outcome_changed={d['n_differing_outcome']}")
    print()
    print("arrival contrast:", json.dumps(contrast, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
