"""真实仿真轨迹 + 载荷组合图（只读 V4 归档数据）。"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

V4 = Path("/data1/wangtao/lerobot_training/endovascular/diagnostics/cadfr_physical_validation_v4")
OUT = Path("/data1/wangtao/lerobot_training/deliverables/cadfr_final_paper_tables/figures")
ARMS = ("coarse", "fixed", "rule", "cadfr")
COLORS = {"coarse": "#d62728", "fixed": "#1f77b4", "rule": "#2ca02c", "cadfr": "#9467bd"}
LABELS = {"coarse": "Coarse", "fixed": "Fixed-LTTO", "rule": "Rule-based", "cadfr": "CA-DFR"}
QIDS = ("V4_b22", "V4_b131", "V4_b126")


def load(qid, arm, seed):
    return json.load(open(V4 / "results" / f"{qid}_{arm}_seed{seed}.json", encoding="utf-8"))


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(16, 10))

    # (a)(b) 尖端轨迹按逐步平均载荷着色
    for k, qid in enumerate(("V4_b22", "V4_b126")):
        ax = fig.add_subplot(2, 3, 1 + k)
        for arm in ARMS:
            d = load(qid, arm, 0)
            tip = np.asarray([s["tip"] for s in d["steps"]], float)
            lm = np.asarray([s["load_mean_mN"] for s in d["steps"]], float)
            if tip.shape[0] < 2:
                continue
            pts = tip[:, :2].reshape(-1, 1, 2)
            seg = np.concatenate([pts[:-1], pts[1:]], axis=1)
            lc = LineCollection(seg, cmap="inferno", norm=plt.Normalize(0, max(lm.max(), 1e-6)),
                                linewidths=2.4)
            lc.set_array(lm[1:])
            ax.add_collection(lc)
            ax.plot(tip[0, 0], tip[0, 1], "k*", ms=10)
            ax.annotate(LABELS[arm], (tip[-1, 0], tip[-1, 1]), fontsize=7, color=COLORS[arm],
                        xytext=(3, 3), textcoords="offset points")
        ax.autoscale(); ax.set_aspect("equal"); ax.grid(alpha=0.3)
        ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
        ax.set_title(f"({'ab'[k]}) {qid}: real tip trajectory coloured by step-mean load (seed 0)", fontsize=9)
        if k == 0:
            sm = plt.cm.ScalarMappable(cmap="inferno", norm=plt.Normalize(0, 12))
            cb = fig.colorbar(sm, ax=ax, fraction=0.035, pad=0.02)
            cb.set_label("constraint-derived load (mN)", fontsize=7)

    # (c) 载荷-推进曲线（b22，四臂）
    ax = fig.add_subplot(2, 3, 3)
    for arm in ARMS:
        d = load("V4_b22", arm, 0)
        fr = np.asarray([s["frac_common"] for s in d["steps"]], float)
        lm = np.asarray([s["load_mean_mN"] for s in d["steps"]], float)
        ax.plot(fr, lm, "-o", ms=2.5, color=COLORS[arm], label=LABELS[arm])
    ax.set_xlabel("progression on common route")
    ax.set_ylabel("step-mean constraint-derived load (mN)")
    ax.set_title("(c) V4_b22 load vs progression", fontsize=9)
    ax.grid(alpha=0.3); ax.legend(fontsize=7)

    # (d) 全程 vs 共同区间 平均载荷（说明比较偏差）
    full = {}
    for r in csv.DictReader(open(V4 / "results/physical_summary_v4.csv", encoding="utf-8")):
        full.setdefault((r["query_id"], r["arm"]), []).append(float(r["load_mean_mN"]))
    common = {}
    for r in csv.DictReader(open("/data1/wangtao/lerobot_training/deliverables/"
                                 "cadfr_final_paper_tables/tables/table_v4_common_interval.csv",
                                 encoding="utf-8")):
        common.setdefault((r["query_id"], r["arm"]), []).append(float(r["load_mean_mN_common"]))
    ax = fig.add_subplot(2, 3, 4)
    width = 0.2
    xs = np.arange(len(QIDS))
    for j, arm in enumerate(ARMS):
        f = [np.mean(full.get((q, arm), [np.nan])) for q in QIDS]
        c = [np.mean(common.get((q, arm), [np.nan])) for q in QIDS]
        ax.bar(xs + (j - 1.5) * width, f, width=width, color=COLORS[arm], alpha=0.95,
               label=f"{LABELS[arm]} full")
        ax.bar(xs + (j - 1.5) * width, c, width=width * 0.45, color="white",
               edgecolor=COLORS[arm], linewidth=1.2)
    ax.set_xticks(xs); ax.set_xticklabels(QIDS, fontsize=8)
    ax.set_ylabel("mean load (mN)")
    ax.set_title("(d) full-run (filled) vs common-interval (open) mean load", fontsize=9)
    ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=6, ncol=2)

    # (e) 推进量：共同区间内四臂几乎一致
    ax = fig.add_subplot(2, 3, 5)
    for j, arm in enumerate(ARMS):
        v = [np.mean([float(r["progress_mm"]) for r in
                      csv.DictReader(open("/data1/wangtao/lerobot_training/deliverables/"
                                          "cadfr_final_paper_tables/tables/table_v4_full_metrics.csv",
                                          encoding="utf-8"))
                      if r["query_id"] == q and r["arm"] == arm]) for q in QIDS]
        ax.bar(xs + (j - 1.5) * width, v, width=width, color=COLORS[arm], label=LABELS[arm])
    ax.set_xticks(xs); ax.set_xticklabels(QIDS, fontsize=8)
    ax.set_ylabel("progress (mm)")
    ax.set_title("(e) anatomical progress within 60-step budget", fontsize=9)
    ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=7)

    # (f) 基端推进 vs 尖端推进（屈曲/滑移量）
    ax = fig.add_subplot(2, 3, 6)
    b = list(csv.DictReader(open("/data1/wangtao/lerobot_training/deliverables/"
                                 "cadfr_final_paper_tables/tables/budget_check.csv", encoding="utf-8")))
    for j, arm in enumerate(ARMS):
        base = [np.mean([float(r["max_base_advance_mm"]) for r in b if r["query_id"] == q and r["arm"] == arm])
                for q in QIDS]
        tip = [np.mean([float(r["progress_mm"]) for r in b if r["query_id"] == q and r["arm"] == arm])
               for q in QIDS]
        ax.scatter(base, tip, color=COLORS[arm], s=45, label=LABELS[arm])
    lim = [50, 85]
    ax.plot(lim, lim, "k--", lw=0.8)
    ax.set_xlabel("max base (proximal) advance (mm)")
    ax.set_ylabel("tip anatomical progress (mm)")
    ax.set_title("(f) base advance vs tip progress (gap = buckling/slip)", fontsize=9)
    ax.grid(alpha=0.3); ax.legend(fontsize=7)

    plt.tight_layout()
    plt.savefig(OUT / "fig_v4_trajectory_load.png", dpi=170)
    plt.close()
    print("wrote fig_v4_trajectory_load.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
