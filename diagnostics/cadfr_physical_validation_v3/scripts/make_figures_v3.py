"""V3 论文候选图形。

fig1_scene_queries.png            同起点多目标点 + 血管整体场景
fig2_paths_vs_trajectories.png    代表性查询的不同方法参考路径与真实导丝轨迹
fig3_geometry_vs_physics.png      几何指标与物理指标配对对比
fig4_agreement.png                几何可行性与物理到达的一致性统计

用 rl_sim 环境运行（需要 skimage / matplotlib）。
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results"
FIG = Path("/data1/wangtao/lerobot_training/deliverables/cadfr_physical_validation_v3/figures")
CASE = Path("/data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain")
ARMS = ("coarse", "fixed", "rule", "cadfr")
COLORS = {"coarse": "#d62728", "fixed": "#1f77b4", "rule": "#2ca02c", "cadfr": "#9467bd"}
LABELS = {"coarse": "Coarse", "fixed": "Fixed-LTTO", "rule": "Rule-based", "cadfr": "CA-DFR"}


def vessel_surface(stride=4, level=0.5):
    from skimage import measure
    inside = np.load(CASE / "inside.npy", mmap_mode="r")
    sub = np.asarray(inside[::stride, ::stride, ::stride], dtype=np.float32)
    meta = {}
    for line in open(CASE / "meta.yaml", encoding="utf-8"):
        pass
    import yaml
    m = yaml.safe_load(open(CASE / "meta.yaml", encoding="utf-8"))
    vox = float(m["voxel"]) * 1000.0 * stride
    origin = np.asarray(m["origin_xyz"], float) * 1000.0
    verts, faces, _, _ = measure.marching_cubes(sub, level=level, spacing=(vox, vox, vox))
    verts = verts + origin
    return verts, faces


def main() -> int:
    FIG.mkdir(parents=True, exist_ok=True)
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    qs = man["queries"]
    rows = {r["query_id"]: r for r in csv.DictReader(open(RES / "physical_summary.csv", encoding="utf-8"))}
    psm = {}
    for r in csv.DictReader(open(RES / "physical_summary.csv", encoding="utf-8")):
        psm[(r["query_id"], r["arm"])] = r

    # ---------------- fig1 ----------------
    try:
        verts, faces = vessel_surface()
        tri_all = verts[faces]
        # 只保留查询区域附近的面片，避免整体包围盒把路线压成一点
        lo_q = np.array([60.0, 93.0, 24.0])
        hi_q = np.array([92.0, 120.0, 46.0])
        centroids = tri_all.mean(axis=1)
        keep = np.all((centroids > lo_q) & (centroids < hi_q), axis=1)
        tri = tri_all[keep][::3]
        fig = plt.figure(figsize=(18, 6.2))
        gs = fig.add_gridspec(1, 3, width_ratios=[1.15, 0.95, 1.0])
        ax = fig.add_subplot(gs[0, 0], projection="3d")
        ax.add_collection3d(Poly3DCollection(tri, alpha=0.24, facecolor="#d08c8c", edgecolor="none"))
        ax.set_xlim(lo_q[0], hi_q[0]); ax.set_ylim(lo_q[1], hi_q[1]); ax.set_zlim(lo_q[2], hi_q[2])
        sk = json.load(open(CASE / "centerline_graph.json", encoding="utf-8"))
        SP = np.asarray(sk["points"], float) * 1000.0
        for b_ in sk["branches"]:
            pid = np.asarray(b_["point_indices"], int)
            ax.plot(SP[pid, 0], SP[pid, 1], SP[pid, 2], color="0.55", lw=0.5, alpha=0.8)
        cmap = plt.get_cmap("tab10")
        for i, q in enumerate(qs):
            route = np.load(OUT / q["route_file"]).astype(float)
            ax.plot(route[:, 0], route[:, 1], route[:, 2], color=cmap(i), lw=2.2,
                    label=f"{q['query_id']} ({q['branch_sequence']})")
        S = np.asarray(qs[0]["start_mm"], float)
        ax.scatter([S[0]], [S[1]], [S[2]], c="k", s=90, marker="*", label="fixed start S")
        for i, q in enumerate(qs):
            G = np.asarray(q["goal_mm"], float)
            ax.scatter([G[0]], [G[1]], [G[2]], color=cmap(i), s=45, marker="o")
        ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
        ax.set_title("(a) local lumen + 8 shared-start queries", fontsize=9)
        ax.legend(fontsize=6, loc="upper left")
        ax.view_init(elev=18, azim=-72)

        axm = fig.add_subplot(gs[0, 1])
        axm.set_aspect("equal")
        for b_ in sk["branches"]:
            pid = np.asarray(b_["point_indices"], int)
            axm.plot(SP[pid, 0], SP[pid, 1], color="0.78", lw=0.5)
        axm.plot([S[0]], [S[1]], "k*", ms=13)
        from matplotlib.patches import Rectangle
        axm.add_patch(Rectangle((lo_q[0], lo_q[1]), hi_q[0] - lo_q[0], hi_q[1] - lo_q[1],
                                fill=False, ec="tab:red", lw=1.2))
        axm.set_title("(b) whole cerebral tree (top view)", fontsize=9)
        axm.set_xlabel("x (mm)"); axm.set_ylabel("y (mm)")

        ax2 = fig.add_subplot(gs[0, 2])
        ax2.set_aspect("equal")
        for b_ in sk["branches"]:
            pid = np.asarray(b_["point_indices"], int)
            ax2.plot(SP[pid, 0], SP[pid, 1], color="0.78", lw=0.7, zorder=0)
        for i, q in enumerate(qs):
            route = np.load(OUT / q["route_file"]).astype(float)
            ax2.plot(route[:, 0], route[:, 1], color=cmap(i), lw=2.2, zorder=3)
            G = np.asarray(q["goal_mm"], float)
            ax2.plot([G[0]], [G[1]], "o", color=cmap(i), ms=7, zorder=4)
            ax2.annotate(q["query_id"].split("_")[0], (G[0], G[1]), fontsize=8,
                         xytext=(4, 4), textcoords="offset points", color=cmap(i))
        ax2.plot([S[0]], [S[1]], "k*", ms=15, zorder=5)
        ax2.annotate("S", (S[0], S[1]), fontsize=11, xytext=(6, -12), textcoords="offset points")
        ax2.set_xlim(lo_q[0], hi_q[0]); ax2.set_ylim(lo_q[1], hi_q[1])
        ax2.set_title("(c) query routes (zoom)", fontsize=9)
        ax2.set_xlabel("x (mm)"); ax2.set_ylabel("y (mm)")
        ax2.grid(alpha=0.3)
        plt.tight_layout()
        plt.savefig(FIG / "fig1_scene_queries.png", dpi=170)
        plt.close()
        print("fig1 ok")
    except Exception as exc:  # noqa: BLE001
        print(f"fig1 failed: {exc}")

    # ---------------- fig2 ----------------
    reps = [q["query_id"] for q in qs if q["query_id"] in
            ("Q1_b155_12", "Q2_b156_18", "Q4_154_18", "Q7_24_26")]
    reps = reps or [q["query_id"] for q in qs[:4]]
    fig, axes = plt.subplots(2, len(reps[:4]), figsize=(18, 8))
    for k, qid in enumerate(reps[:4]):
        ax = axes[0, k]
        route = np.load(OUT / f"paths/centerline_route_{qid}.npy").astype(float)
        ax.plot(route[:, 0], route[:, 1], color="0.6", lw=3.2, ls=":", label="centerline route")
        for arm in ARMS:
            p = OUT / "paths" / qid / f"{arm}.npy"
            if p.is_file():
                P = np.load(p).astype(float) * 1000.0
                ax.plot(P[:, 0], P[:, 1], color=COLORS[arm], lw=1.5, alpha=0.95, label=LABELS[arm])
            f = RES / f"{qid}_{arm}_seed0.json"
            if f.is_file():
                js = json.load(open(f, encoding="utf-8"))
                tip = np.asarray([s["tip"] for s in js["steps"]], float)
                if tip.size:
                    ax.plot(tip[:, 0], tip[:, 1], color=COLORS[arm], lw=0.9, ls="--", alpha=0.85)
        G = np.asarray(next(x for x in qs if x["query_id"] == qid)["goal_mm"], float)
        S = np.asarray(next(x for x in qs if x["query_id"] == qid)["start_mm"], float)
        ax.plot([S[0]], [S[1]], "k*", ms=13)
        ax.plot([G[0]], [G[1]], "gX", ms=11)
        ax.set_aspect("equal"); ax.grid(alpha=0.3)
        ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
        ax.set_title(f"{qid}: reference paths (solid) and actual tip (dashed)", fontsize=9)
        if k == 0:
            ax.legend(fontsize=6, loc="best")

        ax = axes[1, k]
        for arm in ARMS:
            f = RES / f"{qid}_{arm}_seed0.json"
            if not f.is_file():
                continue
            js = json.load(open(f, encoding="utf-8"))
            fr = [s["frac_common"] for s in js["steps"]]
            ax.plot(np.arange(1, len(fr) + 1), fr, "-o", ms=3.5, color=COLORS[arm], label=LABELS[arm])
        ax.axhline(0.90, color="0.5", lw=0.8, ls="--")
        ax.set_ylim(0, 1.02); ax.grid(alpha=0.3)
        ax.set_xlabel("control step"); ax.set_ylabel("progression on common route")
        ax.set_title("progression (arrival needs >=0.90 and tip-goal <=2 mm)", fontsize=8)
    plt.tight_layout()
    plt.savefig(FIG / "fig2_paths_vs_trajectories.png", dpi=170)
    plt.close()
    print("fig2 ok")

    # ---------------- fig3 ----------------
    fig, axes = plt.subplots(2, 2, figsize=(13, 10))
    pairs = [("geom_kappa_max", "max_frac_common", "point-wise $\\kappa_{max}$ (1/mm)", "max progression ratio"),
             ("geom_kappa_win5_max", "max_frac_common", "device-scale $\\kappa$ max, 5 mm window (1/mm)", "max progression ratio"),
             ("geom_wall_min_esdf_mm", "contact_time_ratio", "path min ESDF clearance (mm)", "wall-interaction ratio"),
             ("min_gap_mm", "load_mean_mN", "executed min surface gap (mm)", "mean normal load (mN)")]
    cmap = plt.get_cmap("tab10")
    for ax, (xk, yk, xl, yl) in zip(axes.ravel(), pairs):
        for i, q in enumerate(qs):
            qid = q["query_id"]
            xs, ys = [], []
            for arm in ARMS:
                r = psm.get((qid, arm))
                if not r:
                    continue
                try:
                    xv, yv = float(r[xk]), float(r[yk])
                except (KeyError, TypeError, ValueError):
                    continue
                xs.append(xv); ys.append(yv)
            if xs:
                ax.plot(xs, ys, "-", color=cmap(i), alpha=0.35, lw=1)
                ax.scatter(xs, ys, color=cmap(i), s=34, label=qid if xk == "geom_kappa_max" else None)
        ax.set_xlabel(xl); ax.set_ylabel(yl); ax.grid(alpha=0.3)
    axes[0, 0].legend(fontsize=6, ncol=2)
    for ax, t in zip(axes.ravel(), ["(a)", "(b)", "(c)", "(d)"]):
        ax.set_title(t, loc="left", fontsize=10)
    plt.tight_layout()
    plt.savefig(FIG / "fig3_geometry_vs_physics.png", dpi=170)
    plt.close()
    print("fig3 ok")

    # ---------------- fig4 ----------------
    ag = list(csv.DictReader(open(RES / "geometry_physics_agreement.csv", encoding="utf-8")))
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.4))
    for ax, key, title in (
        (axes[0], "class_strict", "paper strict criterion\n($\\kappa_{max}\\leq1.5$, ESDF$\\geq$0.2, endpoint)"),
        (axes[1], "class_p95_diagnostic", "diagnostic criterion\n($\\kappa_{p95}\\leq1.5$, ESDF$\\geq$0.2)"),
    ):
        cats = ["1_feasible_arrived", "2_feasible_not_arrived",
                "3_infeasible_arrived", "4_infeasible_not_arrived"]
        counts = {a: [sum(1 for r in ag if r["arm"] == a and r[key] == c) for c in cats] for a in ARMS}
        bottom = np.zeros(len(cats))
        for a in ARMS:
            vals = np.asarray(counts[a], float)
            ax.bar(range(len(cats)), vals, bottom=bottom, color=COLORS[a], label=LABELS[a])
            bottom += vals
        ax.set_xticks(range(len(cats)))
        ax.set_xticklabels(["feasible\n+arrived", "feasible\nnot arrived", "infeasible\n+arrived", "infeasible\nnot arrived"], fontsize=8)
        ax.set_ylabel("num runs"); ax.set_title(title, fontsize=9)
        ax.legend(fontsize=7)
    # panel c: per-query progression grouped bar
    ax = axes[2]
    w = 0.2
    for j, arm in enumerate(ARMS):
        vals = [float(psm[(q["query_id"], arm)]["max_frac_common"]) if (q["query_id"], arm) in psm else np.nan for q in qs]
        ax.bar(np.arange(len(qs)) + (j - 1.5) * w, vals, width=w, color=COLORS[arm], label=LABELS[arm])
    ax.set_xticks(range(len(qs)))
    ax.set_xticklabels([q["query_id"].split("_")[0] for q in qs], fontsize=8)
    ax.set_ylabel("max progression ratio (common route)")
    ax.set_title("per-query progression", fontsize=9)
    ax.legend(fontsize=7)
    plt.tight_layout()
    plt.savefig(FIG / "fig4_agreement.png", dpi=170)
    plt.close()
    print("fig4 ok")

    # ---------------- fig5（真实仿真状态，需 --capture 复跑） ----------------
    caps = sorted(RES.glob("*_capture*.npz"))
    if caps:
        try:
            verts, faces = vessel_surface()
            tri = verts[faces][::6]
            n = len(caps)
            fig = plt.figure(figsize=(6 * min(n, 3), 6))
            for k, f in enumerate(caps[:3]):
                ax = fig.add_subplot(1, min(n, 3), k + 1, projection="3d")
                ax.add_collection3d(Poly3DCollection(tri, alpha=0.09, facecolor="#b0b0b0", edgecolor="none"))
                d = np.load(f)
                dev = d["device_samples_mm"]
                arm_p = d["arm_path"]
                ax.plot(arm_p[:, 0], arm_p[:, 1], arm_p[:, 2], color="0.35", lw=1.0, ls=":", label="reference path")
                if dev.size:
                    ax.plot(dev[:, 0], dev[:, 1], dev[:, 2], color="#d62728", lw=2.4, label="simulated device (live kinematics)")
                    ax.scatter([dev[0, 0]], [dev[0, 1]], [dev[0, 2]], c="#d62728", s=40, marker=">")
                ax.scatter([arm_p[0, 0]], [arm_p[0, 1]], [arm_p[0, 2]], c="k", s=70, marker="*", label="start S")
                ax.scatter([arm_p[-1, 0]], [arm_p[-1, 1]], [arm_p[-1, 2]], c="g", s=60, marker="X", label="goal G")
                c = dev.mean(0) if dev.size else arm_p.mean(0)
                ax.set_xlim(c[0] - 14, c[0] + 14); ax.set_ylim(c[1] - 14, c[1] + 14); ax.set_zlim(c[2] - 14, c[2] + 14)
                ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
                ax.set_title(f.name.replace("_capture.npz", ""), fontsize=8)
                ax.legend(fontsize=6, loc="upper left")
                ax.view_init(elev=16, azim=-70)
            plt.tight_layout()
            plt.savefig(FIG / "fig5_simulated_device_state.png", dpi=170)
            plt.close()
            print("fig5 ok")
        except Exception as exc:  # noqa: BLE001
            print(f"fig5 failed: {exc}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
