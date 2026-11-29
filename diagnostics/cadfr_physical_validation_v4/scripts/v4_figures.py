"""V4 图形：场景/路径、真实轨迹、几何-物理对照（用 rl_sim 环境运行）。"""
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
FIG = Path("/data1/wangtao/lerobot_training/deliverables/cadfr_physical_validation_v4/figures")
CASE = Path("/data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain")
ARMS = ("coarse", "fixed", "rule", "cadfr")
COLORS = {"coarse": "#d62728", "fixed": "#1f77b4", "rule": "#2ca02c", "cadfr": "#9467bd"}
LABELS = {"coarse": "Coarse", "fixed": "Fixed-LTTO", "rule": "Rule-based", "cadfr": "CA-DFR"}


def vessel_surface(stride=4, level=0.5):
    from skimage import measure
    import yaml
    inside = np.load(CASE / "inside.npy", mmap_mode="r")
    sub = np.asarray(inside[::stride, ::stride, ::stride], dtype=np.float32)
    m = yaml.safe_load(open(CASE / "meta.yaml", encoding="utf-8"))
    vox = float(m["voxel"]) * 1000.0 * stride
    origin = np.asarray(m["origin_xyz"], float) * 1000.0
    v, f, _, _ = measure.marching_cubes(sub, level=level, spacing=(vox, vox, vox))
    return v + origin, f


def main() -> int:
    FIG.mkdir(parents=True, exist_ok=True)
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))
    qs = man["queries"]
    ps = list(csv.DictReader(open(RES / "physical_summary_v4.csv", encoding="utf-8")))
    pm = {(r["query_id"], r["arm"], int(r["seed"])): r for r in ps}

    # fig1：血管 + 三条正式路径
    try:
        verts, faces = vessel_surface()
        tri_all = verts[faces]
        lo = np.array([45.0, 80.0, 0.0]); hi = np.array([100.0, 150.0, 70.0])
        c = tri_all.mean(1)
        tri = tri_all[np.all((c > lo) & (c < hi), axis=1)][::3]
        fig = plt.figure(figsize=(15, 6))
        ax = fig.add_subplot(121, projection="3d")
        ax.add_collection3d(Poly3DCollection(tri, alpha=0.10, facecolor="#d08c8c", edgecolor="none"))
        sk = json.load(open(CASE / "centerline_graph.json", encoding="utf-8"))
        SP = np.asarray(sk["points"], float) * 1000.0
        for b_ in sk["branches"]:
            pid = np.asarray(b_["point_indices"], int)
            ax.plot(SP[pid, 0], SP[pid, 1], SP[pid, 2], color="0.62", lw=0.5)
        cmap = plt.get_cmap("tab10")
        for i, q in enumerate(qs):
            r = np.load(OUT / q["route_file"]).astype(float)
            ax.plot(r[:, 0], r[:, 1], r[:, 2], color=cmap(i), lw=2.2,
                    label=f"{q['query_id']} ({q['branch']})")
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
        ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
        ax.set_title("(a) vessel + 3 frozen formal CA-DFR paths", fontsize=9)
        ax.legend(fontsize=7, loc="upper left")
        ax.view_init(elev=20, azim=-70)

        ax2 = fig.add_subplot(122)
        ax2.set_aspect("equal")
        for b_ in sk["branches"]:
            pid = np.asarray(b_["point_indices"], int)
            ax2.plot(SP[pid, 0], SP[pid, 1], color="0.8", lw=0.6)
        for i, q in enumerate(qs):
            r = np.load(OUT / q["route_file"]).astype(float)
            ax2.plot(r[:, 0], r[:, 1], color=cmap(i), lw=2.2, label=q["query_id"])
            ax2.plot([r[-1, 0]], [r[-1, 1]], "o", color=cmap(i), ms=7)
            ax2.annotate(q["query_id"], (r[-1, 0], r[-1, 1]), fontsize=8,
                         xytext=(4, 4), textcoords="offset points", color=cmap(i))
        ax2.plot([57.28], [86.30], "k*", ms=15)
        ax2.annotate("ICA entry", (57.28, 86.30), fontsize=9, xytext=(6, -12),
                     textcoords="offset points")
        ax2.set_xlabel("x (mm)"); ax2.set_ylabel("y (mm)")
        ax2.set_title("(b) top view: shared ICA entry → 3 targets", fontsize=9)
        ax2.grid(alpha=0.3)
        plt.tight_layout(); plt.savefig(FIG / "fig1_v4_paths.png", dpi=170); plt.close()
        print("fig1 ok")
    except Exception as e:  # noqa: BLE001
        print("fig1 failed", e)

    # fig2：三查询 × 四臂参考路径 + 实际尖端轨迹（seed 0）
    fig, axes = plt.subplots(2, 3, figsize=(17, 9))
    for k, q in enumerate(qs):
        qid = q["query_id"]
        ax = axes[0, k]
        route = np.load(OUT / q["route_file"]).astype(float)
        ax.plot(route[:, 0], route[:, 1], color="0.6", lw=3.0, ls=":", label="structural route")
        for arm in ARMS:
            P = np.load(OUT / "paths" / qid / f"{arm}.npy").astype(float) * 1000.0
            ax.plot(P[:, 0], P[:, 1], color=COLORS[arm], lw=1.4, label=LABELS[arm])
            f = RES / f"{qid}_{arm}_seed0.json"
            if f.is_file():
                d = json.load(open(f, encoding="utf-8"))
                tip = np.asarray([s["tip"] for s in d["steps"]], float)
                if tip.size:
                    ax.plot(tip[:, 0], tip[:, 1], color=COLORS[arm], lw=0.9, ls="--", alpha=0.9)
        ax.plot([route[-1, 0]], [route[-1, 1]], "gX", ms=10)
        ax.set_aspect("equal"); ax.grid(alpha=0.3)
        ax.set_title(f"{qid}: paths (solid) + real tip (dashed)", fontsize=8)
        ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)")
        if k == 0:
            ax.legend(fontsize=6)
        ax2 = axes[1, k]
        for arm in ARMS:
            f = RES / f"{qid}_{arm}_seed0.json"
            if not f.is_file():
                continue
            d = json.load(open(f, encoding="utf-8"))
            fr = [s["frac_common"] for s in d["steps"]]
            ax2.plot(np.arange(1, len(fr) + 1), fr, "-o", ms=2.5, color=COLORS[arm], label=LABELS[arm])
        ax2.axhline(0.90, color="0.5", lw=0.8, ls="--")
        ax2.set_ylim(0, 1.02); ax2.grid(alpha=0.3)
        ax2.set_xlabel("control step"); ax2.set_ylabel("progression on common route")
        ax2.set_title(f"{qid}: progression (budget 60 steps)", fontsize=8)
    plt.tight_layout(); plt.savefig(FIG / "fig2_v4_trajectories.png", dpi=170); plt.close()
    print("fig2 ok")

    # fig3：几何-物理对照（点 = 查询×臂，取 seed 中位）
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.6))
    pairs = [("geom_kappa_max", "max_frac_common", "κ_max (P_s, 1/mm)", "max progression ratio"),
             ("geom_kappa_p99", "contact_time_ratio", "κ99 (P_s, 1/mm)", "wall-interaction ratio"),
             ("min_gap_mm", "load_mean_mN", "executed min gap (mm)", "mean normal load (mN)")]
    cmap = plt.get_cmap("tab10")
    for ax, (xk, yk, xl, yl) in zip(axes, pairs):
        for i, q in enumerate(qs):
            qid = q["query_id"]
            xs, ys = [], []
            for arm in ARMS:
                vals = [(float(pm[(qid, arm, s)][xk]), float(pm[(qid, arm, s)][yk]))
                        for s in (0, 1) if (qid, arm, s) in pm]
                if not vals:
                    continue
                xs.append(float(np.mean([v[0] for v in vals])))
                ys.append(float(np.mean([v[1] for v in vals])))
            if xs:
                ax.plot(xs, ys, "-", color=cmap(i), alpha=0.5, lw=1)
                ax.scatter(xs, ys, color=cmap(i), s=40, label=qid)
        ax.set_xlabel(xl); ax.set_ylabel(yl); ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7)
    plt.tight_layout(); plt.savefig(FIG / "fig3_v4_geometry_physics.png", dpi=170); plt.close()
    print("fig3 ok")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
