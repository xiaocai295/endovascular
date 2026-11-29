"""07: 生成关键图表（2D 统计 + 3D 局部对比）。

输出: figures/*.png
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gbcommon as gb

OUT = gb.OUT_DIR / "results"
FIG = gb.OUT_DIR / "figures"
CACHE = Path("/tmp/gb_cache")
FIG.mkdir(parents=True, exist_ok=True)

KEY_BRANCH = ["brain_branch_1", "brain_branch_49", "brain_branch_51",
              "brain_branch_116", "brain_branch_65", "brain_branch_37"]
JUNCTIONS = {
    "49_to_51": np.array([93.23, 99.21, 38.95]),
    "51_to_116": np.array([93.78, 108.85, 34.31]),
    "116_to_65": np.array([95.87, 110.73, 39.23]),
}


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


def fig_surface_deviation():
    d = np.load(OUT / "surface_distance_samples.npz")
    c2r = d["d_c2r"]; r2c = d["d_r2c"]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2), constrained_layout=True)
    bins = np.linspace(0, 0.05, 101)
    ax[0].hist(c2r, bins=bins, alpha=0.65, label="collision vertex → raw surface", color="#1f77b4")
    ax[0].hist(r2c, bins=bins, alpha=0.6, label="raw surface sample → collision", color="#d62728")
    for x, c, lab in ((0.1016, "k", "wire tip radius 0.102 mm"),
                      (0.25, "0.4", "catheter tip radius 0.25 mm")):
        ax[0].axvline(x, ls="--", lw=1.2, color=c, label=lab)
    ax[0].set_xlabel("unsigned surface distance (mm)")
    ax[0].set_ylabel("count")
    ax[0].set_title("A. Bidirectional surface distance (95% decimation)")
    ax[0].legend(fontsize=7, loc="upper right")
    ax[0].set_yscale("log")
    ax[0].grid(alpha=0.25)

    for arr, c, lab in ((c2r, "#1f77b4", "collision→raw"), (r2c, "#d62728", "raw→collision")):
        x = np.sort(arr)
        y = np.arange(1, len(x) + 1) / len(x)
        ax[1].plot(x, y, color=c, lw=1.6, label=lab)
    ax[1].axvline(0.02, ls=":", color="0.3", label="20 µm")
    ax[1].axvline(0.10, ls=":", color="0.5", label="100 µm")
    ax[1].set_xlim(0, 0.06)
    ax[1].set_xlabel("unsigned surface distance (mm)")
    ax[1].set_ylabel("cumulative fraction")
    ax[1].set_title("B. CDF (max 0.0284 / 0.0436 mm)")
    ax[1].legend(fontsize=7, loc="lower right")
    ax[1].grid(alpha=0.25)
    fig.savefig(FIG / "fig01_surface_deviation.png", dpi=200)
    plt.close(fig)
    log("fig01")


def fig_triangle_scale():
    st = json.load(open(OUT / "mesh_global_stats.json"))
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2), constrained_layout=True)
    names = ["raw_stl", "collision_obj", "visual_obj"]
    labels = ["raw STL\n3.64M tri", "collision OBJ\n182k tri (5%)", "visual OBJ\n36k tri (1%)"]
    colors = ["#2ca02c", "#1f77b4", "#9467bd"]
    keys = ["p50", "p95", "p99", "max"]
    x = np.arange(len(keys))
    w = 0.26
    for i, (n, lab, c) in enumerate(zip(names, labels, colors)):
        q = st[n]["quality"]["edge_len_mm"]
        ax[0].bar(x + (i - 1) * w, [q[k] for k in keys], w, label=lab, color=c, alpha=0.85)
    ax[0].set_xticks(x); ax[0].set_xticklabels(["p50", "p95", "p99", "max"])
    ax[0].set_yscale("log")
    ax[0].set_ylabel("triangle edge length (mm)")
    ax[0].set_title("A. Edge length: collision is ~5× coarser than raw")
    for y, t in ((0.203, "wire Ø0.203"), (0.50, "catheter Ø0.50"), (0.15, "LMD contact 0.15")):
        ax[0].axhline(y, ls="--", lw=0.9, color="0.35")
        ax[0].text(3.42, y, t, fontsize=6.5, va="bottom", ha="right", color="0.3")
    ax[0].legend(fontsize=7)
    ax[0].grid(alpha=0.25, axis="y")

    ks = ["p50", "p95", "p99", "max"]
    for i, (n, lab, c) in enumerate(zip(names, labels, colors)):
        q = st[n]["quality"]["dihedral_angle_deg"]
        ax[1].bar(x + (i - 1) * w, [q[k] for k in ks], w, label=lab.split("\n")[0], color=c, alpha=0.85)
    ax[1].set_xticks(x); ax[1].set_xticklabels(["p50", "p95", "p99", "max"])
    ax[1].set_ylabel("adjacent-face angle (deg)")
    ax[1].set_title("B. Normal change across shared edges")
    ax[1].legend(fontsize=7)
    ax[1].grid(alpha=0.25, axis="y")
    fig.savefig(FIG / "fig02_triangle_scale.png", dpi=200)
    plt.close(fig)
    log("fig02")


def fig_branch_sections():
    rows = []
    import csv
    with open(OUT / "path_clearance_comparison.csv", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    fig, axes = plt.subplots(2, 3, figsize=(13, 6.2), constrained_layout=True)
    for ax, b in zip(axes.ravel(), KEY_BRANCH):
        rr = [r for r in rows if r["branch"] == b]
        s = np.array([float(r["arc_mm"]) for r in rr])
        raw = np.array([float(r["dist_to_raw_wall_mm"]) for r in rr])
        col = np.array([float(r["dist_to_coll_wall_mm"]) for r in rr])
        ax.plot(s, raw, color="#2ca02c", lw=1.5, label="raw STL")
        ax.plot(s, col, color="#1f77b4", lw=1.5, ls="--", label="collision OBJ")
        ax2 = ax.twinx()
        ax2.fill_between(s, col - raw, 0, color="#d62728", alpha=0.25, lw=0)
        ax2.set_ylim(-0.03, 0.03)
        ax2.set_yticks([-0.02, 0, 0.02])
        ax2.tick_params(axis="y", labelsize=6, colors="#d62728")
        if b == KEY_BRANCH[1]:
            ax2.set_ylabel("collision − raw (mm)", color="#d62728", fontsize=7)
        ax.set_title(f"{b.replace('brain_branch_','branch ')}", fontsize=9)
        ax.set_xlabel("arc length (mm)", fontsize=7)
        ax.set_ylabel("path → wall gap (mm)", fontsize=7)
        ax.tick_params(labelsize=6)
        ax.grid(alpha=0.25)
        if b == KEY_BRANCH[0]:
            ax.legend(fontsize=6.5, loc="lower left")
    fig.suptitle("Reference path clearance to wall: raw STL vs collision OBJ (red = collision − raw)", fontsize=10)
    fig.savefig(FIG / "fig03_branch_path_clearance.png", dpi=200)
    plt.close(fig)
    log("fig03")


def fig_branch37_detail():
    import csv
    with open(OUT / "path_clearance_comparison.csv", encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r["branch"] == "brain_branch_37"]
    s = np.array([float(r["arc_mm"]) for r in rows])
    raw = np.array([float(r["dist_to_raw_wall_mm"]) for r in rows])
    col = np.array([float(r["dist_to_coll_wall_mm"]) for r in rows])
    P = np.array([[float(r["x_mm"]), float(r["y_mm"]), float(r["z_mm"])] for r in rows])

    fig, ax = plt.subplots(2, 1, figsize=(10, 6.2), constrained_layout=True,
                           gridspec_kw={"height_ratios": [2, 1]})
    ax[0].plot(s, raw, color="#2ca02c", lw=2, label="raw STL")
    ax[0].plot(s, col, color="#1f77b4", lw=1.6, ls="--", label="collision OBJ")
    for name, p in JUNCTIONS.items():
        i = int(np.argmin(np.linalg.norm(P - p, axis=1)))
        d = np.linalg.norm(P - p, axis=1)[i]
        if d < 3.0:
            ax[0].axvline(s[i], color="0.4", ls=":", lw=1)
            ax[0].text(s[i], ax[0].get_ylim()[1] * 0.92, name, rotation=90,
                       fontsize=7, va="top", ha="right", color="0.25")
    ax[0].set_ylabel("path → wall gap (mm)")
    ax[0].set_title("branch_37 reference path: wall clearance along arc (129.0 mm)")
    ax[0].legend(fontsize=8)
    ax[0].grid(alpha=0.3)
    ax[1].plot(s, col - raw, color="#d62728", lw=1.2)
    ax[1].axhline(0, color="0.5", lw=0.8)
    ax[1].set_ylim(-0.03, 0.02)
    ax[1].set_xlabel("arc length (mm)")
    ax[1].set_ylabel("collision − raw (mm)")
    ax[1].grid(alpha=0.3)
    fig.savefig(FIG / "fig04_branch37_path_clearance.png", dpi=200)
    plt.close(fig)
    log("fig04")


def slice_segments(V, F, origin, normal):
    """返回三角网与平面的交线段（3D 端点对）。"""
    V = np.asarray(V, float); F = np.asarray(F)
    d = (V - origin) @ normal
    td = d[F]
    segs = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        a, b = F[:, i], F[:, j]
        da, db = td[:, i], td[:, j]
        m = da * db < 0
        if not m.any():
            continue
        t = da[m] / (da[m] - db[m])
        p = V[a[m]] + t[:, None] * (V[b[m]] - V[a[m]])
        segs.append(p)
    if not segs:
        return np.zeros((0, 2, 3))
    p = np.vstack(segs)
    if len(p) % 2:
        p = p[:-1]
    return p.reshape(-1, 2, 3)


def fig_polar_sections():
    import csv
    raw = np.load(CACHE / "raw_welded.npz")
    coll = np.load(CACHE / "collision_obj.npz")
    q_raw = gb.SurfaceQuery(raw["V"], raw["F"], "raw")
    q_col = gb.SurfaceQuery(coll["V"], coll["F"], "coll")
    branches = {b["name"]: b for b in gb.load_branches()["branches"]}
    parent = {"49_to_51": "brain_branch_51", "51_to_116": "brain_branch_116",
              "116_to_65": "brain_branch_65"}
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.4), subplot_kw={"projection": "polar"},
                             constrained_layout=True)
    n_rays = 72
    for ax, (name, p) in zip(axes, JUNCTIONS.items()):
        b = branches[parent[name]]
        P = np.asarray(b["coordinates"], float)
        i = int(np.argmin(np.linalg.norm(P - p, axis=1)))
        t = P[min(i + 1, len(P) - 1)] - P[max(i - 1, 0)]
        rr, ang_r = q_raw.cross_section_radius(p, t, n_rays)
        rc, ang_c = q_col.cross_section_radius(p, t, n_rays)
        theta = np.linspace(0, 2 * np.pi, n_rays, endpoint=False)
        ax.plot(theta, np.nan_to_num(ang_r, nan=0.0), color="#2ca02c", lw=1.6, label="raw")
        ax.plot(theta, np.nan_to_num(ang_c, nan=0.0), color="#1f77b4", lw=1.4, ls="--", label="collision")
        ax.fill_between(theta, 0, np.nan_to_num(ang_c, nan=0.0), color="#1f77b4", alpha=0.10)
        ax.set_title(f"{name}\nmin r raw {rr:.3f} / coll {rc:.3f} mm", fontsize=8)
        ax.tick_params(labelsize=6)
        ax.set_rlim(0, max(np.nanmax(ang_r), 0.1) * 1.15)
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=6.5, loc="lower right")
    fig.suptitle("Lumen cross-section at key junctions (radial wall distance from centerline)", fontsize=9)
    fig.savefig(FIG / "fig05_junction_cross_sections.png", dpi=200)
    plt.close(fig)
    log("fig05")


def make_pv():
    import pyvista as pv
    raw = np.load(CACHE / "raw_welded.npz")
    coll = np.load(CACHE / "collision_obj.npz")
    pr = pv.wrap(gb.polydata(raw["V"], raw["F"]))
    pc = pv.wrap(gb.polydata(coll["V"], coll["F"]))
    return pv, pr, pc, raw, coll


def crop(mesh, center, radius):
    c = np.asarray(mesh.points)
    tri = c  # cell centers via points averaging
    # 用 cell 的 3 个点索引求中心
    from vtk.util.numpy_support import vtk_to_numpy
    offs = vtk_to_numpy(mesh.GetPolys().GetOffsetsArray())
    conn = vtk_to_numpy(mesh.GetPolys().GetConnectivityArray())
    ids = conn.reshape(-1, 3)
    cen = c[ids].mean(1)
    sel = np.where(np.linalg.norm(cen - center, axis=1) < radius)[0]
    return mesh.extract_cells(sel)


def fig_junction_3d():
    import pyvista as pv
    pv.OFF_SCREEN = True
    _, pr, pc, _, _ = make_pv()
    branches = {b["name"]: b for b in gb.load_branches()["branches"]}

    views = {
        "49_to_51": [np.array([-0.35, 0.45, -0.82]), np.array([0.95, 0.10, 0.29])],
        "51_to_116": [np.array([0.25, 0.55, 0.80]), np.array([0.95, -0.20, 0.24])],
        "116_to_65": [np.array([0.35, 0.20, 0.92]), np.array([0.95, 0.25, -0.18])],
    }
    for name, center in JUNCTIONS.items():
        pl = pv.Plotter(off_screen=True, window_size=(1400, 720), shape=(1, 2))
        prc = crop(pr, center, 4.5)
        pcc = crop(pc, center, 4.5)
        for k, cam_dir in enumerate(views[name]):
            cam_dir = cam_dir / np.linalg.norm(cam_dir)
            pl.subplot(0, k)
            rc = prc.clip(normal=-cam_dir, origin=center, invert=False)
            cc = pcc.clip(normal=-cam_dir, origin=center, invert=False)
            pl.add_mesh(rc, color="#d0d0d0", opacity=0.55, smooth_shading=True)
            pl.add_mesh(cc, color="#1f77b4", opacity=0.30, show_edges=True,
                        edge_color="#1f77b4", line_width=0.7)
            for bn, bc in (("brain_branch_51", "#ff7f0e"), ("brain_branch_116", "#d62728"),
                           ("brain_branch_65", "#2ca02c"), ("brain_branch_37", "#9467bd"),
                           ("brain_branch_49", "#8c564b"), ("brain_branch_48", "#17becf")):
                b = branches[bn]
                P = np.asarray(b["coordinates"], float)
                if np.linalg.norm(P - center, axis=1).min() > 3.0:
                    continue
                pl.add_mesh(pv.lines_from_points(P).tube(radius=0.06), color=bc)
            pl.camera.position = center + cam_dir * 16.0
            pl.camera.focal_point = center
            pl.camera.up = (0, 0, 1)
            pl.add_text("raw STL (grey) | collision OBJ (blue, edges) | cut-away half-space",
                        font_size=8, position="lower_left")
            pl.show_axes()
        pl.screenshot(FIG / f"fig06_junction_{name}.png")
        pl.close()
        log(f"fig06_{name}")


def fig_deviation_map():
    import pyvista as pv
    pv.OFF_SCREEN = True
    raw = np.load(CACHE / "raw_welded.npz")
    coll = np.load(CACHE / "collision_obj.npz")
    Vc = np.asarray(coll["V"], float)
    q = gb.SurfaceQuery(raw["V"], raw["F"], "raw")
    Q, d, cid = q.closest(Vc)
    s = np.sign(np.einsum("ij,ij->i", Vc - Q, q.face_normals[cid])) * d
    pc = pv.wrap(gb.polydata(coll["V"], coll["F"]))
    pc.point_data["signed_dev_mm"] = s
    branches = {b["name"]: b for b in gb.load_branches()["branches"]}

    pl = pv.Plotter(off_screen=True, window_size=(1500, 760), shape=(1, 2))
    for k, view in enumerate(["xy", "xz"]):
        pl.subplot(0, k)
        pl.add_mesh(pc, scalars="signed_dev_mm", cmap="coolwarm", clim=(-0.03, 0.03),
                    smooth_shading=True,
                    scalar_bar_args={"title": "collision − raw (mm)", "n_labels": 5,
                                     "fmt": "%.3f", "vertical": True, "title_font_size": 12,
                                     "label_font_size": 10})
        for bn, bc in (("brain_branch_1", "#00cc00"), ("brain_branch_37", "#cc00cc")):
            P = np.asarray(branches[bn]["coordinates"], float)
            pl.add_mesh(pv.lines_from_points(P).tube(radius=0.35), color=bc)
        if view == "xy":
            pl.view_xy(); pl.add_text("axial (XY)", font_size=12)
        else:
            pl.view_xz(); pl.add_text("coronal (XZ)", font_size=12)
        pl.camera.zoom(1.35)
    pl.screenshot(FIG / "fig07_deviation_map.png")
    pl.close()
    log("fig07")


def fig_deviation_junction():
    import pyvista as pv
    pv.OFF_SCREEN = True
    raw = np.load(CACHE / "raw_welded.npz")
    coll = np.load(CACHE / "collision_obj.npz")
    Vc = np.asarray(coll["V"], float)
    q = gb.SurfaceQuery(raw["V"], raw["F"], "raw")
    Q, d, cid = q.closest(Vc)
    s = np.sign(np.einsum("ij,ij->i", Vc - Q, q.face_normals[cid])) * d
    pc = pv.wrap(gb.polydata(coll["V"], coll["F"]))
    pc.point_data["signed_dev_mm"] = s
    center = JUNCTIONS["51_to_116"]
    patch = crop(pc, center, 4.0)
    pl = pv.Plotter(off_screen=True, window_size=(1400, 700), shape=(1, 2))
    for k, cam_dir in enumerate([np.array([0.25, 0.55, 0.80]), np.array([0.95, -0.20, 0.24])]):
        cam_dir = cam_dir / np.linalg.norm(cam_dir)
        pl.subplot(0, k)
        cc = patch.clip(normal=-cam_dir, origin=center, invert=False)
        pl.add_mesh(cc, scalars="signed_dev_mm", cmap="coolwarm", clim=(-0.03, 0.03),
                    show_edges=True, edge_color="gray", line_width=0.5,
                    scalar_bar_args={"title": "collision − raw (mm)", "n_labels": 5,
                                     "fmt": "%.3f", "vertical": False,
                                     "position_x": 0.25, "position_y": 0.02,
                                     "width": 0.5, "height": 0.10})
        pl.camera.position = center + cam_dir * 11.0
        pl.camera.focal_point = center
        pl.camera.up = (0, 0, 1)
        pl.add_text("51→116 junction: signed deviation of collision vertices",
                    font_size=10, position="upper_left")
    pl.screenshot(FIG / "fig08_deviation_junction_51_116.png")
    pl.close()
    log("fig08")


if __name__ == "__main__":
    fig_surface_deviation()
    fig_triangle_scale()
    fig_branch_sections()
    fig_branch37_detail()
    fig_polar_sections()
    fig_deviation_map()
    fig_junction_3d()
    fig_deviation_junction()
