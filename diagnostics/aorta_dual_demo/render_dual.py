"""渲染腹主动脉双器械运行视频（真实 BeamAdapter DOF；线宽仅用于显示）。"""
import argparse
import os

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
N_PTS = 240


def resample_n(poly, n=N_PTS):
    poly = np.asarray(poly, float)
    if len(poly) < 2 or np.linalg.norm(np.diff(poly, axis=0)).sum() < 1e-9:
        return np.tile(poly[:1] if len(poly) else np.zeros((1, 3)), (n, 1))
    seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    u = np.linspace(0.0, s[-1], n)
    return np.stack([np.interp(u, s, poly[:, k]) for k in range(3)], axis=1)


def split_instruments(dof, ins):
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(dof, axis=0), axis=1))])
    ins_w, ins_c = float(ins[0]), float(ins[1])
    arc_cath = max(0.0, ins_w - ins_c)

    def take(a, b):
        b = min(b, cum[-1])
        if b <= a + 1e-6:
            return np.zeros((0, 3))
        mask = (cum >= a) & (cum <= b)
        pts = list(dof[mask])
        for target, front in ((a, True), (b, False)):
            k = int(np.searchsorted(cum, target) - 1)
            k = max(0, min(k, len(dof) - 2))
            t = (target - cum[k]) / max(cum[k + 1] - cum[k], 1e-9)
            p = dof[k] + t * (dof[k + 1] - dof[k])
            pts.insert(0, p) if front else pts.append(p)
        return np.asarray(pts)

    wire = take(0.0, arc_cath)
    cath = take(arc_cath, cum[-1]) if ins_c > 1e-6 else np.zeros((0, 3))
    return wire, cath


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case-dir", default="run_full")
    ap.add_argument("--case", default="full")
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--out", default=os.path.join(HERE, "video"))
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    z = np.load(os.path.join(HERE, a.case_dir, f"{a.case}.npz"))
    dofs, ins, path = z["dof"], z["ins"], z["path"]
    T = len(dofs)
    idx = np.linspace(0, T - 1, a.frames).round().astype(int)
    print("states", T, "frames", a.frames)

    m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))

    # 参考路径
    ref_pts = resample_n(path, 400)
    ref_line = pv.lines_from_points(ref_pts)

    def tangent_at(p):
        d = np.linalg.norm(path - p[None, :], axis=1)
        k = int(np.argmin(d))
        k0, k1 = max(0, k - 6), min(len(path) - 1, k + 6)
        v = path[k1] - path[k0]
        n = np.linalg.norm(v)
        return v / n if n > 1e-9 else np.array([0.0, 0.0, -1.0])

    pl = pv.Plotter(shape=(1, 2), off_screen=True, window_size=(1500, 800))
    try:
        pl.enable_depth_peeling(0)
    except Exception:
        pass
    actors = {}
    init = np.tile(np.array([[0.0, 0.0, 0.0]]), (N_PTS, 1))
    for c in range(2):
        pl.subplot(0, c)
        pl.set_background("#f7f7f5")
        pl.add_mesh(m, color="#d9cfb8", opacity=0.18, smooth_shading=True)
        pl.add_mesh(ref_line, color="#b9c7da", line_width=2)
        actors[("cath", c)] = pl.add_mesh(
            pv.lines_from_points(init), color="#1f5fbf", line_width=6)
        actors[("wire", c)] = pl.add_mesh(
            pv.lines_from_points(init.copy()), color="#d62728", line_width=3)
        if c == 0:
            pl.add_text("guidewire + microcatheter", position="upper_left",
                        font_size=12, color="#333333")
            pl.add_text("red wire 0.203/0.305 mm | blue catheter 0.50/0.90 mm"
                        "  (line width for display)", position="lower_left",
                        font_size=8, color="#666666")
        else:
            pl.add_text("overview", position="upper_left", font_size=12, color="#333333")
        pl.camera.view_angle = 55

    pl.subplot(0, 0)
    pl.show(auto_close=False)

    for fi, t in enumerate(idx):
        dof = dofs[t]
        wire, cath = split_instruments(dof, ins[t])
        tip = dof[0]
        wp = resample_n(wire)
        cp = resample_n(cath) if len(cath) >= 2 else np.tile(wp[-1], (N_PTS, 1))
        for c in range(2):
            actors[("wire", c)].mapper.dataset.points = wp
            actors[("cath", c)].mapper.dataset.points = cp

        tan = tangent_at(tip)
        ref = np.array([0.0, 0.0, 1.0]) if abs(tan[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
        side = np.cross(tan, ref)
        side /= max(np.linalg.norm(side), 1e-9)
        up = np.cross(side, tan)
        ctip = cath[0] if len(cath) >= 2 else tip - 30.0 * tan
        focal = 0.5 * (tip + ctip)
        pl.subplot(0, 0)
        pl.camera_position = [tuple(focal + 110.0 * side + 50.0 * up),
                             tuple(focal), tuple(up)]
        pl.camera.clipping_range = (1.0, 900.0)
        pl.subplot(0, 1)
        pl.camera_position = [(450.0, 400.0, -150.0), (-20.0, 0.0, -260.0), (0, 0, 1)]
        pl.camera.clipping_range = (1.0, 2000.0)
        pl.render()
        if a.test and fi not in (0, len(idx) // 2, len(idx) - 1):
            continue
        pl.screenshot(os.path.join(a.out, f"frame_{fi:04d}.png"))
    pl.close()
    print("written", a.out)


if __name__ == "__main__":
    main()
