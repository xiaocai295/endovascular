"""腹主动脉总览：同一路径，左成功（参考路径）/ 右失败（真实双器械错支）。

渲染：脑血管风格——血管表面 + 导丝/导管 tube 几何。
显示半径放大（真实物理半径 0.1015/0.25 mm），图中标注。
"""
import os

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "video_pair")
os.makedirs(OUT, exist_ok=True)

R_WIRE = 1.2   # mm，显示半径
R_CATH = 2.2   # mm，显示半径

z = np.load(os.path.join(HERE, "run_full/full.npz"))
dofs, ins, path = z["dof"], z["ins"], z["path"]
T = len(dofs)


def arc(poly):
    d = np.linalg.norm(np.diff(poly, axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(d)])


def point_at(poly, sarr, s):
    s = float(np.clip(s, 0, sarr[-1]))
    k = int(np.searchsorted(sarr, s, side="right") - 1)
    k = min(max(k, 0), len(poly) - 2)
    t = (s - sarr[k]) / max(sarr[k + 1] - sarr[k], 1e-12)
    return poly[k] + t * (poly[k + 1] - poly[k])


def seg_between(poly, sarr, a, b):
    a = float(np.clip(a, 0, sarr[-1]))
    b = float(np.clip(b, 0, sarr[-1]))
    if b <= a + 1e-6:
        return np.zeros((0, 3))
    pts = [point_at(poly, sarr, a)]
    mask = (sarr > a) & (sarr < b)
    pts.extend(poly[mask])
    pts.append(point_at(poly, sarr, b))
    return np.asarray(pts)


def project(p, poly, sarr):
    a = poly[:-1]
    ab = poly[1:] - a
    den = np.maximum((ab * ab).sum(1), 1e-12)
    t = np.clip(((p[None, :] - a) * ab).sum(1) / den, 0, 1)
    q = a + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    return float(d[k]), float(sarr[k] + t[k] * (sarr[k + 1] - sarr[k]))


def split_real(dof, insw, insc):
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(dof, axis=0), axis=1))])
    arc_cath = max(0.0, insw - insc)

    def take(a, b):
        b = min(b, cum[-1])
        if b <= a + 1e-6:
            return np.zeros((0, 3))
        m = (cum >= a) & (cum <= b)
        pts = list(dof[m])
        for target, front in ((a, True), (b, False)):
            k = int(np.searchsorted(cum, target) - 1)
            k = max(0, min(k, len(dof) - 2))
            t = (target - cum[k]) / max(cum[k + 1] - cum[k], 1e-9)
            p = dof[k] + t * (dof[k + 1] - dof[k])
            pts.insert(0, p) if front else pts.append(p)
        return np.asarray(pts)

    return take(0, arc_cath), take(arc_cath, cum[-1])


s_path = arc(path)
tips = np.asarray([d[0] for d in dofs])
arc_t = np.array([project(t, path, s_path)[1] for t in tips])
i_b = int(np.argmax(arc_t >= 206.0))
print("bifurcation at real step", i_b, "arc", arc_t[i_b])

# 帧规划：0..f_b 走到分叉；之后成功到终点，失败继续真实 DOF
FR = 240
f_b = int(FR * 0.62)
f_end = int(FR * 0.88)

m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))
cam = [(0, 650, -250), (-20, 5, -280), (0, 0, 1)]

pl = pv.Plotter(shape=(1, 2), off_screen=True, window_size=(1200, 860))
pl.set_background("#0b0d10")


def add_tube(sub, pts, r, color):
    if len(pts) < 2 or np.linalg.norm(np.diff(pts, axis=0)).sum() < 1e-6:
        return None
    # 去重 + 抽稀
    keep = [0]
    for i in range(1, len(pts)):
        if np.linalg.norm(pts[i] - pts[keep[-1]]) > 1e-6:
            keep.append(i)
    pts = pts[keep]
    if len(pts) < 2:
        return None
    if len(pts) > 120:
        k = np.linspace(0, len(pts) - 1, 120).astype(int)
        pts = pts[k]
    tube = pv.lines_from_points(pts).tube(radius=r, n_sides=12)
    return sub.add_mesh(tube, color=color, lighting=False)


for c in range(2):
    pl.subplot(0, c)
    pl.set_background("#0b0d10")
    pl.add_mesh(m, color="#ccd2da", opacity=0.35, smooth_shading=True)
    pl.add_mesh(pv.lines_from_points(path[::2]), color="#46505c", line_width=1)
    pl.camera_position = cam
    pl.camera.view_angle = 45
    pl.camera.clipping_range = (1.0, 2000.0)
    if c == 0:
        pl.add_text("SUCCESS  |  reaches target branch", position="upper_left",
                    font_size=14, color="#7fb3ff")
        pl.add_text("reference path following (idealized)", position="lower_left",
                    font_size=9, color="#8a94a3")
    else:
        pl.add_text("FAILURE  |  wrong branch (real dual-instrument run)",
                    position="upper_left", font_size=13, color="#ff6b6b")
        pl.add_text("real BeamAdapter trajectory, 320 steps", position="lower_left",
                    font_size=9, color="#8a94a3")
    pl.add_points(np.array([path[-1]]), color="#25d0c0", point_size=12,
                  render_points_as_spheres=True)

pl.subplot(0, 0)
pl.show(auto_close=False)

old = {(0, "w"): None, (0, "c"): None, (1, "w"): None, (1, "c"): None}
for f in range(FR):
    # 成功：沿参考路径
    if f <= f_b:
        s_ok = s_path[-1] * (f / max(f_b, 1)) * (206.0 / s_path[-1])
    elif f <= f_end:
        u = (f - f_b) / max(f_end - f_b, 1)
        s_ok = 206.0 + (s_path[-1] - 206.0) * u
    else:
        s_ok = s_path[-1]
    wire_ok = seg_between(path, s_path, max(0.0, s_ok - 40.0), s_ok)
    cath_ok = seg_between(path, s_path, max(0.0, s_ok - 190.0), max(0.0, s_ok - 40.0))

    # 失败：真实 DOF
    if f <= f_b:
        step = int(round(i_b * f / max(f_b, 1)))
    else:
        u = (f - f_b) / max(FR - 1 - f_b, 1)
        step = int(round(i_b + (T - 1 - i_b) * u))
    step = min(max(step, 0), T - 1)
    wire_f, cath_f = split_real(dofs[step], float(ins[step][0]), float(ins[step][1]))

    for c, wpts, cpts in ((0, wire_ok, cath_ok), (1, wire_f, cath_f)):
        pl.subplot(0, c)
        if old[(c, "w")] is not None:
            pl.remove_actor(old[(c, "w")])
        if old[(c, "c")] is not None:
            pl.remove_actor(old[(c, "c")])
        old[(c, "w")] = add_tube(pl, wpts, R_WIRE, "#d62728")
        old[(c, "c")] = add_tube(pl, cpts, R_CATH, "#1f5fbf")
    pl.render()
    pl.screenshot(os.path.join(OUT, f"frame_{f:04d}.png"))

pl.close()
print("written", OUT)
