#!/usr/bin/env python
"""device_collision_resolution_v2 统一短实验脚本。

模式：
  dual       R1: 真实导丝/导管，缓 S 形，推进 + 回撤，实际映射逐点对照
  entrance   R2/R3: J-tip vs 无预弯对照，直管 R=0.8，0.2 mm 脉冲
  tight_s    R4: 原始紧 S 形，运行到首次安全异常或导管推进阶段结束
  dt         R5: dt=0.0015，固定基端进给/观察时长，对照 v1 dt=0.003

所有保存使用独立 copy；安全函数在子步后检查实体表面间隙。
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from types import SimpleNamespace

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
sys.path.insert(0, os.path.abspath(os.path.join(_HERE, "..", "..", "..", "repositories", "stEVE")))
sys.path.insert(0, os.path.abspath(os.path.join(_HERE, "..", "..", "..", "repositories", "stEVE_bench")))

import tube_geometry as G  # noqa: E402
from radius_aware_sofabeamadapter import SofaBeamAdapter  # noqa: E402
from collision_radius import DeviceProfile  # noqa: E402
from eve.intervention.device import JShaped  # noqa: E402
from eve.intervention.device.sofadevice import ProceduralShape  # noqa: E402

DURATION = 1.0 / 7.5
OUT = os.path.abspath(os.path.join(_HERE, "..", "results"))
os.makedirs(OUT, exist_ok=True)
INSERTION = np.array([-2.0, 0.0, 0.0])
DIRECTION = np.array([1.0, 0.0, 0.0])


def safe_name(s):
    return re.sub(r"[^A-Za-z0-9_]", "_", s)


def make_uniform(name, radius, length=60.0, collis_per_mm=2.0):
    sd = ProceduralShape(
        length=length, straight_length=length, spire_diameter=0.0,
        spire_height=0.0, poisson_ratio=0.49, young_modulus=83700.0,
        young_modulus_extremity=423600.0, radius=radius,
        radius_extremity=radius, inner_radius=0.0,
        inner_radius_extremity=0.0, mass_density=6.45e-6,
        mass_density_extremity=6.45e-6, num_edges=int(math.ceil(0.5 * length)),
        num_edges_collis=(int(math.ceil(collis_per_mm * length)),),
        density_of_beams=(int(math.ceil(0.6 * length)),),
        key_points=(0.0, length), color=(0.2, 0.2, 0.9))
    return SimpleNamespace(name=name, sofa_device=sd, color=(0.2, 0.2, 0.9),
                           velocity_limit=(40.0, 3.14), length=length)


def make_wire_jtip(name="micro_guidewire"):
    d = JShaped(name=name, length=300, velocity_limit=(40, 3.14),
                visu_edges_per_mm=0.5, tip_radius=2.0,
                tip_angle=math.radians(72.0), tip_outer_diameter=0.203,
                straight_outer_diameter=0.305, tip_inner_diameter=0.0,
                straight_inner_diameter=0.0, mass_density_tip=6.45e-6,
                mass_density_straight=6.45e-6, young_modulus_tip=423600.0,
                young_modulus_straight=83700.0, collis_edges_per_mm_tip=2.0,
                collis_edges_per_mm_straight=2.0, beams_per_mm_tip=1.4,
                beams_per_mm_straight=0.6)
    return SimpleNamespace(name=name, sofa_device=d.sofa_device, color=(0, 0, 1),
                           velocity_limit=(40, 3.14), length=300)


def make_cath_jtip(name="micro_catheter"):
    d = JShaped(name=name, length=300, velocity_limit=(40, 3.14),
                visu_edges_per_mm=0.5, tip_radius=2.0,
                tip_angle=math.radians(72.0), tip_outer_diameter=0.50,
                straight_outer_diameter=0.90, tip_inner_diameter=0.33,
                straight_inner_diameter=0.381, mass_density_tip=2.0e-6,
                mass_density_straight=2.0e-6, young_modulus_tip=79400.0,
                young_modulus_straight=79400.0, collis_edges_per_mm_tip=2.0,
                collis_edges_per_mm_straight=2.0, beams_per_mm_tip=1.4,
                beams_per_mm_straight=0.6)
    return SimpleNamespace(name=name, sofa_device=d.sofa_device, color=(1, 0, 0),
                           velocity_limit=(40, 3.14), length=300)


def make_wire_no_precurve(name="wire_no_precurve"):
    """同长度/同分段/同半径/同 E 的直线 rest shape（无 J 预弯）。

    不是 Straight 类：用非程序化 line mesh 保持 key_points/num_edges_collis/
    density_of_beams 与 J-tip 完全一致，只改变自然形状。
    """
    # WireRestShape::initRestConfig() 会执行
    #   newLength = straightLength + m_absOfGeometry
    # 因此 OBJ 只能是“末端几何”（与 J-tip 的弧长 2*72° = 2.513274 mm 等长），
    # 不能是 300 mm 全长；否则总长被错误扩展到 597.4867 mm。
    tip_geo_len = 300.0 - 297.48672587712815
    mesh = os.path.join(OUT, "straight_wire_tip_2p513mm.obj")
    with open(mesh, "w", encoding="utf-8") as f:
        f.write(f"v 0 0 0\nv {tip_geo_len:.15f} 0 0\nl 1 2\n")
    sd = SimpleNamespace(
        is_a_procedural_shape=False, mesh_path=mesh, length=300.0,
        straight_length=297.48672587712815, spire_diameter=0.0,
        spire_height=0.0, poisson_ratio=0.49, young_modulus=83700.0,
        young_modulus_extremity=423600.0, radius=0.1525,
        radius_extremity=0.1015, inner_radius=0.0,
        inner_radius_extremity=0.0, mass_density=6.45e-6,
        mass_density_extremity=6.45e-6, num_edges=150,
        num_edges_collis=(595, 6), density_of_beams=(179, 4),
        key_points=(0.0, 297.48672587712815, 300.0), color=(0, 0, 1))
    return SimpleNamespace(name=name, sofa_device=sd, color=(0, 0, 1),
                           velocity_limit=(40, 3.14), length=300)


def profile_no_precurve():
    return DeviceProfile(
        name="wire_no_precurve", length=300.0,
        straight_length=297.48672587712815, radius=0.1525,
        radius_extremity=0.1015,
        key_points=(0.0, 297.48672587712815, 300.0),
        num_edges_collis=(595, 6))


def make_safety(cline, tube_radius, tol=0.02):
    s_total = float(np.linalg.norm(np.diff(cline, axis=0), axis=1).sum())

    def safety(coll, radii, xtips, mapping):
        if coll is None or radii is None:
            return {"ok": False, "reason": "missing_data"}
        if np.any(~np.isfinite(coll)) or np.any(~np.isfinite(radii)):
            return {"ok": False, "reason": "nan_inf"}
        s_proj, d_cl, _, _ = G.project_to_polyline_s(coll, cline)
        in_dom = (s_proj > 0.05) & (s_proj < s_total - 0.05)
        if not in_dom.any():
            return {"ok": True, "reason": "no_in_domain_point",
                    "n_in_domain": 0, "n_outside_wall": 0,
                    "min_surface_gap": float("nan")}
        clear = tube_radius - d_cl
        gap = clear - radii
        sub = gap[in_dom]
        k = int(np.argmin(sub))
        idx = np.flatnonzero(in_dom)[k]
        info = {
            "ok": bool(sub[k] >= -tol),
            "min_surface_gap": float(sub[k]),
            "worst_point": coll[idx].tolist(),
            "worst_s": float(s_proj[idx]),
            "worst_radius": float(radii[idx]),
            "n_in_domain": int(in_dom.sum()),
            "n_outside_wall": int(np.sum(sub < 0.0)),
            "tol": float(tol),
            "xtips": np.asarray(xtips, dtype=float).tolist(),
        }
        return info

    return safety


def cpp_activation(xpl, ids, xtips, profiles):
    n = len(xpl)
    out = np.zeros(n, dtype=bool)
    prev = None
    for i in range(n):
        j = int(ids[i]) if i < len(ids) else 0
        if j < 0 or j >= len(profiles):
            continue
        L = profiles[j].length
        a = float(xpl[i]) - L + float(xtips[j])
        eps = np.finfo(float).eps * L
        if i == 0:
            out[i] = False
        elif a < eps or (prev is not None and abs(a - prev) < eps):
            out[i] = False
        else:
            out[i] = True
        prev = a
    return out


def make_safety_mesh(mesh_path, tol, cline, chord_samples=21):
    """实际三角网格上的实体表面安全检查（点 + 点间弦）。"""
    import pyvista as pv
    m = pv.read(mesh_path).triangulate()
    m.compute_normals(cell_normals=True, point_normals=False, inplace=True,
                      consistent_normals=True, auto_orient_normals=False,
                      split_vertices=False)
    normals = np.asarray(m.cell_data["Normals"], dtype=float)
    s_total = float(np.linalg.norm(np.diff(cline, axis=0), axis=1).sum())

    def signed_clearance(points):
        p = np.asarray(points, dtype=float).reshape(-1, 3)
        cid, closest = m.find_closest_cell(p, return_closest_point=True)
        cid = np.asarray(cid, dtype=int).reshape(-1)
        closest = np.asarray(closest, dtype=float).reshape(-1, 3)
        d = np.linalg.norm(p - closest, axis=1)
        side = np.einsum("ij,ij->i", p - closest, normals[cid])
        return np.where(side > 0, d, -d)

    def safety(coll, radii, xtips, mapping):
        if coll is None or radii is None:
            return {"ok": False, "reason": "missing_data"}
        if np.any(~np.isfinite(coll)) or np.any(~np.isfinite(radii)):
            return {"ok": False, "reason": "nan_inf"}
        s_proj, _, _, _ = G.project_to_polyline_s(coll, cline)
        in_dom = (s_proj > 0.05) & (s_proj < s_total - 0.05)
        if not in_dom.any():
            return {"ok": True, "reason": "no_in_domain_point",
                    "n_in_domain": 0, "n_outside_wall": 0,
                    "min_surface_gap": float("nan")}
        pts = coll[in_dom]
        rr = radii[in_dom]
        gap_pts = signed_clearance(pts) - rr
        k = int(np.argmin(gap_pts))
        best = float(gap_pts[k])
        worst = pts[k].copy()
        n_bad_chord = 0
        for i in range(len(pts) - 1):
            if np.linalg.norm(pts[i + 1] - pts[i]) > 1.2:
                continue
            ts = np.linspace(0.0, 1.0, chord_samples)
            seg = pts[i][None, :] * (1 - ts[:, None]) + pts[i + 1][None, :] * ts[:, None]
            # 半径沿弦线性插值；双器械在导丝/导管半径过渡处不能用首点半径，
            # 否则会把“大半径端”错误地施加到整条弦上（虚假穿透）。
            r_chord = rr[i] * (1 - ts) + rr[i + 1] * ts
            g = signed_clearance(seg) - r_chord
            if g.min() < best:
                best = float(g.min())
                worst = seg[int(np.argmin(g))].copy()
            n_bad_chord += int(np.sum(g < -tol))
        ws = float(G.project_to_polyline_s(worst[None, :], cline)[0][0])
        return {
            "ok": bool(best >= -tol),
            "min_surface_gap": best,
            "worst_point": worst.tolist(),
            "worst_s": ws,
            "n_in_domain": int(in_dom.sum()),
            "n_outside_wall": int(np.sum(gap_pts < 0.0)),
            "n_chord_samples_below_tol": n_bad_chord,
            "tol": float(tol),
            "xtips": np.asarray(xtips, dtype=float).tolist(),
        }

    return safety


def mapping_check(snap, profiles):
    """actual C++ mapping vs Python reconstruction (per substep)."""
    m = snap.get("mapping") or {}
    py = snap.get("py_dist") or {}
    xpl = m.get("xPointList")
    ids = m.get("idInstrument")
    act = m.get("activated")
    if xpl is None or ids is None or not py:
        return {"mapping_check_ok": False, "reason": "missing_actual_or_python"}
    py_x = np.asarray(py.get("x_local"), dtype=float)
    py_id = np.asarray(py.get("instrument"), dtype=int)
    n = min(len(xpl), len(py_x))
    out = {
        "n_actual": int(len(xpl)),
        "n_python": int(len(py_x)),
        "n_compare": int(n),
        "length_mismatch": int(len(xpl) != len(py_x)),
        "max_abs_xpl_diff": float(np.max(np.abs(np.asarray(xpl)[:n] - py_x[:n]))) if n else float("nan"),
        "n_id_mismatch": int(np.sum(np.asarray(ids)[:min(len(ids), len(py_id))] != py_id[:min(len(ids), len(py_id))])),
    }
    # C++ 激活规则 vs actual activatedPointsOut（独立于 Python active mask）
    if act is not None:
        try:
            rule = cpp_activation(np.asarray(xpl), np.asarray(ids),
                                  np.asarray(m.get("xtip"), dtype=float), profiles)
            na = min(len(rule), len(act))
            out["n_activation_rule_mismatch"] = int(np.sum(rule[:na] != np.asarray(act)[:na]))
            out["n_activated_actual"] = int(np.sum(np.asarray(act, dtype=bool)))
        except Exception as exc:
            out["n_activation_rule_mismatch"] = -1
            out["activation_error"] = f"{type(exc).__name__}: {exc}"
    if py.get("active") is not None:
        py_act = np.asarray(py.get("active"), dtype=bool)
        na = min(len(act) if act is not None else 0, len(py_act))
        out["n_python_active"] = int(np.sum(py_act))
        out["n_active_mask_diff_vs_python"] = int(np.sum(np.asarray(act)[:na] != py_act[:na])) if na else -1
    ra = snap.get("radii")
    rp = snap.get("radii_python")
    if ra is not None and rp is not None and len(ra) == len(rp):
        out["max_abs_radius_diff"] = float(np.max(np.abs(np.asarray(ra) - np.asarray(rp))))
    else:
        out["max_abs_radius_diff"] = float("nan")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["dual", "entrance", "tight_s", "dt", "continuous"], required=True)
    ap.add_argument("--case", required=True)
    ap.add_argument("--margin", type=float, default=0.02)
    ap.add_argument("--v", type=float, default=10.0)
    ap.add_argument("--n-env-steps", type=int, default=16)
    ap.add_argument("--hold-steps", type=int, default=6)
    ap.add_argument("--cat-steps", type=int, default=11)
    ap.add_argument("--wire-steps", type=int, default=19)
    ap.add_argument("--entrance-pulses", type=int, default=60)
    ap.add_argument("--natural-shape", choices=["jtip", "straight"], default="jtip")
    ap.add_argument("--dt", type=float, default=0.003)
    ap.add_argument("--tube-radius", type=float, default=0.6)
    ap.add_argument("--bend-radius", type=float, default=2.0)
    ap.add_argument("--n-circ", type=int, default=16)
    ap.add_argument("--ds", type=float, default=2.0)
    ap.add_argument("--collis-per-mm", type=float, default=10.0)
    ap.add_argument("--mesh-safety", action="store_true",
                    help="use actual triangle mesh signed distance + chord check")
    ap.add_argument("--guide", action="store_true",
                    help="add a fixed proximal guide-channel collision mesh")
    ap.add_argument("--guide-radius", type=float, default=0.5)
    ap.add_argument("--guide-start", type=float, default=-4.0)
    ap.add_argument("--guide-end", type=float, default=2.0)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    # Geometry per mode
    if args.mode == "dual":
        segs = [("line", 6.0), ("arc", 6.0, 90.0), ("line", 4.0),
                ("arc", 6.0, -90.0), ("line", 12.0)]
        tube_r = 1.0
        ds = 0.2
        devices = [make_wire_jtip(), make_cath_jtip()]
        profiles = None
    elif args.mode == "tight_s":
        segs = [("line", 8.0), ("arc", 3.0, 90.0), ("line", 5.0),
                ("arc", 3.0, -90.0), ("line", 10.0)]
        tube_r = 0.8
        ds = 0.2
        devices = [make_wire_jtip(), make_cath_jtip()]
        profiles = None
    elif args.mode == "entrance":
        segs = [("line", 24.0)]
        tube_r = 0.8
        ds = 0.2
        if args.natural_shape == "jtip":
            devices = [make_wire_jtip()]
            profiles = None
        else:
            devices = [make_wire_no_precurve()]
            profiles = [profile_no_precurve()]
    elif args.mode == "dt":
        segs = [("line", 8.0), ("arc", 3.0, 90.0), ("line", 8.0)]
        tube_r = 0.8
        ds = 0.2
        devices = [make_uniform("cath_distal", 0.25)]
        profiles = None
    elif args.mode == "continuous":
        segs = [("line", 6.0), ("arc", args.bend_radius, 90.0), ("line", 6.0)]
        tube_r = args.tube_radius
        ds = args.ds  # 真正用于几何生成（v1 的 ds 只用于文件名）
        devices = [make_uniform("cath_distal", 0.25,
                                collis_per_mm=args.collis_per_mm)]
        profiles = None
    else:
        raise ValueError(args.mode)

    cline, tan, _ = G.make_centerline(segs, ds=ds)
    verts, faces = G.make_tube_mesh(cline, tan, tube_r,
                                    n_circ=args.n_circ if args.mode == "continuous" else 96,
                                    inward=True)
    mesh_path = os.path.join(OUT, f"tube_{args.case}.obj")
    G.write_obj(mesh_path, verts, faces)
    s_total = float(np.linalg.norm(np.diff(cline, axis=0), axis=1).sum())
    safety = (make_safety_mesh(mesh_path, 0.02, cline, chord_samples=5)
              if args.mesh_safety else make_safety(cline, tube_r, tol=0.02))

    # 近端导引通道：与主血管同轴的固定圆管，两端开口；所有对照组完全一致。
    guide_path = None
    guide_check = None
    guide_x0, guide_x1 = args.guide_start, args.guide_end
    if args.guide:
        glen = args.guide_end - args.guide_start
        gcl, gtan, _ = G.make_centerline([("line", glen)], ds=0.25)
        # 导引通道是固定工具几何：32 边、0.25 mm 轴向切片；两组实验共用同一网格。
        gverts, gfaces = G.make_tube_mesh(
            gcl, gtan, args.guide_radius, n_circ=32, inward=True)
        gverts[:, 0] += args.guide_start
        guide_path = os.path.join(OUT, f"guide_{args.case}.obj")
        G.write_obj(guide_path, gverts, gfaces)

        import pyvista as pv
        gm = pv.read(guide_path).triangulate()
        gm.compute_normals(cell_normals=True, point_normals=False, inplace=True,
                           consistent_normals=True, auto_orient_normals=False,
                           split_vertices=False)
        gnrm = np.asarray(gm.cell_data["Normals"], dtype=float)

        def guide_signed(points):
            p = np.asarray(points, dtype=float).reshape(-1, 3)
            cid, closest = gm.find_closest_cell(p, return_closest_point=True)
            cid = np.asarray(cid, dtype=int).reshape(-1)
            closest = np.asarray(closest, dtype=float).reshape(-1, 3)
            d = np.linalg.norm(p - closest, axis=1)
            side = np.einsum("ij,ij->i", p - closest, gnrm[cid])
            return np.where(side > 0, d, -d)

        def guide_check(points, radii):
            mask = (points[:, 0] >= guide_x0) & (points[:, 0] <= guide_x1)
            if not mask.any():
                return {"guide_min_gap": float("nan"),
                        "guide_n_outside": 0, "guide_n_points": 0}
            g = guide_signed(points[mask]) - radii[mask]
            return {"guide_min_gap": float(g.min()),
                    "guide_n_outside": int((g < 0.0).sum()),
                    "guide_n_points": int(mask.sum())}

    sim = SofaBeamAdapter(
        friction=0.1, dt_simulation=args.dt, lmd_contact=args.margin,
        lmd_alarm=0.5, lcp_build=False, lcp_max_iterations=3000,
        radius_profiles=profiles, safety_fn=safety, safety_tol=0.02,
        record_substeps=True)
    sim.reset(INSERTION, DIRECTION, mesh_path, devices,
              coords_high=np.array([40.0, 40.0, 3.0]),
              coords_low=np.array([-5.0, -5.0, -3.0]), seed=args.seed,
              guide_mesh_path=guide_path)

    records = []
    arrays = {k: [] for k in
              ("coll", "radii", "radii_python", "xtips", "xpl", "ids",
               "node_curv", "py_xlocal", "safety_gap")}
    map_rows = []

    def record(tag, save_arrays=True):
        snap = sim._mapping_snapshots[-1]
        m = snap.get("mapping") or {}
        py = snap.get("py_dist") or {}
        coll = np.array(snap["coll"], dtype=float, copy=True)
        radii = np.array(snap["radii"], dtype=float, copy=True) if snap["radii"] is not None else np.zeros(0)
        rp = np.array(snap["radii_python"], dtype=float, copy=True) if snap["radii_python"] is not None else np.zeros(0)
        xt = np.array(snap["xtips"], dtype=float, copy=True)
        xpl = np.array(m.get("xPointList"), dtype=float, copy=True) if m.get("xPointList") is not None else np.zeros(0)
        ids = np.array(m.get("idInstrument"), dtype=int, copy=True) if m.get("idInstrument") is not None else np.zeros(0, dtype=int)
        ncv = np.array(m.get("nodeCurvAbs"), dtype=float, copy=True) if m.get("nodeCurvAbs") is not None else np.zeros(0)
        pyx = np.array(py.get("x_local"), dtype=float, copy=True) if py.get("x_local") is not None else np.zeros(0)
        s_proj, d_cl, _, _ = G.project_to_polyline_s(coll, cline)
        in_dom = (s_proj > 0.05) & (s_proj < s_total - 0.05)
        gap = tube_r - d_cl - radii
        chk = mapping_check(snap, sim._radius_profiles)
        sinfo = sim._safety_trace[-1] if sim._safety_trace else {}
        analytic_gap = float(gap[in_dom].min()) if in_dom.any() else float("nan")
        mesh_gap = sinfo.get("min_surface_gap", None) if args.mesh_safety else None
        reported_gap = float(mesh_gap) if (mesh_gap is not None and np.isfinite(mesh_gap)) else analytic_gap
        rec = {
            "tag": tag,
            "xtip": xt.tolist(),
            "tip": np.array(sim.dof_positions[0], dtype=float).tolist(),
            "mapping_xtip": m.get("xtip").tolist() if m.get("xtip") is not None else None,
            "n_coll": int(len(coll)),
            "n_in_domain": int(in_dom.sum()),
            "min_surface_gap": reported_gap,
            "min_surface_gap_analytic": analytic_gap,
            "min_surface_gap_mesh": mesh_gap,
            "n_chord_samples_below_tol": int(sinfo.get("n_chord_samples_below_tol", 0) or 0),
            "min_centerline_clearance": float((tube_r - d_cl)[in_dom].min()) if in_dom.any() else float("nan"),
            "radius_unique": sorted(set(np.round(radii, 6).tolist())),
            "radius_python_unique": sorted(set(np.round(rp, 6).tolist())) if len(rp) else [],
            "n_radius_mismatch": int(np.sum(~np.isclose(radii, rp, atol=1e-6))) if len(radii) == len(rp) else -1,
            "mapping": chk,
            "safety": sinfo,
            "channels": {
                "tri_sphere": int(sim._contact_listener.getNumberOfContacts()),
                "tri_line": int(sim._line_contact_listener.getNumberOfContacts()),
                "line_sphere": int(getattr(sim, "_vessel_line_sphere_listener", None).getNumberOfContacts())
                if getattr(sim, "_vessel_line_sphere_listener", None) is not None else -1,
                "line_line": int(getattr(sim, "_vessel_line_line_listener", None).getNumberOfContacts())
                if getattr(sim, "_vessel_line_line_listener", None) is not None else -1,
                "guide_tri_sphere": int(sim._guide_contact_listener.getNumberOfContacts())
                if getattr(sim, "_guide_contact_listener", None) is not None else -1,
                "guide_line_sphere": int(sim._guide_line_sphere_listener.getNumberOfContacts())
                if getattr(sim, "_guide_line_sphere_listener", None) is not None else -1,
            },
            "nan": bool(np.any(~np.isfinite(coll)) or np.any(~np.isfinite(radii))),
            "safety_stopped": bool(sim._safety_stopped),
        }
        if guide_check is not None and len(coll) == len(radii):
            rec.update(guide_check(coll, radii))
        records.append(rec)
        if not save_arrays:
            return rec
        arrays["coll"].append(coll)
        arrays["radii"].append(radii)
        arrays["radii_python"].append(rp)
        arrays["xtips"].append(xt)
        arrays["xpl"].append(xpl)
        arrays["ids"].append(ids)
        arrays["node_curv"].append(ncv)
        arrays["py_xlocal"].append(pyx)
        arrays["safety_gap"].append(np.array([sinfo.get("min_surface_gap", np.nan)], dtype=float))
        map_rows.append({
            "case": args.case, "tag": tag, "substep": snap["substep"],
            "n_actual": chk.get("n_actual"), "n_python": chk.get("n_python"),
            "length_mismatch": chk.get("length_mismatch"),
            "max_abs_xpl_diff": chk.get("max_abs_xpl_diff"),
            "n_id_mismatch": chk.get("n_id_mismatch"),
            "n_activation_rule_mismatch": chk.get("n_activation_rule_mismatch"),
            "n_active_mask_diff_vs_python": chk.get("n_active_mask_diff_vs_python"),
            "max_abs_radius_diff": chk.get("max_abs_radius_diff"),
            "n_radius_mismatch": rec["n_radius_mismatch"],
            "min_surface_gap": rec["min_surface_gap"],
        })

    # 不在首个 animate 前调用 _after_substep：此时 C++ 半径尚未更新，
    # updateOk 仍为 false，会被误判为半径更新失败。
    # 初始状态由首个 insert_0 记录代表。
    if args.mode == "dual":
        hold = np.zeros((2, 2))
        act_c = np.array([[0.0, 0.0], [args.v, 0.0]])
        for k in range(args.cat_steps):
            sim.step(act_c, DURATION)
            record(f"cat_{k}")
            if sim._safety_stopped:
                break
        act_w = np.array([[args.v, 0.0], [0.0, 0.0]])
        if not sim._safety_stopped:
            for k in range(args.wire_steps):
                sim.step(act_w, DURATION)
                record(f"wire_{k}")
                if sim._safety_stopped:
                    break
        if not sim._safety_stopped:
            for k in range(4):
                sim.step(hold, DURATION)
                record(f"hold_{k}")
        if not sim._safety_stopped:
            act_r = np.array([[-5.0, 0.0], [0.0, 0.0]])
            for k in range(3):
                sim.step(act_r, DURATION)
                record(f"retract_{k}")
                if sim._safety_stopped:
                    break
        if not sim._safety_stopped:
            for k in range(3):
                sim.step(hold, DURATION)
                record(f"post_retract_hold_{k}")
    elif args.mode == "entrance":
        v_pulse = 0.2 / (int(round(DURATION / args.dt)) * args.dt)
        act = np.array([[v_pulse, 0.0]])
        for k in range(args.entrance_pulses):
            sim.step(act, DURATION)
            record(f"pulse_{k:03d}")
            if sim._safety_stopped:
                break
    elif args.mode == "tight_s":
        act_c = np.array([[0.0, 0.0], [args.v, 0.0]])
        for k in range(args.cat_steps):
            sim.step(act_c, DURATION)
            record(f"cat_{k}")
            if sim._safety_stopped:
                break
        # 只到首次异常或完成导管推进阶段；不继续原送丝序列。
    elif args.mode == "dt":
        act = np.array([[args.v, 0.0]])
        for k in range(args.n_env_steps):
            sim.step(act, DURATION)
            record(f"insert_{k}")
            if sim._safety_stopped:
                break
        if not sim._safety_stopped:
            hold = np.zeros((1, 2))
            for k in range(args.hold_steps):
                sim.step(hold, DURATION)
                record(f"hold_{k}")
    elif args.mode == "continuous":
        act = np.array([[args.v, 0.0]])
        for k in range(args.n_env_steps):
            sim.step(act, DURATION)
            record(f"insert_{k}")
            if sim._safety_stopped:
                break
        if not sim._safety_stopped:
            hold = np.zeros((1, 2))
            for k in range(8):
                sim.step(hold, DURATION)
                record(f"hold_{k}")

    # Data-save audit: unique frames, frame-to-frame variation, last frame vs JSON
    def audit(name):
        arr = arrays[name]
        if not arr:
            return {"n_frames": 0}
        frames = [np.asarray(x, dtype=float) for x in arr]
        uniq = len({f.tobytes() for f in frames if f.size})
        diffs = []
        for i in range(1, len(frames)):
            if frames[i].shape != frames[i - 1].shape:
                diffs.append(float("nan"))
            else:
                diffs.append(float(np.max(np.abs(frames[i] - frames[i - 1]))))
        return {
            "n_frames": len(frames),
            "n_unique_frames": uniq,
            "max_frame_to_frame_diff": max([d for d in diffs if np.isfinite(d)]) if any(np.isfinite(d) for d in diffs) else float("nan"),
            "n_shape_changes": int(sum(not np.isfinite(d) for d in diffs)),
            "last_shape": list(frames[-1].shape),
        }

    audit_info = {k: audit(k) for k in ("coll", "radii", "xtips", "xpl")}
    last = records[-1]
    # last coll frame vs JSON tip / xtip
    last_coll = arrays["coll"][-1]
    last_tip = np.asarray(last["tip"], dtype=float)
    last_x = np.asarray(last["xtip"], dtype=float)
    last_frame_xtip = np.asarray(arrays["xtips"][-1], dtype=float)
    audit_info["last_coll_vs_json_tip_norm"] = float(
        np.min(np.linalg.norm(last_coll - last_tip[None, :], axis=1))) if len(last_coll) else float("nan")
    audit_info["last_frame_xtip_vs_json_xtip"] = float(
        np.max(np.abs(last_frame_xtip - last_x))) if len(last_frame_xtip) == len(last_x) else float("nan")
    audit_info["all_frames_same"] = bool(
        audit_info["coll"].get("n_unique_frames", 0) <= 1 and len(records) > 2)

    meta = {
        "case": args.case,
        "mode": args.mode,
        "model": "v2_cpp_actual_mapping_sphere_plus_line",
        "margin_mm": args.margin,
        "tube_radius_mm": tube_r,
        "segments": segs,
        "dt": args.dt,
        "n_substeps": int(round(DURATION / args.dt)),
        "natural_shape": args.natural_shape,
        "safety_tol_mm": 0.02,
        "safety_stopped": bool(sim._safety_stopped),
        "safety_info": sim._safety_info,
        "safety_failure": None if sim._safety_failure is None else {
            "info": sim._safety_failure["info"],
            "before_substep": sim._safety_failure["before"]["substep"] if sim._safety_failure["before"] else None,
            "after_substep": sim._safety_failure["after"]["substep"],
        },
        "data_audit": audit_info,
        "records": records,
    }
    with open(os.path.join(OUT, f"{args.case}.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    npz = {}
    for k, v in arrays.items():
        try:
            npz[k] = np.stack([np.asarray(x) for x in v], axis=0)
        except Exception:
            npz[k] = np.asarray(v, dtype=object)
    np.savez_compressed(os.path.join(OUT, f"{args.case}.npz"), **npz)
    # 失败前后完整快照（仅 safety 失败时）
    if sim._safety_failure is not None:
        np.savez_compressed(
            os.path.join(OUT, f"{args.case}_failure.npz"),
            before_coll=sim._safety_failure["before"]["coll"] if sim._safety_failure["before"] else np.zeros(0),
            after_coll=sim._safety_failure["after"]["coll"],
            before_radii=sim._safety_failure["before"]["radii"] if sim._safety_failure["before"] else np.zeros(0),
            after_radii=sim._safety_failure["after"]["radii"],
            after_xpl=sim._safety_failure["after"]["mapping"].get("xPointList")
            if sim._safety_failure["after"]["mapping"].get("xPointList") is not None else np.zeros(0),
            after_ids=sim._safety_failure["after"]["mapping"].get("idInstrument")
            if sim._safety_failure["after"]["mapping"].get("idInstrument") is not None else np.zeros(0),
            after_xtips=sim._safety_failure["after"]["xtips"],
        )
    with open(os.path.join(OUT, f"{args.case}_mapping_validation.csv"), "w",
              newline="", encoding="utf-8") as f:
        import csv
        w = csv.DictWriter(f, fieldnames=list(map_rows[0].keys()))
        w.writeheader()
        w.writerows(map_rows)
    print(json.dumps({
        "case": args.case, "mode": args.mode,
        "n_records": len(records), "safety_stopped": bool(sim._safety_stopped),
        "final": records[-1], "data_audit": audit_info,
    }, ensure_ascii=False))
    try:
        sim.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
