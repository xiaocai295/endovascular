#!/usr/bin/env python
"""对 v2 R2/R4 的入口失败做离线重分类。

输入：v2 的 NPZ（逐帧真实碰撞球中心/半径）与 JSON（tip/xtip）。
输出：entrance_miss / external_buckling / wall_penetration 的逐帧判定、
首次事件、以及 x-y 轨迹诊断图。

关键修正：不再用 s>0.05 的“管内”判据把管口外的点误判为管壁穿透。
只有同时满足 (0<s<s_total) 且 d_centerline < tube_radius 的点才视为
“管腔内”；管壁穿透 = 管腔内且 mesh 有符号间隙 - radius < -tol。
"""
from __future__ import annotations

import json
import os
import sys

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

V2 = os.path.abspath(os.path.join(_HERE, "..", "..", "device_collision_resolution_v2"))
OUT = os.path.abspath(os.path.join(_HERE, "..", "results"))
os.makedirs(OUT, exist_ok=True)

CASES = {
    "r2_entrance_jtip": {
        "segs": [("line", 24.0)], "tube_r": 0.8, "tol": 0.02,
    },
    "r4_tight_s": {
        "segs": [("line", 8.0), ("arc", 3.0, 90.0), ("line", 5.0),
                 ("arc", 3.0, -90.0), ("line", 10.0)],
        "tube_r": 0.8, "tol": 0.02,
    },
}


def signed_mesh(mesh_path):
    import pyvista as pv
    m = pv.read(mesh_path).triangulate()
    m.compute_normals(cell_normals=True, point_normals=False, inplace=True,
                      consistent_normals=True, auto_orient_normals=False,
                      split_vertices=False)
    normals = np.asarray(m.cell_data["Normals"], dtype=float)

    def f(points):
        p = np.asarray(points, dtype=float).reshape(-1, 3)
        cid, closest = m.find_closest_cell(p, return_closest_point=True)
        cid = np.asarray(cid, dtype=int).reshape(-1)
        closest = np.asarray(closest, dtype=float).reshape(-1, 3)
        d = np.linalg.norm(p - closest, axis=1)
        side = np.einsum("ij,ij->i", p - closest, normals[cid])
        return np.where(side > 0, d, -d)

    return f


def classify_case(name, cfg):
    d = json.load(open(os.path.join(V2, "results", f"{name}.json")))
    z = np.load(os.path.join(V2, "results", f"{name}.npz"), allow_pickle=True)
    cline, tan, _ = G.make_centerline(cfg["segs"], ds=0.2)
    tube_r = cfg["tube_r"]
    tol = cfg["tol"]
    s_total = float(np.linalg.norm(np.diff(cline, axis=0), axis=1).sum())
    verts, faces = G.make_tube_mesh(cline, tan, tube_r, n_circ=96, inward=True)
    mesh_path = os.path.join(OUT, f"v2mesh_{name}.obj")
    G.write_obj(mesh_path, verts, faces)
    sdf = signed_mesh(mesh_path)

    records = d["records"]

    def classify_one(coll, radii, tip, tag, xtip, i):
        s_proj, d_cl, _, _ = G.project_to_polyline_s(coll, cline)
        in_axial = (s_proj > 0.05) & (s_proj < s_total - 0.05)
        in_lumen = in_axial & (d_cl < tube_r)
        gap = np.full(len(coll), np.nan)
        if in_lumen.any():
            gap[in_lumen] = sdf(coll[in_lumen]) - radii[in_lumen]
        wall_pen = bool(np.any(gap[in_lumen] < -tol)) if in_lumen.any() else False
        ts, td, _, _ = G.project_to_polyline_s(tip[None, :], cline)
        # 必须同时满足轴向已进入（x>0.05）与径向在管腔内；仅靠投影 s 会把
        # 管口外（x<0）但靠近入口点的尖端误判为“管内”。
        tip_inside = bool((tip[0] > 0.05) and (ts[0] <= s_total - 0.05)
                          and (td[0] < tube_r))
        tip_rho = float(np.hypot(tip[1], tip[2]))
        tip_at_entrance = bool((-0.2 <= tip[0] <= 0.2))
        # 入口外屈曲：已到达入口附近（x>-1）但径向超出管口，仍继续进给。
        external_buckling = bool((not tip_inside) and (tip[0] > -1.0)
                                 and (tip_rho > tube_r + 0.05))
        # 管口未入：在入口平面附近但径向在有效开口之外。
        entrance_miss = bool((not tip_inside) and tip_at_entrance
                             and (tip_rho > tube_r))
        # 入口外合法区域：在入口外但尚未出现超出管口的径向偏移。
        outside_legal = bool((not tip_inside) and (not external_buckling))
        return {
            "i": i, "tag": tag, "xtip": xtip,
            "tip": tip.tolist(), "tip_s": float(ts[0]), "tip_d": float(td[0]),
            "tip_rho": tip_rho,
            "tip_inside": tip_inside, "tip_at_entrance": tip_at_entrance,
            "n_in_axial": int(in_axial.sum()), "n_in_lumen": int(in_lumen.sum()),
            "min_gap_lumen": float(np.nanmin(gap)) if in_lumen.any() else float("nan"),
            "n_wall_gap_below_tol": int(np.sum(gap < -tol)) if in_lumen.any() else 0,
            "wall_penetration": wall_pen,
            "entrance_miss": entrance_miss,
            "external_buckling": external_buckling,
            "outside_legal": outside_legal,
            "safety_record_gap": None,
        }

    frames = []
    for i, rec in enumerate(records):
        if i >= len(z["coll"]):
            break
        coll = np.asarray(z["coll"][i], dtype=float)
        radii = np.asarray(z["radii"][i], dtype=float)
        tip = np.asarray(rec.get("tip", coll[0]), dtype=float).reshape(3)
        fr = classify_one(coll, radii, tip, rec.get("tag"), rec.get("xtip"), i)
        fr["safety_record_gap"] = rec.get("min_surface_gap")
        frames.append(fr)

    # 首次异常的子步快照（v2 未放进逐帧 NPZ，但在 failure.npz 中）。
    fail_path = os.path.join(V2, "results", f"{name}_failure.npz")
    if os.path.exists(fail_path) and records:
        fz = np.load(fail_path, allow_pickle=True)
        coll = np.asarray(fz["after_coll"], dtype=float)
        radii = np.asarray(fz["after_radii"], dtype=float)
        rec = records[-1]
        tip = np.asarray(rec.get("tip", coll[0]), dtype=float).reshape(3)
        fr = classify_one(coll, radii, tip, rec.get("tag") + "_failure_after",
                          np.asarray(fz["after_xtips"]).tolist(), len(frames))
        fr["safety_record_gap"] = rec.get("min_surface_gap")
        frames.append(fr)

    passed_opening = bool(any(f["tip_inside"] for f in frames))
    first = {}
    for kind in ("wall_penetration", "entrance_miss", "external_buckling"):
        hit = [f for f in frames if f[kind]]
        first[kind] = hit[0]["tag"] if hit else None

    return {
        "case": name, "mesh_path": mesh_path, "tube_radius": tube_r,
        "tol": tol, "s_total": s_total,
        "passed_opening": passed_opening,
        "classification": (
            "wall_penetration" if first["wall_penetration"] is not None
            else "entrance_miss/external_buckling" if first["entrance_miss"] is not None
            else "external_buckling" if first["external_buckling"] is not None
            else "no_entry_attempt"),
        "first_events": first,
        "final_frame": frames[-1] if frames else None,
        "frames": frames,
    }


def plot(results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, len(results), figsize=(6.2 * len(results), 4.4))
    if len(results) == 1:
        axes = [axes]
    for ax, res in zip(axes, results):
        cfg = CASES[res["case"]]
        cline, tan, _ = G.make_centerline(cfg["segs"], ds=0.2)
        ax.plot(cline[:, 0], cline[:, 1], "k-", lw=1.0, label="centerline")
        # 管壁上下边界
        for sgn in (1, -1):
            ax.plot(cline[:, 0], cline[:, 1] + sgn * cfg["tube_r"],
                    color="0.6", lw=1.0, ls="--")
        tips = np.array([f["tip"] for f in res["frames"]])
        ax.plot(tips[:, 0], tips[:, 1], "-o", ms=2.5, color="C3", label="tip")
        first = res["first_events"]
        ax.set_title(f"{res['case']}  passed_opening={res['passed_opening']}\n"
                     f"miss={first['entrance_miss']}  "
                     f"buckle={first['external_buckling']}  "
                     f"wall={first['wall_penetration']}", fontsize=9)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x (mm)")
        ax.set_ylabel("y (mm)")
        ax.legend(fontsize=7)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    path = os.path.join(OUT, "fig_entrance_classification.png")
    fig.savefig(path, dpi=160)
    print("figure", path)
    return path


def main():
    results = [classify_case(n, c) for n, c in CASES.items()]
    with open(os.path.join(OUT, "entrance_classification.json"), "w",
              encoding="utf-8") as f:
        json.dump(results, f, indent=1)
    # 简化 CSV
    with open(os.path.join(OUT, "entrance_classification.csv"), "w",
              encoding="utf-8") as f:
        f.write("case,tag,xtip,tip_x,tip_y,tip_rho,tip_d,tip_inside,"
                "entrance_miss,external_buckling,outside_legal,wall_penetration,"
                "min_gap_lumen,n_wall_gap_below_tol\n")
        for res in results:
            for fr in res["frames"]:
                f.write(",".join(str(x) for x in (
                    res["case"], fr["tag"], fr["xtip"], fr["tip"][0],
                    fr["tip"][1], round(fr["tip_rho"], 6),
                    round(fr["tip_d"], 6), fr["tip_inside"],
                    fr["entrance_miss"], fr["external_buckling"],
                    fr["outside_legal"], fr["wall_penetration"],
                    fr["min_gap_lumen"], fr["n_wall_gap_below_tol"])) + "\n")
    plot(results)
    for res in results:
        print(res["case"], "first", res["first_events"])


if __name__ == "__main__":
    main()
