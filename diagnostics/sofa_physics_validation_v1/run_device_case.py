#!/usr/bin/env python
"""最小物理验证 case：生产 SofaBeamAdapter 栈 + 已知几何圆管 + 单一器械。

不修改 stEVE/SOFA 源码、不修改脑血管实验文件；只在本目录生成管腔网格并
复用生产 `SofaBeamAdapter`（MultiAdaptiveBeamMapping / PointCollisionModel /
LineCollisionModel / LocalMinDistance 0.15-0.5 / LCP 1e-4-3000 / build_lcp=False）。

用法：
  python run_device_case.py --case wire_bent --device wire --tube bent --insert-mm 26
  python run_device_case.py --case cath_bent --device catheter --tube bent --insert-mm 26
输出：results/<case>.json + results/<case>.npz
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from types import SimpleNamespace

os.environ.setdefault("DISPLAY", ":99")

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
sys.path.insert(0, os.path.abspath(os.path.join(_HERE, "..", "..", "repositories", "stEVE")))
sys.path.insert(0, os.path.abspath(os.path.join(_HERE, "..", "..", "repositories", "stEVE_bench")))

import geom_tube as G  # noqa: E402
from eve.intervention.simulation.sofabeamadapter import SofaBeamAdapter  # noqa: E402
from eve.intervention.device.sofadevice import ProceduralShape  # noqa: E402

OUT = os.path.join(_HERE, "results")
os.makedirs(OUT, exist_ok=True)

DURATION = 1.0 / 7.5
DT = 0.003
N_SUB = int(round(DURATION / DT))

TUBE_R = 0.8
TUBE_ENTRY = 8.0
TUBE_BEND_R = 3.0
TUBE_BEND_DEG = 90.0
TUBE_EXIT = 8.0


def tube_segments(tube: str):
    if tube == "straight":
        return [("line", 24.0)]
    if tube == "bent":
        return [("line", TUBE_ENTRY), ("arc", TUBE_BEND_R, TUBE_BEND_DEG),
                ("line", TUBE_EXIT)]
    raise ValueError(tube)


def make_device(kind: str, length: float = 60.0):
    """直线截面器械；半径与材料参数取生产脑血管配置的远端值。"""
    if kind == "wire":
        r, e_straight, e_tip = 0.1015, 83700.0, 423600.0
        rho = 6.45e-6
        color = (0.2, 0.2, 0.9)
    elif kind == "catheter":
        r, e_straight, e_tip = 0.25, 79400.0, 79400.0
        rho = 2.0e-6
        color = (0.9, 0.2, 0.2)
    else:
        raise ValueError(kind)
    dev = ProceduralShape(
        length=length,
        straight_length=length,
        spire_diameter=0.0,
        spire_height=0.0,
        poisson_ratio=0.49,
        young_modulus=e_straight,
        young_modulus_extremity=e_tip,
        radius=r,
        radius_extremity=r,
        inner_radius=0.0,
        inner_radius_extremity=0.0,
        mass_density=rho,
        mass_density_extremity=rho,
        num_edges=int(math.ceil(0.5 * length)),
        num_edges_collis=(int(math.ceil(2.0 * length)),),
        density_of_beams=(int(math.ceil(0.6 * length)),),
        key_points=(0.0, length),
        color=color,
    )
    return SimpleNamespace(name=kind, sofa_device=dev, color=color,
                           velocity_limit=(40.0, 3.14), length=length)


def attach_extra_listeners(sim):
    """补上生产场景未监控的两条 vessel-line 通道。

    生产代码只监听 vessel_triangles vs instrument_points / instrument_lines；
    vessel 节点上还有一个 LineCollisionModel，它与 instrument_lines 的 Line/Line
    接触是有效的，但不在生产 ContactListener 统计里。
    """
    ves = sim._vessel_object
    vl = [o for o in ves.objects if "LineCollisionModel" in o.getClassName()][0]
    sn = sim._instruments_combined.CollisionModel
    l_vl_ip = sim.root.addObject(
        "ContactListener", name="vl_ip",
        collisionModel1=vl.getLinkPath(),
        collisionModel2=sn.instrument_points.getLinkPath(),
    )
    l_vl_il = sim.root.addObject(
        "ContactListener", name="vl_il",
        collisionModel1=vl.getLinkPath(),
        collisionModel2=sn.instrument_lines.getLinkPath(),
    )
    for listener in (l_vl_ip, l_vl_il):
        listener.init()
    return {"vl_ip": l_vl_ip, "vl_il": l_vl_il}


def read_internals(sim, extra=None):
    inst = sim._instruments_combined
    beam = np.asarray(inst.DOFs.position.value, dtype=float)
    coll = np.asarray(inst.CollisionModel.CollisionDOFs.position.value, dtype=float)
    ctrl = inst.m_ircontroller
    try:
        node_curv = np.asarray(ctrl.getCurrentCurvAbscisses(), dtype=float)
    except Exception:
        node_curv = None
    try:
        index_first = int(ctrl.indexFirstNode.value)
    except Exception:
        index_first = None
    cp = sim._contact_listener.getContactPoints() or []
    cl = sim._line_contact_listener.getContactPoints() or []
    out = {
        "beam": beam,
        "coll": coll,
        "node_curv": node_curv,
        "index_first": index_first,
        "n_contacts_point": len(cp),
        "n_contacts_line_tri": len(cl),
        "n_contacts_vline_point": 0,
        "n_contacts_vline_line": 0,
        "contact_elements": [list(map(int, e)) for e in
                             (sim._contact_listener.getContactElements() or [])],
        "contact_distances": [float(x) for x in
                              (sim._contact_listener.getDistances() or [])],
    }
    if extra:
        out["n_contacts_vline_point"] = int(extra["vl_ip"].getNumberOfContacts())
        out["n_contacts_vline_line"] = int(extra["vl_il"].getNumberOfContacts())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True)
    ap.add_argument("--device", choices=["wire", "catheter"], required=True)
    ap.add_argument("--tube", choices=["straight", "bent"], default="bent")
    ap.add_argument("--insert-mm", type=float, default=26.0)
    ap.add_argument("--v-insert", type=float, default=10.0)
    ap.add_argument("--hold-steps", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device-length", type=float, default=60.0)
    ap.add_argument("--disable-vessel-lines", action="store_true",
                    help="诊断消融：关闭 vessel LineCollisionModel，仅保留 Triangle–Point")
    ap.add_argument("--disable-instrument-lines", action="store_true",
                    help="诊断消融：关闭 instrument LineCollisionModel，保留点通道")
    args = ap.parse_args()

    segs = tube_segments(args.tube)
    cline, tan, _ = G.make_centerline(segs, ds=0.2)
    verts, faces = G.make_tube_mesh(cline, tan, TUBE_R, n_circ=96, inward=True)
    mesh_path = os.path.join(OUT, f"tube_{args.tube}.obj")
    G.write_obj(mesh_path, verts, faces)

    rr = np.linalg.norm(verts - cline[0], axis=1)
    print(f"[tube] {args.tube}: cl={len(cline)} verts={len(verts)} faces={len(faces)} "
          f"vert_r=[{rr.min():.3f},{rr.max():.3f}]", flush=True)

    dev = make_device(args.device, length=args.device_length)
    sim = SofaBeamAdapter(friction=0.1, dt_simulation=DT, lmd_contact=0.15,
                          lmd_alarm=0.5, lcp_build=False, lcp_max_iterations=3000)

    insertion = np.array([-2.0, 0.0, 0.0])
    direction = np.array([1.0, 0.0, 0.0])
    sim.reset(insertion, direction, mesh_path, [dev],
              coords_high=np.array([30.0, 30.0, 2.0]),
              coords_low=np.array([-5.0, -5.0, -2.0]), seed=args.seed)

    extra_listeners = attach_extra_listeners(sim)
    if args.disable_vessel_lines:
        for obj in sim._vessel_object.objects:
            if "LineCollisionModel" in obj.getClassName():
                obj.active.value = False
        print("[ablation] vessel LineCollisionModel disabled", flush=True)
    if args.disable_instrument_lines:
        sim._instruments_combined.CollisionModel.instrument_lines.active.value = False
        print("[ablation] instrument LineCollisionModel disabled", flush=True)
    log = []
    arrays = {"beam": [], "coll": [], "coll_s": [], "node_curv": []}

    def record(tag, extra=None):
        st = read_internals(sim, extra_listeners)
        beam = st["beam"]
        n = len(beam)
        tip = beam[-1, :3] if n else np.zeros(3)
        base_idx = st["index_first"] if st["index_first"] is not None else 0
        base = beam[base_idx, :3] if n else np.zeros(3)
        active = beam[base_idx:, :3] if n else np.zeros((0, 3))
        seg = np.linalg.norm(np.diff(active, axis=0), axis=1) if len(active) > 1 else np.zeros(0)
        arc = float(seg.sum()) if len(seg) else 0.0
        clear = G.tube_clearance(st["coll"], cline, TUBE_R)
        # 非激活碰撞点全部堆在插入点：用与插入点的距离区分（近似 active）
        d_ins = np.linalg.norm(st["coll"] - insertion[None, :], axis=1)
        active_coll = d_ins > 1e-6
        # 投影到管腔中心线，得到真实弧长坐标 s 与到中心线距离 d
        s_proj, d_cl, _, _ = G.project_to_polyline_s(st["coll"], cline)
        s_total = float(np.linalg.norm(np.diff(cline, axis=0), axis=1).sum())
        in_domain = (s_proj > 0.05) & (s_proj < s_total - 0.05)
        clear = TUBE_R - d_cl
        tip_s = float(G.project_to_polyline_s(tip[None, :], cline)[0][0])
        chord_pen = 0.0
        chord_at = None
        if in_domain.sum() >= 2:
            chord_pen, chord_at = G.polyline_chord_penetration(
                st["coll"][in_domain], cline, TUBE_R)
        rec = {
            "tag": tag,
            "xtip": float(sim.inserted_lengths[0]),
            "rot": float(sim.rotations[0]),
            "n_beam_dof": int(n),
            "index_first": int(base_idx),
            "n_active_beam": int(max(n - base_idx, 0)),
            "n_node_curv": int(len(st["node_curv"])) if st["node_curv"] is not None else -1,
            "node_curv": st["node_curv"].tolist() if st["node_curv"] is not None else None,
            "tip": tip.tolist(),
            "tip_s": tip_s,
            "base": base.tolist(),
            "active_arc_len": arc,
            "n_coll_dof": int(len(st["coll"])),
            "n_coll_active_approx": int(active_coll.sum()),
            "n_coll_in_domain": int(in_domain.sum()),
            "n_coll_outside_wall": int(np.sum(clear[in_domain] < 0.0)) if in_domain.any() else 0,
            "min_clearance": float(clear[in_domain].min()) if in_domain.any() else float("nan"),
            "clearance_p05": float(np.percentile(clear[in_domain], 5)) if in_domain.any() else float("nan"),
            "clearance_p50": float(np.percentile(clear[in_domain], 50)) if in_domain.any() else float("nan"),
            "max_chord_penetration": float(chord_pen),
            "chord_penetration_at": None if chord_at is None else np.asarray(chord_at).tolist(),
            "n_contacts_point": st["n_contacts_point"],
            "n_contacts_line_tri": st["n_contacts_line_tri"],
            "n_contacts_vline_point": st["n_contacts_vline_point"],
            "n_contacts_vline_line": st["n_contacts_vline_line"],
            "contact_elements": st["contact_elements"][:20],
            "contact_distances": st["contact_distances"][:20],
        }
        if extra:
            rec.update(extra)
        log.append(rec)
        arrays["beam"].append(beam)
        arrays["coll"].append(st["coll"])
        arrays["coll_s"].append(s_proj)
        if st["node_curv"] is not None:
            arrays["node_curv"].append(st["node_curv"])
        return rec

    record("initial")

    act = np.array([[args.v_insert, 0.0]])
    n_insert_steps = int(math.ceil(args.insert_mm / (args.v_insert * N_SUB * DT)))
    for k in range(n_insert_steps):
        sim.step(act, DURATION)
        record(f"insert_{k}")
        if sim.simulation_error:
            break

    hold = np.array([[0.0, 0.0]])
    for k in range(args.hold_steps):
        sim.step(hold, DURATION)
        record(f"hold_{k}")

    meta = {
        "case": args.case,
        "device": args.device,
        "tube": args.tube,
        "tube_radius_mm": TUBE_R,
        "tube_segments": segs,
        "device_length_mm": args.device_length,
        "device_radius_mm": float(dev.sofa_device.radius),
        "device_radius_extremity_mm": float(dev.sofa_device.radius_extremity),
        "insert_mm": args.insert_mm,
        "v_insert_mm_s": args.v_insert,
        "hold_steps": args.hold_steps,
        "seed": args.seed,
        "n_substeps_per_env_step": N_SUB,
        "dt": DT,
        "lmd_contact_mm": 0.15,
        "lmd_alarm_mm": 0.5,
        "lcp_tolerance": 1e-4,
        "lcp_max_iterations": 3000,
        "lcp_build": False,
        "friction": 0.1,
        "insertion_point": insertion.tolist(),
        "insertion_direction": direction.tolist(),
        "records": log,
    }
    with open(os.path.join(OUT, f"{args.case}.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    np.savez_compressed(os.path.join(OUT, f"{args.case}.npz"),
                        **{k: np.asarray(v, dtype=object) for k, v in arrays.items()})
    print(json.dumps({k: meta[k] for k in ("case", "device", "tube")}, ensure_ascii=False))
    print("final:", {k: log[-1][k] for k in
                     ("xtip", "n_active_beam", "n_coll_in_domain", "n_coll_outside_wall",
                      "min_clearance", "max_chord_penetration",
                      "n_contacts_point", "n_contacts_line_tri",
                      "n_contacts_vline_point", "n_contacts_vline_line")})
    try:
        sim.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
