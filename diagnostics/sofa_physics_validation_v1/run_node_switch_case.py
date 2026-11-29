#!/usr/bin/env python
"""BeamAdapter 自适应节点切换验证：0.2 mm 进给脉冲。

复现原实验中“0.2 mm 进给引起活动节点数变化”的现象，并区分：
  - material 弧长（controller xtip / 采样节点 curv abs）
  - 实际空间尖端位移（beam 末端位置 / 沿管腔投影）
  - 活动节点数与碰撞点数

直管、无接触，只考察运动学与自适应离散；不修改生产参数。
输出：results/node_switch.json / .npz
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

os.environ.setdefault("DISPLAY", ":99")

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)

import geom_tube as G  # noqa: E402
from run_device_case import (  # noqa: E402
    DURATION, DT, N_SUB, OUT, SofaBeamAdapter, make_device, read_internals,
)

PULSE_MM = 0.2
V_PULSE = PULSE_MM / (N_SUB * DT)  # 1.515 mm/s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", default="node_switch_v1")
    ap.add_argument("--pulses", type=int, default=100)
    ap.add_argument("--device-length", type=float, default=60.0)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    cline, tan, _ = G.make_centerline([("line", 24.0)], ds=0.2)
    verts, faces = G.make_tube_mesh(cline, tan, 0.8, n_circ=64, inward=True)
    mesh_path = os.path.join(OUT, "tube_straight.obj")
    G.write_obj(mesh_path, verts, faces)

    dev = make_device("wire", length=args.device_length)
    sim = SofaBeamAdapter(friction=0.1, dt_simulation=DT, lmd_contact=0.15,
                          lmd_alarm=0.5, lcp_build=False, lcp_max_iterations=3000)
    insertion = np.array([-2.0, 0.0, 0.0])
    sim.reset(insertion, np.array([1.0, 0.0, 0.0]), mesh_path, [dev],
              coords_high=np.array([30.0, 30.0, 2.0]),
              coords_low=np.array([-5.0, -5.0, -2.0]), seed=args.seed)

    log = []
    arrays = {"beam": [], "coll": [], "coll_s": []}

    def record(tag):
        st = read_internals(sim)
        beam = st["beam"]
        n = len(beam)
        tip = beam[-1, :3]
        idx = int(st["index_first"])
        base = beam[idx, :3]
        active = beam[idx:, :3]
        seg = np.linalg.norm(np.diff(active, axis=0), axis=1) if len(active) > 1 else np.zeros(0)
        s_proj, d_cl, t_proj, _ = G.project_to_polyline_s(st["coll"], cline)
        tip_s = float(G.project_to_polyline_s(tip[None, :], cline)[0][0])
        newly = beam[idx, :3] if idx < n else np.zeros(3)
        rec = {
            "tag": tag,
            "xtip": float(sim.inserted_lengths[0]),
            "n_beam_dof": int(n),
            "index_first": idx,
            "n_active_beam": int(max(n - idx, 0)),
            "active_arc_len": float(seg.sum()) if len(seg) else 0.0,
            "tip": tip.tolist(),
            "tip_s": tip_s,
            "tip_displacement_from_insert": float(tip_s + 2.0),
            "base": base.tolist(),
            "new_node_pos": newly.tolist(),
            "new_node_dist_to_insert": float(np.linalg.norm(newly - insertion)),
            "n_coll_active_approx": int(np.sum(
                np.linalg.norm(st["coll"] - insertion[None, :], axis=1) > 1e-6)),
            "n_coll_in_domain": int(np.sum(
                (s_proj > 0.05) & (s_proj < float(np.linalg.norm(np.diff(cline, axis=0), axis=1).sum()) - 0.05))),
            "min_clearance": float(np.min(0.8 - d_cl)),
            "n_contacts_point": st["n_contacts_point"],
            "n_contacts_line_tri": st["n_contacts_line_tri"],
            "n_contacts_vline_point": st["n_contacts_vline_point"],
            "n_contacts_vline_line": st["n_contacts_vline_line"],
        }
        log.append(rec)
        arrays["beam"].append(beam)
        arrays["coll"].append(st["coll"])
        arrays["coll_s"].append(s_proj)
        return rec

    record("initial")
    act = np.array([[V_PULSE, 0.0]])
    for k in range(args.pulses):
        sim.step(act, DURATION)
        record(f"pulse_{k:03d}")
        if sim.simulation_error:
            break

    meta = {
        "case": args.case,
        "device": "wire",
        "device_length_mm": args.device_length,
        "device_radius_mm": 0.1015,
        "beams_per_mm": 0.6,
        "beam_material_spacing_mm": args.device_length / float(
            dev.sofa_device.density_of_beams[0]),
        "collis_edges_per_mm": 2.0,
        "collision_point_spacing_mm": 0.5,
        "pulse_mm": PULSE_MM,
        "v_pulse_mm_s": V_PULSE,
        "n_substeps_per_env_step": N_SUB,
        "dt": DT,
        "seed": args.seed,
        "insertion_point": insertion.tolist(),
        "records": log,
    }
    with open(os.path.join(OUT, f"{args.case}.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    np.savez_compressed(os.path.join(OUT, f"{args.case}.npz"),
                        **{k: np.asarray(v, dtype=object) for k, v in arrays.items()})

    act_steps = [log[i] for i in range(1, len(log))
                 if log[i]["n_active_beam"] != log[i - 1]["n_active_beam"]]
    print(json.dumps({
        "case": args.case, "pulses": len(log) - 1,
        "final_xtip": log[-1]["xtip"],
        "final_tip_displacement": log[-1]["tip_displacement_from_insert"],
        "n_activations": len(act_steps),
        "activation_tags": [r["tag"] for r in act_steps],
    }, ensure_ascii=False))
    try:
        sim.close()
    except Exception:
        pass


if __name__ == "__main__":
    main()
