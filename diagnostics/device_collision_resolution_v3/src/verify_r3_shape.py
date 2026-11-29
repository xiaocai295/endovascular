#!/usr/bin/env python
"""R3 形状对照的 SOFA 真实 Data 核验。

只建一条短直管场景，读取 WireRestShape 的实际 Data（length / straightLength /
keyPoints / 截面属性）与 BeamAdapter 自由状态 DOF 末端曲线。用于确认
J-tip 与无预弯对照除自然形状外一致。
"""
from __future__ import annotations

import argparse
import json
import math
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
from radius_aware_sofabeamadapter import SofaBeamAdapter  # noqa: E402
import run_case_v3 as R  # noqa: E402

OUT = os.path.abspath(os.path.join(_HERE, "..", "results"))
os.makedirs(OUT, exist_ok=True)

FIELDS = (
    "length", "straightLength", "keyPoints", "numEdgesCollis",
    "densityOfBeams", "radius", "radiusExtremity", "innerRadius",
    "innerRadiusExtremity", "youngModulus", "youngModulusExtremity",
    "poissonRatio", "massDensity", "massDensityExtremity",
    "isAProceduralShape", "spireDiameter", "spireHeight",
)


def iter_objects(node):
    for obj in node.objects:
        yield obj
    for c in node.children:
        yield from iter_objects(c)


def data_value(obj, name):
    try:
        d = obj.findData(name)
        if d is None:
            return None
        return list(d.value) if hasattr(d.value, "__len__") and not isinstance(d.value, str) else d.value
    except Exception as exc:  # noqa: BLE001
        return f"<{type(exc).__name__}: {exc}>"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shape", choices=["jtip", "straight"], required=True)
    ap.add_argument("--case", required=True)
    ap.add_argument("--dt", type=float, default=0.003)
    args = ap.parse_args()

    if args.shape == "jtip":
        device = R.make_wire_jtip()
        profiles = None
    else:
        device = R.make_wire_no_precurve()
        profiles = [R.profile_no_precurve()]

    # 大半径直管：只用于给 SOFA 一个合法 vessel，避免接触干扰自由状态曲线。
    cline, tan, _ = G.make_centerline([("line", 30.0)], ds=0.2)
    verts, faces = G.make_tube_mesh(cline, tan, 50.0, n_circ=24, inward=True)
    mesh_path = os.path.join(OUT, f"tube_{args.case}.obj")
    G.write_obj(mesh_path, verts, faces)

    sim = SofaBeamAdapter(
        friction=0.1, dt_simulation=args.dt, lmd_contact=0.02, lmd_alarm=0.5,
        lcp_build=False, lcp_max_iterations=3000, radius_profiles=profiles,
        record_substeps=False)
    sim.reset(R.INSERTION, R.DIRECTION, mesh_path, [device],
              coords_high=np.array([40.0, 40.0, 3.0]),
              coords_low=np.array([-5.0, -5.0, -3.0]), seed=0)

    rest = None
    for obj in iter_objects(sim.root):
        if obj.getClassName() == "WireRestShape":
            rest = obj
            break
    if rest is None:
        raise RuntimeError("WireRestShape not found")

    fields = {k: data_value(rest, k) for k in FIELDS}
    ctrl = sim._instruments_combined.m_ircontroller
    fields["controller_xtip"] = list(ctrl.xtip.value)
    fields["controller_rotation"] = list(ctrl.rotationInstrument.value)

    # 空管（R=50 mm）内推进 10.56 mm：让远端 3 mm 自由展开，不产生接触。
    for _ in range(8):
        sim.step(np.array([[10.0, 0.0]]), R.DURATION)

    # 自由状态末端曲线：SOFA DOF index 0 是固定基端；反转后 index 0 是远端尖端。
    dofs = sim._instruments_combined.DOFs
    pos = np.asarray(dofs.position.value, dtype=float)
    xyz = pos[:, :3][::-1]
    free = np.asarray(dofs.freePosition.value, dtype=float)[:, :3][::-1] \
        if hasattr(dofs, "freePosition") else xyz
    fields["controller_xtip"] = list(ctrl.xtip.value)

    def tip_curve(p):
        if len(p) < 4:
            return {}
        # 只取从尖端起 3 mm 内的节点，报告累计转角。
        d = np.linalg.norm(np.diff(p, axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(d)])
        m = int(np.searchsorted(cum, 3.0)) + 1
        m = max(min(m, len(p)), 4)
        ang = []
        for i in range(m - 2):
            v1 = p[i + 1] - p[i]
            v2 = p[i + 2] - p[i + 1]
            n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
            if n1 < 1e-9 or n2 < 1e-9:
                continue
            c = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
            ang.append(math.degrees(math.acos(c)))
        return {
            "tip_points_first_3mm": p[:m].tolist(),
            "segment_lengths_first_3mm": d[:m - 1].tolist(),
            "turn_angle_first_3mm_deg": float(sum(ang)),
            "n_points": int(len(p)),
            "first_point": p[0].tolist(),
            "last_point": p[-1].tolist(),
        }

    out = {
        "shape": args.shape,
        "case": args.case,
        "mesh_path": mesh_path,
        "rest_shape_fields": fields,
        "dof_position_tip_curve": tip_curve(xyz),
        "dof_freeposition_tip_curve": tip_curve(free),
        "profiles": [
            {"name": p.name, "length": p.length, "straight_length": p.straight_length,
             "radius": p.radius, "radius_extremity": p.radius_extremity,
             "key_points": list(p.key_points),
             "num_edges_collis": list(p.num_edges_collis)}
            for p in sim._radius_profiles
        ],
        "n_coll_points": int(sim._num_collis_points),
    }
    def _default(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, np.generic):
            return o.item()
        return str(o)

    path = os.path.join(OUT, f"{args.case}_shape.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1, default=_default)
    print(json.dumps(out, indent=1, default=_default))


if __name__ == "__main__":
    main()
