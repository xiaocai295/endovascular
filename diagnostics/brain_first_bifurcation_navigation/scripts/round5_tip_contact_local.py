"""Round 5 局部 SOFA 组件验证：导管末端碰撞球是否真正进入接触求解。

构造一个**局部**台阶管（大管 r=0.6 → 台阶 → 小管 r=0.22），两器械从开口插入：
- 导丝（r=0.1015）通过小管；
- 导管（r=0.25）末端停在台阶前 0.25 mm 处；
- 台阶段只有“末端球”能接触（近端相邻球距台阶 0.30 mm，超出 0.25 半径）。

对比 enableBoundaryPoint=True/False：
- 末端球是否存在且 r=0.25；
- ContactListener 是否记录末端球与台阶三角面的接触（元素 ID、点、距离）；
- LCP 是否产生约束力；
- 一个子步后末端实体间隙是否改善。

注意：这是**构造的局部组件场景**，不是原轨迹续跑；不修改任何物理/器械参数。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parent
_ENDO = _ROOT.parents[2]
_CAND = _ROOT / "candidate_env"
sys.path.insert(0, str(_CAND))
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from eve.intervention.vesseltree import FromMesh  # noqa: E402
from scene import build_devices  # noqa: E402
from sofabeamadapter_v33 import SofaBeamAdapter  # noqa: E402
from vessel_safety_v2 import SurfaceQuery  # noqa: E402

OUT = _ROOT / "results/round5_tip_coverage_fix"
MESH = OUT / "step_tube.obj"
R_BIG, R_SMALL = 2.00, 0.20
X_CONE0, X_CONE1 = 11.0, 14.0
X_END = 26.0
TIP_TARGET = 13.92


def make_step_tube(path: Path, n_theta=64, n_body=45, n_cone=45, n_small=35):
    V, F = [], []

    def radius(x):
        if x <= X_CONE0:
            return R_BIG
        if x >= X_CONE1:
            return R_SMALL
        u = (x - X_CONE0) / (X_CONE1 - X_CONE0)
        return R_BIG + (R_SMALL - R_BIG) * u

    def ring(x):
        r = radius(x)
        i0 = len(V)
        for k in range(n_theta):
            th = 2 * np.pi * k / n_theta
            V.append([x, r * np.cos(th), r * np.sin(th)])
        return i0

    xs = ([X_CONE0 * i / n_body for i in range(n_body + 1)]
          + [X_CONE0 + (X_CONE1 - X_CONE0) * i / n_cone for i in range(1, n_cone + 1)]
          + [X_CONE1 + (X_END - X_CONE1) * i / n_small
             for i in range(1, n_small + 1)])
    rows = [ring(x) for x in xs]
    for a, b in zip(rows[:-1], rows[1:]):
        for k in range(n_theta):
            k2 = (k + 1) % n_theta
            F.append([a + k, a + k2, b + k2])
            F.append([a + k, b + k2, b + k])
    V = np.asarray(V, float)
    F = np.asarray(F, int)
    # 逐面翻转到“指向流体内部”：面中心 → 同 x 的轴心
    for i in range(len(F)):
        ia, ib, ic = F[i]
        p0, p1, p2 = V[ia], V[ib], V[ic]
        n = np.cross(p1 - p0, p2 - p0)
        nn = np.linalg.norm(n)
        if nn < 1e-15:
            continue
        n /= nn
        c = (p0 + p1 + p2) / 3.0
        axis = np.array([c[0], 0.0, 0.0])
        if float(np.dot(n, axis - c)) < 0:
            F[i] = [ia, ic, ib]
    with open(path, "w", encoding="utf-8") as fh:
        for v in V:
            fh.write(f"v {v[0]:.10f} {v[1]:.10f} {v[2]:.10f}\n")
        for f in F:
            fh.write(f"f {f[0]+1} {f[1]+1} {f[2]+1}\n")
    return V, F


def _stub_safety(*a, **k):
    return {"ok": True, "min_surface_gap": 1.0, "n_active": 0,
            "capsule_check": {"status": "ok", "min_gap": 1.0}}


def _build(enable: bool):
    devices, dev = build_devices("simplified_research_v1", wire_only=False)
    sim = SofaBeamAdapter(
        friction=0.1, dt_simulation=0.003, lmd_contact=0.02, lmd_alarm=0.5,
        lcp_build=False, lcp_max_iterations=3000, vessel_both_side=False,
        safety_fn=_stub_safety, safety_tol=0.02, record_substeps=False)
    V, _ = make_step_tube(MESH)
    lo, hi = V.min(axis=0), V.max(axis=0)
    sim.reset(insertion_point=np.array([0.05, 0.0, 0.0]),
              insertion_direction=np.array([1.0, 0.0, 0.0]),
              mesh_path=str(MESH), devices=devices,
              coords_low=lo - 1.0, coords_high=hi + 1.0, seed=0)
    sim._diag_map.enableBoundaryPoint.value = bool(enable)
    for name in ("computeConstraintForces", "d_computeConstraintForces"):
        try:
            getattr(sim._lcp, name).value = True
            break
        except Exception:
            continue
    # 组件测试只验证 Sphere ↔ Triangle 主接触通道；关闭血管 Line 通道，
    # 避免局部台阶网格上的 Line-Sphere 响应通道（本轮崩溃点）干扰。
    for obj in sim._vessel_object.objects:
        if obj.getClassName().startswith("LineCollisionModel"):
            try:
                obj.active = False
            except Exception:
                try:
                    obj.activated = False
                except Exception:
                    pass
    return sim, dev


def _advance(sim):
    """两器械同步推进到导管末端 ≈13.92 mm（导丝 14.05 mm）。"""
    dur = 1.0 / 7.5
    for i in range(10):
        sim.step(np.array([[10.0, 0.0], [10.0, 0.0]]), dur)
        print(f"  step {i}: xtips={np.round(sim._inserted_lengths, 3).tolist()}",
              flush=True)
    sim.step(np.array([[5.68, 0.0], [5.45, 0.0]]), dur)
    print(f"  final: xtips={np.round(sim._inserted_lengths, 3).tolist()}", flush=True)
    return sim.step(np.array([[0.0, 0.0], [0.0, 0.0]]), dur)


def _read(sim, query, label, verts, faces):
    xt = np.array(sim._instruments_combined.m_ircontroller.xtip.value, float)
    xpl = np.array(sim._diag_map.xPointListOut.value, float)
    ids = np.array(sim._diag_map.idInstrumentOut.value, int)
    lens = np.array([p.length for p in sim._radius_profiles], float)
    gm = xpl + (xt[ids] - lens[ids])
    radii = np.array(sim._sphere_model.listRadius.value, float)
    coll = np.array(
        sim._instruments_combined.CollisionModel.CollisionDOFs.position.value, float)
    # 取导管末端（xtip_c）
    k = int(np.argmin(np.abs(gm - xt[1])))
    sd = float(query.signed_clearance_simple(coll[k][None, :])[0])
    # 实际导管尖端（BeamInterpolation 复算，不依赖是否有碰撞球）
    try:
        p_tip, _, _, _, _ = sim._kinematics.tip(1, float(xt[1]),
                                                np.array(sim._instruments_combined.DOFs.position.value))
        p_tip = np.asarray(p_tip, float)
        sd_tip = float(query.signed_clearance_simple(p_tip[None, :])[0])
    except Exception as exc:
        p_tip, sd_tip = None, None
    contacts = {"n": None, "elements": [], "distances": [], "points": [],
                "error": None}
    try:
        lst = sim._contact_listener
        contacts["n"] = int(lst.getNumberOfContacts())
        contacts["elements"] = [list(map(int, e)) for e in lst.getContactElements()]
        contacts["distances"] = [float(x) for x in lst.getDistances()]
        contacts["points"] = [[list(map(float, p)) for p in t]
                              for t in lst.getContactPoints()]
    except Exception as exc:
        contacts["error"] = f"{type(exc).__name__}: {exc}"
    tip_contacts = []
    for i, e in enumerate(contacts.get("elements") or []):
        if e[1] == k or e[3] == k:
            tri = e[3] if e[1] == k else e[1]
            normal = None
            if 0 <= tri < len(faces):
                a, b, c = verts[faces[tri]]
                n = np.cross(b - a, c - a)
                nn = float(np.linalg.norm(n))
                if nn > 1e-15:
                    normal = (n / nn).tolist()
            tip_contacts.append({
                "i": i, "elements": e, "vessel_triangle": int(tri),
                "triangle_normal": normal,
                "distance": (contacts["distances"][i]
                             if i < len(contacts["distances"]) else None),
                "points": (contacts["points"][i]
                           if i < len(contacts["points"]) else None)})
    forces = []
    for name in ("constraintForces", "d_constraintForces"):
        try:
            forces = [float(x) for x in getattr(sim._lcp, name).value]
            break
        except Exception:
            continue
    return {"label": label,
            "xtips_mm": xt.tolist(),
            "n_points": int(len(xpl)),
            "tip_index": k, "tip_global_mm": float(gm[k]),
            "tip_id": int(ids[k]), "tip_local_mm": float(xpl[k]),
            "tip_radius_mm": float(radii[k]),
            "tip_pos_mm": coll[k].tolist(),
            "tip_signed_clearance_mm": sd,
            "tip_solid_gap_mm": float(sd - radii[k]),
            "actual_tip_pos_mm": (None if p_tip is None else p_tip.tolist()),
            "actual_tip_signed_clearance_mm": sd_tip,
            "actual_tip_solid_gap_mm": (None if sd_tip is None
                                        else float(sd_tip - 0.25)),
            "boundary": {"n_adjusted": int(sim._diag_map.nBoundaryAdjusted.value),
                         "global": list(map(float, sim._diag_map.boundaryGlobalOut.value)),
                         "id": list(map(int, sim._diag_map.boundaryIdOut.value)),
                         "index": list(map(int, sim._diag_map.boundaryIndexOut.value))},
            "contacts": contacts, "tip_contacts": tip_contacts,
            "lcp_forces": forces[:20], "n_lcp_forces": len(forces)}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    V, F = make_step_tube(MESH)
    query = SurfaceQuery(V, F, "step_tube")
    res = {"mesh": str(MESH), "r_big": R_BIG, "r_small": R_SMALL,
           "cone_mm": [X_CONE0, X_CONE1], "tip_target_mm": TIP_TARGET,
           "note": "constructed local component scene, not a trajectory continuation"}
    for enable, label in ((True, "on"), (False, "off")):
        sim, dev = _build(enable)
        err = None
        try:
            _advance(sim)
        except Exception as exc:
            err = f"{type(exc).__name__}: {exc}"
        try:
            res[label] = _read(sim, query, label, V, F)
        except Exception as exc:
            res[label] = {"label": label, "error": f"{type(exc).__name__}: {exc}"}
        res[label]["advance_error"] = err
        try:
            sim.close()
        except Exception:
            pass
    a, b = res.get("on", {}), res.get("off", {})
    res["delta"] = {
        "tip_index_on": a.get("tip_index"), "tip_index_off": b.get("tip_index"),
        "radius_on": a.get("tip_radius_mm"), "radius_off": b.get("tip_radius_mm"),
        "gap_on": a.get("tip_solid_gap_mm"), "gap_off": b.get("tip_solid_gap_mm"),
        "gap_improvement_mm": (None if a.get("tip_solid_gap_mm") is None
                               or b.get("tip_solid_gap_mm") is None
                               else float(a["tip_solid_gap_mm"] - b["tip_solid_gap_mm"])),
        "actual_tip_gap_on": a.get("actual_tip_solid_gap_mm"),
        "actual_tip_gap_off": b.get("actual_tip_solid_gap_mm"),
        "actual_tip_gap_improvement_mm": (
            None if a.get("actual_tip_solid_gap_mm") is None
            or b.get("actual_tip_solid_gap_mm") is None
            else float(a["actual_tip_solid_gap_mm"] - b["actual_tip_solid_gap_mm"])),
        "tip_contacts_on": len(a.get("tip_contacts") or []),
        "tip_contacts_off": len(b.get("tip_contacts") or []),
        "lcp_forces_on": a.get("n_lcp_forces"),
        "lcp_forces_off": b.get("n_lcp_forces"),
    }
    (OUT / "component_test_local.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(res["delta"], ensure_ascii=False, indent=1))
    for k in ("on", "off"):
        r = res.get(k, {})
        print(k, "xtips", r.get("xtips_mm"), "err", r.get("advance_error"),
              "tip", {kk: r.get(kk) for kk in (
                  "tip_index", "tip_global_mm", "tip_id", "tip_radius_mm",
                  "tip_solid_gap_mm")},
              "n_contacts", (r.get("contacts") or {}).get("n"),
              "tip_contacts", len(r.get("tip_contacts") or []),
              "n_lcp", r.get("n_lcp_forces"),
              "boundary", r.get("boundary"))


if __name__ == "__main__":
    main()
