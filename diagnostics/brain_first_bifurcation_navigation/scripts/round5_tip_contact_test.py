"""Round 5 根因修复：导管末端碰撞覆盖的离线 + 局部 SOFA 组件验证。

- 离线：用 Round 5 失败帧的实际 xPointList/idInstrument/xtips 复算“末端无碰撞球”；
- 组件：构建真实场景，把控制器状态设置为失败帧的 xtips/rotations 与 DOF 位置/速度，
  只执行 **1 个 3 ms 子步**（不是轨迹续跑），对比 enableBoundaryPoint=True/False：
  末端球是否存在、是否进入接触检测、LCP 是否生成约束力、末端实体间隙是否改善。

输出：results/round5_tip_coverage_fix/component_test.json
"""
from __future__ import annotations

import json
import sys
import time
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

from scene import build_scene  # noqa: E402

RUN5 = _ROOT / "results/round5_replay_entry"
OUT = _ROOT / "results/round5_tip_coverage_fix"
TIP_GLOBAL = 65.07907907587159
TIP_SPATIAL = [78.38875349550803, 115.52615777021249, 27.318264922823378]


def _load_failure():
    z = np.load(RUN5 / "failure_frames.npz")
    d = json.loads((RUN5 / "run_round5.json").read_text())
    rot = None
    for r in d["records"]:
        if int(r["step"]) == 70:
            rot = r["rotations_rad"]
    return z, rot


def _offline(z):
    xt = z["after_xtips"]
    xpl = z["after_xPointList"]
    ids = z["after_idInstrument"]
    lens = np.array([300.0, 300.0])
    gm = xpl + (xt[ids] - lens[ids])
    near = np.argsort(np.abs(gm - TIP_GLOBAL))[:4]
    return {
        "xtips_mm": xt.tolist(),
        "n_points": int(len(xpl)),
        "closest_points": [
            {"index": int(k), "global_mm": float(gm[k]),
             "id": int(ids[k]), "local_mm": float(xpl[k]),
             "distance_to_tip_mm": float(abs(gm[k] - TIP_GLOBAL))}
            for k in near],
        "point_exactly_at_tip": bool(np.min(np.abs(gm - TIP_GLOBAL)) < 1e-6),
    }


def _read_case(sim, label):
    xpl = np.array(sim._diag_map.xPointListOut.value, float)
    ids = np.array(sim._diag_map.idInstrumentOut.value, int)
    xt = np.array(sim._instruments_combined.m_ircontroller.xtip.value, float)
    lens = np.array([p.length for p in sim._radius_profiles], float)
    gm = xpl + (xt[ids] - lens[ids])
    radii = np.array(sim._sphere_model.listRadius.value, float)
    coll = np.array(
        sim._instruments_combined.CollisionModel.CollisionDOFs.position.value, float)
    k = int(np.argmin(np.abs(gm - TIP_GLOBAL)))
    sd = float(sim._safety_fn.query.signed_clearance_simple(coll[k][None, :])[0])
    tip = {
        "index": k, "global_mm": float(gm[k]), "id": int(ids[k]),
        "local_mm": float(xpl[k]), "radius_mm": float(radii[k]),
        "position_mm": coll[k].tolist(),
        "signed_clearance_mm": sd,
        "solid_gap_mm": float(sd - radii[k]),
        "boundary": {
            "n_adjusted": int(sim._diag_map.nBoundaryAdjusted.value),
            "global": list(map(float, sim._diag_map.boundaryGlobalOut.value)),
            "id": list(map(int, sim._diag_map.boundaryIdOut.value)),
            "index": list(map(int, sim._diag_map.boundaryIndexOut.value)),
            "dist_mm": list(map(float, sim._diag_map.boundaryDistOut.value)),
        },
    }
    contacts = {"n": None, "elements": [], "distances": [], "points": []}
    try:
        lst = sim._contact_listener
        contacts["n"] = int(lst.getNumberOfContacts())
        contacts["elements"] = [list(map(int, e)) for e in lst.getContactElements()]
        contacts["distances"] = [float(x) for x in lst.getDistances()]
        contacts["points"] = [[list(map(float, p)) for p in t]
                              for t in lst.getContactPoints()]
    except Exception as exc:
        contacts["error"] = f"{type(exc).__name__}: {exc}"
    # 球-三角监听器中与末端球相关的接触
    tip_contacts = []
    for i, e in enumerate(contacts.get("elements") or []):
        if e[1] == k or e[3] == k:
            tip_contacts.append({
                "contact_index": i, "elements": e,
                "distance": (contacts["distances"][i]
                             if i < len(contacts["distances"]) else None),
                "points": (contacts["points"][i]
                           if i < len(contacts["points"]) else None)})
    forces = []
    for name in ("constraintForces", "d_constraintForces"):
        try:
            v = getattr(sim._lcp, name).value
            forces = [float(x) for x in v]
            break
        except Exception:
            continue
    return {"label": label, "tip": tip, "contacts": contacts,
            "tip_contacts": tip_contacts,
            "lcp_constraint_forces": forces[:20],
            "n_lcp_constraint_forces": len(forces)}


def _run_case(enable: bool, z, rot, label):
    t0 = time.time()
    built = build_scene("simplified_research_v1", "simplified_sphere_line_v1",
                        wire_only=False, seed=0, tol_mm=0.02,
                        safety_step_mm=0.02)
    sim = built.sim
    sim._diag_map.enableBoundaryPoint.value = bool(enable)
    ctrl = sim._instruments_combined.m_ircontroller
    ctrl.xtip.value = np.asarray(z["after_xtips"], float).tolist()
    ctrl.rotationInstrument.value = [float(x) for x in rot]
    sim._instruments_combined.DOFs.position.value = np.asarray(
        z["after_dofs"], float).tolist()
    sim._instruments_combined.DOFs.velocity.value = np.asarray(
        z["after_dof_velocity"], float).tolist()
    err = None
    t1 = time.time()
    try:
        sim._sofa.Simulation.animate(sim.root, 0.003)
    except Exception as exc:
        err = f"{type(exc).__name__}: {exc}"
    out = {"enable_boundary_point": bool(enable), "build_s": t1 - t0,
           "step_s": time.time() - t1, "error": err}
    try:
        out.update(_read_case(sim, label))
    except Exception as exc:
        out["read_error"] = f"{type(exc).__name__}: {exc}"
    try:
        sim.close()
    except Exception:
        pass
    return out


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    z, rot = _load_failure()
    off = _offline(z)
    res = {"failure_frame": str(RUN5 / "failure_frames.npz"),
           "offline": off,
           "tip_global_mm": TIP_GLOBAL, "tip_spatial_mm": TIP_SPATIAL,
           "rotations_rad": rot}
    res["case_on"] = _run_case(True, z, rot, "on")
    res["case_off"] = _run_case(False, z, rot, "off")
    a = res["case_on"].get("tip", {})
    b = res["case_off"].get("tip", {})
    res["delta"] = {
        "tip_index_on": a.get("index"), "tip_index_off": b.get("index"),
        "radius_on": a.get("radius_mm"), "radius_off": b.get("radius_mm"),
        "gap_on": a.get("solid_gap_mm"), "gap_off": b.get("solid_gap_mm"),
        "gap_improvement_mm": (None if (a.get("solid_gap_mm") is None
                                        or b.get("solid_gap_mm") is None)
                               else float(a["solid_gap_mm"] - b["solid_gap_mm"])),
        "tip_contacts_on": len(res["case_on"].get("tip_contacts") or []),
        "tip_contacts_off": len(res["case_off"].get("tip_contacts") or []),
    }
    (OUT / "component_test.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({
        "offline": off,
        "on": {k: res["case_on"].get(k) for k in ("error", "tip", "tip_contacts",
                                                  "n_lcp_constraint_forces")},
        "off": {k: res["case_off"].get(k) for k in ("error", "tip", "tip_contacts",
                                                    "n_lcp_constraint_forces")},
        "delta": res["delta"]}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
