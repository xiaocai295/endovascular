"""只读仪表化：修复速度观测，并记录接触/梁形态。

设计约束：
- 不改变 SOFA 场景、物理参数或动作；只复制观测值。
- `SofaBeamAdapter._update_properties()` 将 DOFs.position 反转为 tip→base，
  但旧 `read_state()` 读取 velocity 时没有反转，且没有 copy。这里统一为
  tip→base，并保存原始顺序用于审计。
- BeamAdapter 的节点是自适应重映射的：同一数组下标在不同 step 不一定是
  同一材料点。因此速度一致性检查只做同一帧的几何/差分核对，不做跨帧材料点追踪。
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402

_ORIG_CONTACT_COUNTS = L.contact_counts
_LOG = []
_LCP_CFG = {}


def read_state_validated(inter, with_internals: bool = True):
    """与 diag_lib.read_state 相同的键，但速度与位置同序且为独立副本。"""
    sim = inter.simulation
    dof = np.array(sim.dof_positions, dtype=np.float64, copy=True)
    out = {
        "dof": dof,
        "ins": np.array(sim.inserted_lengths, dtype=np.float64, copy=True),
        "rot": np.array(sim.rotations, dtype=np.float64, copy=True),
        "sim_error": bool(sim.simulation_error),
        "error_reason": getattr(sim, "_error_reason", None),
        "vel": None,
        "vel_raw": None,
        "index_first_node": None,
        "n_dof": int(len(dof)),
    }
    if with_internals:
        try:
            raw = np.array(
                sim._instruments_combined.DOFs.velocity.value,
                dtype=np.float64, copy=True)
            out["vel_raw"] = raw
            # DOFs.position 在 _update_properties 中被 [::-1]；
            # velocity 必须使用同一反转顺序，才能与 dof 的节点一一对应。
            out["vel"] = raw[::-1].copy()
        except Exception:
            pass
        try:
            out["index_first_node"] = int(
                sim._instruments_combined.m_ircontroller.indexFirstNode.value)
        except Exception:
            pass
    return out


def active_node_count(dof: np.ndarray, index_first: int | None) -> int:
    """有效节点数：优先用 indexFirstNode，并用几何平坦段交叉校验。"""
    n = len(dof)
    cand = n - int(index_first) if index_first is not None else n
    cand = int(np.clip(cand, 2, n))
    if cand < n:
        # 反向位置数组中，active 段在 [0:cand)，之后应基本重合。
        seg = np.linalg.norm(np.diff(dof[:, :3], axis=0), axis=1)
        # 若候选边界后仍有明显运动，改为从尖端连续非零段推断。
        if seg[cand - 1] < 1e-6 or np.max(seg[cand:]) > 1e-3:
            nz = np.where(seg > 1e-6)[0]
            cand = int(nz[-1] + 1) if len(nz) else 1
            cand = int(np.clip(cand, 2, n))
    return cand


def _project_to_beam(p, dof, seg, cum, n_active):
    a = dof[:n_active - 1, :3]
    b = dof[1:n_active, :3]
    ab = b - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0.0, 1.0)
    q = a + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    arc = float(cum[k] + t[k] * seg[k])
    return float(d[k]), arc, k


def _range_shape(dof, seg, cum, lo, hi):
    """返回 [lo,hi] mm（从尖端起）内的弦长、弧长、累计转角、最大侧偏。"""
    idx = np.where((cum >= lo) & (cum <= hi))[0]
    if len(idx) < 3:
        return (np.nan, np.nan, np.nan, np.nan)
    pts = dof[idx, :3]
    chord_vec = pts[-1] - pts[0]
    chord = float(np.linalg.norm(chord_vec))
    arc = float(cum[idx[-1]] - cum[idx[0]])
    ang = 0.0
    for i in range(len(idx) - 2):
        u = dof[idx[i] + 1, :3] - dof[idx[i], :3]
        v = dof[idx[i] + 2, :3] - dof[idx[i] + 1, :3]
        nu, nv = np.linalg.norm(u), np.linalg.norm(v)
        if nu > 1e-9 and nv > 1e-9:
            ang += float(np.degrees(np.arccos(np.clip(u @ v / (nu * nv), -1, 1))))
    if chord > 1e-9:
        u = chord_vec / chord
        rel = pts - pts[0]
        perp = rel - np.outer(rel @ u, u)
        lateral = float(np.max(np.linalg.norm(perp, axis=1)))
    else:
        lateral = np.nan
    return (chord, arc, ang, lateral)


def _lcp_state(sim):
    global _LCP_CFG
    try:
        lcp = sim.root.getObject("LCP")
        if lcp is None:
            return {}
        if not _LCP_CFG:
            _LCP_CFG = {
                "tolerance": float(lcp.tolerance.value),
                "maxIt": int(lcp.maxIt.value),
                "build_lcp": int(lcp.build_lcp.value),
                "mu": float(lcp.mu.value),
            }
        out = dict(_LCP_CFG)
        try:
            out["constraint_forces_len"] = int(len(lcp.constraintForces.value))
        except Exception:
            out["constraint_forces_len"] = None
        return out
    except Exception:
        return {}


def _contact_snapshot(sim, step):
    dof = np.asarray(sim.dof_positions, dtype=float)
    ins = np.asarray(sim.inserted_lengths, dtype=float)
    try:
        idx_first = int(sim._instruments_combined.m_ircontroller.indexFirstNode.value)
    except Exception:
        idx_first = None
    n_active = active_node_count(dof, idx_first)
    active = dof[:n_active, :3]
    seg = np.linalg.norm(np.diff(active, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(cum[-1])
    # 几何 J-tip 角：尖端段与约 2 mm 处局部切向的夹角（几何代理，不是应变）。
    def tan_at(arc):
        k = int(np.searchsorted(cum, min(arc, total), side="left"))
        k = int(np.clip(k, 1, n_active - 1))
        v = active[k] - active[k - 1]
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-9 else np.zeros(3)
    t0 = tan_at(0.2)
    t2 = tan_at(2.0)
    jtip_deg = float(np.degrees(np.arccos(np.clip(t0 @ t2, -1, 1))))
    shapes = {}
    for nm, (lo, hi) in {"0_5": (0.0, 5.0), "5_10": (5.0, 10.0),
                         "10_20": (10.0, 20.0)}.items():
        c, a, turn, lat = _range_shape(active, seg, cum, lo, hi)
        shapes[nm] = {"chord": c, "arc": a, "turn_deg": turn, "lateral": lat,
                      "available": bool(np.isfinite(a) and a > 1e-6)}

    contacts = []
    for kind, listener in (("point", getattr(sim, "_contact_listener", None)),
                           ("line", getattr(sim, "_line_contact_listener", None))):
        if listener is None:
            continue
        n = int(listener.getNumberOfContacts())
        if n == 0:
            continue
        cp = listener.getContactPoints()
        ce = listener.getContactElements()
        dd = list(listener.getDistances())
        for k in range(min(n, len(cp))):
            pair = cp[k]
            elems = ce[k] if k < len(ce) else (None, None, None, None)
            pts = []
            for j in (1, 3):
                v = pair[j]
                pts.append(np.array([v[0], v[1], v[2]], dtype=float))
            d0, arc0, node0 = _project_to_beam(pts[0], dof, seg, cum, n_active)
            d1, arc1, node1 = _project_to_beam(pts[1], dof, seg, cum, n_active)
            # 碰撞模型1是血管、模型2是器械；同时用“更贴近梁中心线”做交叉校验。
            inst_is_second = True
            if d0 < d1:
                inst_is_second = False
            inst_pt = pts[1] if inst_is_second else pts[0]
            ves_pt = pts[0] if inst_is_second else pts[1]
            inst_d, inst_arc, inst_node = ((d1, arc1, node1) if inst_is_second
                                           else (d0, arc0, node0))
            inst_id = pair[2] if inst_is_second else pair[0]
            ves_id = pair[0] if inst_is_second else pair[2]
            inst_elem = elems[3] if inst_is_second else elems[1]
            ves_elem = elems[1] if inst_is_second else elems[3]
            # 从尖端向后：前 (ins[0]-ins[1]) mm 是伸出导管的导丝，之后是导管。
            boundary = float(ins[0] - ins[1]) if len(ins) > 1 else np.inf
            instrument = "wire" if inst_arc <= boundary + 0.05 else "catheter"
            contacts.append({
                "kind": kind, "distance": float(dd[k]) if k < len(dd) else np.nan,
                "inst_x": float(inst_pt[0]), "inst_y": float(inst_pt[1]),
                "inst_z": float(inst_pt[2]),
                "vessel_x": float(ves_pt[0]), "vessel_y": float(ves_pt[1]),
                "vessel_z": float(ves_pt[2]),
                "inst_id": int(inst_id) if inst_id is not None else -1,
                "vessel_id": int(ves_id) if ves_id is not None else -1,
                "inst_elem": int(inst_elem) if inst_elem is not None else -1,
                "vessel_elem": int(ves_elem) if ves_elem is not None else -1,
                "beam_dist": float(inst_d), "arc_from_tip": float(inst_arc),
                "beam_node": int(inst_node), "instrument": instrument,
                "at_tip": bool(inst_arc < 1.0),
            })

    return {
        "step": int(step), "index_first": idx_first, "n_dof": int(len(dof)),
        "n_active": int(n_active), "active_arc": total,
        "tip_x": float(active[0, 0]), "tip_y": float(active[0, 1]),
        "tip_z": float(active[0, 2]),
        "base_x": float(active[-1, 0]), "base_y": float(active[-1, 1]),
        "base_z": float(active[-1, 2]),
        "jtip_geo_deg": jtip_deg,
        "shape": shapes,
        "contacts": contacts,
        "lcp": _lcp_state(sim),
        "ins_w": float(ins[0]) if len(ins) else np.nan,
        "ins_c": float(ins[1]) if len(ins) > 1 else np.nan,
        "dof": np.array(dof, dtype=float, copy=True),
        "vel_raw": _velocity_raw(sim),
        "vel_corr": _velocity_corr(sim),
    }


def _velocity_raw(sim):
    try:
        return np.array(sim._instruments_combined.DOFs.velocity.value,
                        dtype=float, copy=True)
    except Exception:
        return np.zeros((0, 6), dtype=float)


def _velocity_corr(sim):
    raw = _velocity_raw(sim)
    return raw[::-1].copy() if len(raw) else raw


def contact_counts_instrumented(sim):
    """替换 run_case 中的 L.contact_counts：保持返回计数，同时记录细节。"""
    cp, cl = _ORIG_CONTACT_COUNTS(sim)
    step = len(_LOG)
    _LOG.append(_contact_snapshot(sim, step))
    return cp, cl


def save_sidecar(path: str):
    """把逐 step 接触/形态记录保存为独立 NPZ（不覆盖旧轨迹）。"""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    steps = np.array([r["step"] for r in _LOG], dtype=np.int32)
    active = np.array([r["n_active"] for r in _LOG], dtype=np.int32)
    idx_first = np.array([r["index_first"] if r["index_first"] is not None else -1
                          for r in _LOG], dtype=np.int32)
    active_arc = np.array([r["active_arc"] for r in _LOG], dtype=float)
    jtip = np.array([r["jtip_geo_deg"] for r in _LOG], dtype=float)
    tip = np.array([[r["tip_x"], r["tip_y"], r["tip_z"]] for r in _LOG], float)
    base = np.array([[r["base_x"], r["base_y"], r["base_z"]] for r in _LOG], float)
    shape_cols = ["chord", "arc", "turn_deg", "lateral"]
    shape = {}
    for rng in ("0_5", "5_10", "10_20"):
        for c in shape_cols:
            shape[f"shape_{rng}_{c}"] = np.array(
                [r["shape"][rng][c] for r in _LOG], float)
        shape[f"shape_{rng}_available"] = np.array(
            [r["shape"][rng]["available"] for r in _LOG], bool)
    # 接触展平
    cstep, ckind, cdist, carc, cnode, cinst, cat = [], [], [], [], [], [], []
    cix, ciy, ciz, cvx, cvy, cvz = [], [], [], [], [], []
    cvesseq, cinstelem, cveselem = [], [], []
    for r in _LOG:
        for c in r["contacts"]:
            cstep.append(r["step"]); ckind.append(c["kind"])
            cdist.append(c["distance"]); carc.append(c["arc_from_tip"])
            cnode.append(c["beam_node"]); cinst.append(c["instrument"])
            cat.append(c["at_tip"])
            cix.append(c["inst_x"]); ciy.append(c["inst_y"]); ciz.append(c["inst_z"])
            cvx.append(c["vessel_x"]); cvy.append(c["vessel_y"]); cvz.append(c["vessel_z"])
            cinstelem.append(c["inst_elem"]); cveselem.append(c["vessel_elem"])
    dof_arr = (np.stack([r["dof"] for r in _LOG]) if _LOG
               else np.zeros((0, 0, 3)))
    vel_raw_arr = (np.stack([r["vel_raw"] for r in _LOG]) if _LOG
                   else np.zeros((0, 0, 6)))
    vel_corr_arr = (np.stack([r["vel_corr"] for r in _LOG]) if _LOG
                    else np.zeros((0, 0, 6)))
    np.savez_compressed(
        path, steps=steps, index_first=idx_first, n_active=active,
        active_arc=active_arc, jtip_geo_deg=jtip, tip=tip, base=base,
        dof=dof_arr, vel_raw=vel_raw_arr, vel_corr=vel_corr_arr,
        contact_step=np.array(cstep, np.int32),
        contact_kind=np.array(ckind, dtype="U8"),
        contact_distance=np.array(cdist, float),
        contact_arc_from_tip=np.array(carc, float),
        contact_beam_node=np.array(cnode, np.int32),
        contact_instrument=np.array(cinst, dtype="U8"),
        contact_at_tip=np.array(cat, bool),
        contact_inst_xyz=np.array([cix, ciy, ciz], float).T if cix else np.zeros((0, 3)),
        contact_vessel_xyz=np.array([cvx, cvy, cvz], float).T if cvx else np.zeros((0, 3)),
        contact_inst_elem=np.array(cinstelem, np.int32),
        contact_vessel_elem=np.array(cveselem, np.int32),
        **shape,
    )
    with open(path[:-4] + ".json", "w", encoding="utf-8") as f:
        json.dump({"n_steps": len(_LOG),
                   "lcp": _LOG[0]["lcp"] if _LOG else {},
                   "n_contacts": int(len(cstep))}, f, ensure_ascii=False, indent=1)


def reset_log():
    _LOG.clear()
    _LCP_CFG.clear()
