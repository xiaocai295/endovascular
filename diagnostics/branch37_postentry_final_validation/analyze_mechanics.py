#!/usr/bin/env python
"""合并轨迹 JSON/NPZ 与仪表化侧车，生成逐 step 力学时间线。"""
from __future__ import annotations

import csv
import glob
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
RES = os.path.join(ROOT, "diagnostics", "branch37_junction51_resolution")
sys.path.insert(0, OLD)
sys.path.insert(0, RES)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

DIRS = [os.path.join(HERE, "validated_trajectories"),
        os.path.join(HERE, "e1_trajectories"),
        os.path.join(HERE, "e2_trajectories")]
LOG_DIRS = {"e1_": "e1_logs", "e2_": "e2_logs", "val_": "validated_logs"}


def log_path(cid):
    for prefix, d in LOG_DIRS.items():
        if cid.startswith(prefix):
            return os.path.join(HERE, d, f"{cid}.log")
    return os.path.join(HERE, "logs", f"{cid}.log")


def lcp_per_step(p):
    cur = None
    out = {}
    if not os.path.exists(p):
        return out
    for line in open(p, encoding="utf-8", errors="ignore"):
        m = re.search(r"\[MARK\] case=\S+ step=(\d+)", line)
        if m:
            cur = int(m.group(1))
            out.setdefault(cur, 0)
        if "No convergence" in line and cur is not None:
            out[cur] = out.get(cur, 0) + 1
    return out


def main():
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    B = EC.load_branches()
    bindex = EC.BranchIndex(B, path)
    rows = []
    for d in DIRS:
        for jf in sorted(glob.glob(os.path.join(d, "*.json"))):
            if jf.endswith(".mechanics.json"):
                continue
            cid = os.path.basename(jf)[:-5]
            mech = jf[:-5] + ".mechanics.npz"
            npz = jf[:-5] + ".npz"
            if not (os.path.exists(mech) and os.path.exists(npz)):
                continue
            j = json.load(open(jf, encoding="utf-8"))
            z = np.load(npz, allow_pickle=True)
            m = np.load(mech, allow_pickle=True)
            tips = np.asarray(z["tip"], float)
            signed = L.signed_clearance(tips, L.COLLISION_OBJ)
            lcp = lcp_per_step(log_path(cid))
            cstep = np.asarray(m["contact_step"], int)
            cdist = np.asarray(m["contact_distance"], float)
            carc = np.asarray(m["contact_arc_from_tip"], float)
            cinst = np.asarray(m["contact_instrument"])
            cat = np.asarray(m["contact_at_tip"], bool)
            ckind = np.asarray(m["contact_kind"])
            dof = np.asarray(m["dof"], float)
            vel = np.asarray(m["vel_corr"], float)
            for t, r in enumerate(j["records"]):
                p = np.asarray(r["tip"], float)
                dv = np.asarray(r["dir"], float)
                mv = np.asarray(r["move_vec"], float)
                mn = float(np.linalg.norm(mv))
                mvn = mv / mn if mn > 1e-9 else mv
                dd51, arc51, r51, tan51, _ = bindex.project(p, "brain_branch_51")
                dd116, arc116, r116, tan116, _ = bindex.project(p, "brain_branch_116")
                dd49, arc49, r49, tan49, _ = bindex.project(p, "brain_branch_49")
                cands = bindex.candidates(p)
                proj = {nm: bindex.project(p, nm)[0] for nm in cands}
                order = sorted(proj.items(), key=lambda kv: kv[1])
                best_nm, dbest = order[0]
                margin = (order[1][1] - dbest) if len(order) > 1 else np.nan
                sel = cstep == t
                n_tip = int(np.sum(cat[sel])) if len(cat) else 0
                n_wire = int(np.sum(cinst[sel] == "wire")) if len(cinst) else 0
                n_cath = int(np.sum(cinst[sel] == "catheter")) if len(cinst) else 0
                n_point = int(np.sum(ckind[sel] == "point")) if len(ckind) else 0
                n_line = int(np.sum(ckind[sel] == "line")) if len(ckind) else 0
                min_cd = float(np.min(cdist[sel])) if np.any(sel) else np.nan
                min_ca = float(np.min(carc[sel])) if np.any(sel) else np.nan
                max_ca = float(np.max(carc[sel])) if np.any(sel) else np.nan
                cat_s = (path.project(np.asarray(r["catheter_tip"], float))[0]
                         if r.get("catheter_tip") is not None else np.nan)
                aq = np.asarray(r["action_req"], float)
                ex = np.asarray(r["action_exec"], float)
                ind = np.asarray(r["ins_delta"], float)
                rd = np.asarray(r["rot_delta"], float)
                # 速度一致性：仅对同一帧的尖端节点做位置差分校核
                vcos, vratio = "", ""
                if t > 0 and len(vel) > t and len(dof) > t:
                    fd = (dof[t, 0, :3] - dof[t - 1, 0, :3]) / 0.132
                    v = vel[t, 0, :3]
                    nfd, nv = np.linalg.norm(fd), np.linalg.norm(v)
                    if nfd > 1e-9 and nv > 1e-9:
                        vcos = round(float(fd @ v / (nfd * nv)), 3)
                        vratio = round(float(nv / nfd), 3)
                rows.append({
                    "case_id": cid, "t": t, "phase": r["policy_tag"].get("policy_stage", ""),
                    "path_s": round(float(r["path_s"]), 3),
                    "tip_x": round(float(p[0]), 3),
                    "tip_y": round(float(p[1]), 3),
                    "tip_z": round(float(p[2]), 3),
                    "actual": r.get("actual", ""),
                    "branch_state": r.get("branch_state", ""),
                    "arc51": round(arc51, 3), "d51": round(dd51, 3),
                    "r51": round(r51, 3),
                    "dir_dot_t51": round(float(dv @ tan51), 3),
                    "move_dot_t51": round(float(mvn @ tan51), 3),
                    "signed_tip": round(float(signed[t + 1]), 3),
                    "margin": round(margin, 3) if np.isfinite(margin) else "",
                    "nearest": best_nm,
                    "d116": round(dd116, 3), "arc116": round(arc116, 3),
                    "d49": round(dd49, 3),
                    "cmd_vw": round(float(aq[0, 0]), 3),
                    "cmd_omega": round(float(aq[0, 1]), 3),
                    "cmd_vc": round(float(aq[1, 0]), 3),
                    "exec_vw": round(float(ex[0, 0]), 3),
                    "exec_omega": round(float(ex[0, 1]), 3),
                    "ins_w": round(float(r["ins"][0]), 3),
                    "ins_c": round(float(r["ins"][1]), 3),
                    "d_ins_w": round(float(ind[0]), 4),
                    "d_ins_c": round(float(ind[1]), 4),
                    "d_rot_w": round(float(rd[0]), 4),
                    "move_dist": round(mn, 4),
                    "bend_deg": round(float(r["bend_deg"]), 2),
                    "bend_phase": (round(float(r["bend_phase_rad"]), 3)
                                   if r["bend_phase_rad"] == r["bend_phase_rad"] else ""),
                    "catheter_s": round(float(cat_s), 2) if np.isfinite(cat_s) else "",
                    "catheter_lag": (round(float(r["path_s"] - cat_s), 2)
                                     if np.isfinite(cat_s) else ""),
                    "n_active": int(m["n_active"][t]) if t < len(m["n_active"]) else "",
                    "active_arc": round(float(m["active_arc"][t]), 3) if t < len(m["active_arc"]) else "",
                    "jtip_geo_deg": round(float(m["jtip_geo_deg"][t]), 2) if t < len(m["jtip_geo_deg"]) else "",
                    "shape_0_5_arc": round(float(m["shape_0_5_arc"][t]), 3) if t < len(m["shape_0_5_arc"]) else "",
                    "shape_0_5_turn": round(float(m["shape_0_5_turn_deg"][t]), 2) if t < len(m["shape_0_5_turn_deg"]) else "",
                    "shape_0_5_lateral": round(float(m["shape_0_5_lateral"][t]), 3) if t < len(m["shape_0_5_lateral"]) else "",
                    "shape_5_10_arc": round(float(m["shape_5_10_arc"][t]), 3) if t < len(m["shape_5_10_arc"]) else "",
                    "shape_5_10_turn": round(float(m["shape_5_10_turn_deg"][t]), 2) if t < len(m["shape_5_10_turn_deg"]) else "",
                    "shape_5_10_lateral": round(float(m["shape_5_10_lateral"][t]), 3) if t < len(m["shape_5_10_lateral"]) else "",
                    "shape_10_20_arc": round(float(m["shape_10_20_arc"][t]), 3) if t < len(m["shape_10_20_arc"]) else "",
                    "shape_10_20_available": bool(m["shape_10_20_available"][t]) if t < len(m["shape_10_20_available"]) else "",
                    "n_contacts": int(np.sum(sel)) if len(cstep) else 0,
                    "n_contacts_point": n_point, "n_contacts_line": n_line,
                    "n_contacts_tip": n_tip,
                    "n_contacts_wire": n_wire, "n_contacts_catheter": n_cath,
                    "min_contact_dist": (round(min_cd, 6) if np.isfinite(min_cd) else ""),
                    "min_contact_arc": (round(min_ca, 3) if np.isfinite(min_ca) else ""),
                    "max_contact_arc": (round(max_ca, 3) if np.isfinite(max_ca) else ""),
                    "lcp_warn": int(lcp.get(t, 0)),
                    "vel_tip": (round(float(np.linalg.norm(vel[t, 0, :3])), 3)
                                if t < len(vel) else ""),
                    "vel_tip_cos": vcos, "vel_tip_ratio": vratio,
                })
    if not rows:
        print("no instrumented runs found")
        return
    with open(os.path.join(HERE, "mechanics_timeline.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("wrote mechanics_timeline.csv", len(rows), "rows")


if __name__ == "__main__":
    main()
