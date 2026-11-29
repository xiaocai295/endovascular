#!/usr/bin/env python
"""Phase 1：提前第二段滚转（s=87/88）vs 原 s=91 的配对分析。"""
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
sys.path.insert(0, HERE)
sys.path.insert(0, OLD)
sys.path.insert(0, RES)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

TRAJ = os.path.join(HERE, "trajectories")
B = EC.load_branches()
OUT50 = B["brain_branch_50"].c[4] - B["brain_branch_50"].c[0]
OUT50 = OUT50 / np.linalg.norm(OUT50)
OUT51 = B["brain_branch_51"].c[4] - B["brain_branch_51"].c[0]
OUT51 = OUT51 / np.linalg.norm(OUT51)


def proj(p, nm):
    b = B[nm]
    a = b.c[:-1]
    ab = b.c[1:] - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0, 1)
    q = a + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    return float(d[k]), float(b.s[k] + t[k] * (b.s[k + 1] - b.s[k])), float(b.r[k])


def lcp_per_step(cid):
    cur = None
    out = {}
    p = os.path.join(HERE, "raw_logs", f"{cid}.log")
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
    bindex = EC.BranchIndex(EC.load_branches(), path)
    summary = []
    tl_rows = []
    for jf in sorted(glob.glob(os.path.join(TRAJ, "er_*.json"))):
        cid = os.path.basename(jf)[:-5]
        d = json.load(open(jf, encoding="utf-8"))
        z = np.load(jf[:-5] + ".npz", allow_pickle=True)
        s = np.asarray(z["path_s"], float)
        ins = np.asarray(z["ins"], float)
        lcp = lcp_per_step(cid)
        events, esum, _ = EC.classify_case(jf, path, bindex)
        e51 = [e for e in events if e.branch == "brain_branch_51"
               and e.event.startswith(("sustained", "rapid"))]
        e50 = [e for e in events if e.branch == "brain_branch_50"
               and e.event.startswith(("sustained", "rapid"))]
        # 第二段滚转步
        rot_steps = [r["step"] for r in d["records"]
                     if r["policy_tag"].get("policy_stage") == "rotate"
                     and r["policy_tag"].get("stage_idx") == 1]
        rot0 = d["records"][rot_steps[0]] if rot_steps else None
        rot1 = d["records"][rot_steps[-1]] if rot_steps else None
        post = ([r for r in d["records"] if r["step"] > rot_steps[-1]][:1]
                if rot_steps else [])
        # 导管滞后
        ctip = [r.get("catheter_tip") for r in d["records"]]
        cs = [path.project(np.asarray(x, float))[0] for x in ctip if x is not None]
        lag = []
        for r in d["records"]:
            if r.get("catheter_tip"):
                cs_i = path.project(np.asarray(r["catheter_tip"], float))[0]
                lag.append(r["path_s"] - cs_i)
        # 导管 tip 相对最近分支中心线的 signed clearance（近似；>0 在管内）
        cath_signed = {r["step"]: float(r["catheter_local_r"] - r["catheter_nearest_d"])
                       for r in d["records"]
                       if r.get("catheter_nearest_d") is not None}
        cath_signed_60_110 = [v for k, v in cath_signed.items() if 60 <= k <= 110]
        ent = ([r for r in d["records"]
                if e51[0].t_start <= r["step"] <= e51[0].t_end] if e51 else [])
        ent_cs = ([path.project(np.asarray(r["catheter_tip"], float))[0]
                   for r in ent if r.get("catheter_tip")] if ent else [])
        summary.append({
            "case_id": cid,
            "condition": cid.split("_")[1][0].upper(),
            "roll_at_s": round(float(rot0["path_s"]), 2) if rot0 else "",
            "roll_actual_rot_wire": round(float(rot0["rot"][0]), 3) if rot0 else "",
            "roll_tip_bend_deg": round(float(rot0["bend_deg"]), 1) if rot0 else "",
            "roll_tip_phase_rad": (round(float(rot0["bend_phase_rad"]), 3)
                                   if rot0 and rot0["bend_phase_rad"] == rot0["bend_phase_rad"] else ""),
            "roll_dir": np.round(rot0["dir"], 3).tolist() if rot0 else None,
            "roll_dir_dot_51": (round(float(np.asarray(rot0["dir"]) @ OUT51), 3)
                                if rot0 else ""),
            "roll_end_tip_bend_deg": round(float(rot1["bend_deg"]), 1) if rot1 else "",
            "roll_end_tip_phase_rad": (round(float(rot1["bend_phase_rad"]), 3)
                                       if rot1 and rot1["bend_phase_rad"] == rot1["bend_phase_rad"] else ""),
            "roll_end_dir": np.round(rot1["dir"], 3).tolist() if rot1 else None,
            "roll_end_dir_dot_51": (round(float(np.asarray(rot1["dir"]) @ OUT51), 3)
                                    if rot1 else ""),
            "post_roll_dir_dot_51": (round(float(np.asarray(post[0]["dir"]) @ OUT51), 3)
                                     if post else ""),
            "branch51_entry_steps": (";".join(f"{e.t_start}-{e.t_end}" for e in e51)
                                     if e51 else ""),
            "branch51_entry_forward": (round(float(e51[0].mean_forward_align), 3)
                                       if e51 else ""),
            "branch51_entry_min_signed_mm": (round(float(e51[0].min_signed_mm), 3)
                                             if e51 else ""),
            "branch51_entry_margin_mm": (round(float(e51[0].min_attribution_margin_mm), 3)
                                         if e51 else ""),
            "entry_dir_dot_51_min": (round(min(float(np.asarray(r["dir"], float) @ OUT51)
                                               for r in ent), 3) if ent else ""),
            "entry_move_dot_51_min": (round(min(
                float((np.asarray(r["move_vec"], float)
                       / max(float(np.linalg.norm(r["move_vec"])), 1e-9)) @ OUT51)
                for r in ent), 3) if ent else ""),
            "entry_s_range": (f"{ent[0]['path_s']:.2f}->{ent[-1]['path_s']:.2f}"
                              if ent else ""),
            "entry_ins_range": (f"{ent[0]['ins'][0]:.2f}->{ent[-1]['ins'][0]:.2f}"
                                if ent else ""),
            "entry_catheter_s_range": (f"{min(ent_cs):.2f}->{max(ent_cs):.2f}"
                                       if ent_cs else ""),
            "entry_catheter_lag_mm": (round(float(np.mean(
                [r["path_s"] - c for r, c in zip(ent, ent_cs)])), 2) if ent_cs else ""),
            "entry_contacts_max": (max(int(r["contacts_point"]) for r in ent)
                                   if ent else ""),
            "entry_lcp": (int(sum(lcp.get(r["step"], 0) for r in ent))
                          if ent else ""),
            "entry_catheter_signed_min": (round(min(
                float(r["catheter_local_r"] - r["catheter_nearest_d"])
                for r in ent if r.get("catheter_nearest_d") is not None), 3)
                if ent else ""),
            "roll_end_rot_wire": round(float(rot1["rot"][0]), 3) if rot1 else "",
            "roll_delta_rad": (round(float(rot1["rot"][0] - rot0["rot"][0]), 3)
                               if rot0 and rot1 else ""),
            "branch51_entry": bool(e51),
            "branch51_max_depth_mm": round(summary_51(e51), 2),
            "branch50_entry": bool(e50),
            "branch50_max_depth_mm": round(max([e.max_depth_mm for e in e50] or [0]), 2),
            "max_s_mm": round(float(np.max(s)), 2),
            "final_s_mm": round(float(s[-1]), 2),
            "overfeed_mm": round(float(ins[-1, 0] - s[-1]), 2),
            "max_contacts": int(max(r["contacts_point"] for r in d["records"])),
            "lcp_total": int(sum(lcp.values())),
            "lcp_first_step": min([k for k, v in lcp.items() if v > 0], default=None),
            "lcp_at_roll_steps": int(sum(lcp.get(t, 0) for t in rot_steps)),
            "catheter_max_s_mm": round(max(cs), 2) if cs else None,
            "catheter_lag_at_roll_mm": (round(lag[rot_steps[0]], 2)
                                        if rot_steps and lag else None),
            "catheter_signed_at_roll_mm": (round(cath_signed.get(rot_steps[0]), 3)
                                           if rot_steps and rot_steps[0] in cath_signed else None),
            "catheter_min_signed_60_110_mm": (round(min(cath_signed_60_110), 3)
                                              if cath_signed_60_110 else None),
            "catheter_min_signed_step": (min([k for k in cath_signed if 60 <= k <= 110],
                                             key=cath_signed.get)
                                         if cath_signed_60_110 else None),
        })
        # timeline
        for r in d["records"]:
            if not (60 <= r["step"] <= 110):
                continue
            p = np.asarray(r["tip"], float)
            mv = np.asarray(r["move_vec"], float)
            n = float(np.linalg.norm(mv))
            mv = mv / n if n > 1e-9 else mv
            d50, _, _ = proj(p, "brain_branch_50")
            d51, _, _ = proj(p, "brain_branch_51")
            cs_i = (path.project(np.asarray(r["catheter_tip"], float))[0]
                    if r.get("catheter_tip") else np.nan)
            dr = np.asarray(r["dir"], float)
            tag = r.get("policy_tag", {})
            tl_rows.append({
                "case_id": cid, "t": r["step"], "s": round(r["path_s"], 3),
                "d50": round(d50, 3), "d51": round(d51, 3),
                "dir_dot_50": round(float(dr @ OUT50), 3),
                "dir_dot_51": round(float(dr @ OUT51), 3),
                "move_dot_50": round(float(mv @ OUT50), 3),
                "move_dot_51": round(float(mv @ OUT51), 3),
                "stage1_rot": int(tag.get("policy_stage") == "rotate"
                                  and tag.get("stage_idx") == 1),
                "bend_deg": round(float(r["bend_deg"]), 2),
                "bend_phase_rad": (round(float(r["bend_phase_rad"]), 3)
                                   if r["bend_phase_rad"] == r["bend_phase_rad"] else ""),
                "rot_wire": round(float(r["rot"][0]), 3),
                "v_w": round(float(r["action_req"][0][0]), 2),
                "omega": round(float(r["action_req"][0][1]), 3),
                "ins_w": round(float(r["ins"][0]), 2),
                "catheter_s": round(float(cs_i), 2) if np.isfinite(cs_i) else "",
                "catheter_signed": (round(float(r["catheter_local_r"]
                                                - r["catheter_nearest_d"]), 3)
                                    if r.get("catheter_nearest_d") is not None else ""),
                "contacts": int(r["contacts_point"]),
                "lcp": int(lcp.get(r["step"], 0)),
            })
        print(summary[-1])

    with open(os.path.join(HERE, "phase1_results.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)
    with open(os.path.join(HERE, "phase1_timeline.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(tl_rows[0].keys()))
        w.writeheader()
        w.writerows(tl_rows)
    print("wrote phase1_results.csv / phase1_timeline.csv")


def summary_51(e51):
    return max([e.max_depth_mm for e in e51] or [0])


if __name__ == "__main__":
    main()
