#!/usr/bin/env python
"""离线解析 er_a87 / er_b87 进入 branch_51 前后的完整状态序列（不重跑仿真）。

只读取已有轨迹、npz、SOFA 日志和冻结的血管/分支几何，输出：
  - post_entry_timeline.csv：t=70–100 的逐步控制指令、实际插入、J-tip 姿态、
    51 有向弧长/壁距/接触/LCP、微导管位置。
  - post_entry_summary.csv：首次进入、首次回退、最大有向进度、回退量及归因证据。

所有几何度量沿用 branch37_junction51_resolution/entry_criteria.py 的定义：
  - 有向弧长 arc 以近端为 0，沿分支向远端增加；
  - signed clearance 为尖端到闭合碰撞网格的有符号距离（腔内为正）。
"""
from __future__ import annotations

import csv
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
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

TRAJ = os.path.join(HERE, "trajectories")
CASES = ["er_a87", "er_b87"]
T0, T1 = 70, 100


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
    B = EC.load_branches()
    bindex = EC.BranchIndex(B, path)
    tips_all = {}
    signed_all = {}
    rows = []
    summary = []
    for cid in CASES:
        jf = os.path.join(TRAJ, f"{cid}.json")
        d = json.load(open(jf, encoding="utf-8"))
        z = np.load(jf[:-5] + ".npz", allow_pickle=True)
        tips = np.asarray(z["tip"], float)
        tips_all[cid] = tips
        signed_all[cid] = L.signed_clearance(tips, L.COLLISION_OBJ)
        lcp = lcp_per_step(cid)
        raw = {int(r["step"]): r for r in d["records"]}

        case_rows = []
        for t in range(T0, T1 + 1):
            r = raw[t]
            p = np.asarray(r["tip"], float)
            dv = np.asarray(r["dir"], float)
            mv = np.asarray(r["move_vec"], float)
            mn = float(np.linalg.norm(mv))
            mvn = mv / mn if mn > 1e-9 else mv
            d51, arc51, r51, tan51, _ = bindex.project(p, "brain_branch_51")
            d116, arc116, r116, tan116, _ = bindex.project(p, "brain_branch_116")
            d49, arc49, r49, tan49, _ = bindex.project(p, "brain_branch_49")
            d50, arc50, r50, tan50, _ = bindex.project(p, "brain_branch_50")
            cands = bindex.candidates(p)
            proj = {nm: bindex.project(p, nm)[0] for nm in cands}
            order = sorted(proj.items(), key=lambda kv: kv[1])
            best_nm, d_best = order[0]
            d_second = order[1][1] if len(order) > 1 else np.nan
            margin = d_second - d_best if len(order) > 1 else np.nan
            cat = r.get("catheter_tip")
            cat_s = (path.project(np.asarray(cat, float))[0]
                     if cat is not None else np.nan)
            cat_signed = (float(r["catheter_local_r"] - r["catheter_nearest_d"])
                          if r.get("catheter_nearest_d") is not None else np.nan)
            aq = np.asarray(r["action_req"], float)
            ex = np.asarray(r["action_exec"], float)
            ind = np.asarray(r["ins_delta"], float)
            rd = np.asarray(r["rot_delta"], float)
            case_rows.append({
                "case_id": cid, "t": t, "policy_state": r["policy_tag"].get("policy_stage", ""),
                "stage_idx": r["policy_tag"].get("stage_idx", ""),
                "hold_i": r["policy_tag"].get("hold", ""),
                "rot_i": r["policy_tag"].get("rot_step", ""),
                "path_s": round(float(r["path_s"]), 3),
                "overfeed": round(float(r["ins"][0] - r["path_s"]), 3),
                "tip_x": round(float(p[0]), 3), "tip_y": round(float(p[1]), 3),
                "tip_z": round(float(p[2]), 3),
                "dir_x": round(float(dv[0]), 3), "dir_y": round(float(dv[1]), 3),
                "dir_z": round(float(dv[2]), 3),
                "move_x": round(float(mv[0]), 3), "move_y": round(float(mv[1]), 3),
                "move_z": round(float(mv[2]), 3),
                "rot_wire": round(float(r["rot"][0]), 3),
                "actual": r.get("actual", ""), "branch_state": r.get("branch_state", ""),
                "actual_d": round(float(r.get("actual_d", np.nan)), 3),
                "actual_align": round(float(r.get("actual_align", np.nan)), 3),
                "signed_tip_mm": round(float(signed_all[cid][t]), 3),
                "d51": round(d51, 3), "arc51": round(arc51, 3), "r51": round(r51, 3),
                "dir_dot_t51": round(float(dv @ tan51), 3),
                "move_dot_t51": round(float(mvn @ tan51), 3),
                "d116": round(d116, 3), "arc116": round(arc116, 3),
                "d49": round(d49, 3), "d50": round(d50, 3),
                "nearest": best_nm, "d_best": round(d_best, 3),
                "margin": round(margin, 3) if np.isfinite(margin) else "",
                "ins_w": round(float(r["ins"][0]), 2),
                "ins_c": round(float(r["ins"][1]), 2),
                "cmd_vw": round(float(aq[0, 0]), 2),
                "cmd_omega": round(float(aq[0, 1]), 3),
                "cmd_vc": round(float(aq[1, 0]), 2),
                "exec_vw": round(float(ex[0, 0]), 2),
                "exec_omega": round(float(ex[0, 1]), 3),
                "exec_vc": round(float(ex[1, 0]), 2),
                "d_ins_w": round(float(ind[0]), 3),
                "d_ins_c": round(float(ind[1]), 3),
                "d_rot_w": round(float(rd[0]), 3),
                "move_dist": round(mn, 3),
                "catheter_s": round(float(cat_s), 2) if np.isfinite(cat_s) else "",
                "catheter_lag": (round(float(r["path_s"] - cat_s), 2)
                                 if np.isfinite(cat_s) else ""),
                "catheter_signed": (round(cat_signed, 3)
                                    if np.isfinite(cat_signed) else ""),
                "contacts": int(r["contacts_point"]),
                "lcp": int(lcp.get(t, 0)),
            })
        amax = -1.0
        for r in case_rows:
            amax = max(amax, r["arc51"])
            r["arc51_max_so_far"] = round(amax, 3)
            r["arc51_from_max"] = round(r["arc51"] - amax, 3)
        rows.extend(case_rows)

        # ---- 首次进入/回退摘要 ----
        ev, _, _ = EC.classify_case(jf, path, bindex)
        e51 = [e for e in ev if e.branch == "brain_branch_51"
               and e.event.startswith(("sustained", "rapid"))]
        arcs = {r["t"]: r["arc51"] for r in case_rows}
        sgn = {r["t"]: r["signed_tip_mm"] for r in case_rows}
        if e51:
            ent = e51[0]
            t_ent, t_end = ent.t_start, ent.t_end
            t_search = [t for t in range(t_ent, min(T1, t_end + 12) + 1)]
            t_max = max(t_search, key=lambda t: arcs[t])
            t_first_drop = next((t for t in range(t_max + 1, T1 + 1)
                                 if arcs[t] < arcs[t - 1] - 1e-6), None)
            t_exit = next((t for t in range(t_max + 1, T1 + 1)
                           if (arcs[t] < arcs[t_max] - 1.0
                               or signed_tip(cid, signed_all, t) < 0)), None)
            drop_mm = arcs[t_max] - arcs[t_exit] if t_exit else None
            seg = [raw[t] for t in range(t_ent, (t_exit or t_end) + 1)]
            neg_cmd = [t for t in range(t_ent, (t_exit or t_end) + 1)
                       if float(np.asarray(raw[t]["action_req"], float)[0, 0]) < 0]
            pos_ins = [t for t in range(t_ent, (t_exit or t_end) + 1)
                       if float(np.asarray(raw[t]["ins_delta"], float)[0]) > 0]
            summary.append({
                "case_id": cid,
                "event": ent.event,
                "t_entry": t_ent, "t_event_end": t_end,
                "arc_at_entry_max": round(arcs[t_max], 3),
                "depth_from_event_mm": round(ent.max_depth_mm, 3),
                "t_first_drop": t_first_drop,
                "t_exit_arc_or_lumen": t_exit,
                "drop_mm": round(drop_mm, 3) if drop_mm is not None else "",
                "signed_at_max_mm": round(sgn[t_max], 3),
                "d51_at_max_mm": round(next(r["d51"] for r in case_rows if r["t"] == t_max), 3),
                "dir_dot_t51_at_max": round(next(r["dir_dot_t51"] for r in case_rows
                                                  if r["t"] == t_max), 3),
                "move_dot_t51_at_max": round(next(r["move_dot_t51"] for r in case_rows
                                                   if r["t"] == t_max), 3),
                "cmd_vw_at_max": round(float(np.asarray(raw[t_max]["action_req"], float)[0, 0]), 2),
                "ins_delta_next": round(float(np.asarray(raw[min(t_max + 1, T1)]["ins_delta"], float)[0]), 3),
                "negative_vw_cmds_in_window": len(neg_cmd),
                "positive_ins_steps_in_window": len(pos_ins),
                "window_steps": len(seg),
                "contacts_at_max": int(raw[t_max]["contacts_point"]),
                "lcp_sum_after_entry": int(sum(lcp.get(t, 0) for t in
                                               range(t_ent, (t_exit or t_end) + 1))),
            })

    with open(os.path.join(HERE, "post_entry_timeline.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(HERE, "post_entry_summary.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)
    for s in summary:
        print(json.dumps(s, ensure_ascii=False))
    print("wrote post_entry_timeline.csv / post_entry_summary.csv")


def signed_tip(cid, signed_all, t):
    return float(signed_all[cid][t])


if __name__ == "__main__":
    main()
