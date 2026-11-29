#!/usr/bin/env python
"""评估“固定成功前缀 + 进入后控制”运行。

输出：
  - post_control_results.csv：每个 case 的前缀保真度、51 最大有向弧长、
    回退量、是否到达 116 入口、过送、安全与 LCP 汇总。
  - post_control_timeline.csv：进入后逐 step 的 51/116 几何与控制状态。
判据沿用 entry_criteria.py；不新增或放宽成功阈值。
"""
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
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

TRAJ = os.path.join(HERE, "post_trajectories")
REF = os.path.join(HERE, "trajectories")
SPEC = os.path.join(HERE, "specs", "post_entry_controls.json")
G0 = {"pe_a_original": ("er_a87", 84), "pe_b_original": ("er_b87", 82)}


def lcp_per_step(cid, log_dir=None):
    cur = None
    out = {}
    p = os.path.join(log_dir or os.path.join(HERE, "post_logs"), f"{cid}.log")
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


def prefix_diff(new, ref, split):
    """比较 0..split 的 tip/dir/path_s/ins/action_req（records 级）。"""
    worst = 0.0
    for t in range(split + 1):
        a, b = new["records"][t], ref["records"][t]
        for k in ("tip", "dir"):
            worst = max(worst, float(np.max(np.abs(np.asarray(a[k], float)
                                                   - np.asarray(b[k], float)))))
        for k in ("path_s",):
            worst = max(worst, abs(float(a[k]) - float(b[k])))
        for k in ("ins",):
            worst = max(worst, float(np.max(np.abs(np.asarray(a[k], float)
                                                   - np.asarray(b[k], float)))))
        worst = max(worst, float(np.max(np.abs(np.asarray(a["action_req"], float)
                                               - np.asarray(b["action_req"], float)))))
    return worst


def main():
    specs = {s["case_id"]: s for s in json.load(open(SPEC, encoding="utf-8"))}
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    B = EC.load_branches()
    bindex = EC.BranchIndex(B, path)
    rows, tl_rows = [], []
    tasks = []
    for jf in sorted(glob.glob(os.path.join(TRAJ, "pe_*.json"))):
        cid = os.path.basename(jf)[:-5]
        if cid in specs:
            tasks.append((cid, jf, specs[cid], False))
    for cid, (refcid, split) in G0.items():
        tasks.append((cid, os.path.join(REF, f"{refcid}.json"),
                      {"POST_REF": refcid, "POST_SPLIT": split,
                       "POST_MODE": "original"}, True))
    for cid, jf, sp, is_g0 in tasks:
        split = int(sp["POST_SPLIT"])
        ref = json.load(open(os.path.join(REF, f"{sp['POST_REF']}.json"),
                             encoding="utf-8"))
        d = json.load(open(jf, encoding="utf-8"))
        z = np.load(jf[:-5] + ".npz", allow_pickle=True)
        tips = np.asarray(z["tip"], float)
        signed = L.signed_clearance(tips, L.COLLISION_OBJ)
        s = np.asarray(z["path_s"], float)
        ins = np.asarray(z["ins"], float)
        lcp = lcp_per_step(sp["POST_REF"] if is_g0 else cid,
                           os.path.join(HERE, "raw_logs") if is_g0
                           else os.path.join(HERE, "post_logs"))
        pworst = 0.0 if is_g0 else prefix_diff(d, ref, split)
        ev, _, _ = EC.classify_case(jf, path, bindex)
        e51 = [e for e in ev if e.branch == "brain_branch_51"
               and e.event.startswith(("sustained", "rapid"))]
        e116 = [e for e in ev if e.branch == "brain_branch_116"]

        arcs, d51s, d116s, signed_post = {}, {}, {}, {}
        for t in range(split, len(d["records"])):
            p = np.asarray(d["records"][t]["tip"], float)
            dd51, arc51, r51, tan51, _ = bindex.project(p, "brain_branch_51")
            dd116, arc116, r116, tan116, _ = bindex.project(p, "brain_branch_116")
            arcs[t] = arc51
            d51s[t] = dd51
            d116s[t] = (dd116, arc116, r116)
            signed_post[t] = float(signed[t + 1])
        if not arcs:
            continue
        t_max = max(arcs, key=arcs.get)
        arc_max = arcs[t_max]
        t_exit = next((t for t in sorted(arcs) if t > t_max
                       and arcs[t] < arc_max - 0.2), None)
        t_goal = next((t for t in sorted(arcs) if arcs[t] >= 10.4), None)
        tag_exit = next((r["step"] for r in d["records"]
                         if r["policy_tag"].get("policy_stage") == "post_exit_stop"),
                        None)
        tag_goal = next((r["step"] for r in d["records"]
                         if r["policy_tag"].get("policy_stage") == "post_goal_stop"),
                        None)
        d116_max = d116s[t_max]
        s_post = [signed_post[t] for t in arcs]
        s51_0 = path.project(B["brain_branch_51"].c[0])[0]
        ins_by_t = {r["step"]: float(r["ins"][0]) for r in d["records"]}
        excess51 = {t: ins_by_t[t] - (s51_0 + arcs[t]) for t in arcs}
        t_last = max(arcs)
        rows.append({
            "case_id": cid, "ref": sp["POST_REF"], "mode": sp["POST_MODE"],
            "split": split, "steps_run": d["steps_run"],
            "stopped_by": d["stopped_by"], "sim_error": bool(d["sim_error"]),
            "prefix_max_abs_diff": f"{pworst:.3e}",
            "t_entry_event": (e51[0].t_start if e51 else ""),
            "event_51": (e51[0].event if e51 else ""),
            "arc51_max_mm": round(arc_max, 3), "t_arc51_max": t_max,
            "arc51_end_mm": round(arcs[max(arcs)], 3),
            "arc51_goal_reached": bool(t_goal is not None),
            "t_goal": t_goal if t_goal is not None else "",
            "policy_goal_stop_t": tag_goal if tag_goal is not None else "",
            "t_first_exit": t_exit if t_exit is not None else "",
            "policy_exit_stop_t": tag_exit if tag_exit is not None else "",
            "retreat_from_max_mm": round(
                arc_max - min(arcs[t] for t in arcs if t >= t_max), 3),
            "d51_at_max_mm": round(d51s[t_max], 3),
            "signed_at_max_mm": round(signed_post[t_max], 3),
            "min_signed_post_mm": round(min(s_post), 3),
            "min_signed_window_mm": round(min(
                signed_post[t] for t in arcs
                if split <= t <= split + 10), 3),
            "d116_at_max_mm": round(d116_max[0], 3),
            "arc116_at_max_mm": round(d116_max[1], 3),
            "r116_at_max_mm": round(d116_max[2], 3),
            "event_116": (";".join(f"{e.event}:{e.t_start}-{e.t_end}" for e in e116)
                          if e116 else ""),
            "max_path_s_mm": round(float(np.max(s)), 3),
            "final_path_s_mm": round(float(s[-1]), 3),
            "max_overfeed_mm": round(float(np.max(ins[:, 0] - s)), 3),
            "final_overfeed_mm": round(float(ins[-1, 0] - s[-1]), 3),
            "max_excess51_mm": round(max(excess51.values()), 3),
            "final_excess51_mm": round(excess51[t_last], 3),
            "post_ins_w_delta_mm": round(ins_by_t[t_last] - ins_by_t[split], 3),
            "max_contacts": int(max(r["contacts_point"] for r in d["records"])),
            "lcp_post": int(sum(v for k, v in lcp.items() if k > split)),
            "lcp_total": int(sum(lcp.values())),
        })
        for t in sorted(arcs):
            p = np.asarray(d["records"][t]["tip"], float)
            dd51, arc51, r51, tan51, _ = bindex.project(p, "brain_branch_51")
            c = bindex.candidates(p)
            proj = {nm: bindex.project(p, nm)[0] for nm in c}
            order = sorted(proj.items(), key=lambda kv: kv[1])
            nm_best, dbest = order[0]
            margin = (order[1][1] - dbest) if len(order) > 1 else np.nan
            dd116, arc116, r116, tan116, _ = bindex.project(p, "brain_branch_116")
            tl_rows.append({
                "case_id": cid, "t": t,
                "mode": sp["POST_MODE"],
                "policy_state": d["records"][t]["policy_tag"].get("policy_stage", ""),
                "arc51": round(arc51, 3), "d51": round(dd51, 3), "r51": round(r51, 3),
                "signed_tip": round(signed_post[t], 3),
                "nearest": nm_best, "margin": (round(margin, 3)
                                               if np.isfinite(margin) else ""),
                "d116": round(dd116, 3), "arc116": round(arc116, 3),
                "cmd_vw": round(float(np.asarray(d["records"][t]["action_req"])[0, 0]), 2),
                "cmd_vc": round(float(np.asarray(d["records"][t]["action_req"])[1, 0]), 2),
                "cmd_omega": round(float(np.asarray(d["records"][t]["action_req"])[0, 1]), 3),
                "d_ins_w": round(float(np.asarray(d["records"][t]["ins_delta"])[0]), 3),
                "contacts": int(d["records"][t]["contacts_point"]),
                "lcp": int(lcp.get(t, 0)),
            })

    if not rows:
        print("no completed pe_* runs yet")
        return
    with open(os.path.join(HERE, "post_control_results.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(HERE, "post_control_timeline.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(tl_rows[0].keys()))
        w.writeheader()
        w.writerows(tl_rows)
    for r in rows:
        print(json.dumps(r, ensure_ascii=False))
    print("wrote post_control_results.csv / post_control_timeline.csv")


if __name__ == "__main__":
    main()
