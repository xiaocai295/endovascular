#!/usr/bin/env python
"""51→116 最小补充验证的离线分析（只读）。

对 pc_a_3mm / pc_b_3mm：
  - 校验 0..diff_point 前缀与历史 val_train_* / 参考轨迹逐位一致；
  - 统计 4 次脉冲是否全部执行、每次实际送丝与远端响应；
  - 用与 entry_criteria 相同的冻结判据离线复核 branch_116 是否 sustained entry；
  - 汇总回退、侧支、接触、signed、LCP、NaN。
"""

from __future__ import annotations

import csv
import json
import os
import re

import numpy as np
from scipy.spatial import cKDTree

ROOT = "/data1/wangtao/lerobot_training/endovascular"
BRANCH_JSON = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json")
COLLISION_OBJ = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj")
D = os.path.join(ROOT, "diagnostics/branch37_postentry_pulse_completion")
HIST = os.path.join(ROOT, "diagnostics/branch37_postentry_final_validation/validated_trajectories")
REFDIR = os.path.join(ROOT, "diagnostics/branch37_junction51_prerotation/trajectories")

CAND_RADIUS = 3.5
MIN_RUN_STEPS = 4
MIN_ARC_GAIN_MM = 2.0
MARGIN_MM = 0.15
MAX_D_RATIO = 1.5
MAX_D_ABS_MM = 1.6
FORWARD_ALIGN = 0.5
ON_ROUTE = {"brain_branch_1", "brain_branch_156", "brain_branch_48",
            "brain_branch_49", "brain_branch_51", "brain_branch_116",
            "brain_branch_65", "brain_branch_37"}
RELEVANT = ["brain_branch_1", "brain_branch_155", "brain_branch_156",
            "brain_branch_48", "brain_branch_47", "brain_branch_49",
            "brain_branch_50", "brain_branch_51", "brain_branch_116",
            "brain_branch_65", "brain_branch_37", "brain_branch_153"]


def load_branches():
    data = json.load(open(BRANCH_JSON, encoding="utf-8"))["branches"]
    B = {}
    for b in data:
        c = np.asarray(b["coordinates"], float)
        r = np.asarray(b["radii"], float)
        if len(c) < 2:
            continue
        seg = np.diff(c, axis=0)
        sl = np.linalg.norm(seg, axis=1)
        s = np.concatenate([[0.0], np.cumsum(sl)])
        t = np.vstack([seg / np.maximum(sl[:, None], 1e-12),
                       seg[-1] / max(sl[-1], 1e-12)])
        B[b["name"]] = dict(c=c, r=r, s=s, t=t, length=float(s[-1]))
    return B


B = load_branches()
allpts = np.vstack([b["c"] for b in B.values()])
owner = np.concatenate([[nm] * len(b["c"]) for nm, b in B.items()])
tree = cKDTree(allpts)


def candidates(p):
    idx = tree.query_ball_point(p, CAND_RADIUS)
    if not idx:
        idx = [int(tree.query(p)[1])]
    names = list(dict.fromkeys(owner[i] for i in idx))
    if len(names) < 2:
        for n in RELEVANT:
            if n in B and n not in names:
                names.append(n)
    return names


def project(p, name, sign=1.0):
    b = B[name]
    a = b["c"][:-1]
    ab = b["c"][1:] - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0.0, 1.0)
    q = a + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    arc_raw = float(b["s"][k] + t[k] * (b["s"][k + 1] - b["s"][k]))
    arc = arc_raw if sign > 0 else b["length"] - arc_raw
    rloc = float(b["r"][k] + t[k] * (b["r"][k + 1] - b["r"][k]))
    return float(d[k]), arc, rloc, b["t"][k] * np.sign(sign), k


def nearest_info(p, move):
    cand = candidates(p)
    proj = {nm: project(p, nm) for nm in cand}
    order = sorted(proj.items(), key=lambda kv: kv[1][0])
    nm, (d, arc, r, tan, _) = order[0]
    margin = (order[1][1][0] - d) if len(order) > 1 else float("nan")
    return dict(best=nm, d=d, arc=arc, r=r, margin=margin,
                fwd_route=float(np.dot(move, tan)))


def signed_clearance(points):
    import pyvista as pv
    m = pv.read(COLLISION_OBJ).triangulate()
    m.compute_normals(cell_normals=True, point_normals=False, inplace=True,
                      consistent_normals=True, auto_orient_normals=False,
                      split_vertices=False)
    p = np.asarray(points, float).reshape(-1, 3)
    cid, closest = m.find_closest_cell(p, return_closest_point=True)
    cid = np.asarray(cid, int).reshape(-1)
    closest = np.asarray(closest, float).reshape(-1, 3)
    dist = np.linalg.norm(p - closest, axis=1)
    normals = np.asarray(m.cell_data["Normals"], float)[cid]
    side = np.einsum("ij,ij->i", p - closest, normals)
    return np.where(side > 0, dist, -dist)


def lcp_by_step(path):
    cur = None
    out = {}
    if not os.path.exists(path):
        return out
    for line in open(path, encoding="utf-8", errors="ignore"):
        m = re.search(r"\[MARK\] case=\S+ step=(\d+)", line)
        if m:
            cur = int(m.group(1))
            out.setdefault(cur, 0)
        if "No convergence" in line and cur is not None:
            out[cur] = out.get(cur, 0) + 1
    return out


def analyse(case, hist_case, ref_case, split, diff_point, branch_len):
    j = json.load(open(os.path.join(D, "trajectories", f"{case}.json"), encoding="utf-8"))
    q = json.load(open(os.path.join(D, "trajectories", f"{case}.complete.json"), encoding="utf-8"))
    z = np.load(os.path.join(D, "trajectories", f"{case}.npz"), allow_pickle=True)
    mk = np.load(os.path.join(D, "trajectories", f"{case}.mechanics.npz"), allow_pickle=True)
    rs = j["records"]
    tips = np.asarray(z["tip"], float)

    print("=" * 80)
    print(case, "steps", j["steps_run"], "stopped_by", j["stopped_by"],
          "sim_error", j["sim_error"], "wall_s", round(j["wall_s"], 1))
    print("  pulses_done/planned:", q["pulses_done"], "/", q["pulses_planned"],
          "| marker_hit:", q["marker_hit"],
          "| stop_reason:", q["stop_reason"])
    for e in q["events"]:
        print("  event:", e)

    # 1) 前缀逐位校验
    ref = json.load(open(os.path.join(REFDIR, f"{ref_case}.json"), encoding="utf-8"))["records"]
    hist = json.load(open(os.path.join(HIST, f"{hist_case}.json"), encoding="utf-8"))["records"]
    def maxdiff(records, upto):
        mx = {"tip": 0.0, "dir": 0.0, "ins": 0.0, "action_req": 0.0, "path_s": 0.0}
        for t in range(0, min(upto, len(records) - 1) + 1):
            for k in mx:
                a = np.asarray(records[t][k], float)
                b = np.asarray(ref[t][k], float)
                mx[k] = max(mx[k], float(np.max(np.abs(a - b))))
        return mx
    print("  prefix vs", ref_case, "(0..%d):" % split, maxdiff(rs, split))
    mx2 = 0.0
    for t in range(0, min(diff_point, len(hist) - 1) + 1):
        for k in ["tip", "dir", "ins", "action_req", "path_s"]:
            mx2 = max(mx2, float(np.max(np.abs(np.asarray(rs[t][k], float)
                                              - np.asarray(hist[t][k], float)))))
    print("  prefix vs 历史", hist_case, "(0..%d): max|diff| = %.3e" % (diff_point, mx2))

    # 2) 脉冲执行
    pulses = q["pulses"]
    print("  脉冲（计划 4 次 0.2 mm）：实际执行", len(pulses))
    for p in pulses:
        pre, pm, pf = p["pre"], p["post_max"], p["post_final"]
        print("    #%d t=%d cmd=%.3f mm 实际Δins=%.4f | arc51 %.3f→max %.3f→final %.3f | "
              "arc116 %.3f→max %.3f→final %.3f | d116 %.3f | signed %.3f"
              % (p["idx"], p["t"], p["cmd_mm"], p["actual_d_ins"] or float("nan"),
                 pre["arc51"], pm["arc51"], pf["arc51"],
                 pre["arc116"], pm["arc116"], pf["arc116"],
                 pf["d116"], pf["signed"]))

    # 3) 逐步几何 + 冻结判据
    signed = signed_clearance(tips)
    rows = []
    run_count = 0
    run_pre = None
    runs = []
    for t, r in enumerate(rs):
        p = tips[t + 1]
        mv = np.asarray(r["move_vec"], float)
        mn = float(np.linalg.norm(mv))
        mvn = mv / mn if mn > 1e-9 else mv
        d51, arc51, r51, tan51, _ = project(p, "brain_branch_51", 1.0)
        d116, arc116, r116, tan116, _ = project(p, "brain_branch_116", 1.0)
        ni = nearest_info(p, mvn)
        in_lumen = signed[t + 1] > 0
        attributed = (np.isfinite(ni["margin"]) and ni["margin"] >= MARGIN_MM
                      and in_lumen
                      and ni["d"] <= MAX_D_RATIO * ni["r"] + 0.05
                      and ni["d"] <= MAX_D_ABS_MM + ni["r"])
        label = ni["best"] if attributed else None
        fwd116 = float(mvn @ tan116)
        good = label == "brain_branch_116" and in_lumen and fwd116 >= FORWARD_ALIGN
        if good:
            if run_count == 0:
                run_pre = arc116_prev if t > 0 else None
            run_count += 1
        else:
            if run_count:
                runs.append((t - run_count, t - 1, run_count, run_pre,
                             rows[-1]["arc116"]))
            run_count = 0
            run_pre = None
        rows.append(dict(t=t, path_s=r["path_s"], arc51=arc51, d51=d51,
                         arc116=arc116, d116=d116, r116=r116, fwd116=fwd116,
                         signed=signed[t + 1], margin=ni["margin"],
                         best=ni["best"], label=label, good116=good,
                         ins_w=r["ins"][0], ins_c=r["ins"][1],
                         d_ins_w=r["ins_delta"][0], move=mn,
                         phase=(r["policy_tag"] or {}).get("policy_stage", ""),
                         actual=r["actual"], state=r["branch_state"],
                         contacts_point=r["contacts_point"]))
        arc116_prev = arc116
    if run_count:
        runs.append((len(rows) - run_count, len(rows) - 1, run_count, run_pre,
                     rows[-1]["arc116"]))

    G = {k: np.array([x[k] for x in rows]) for k in
         ["t", "path_s", "arc51", "d51", "arc116", "d116", "r116", "fwd116",
          "signed", "margin", "good116", "ins_w", "ins_c", "d_ins_w", "move",
          "contacts_point"]}
    first51 = int(np.argmax(G["path_s"] >= 0))
    print("  path_s: max %.3f final %.3f | arc51 max %.3f (=支线全长 %.3f) final %.3f"
          % (G["path_s"].max(), G["path_s"][-1], G["arc51"].max(), branch_len, G["arc51"][-1]))
    print("  arc116: max %.3f final %.3f | d116 min %.3f final %.3f | margin max %.3f final %.3f"
          % (G["arc116"].max(), G["arc116"][-1], G["d116"].min(), G["d116"][-1],
             np.nanmax(G["margin"]), G["margin"][-1]))
    print("  signed: min %.3f final %.3f | NaN %d"
          % (np.nanmin(G["signed"]), G["signed"][-1],
             int(np.sum(~np.isfinite(G["signed"])))))
    print("  116 attributed runs:")
    sustained = False
    if runs:
        for a, b, n, pre, end in runs:
            gain = (end - pre) if pre is not None else float("nan")
            ok = (n >= MIN_RUN_STEPS and np.isfinite(gain) and gain >= MIN_ARC_GAIN_MM)
            sustained = sustained or ok
            print("    t=%d..%d n=%d gain=%.3f mm sustained=%s" % (a, b, n, gain, ok))
    else:
        print("    none")
    print("  >>> 冻结判据 sustained_116_entry =", sustained)
    # 回退与侧支
    d = np.diff(G["path_s"])
    print("  path_s 负步数 %d/%d，最负 %.4f mm；max move %.3f mm/step"
          % (int((d < -1e-9).sum()), len(d), float(d.min()) if len(d) else 0.0,
             G["move"].max()))
    br = sorted(set(rows[i]["actual"] for i in range(len(rows))))
    print("  环境侧 actual 出现:", br)
    off = [nm for nm in br if nm not in ON_ROUTE and nm != "junction"]
    print("  非路线分支出现:", off if off else "无")
    # LCP / NaN
    lcp = lcp_by_step(os.path.join(D, "logs", f"{case}.log"))
    bad = {k: v for k, v in lcp.items() if v}
    print("  LCP 不收敛步:", bad if bad else "无")
    for k in z.keys():
        a = np.asarray(z[k])
        if a.dtype.kind == "f":
            n = int(np.sum(~np.isfinite(a)))
            if n:
                print("  !! npz[%s] 非有限值 %d" % (k, n))
    # 接触
    step = np.asarray(mk["contact_step"], int)
    at_tip = np.asarray(mk["contact_at_tip"], bool)
    inst = np.asarray(mk["contact_instrument"])
    for lo, hi, tag in [(split + 1, split + 60, "pre_hold"),
                        (split + 61, len(rows) - 1, "pulse_phase")]:
        sel = (step >= lo) & (step <= hi)
        if sel.any():
            print("  接触 %s: n=%d tip1mm=%d wire=%d cath=%d"
                  % (tag, int(sel.sum()), int(at_tip[sel].sum()),
                     int((inst[sel] == "wire").sum()),
                     int((inst[sel] == "catheter").sum())))
    return dict(case=case, steps=j["steps_run"], stopped_by=j["stopped_by"],
                pulses_done=len(pulses), marker=q["marker_hit"],
                stop_reason=q["stop_reason"],
                sustained_116=sustained,
                arc51_max=round(float(G["arc51"].max()), 3),
                arc116_max=round(float(G["arc116"].max()), 3),
                arc116_final=round(float(G["arc116"][-1]), 3),
                d116_min=round(float(G["d116"].min()), 3),
                d116_final=round(float(G["d116"][-1]), 3),
                margin_final=round(float(G["margin"][-1]), 3),
                signed_min=round(float(np.nanmin(G["signed"])), 3),
                path_s_max=round(float(G["path_s"].max()), 3),
                path_s_final=round(float(G["path_s"][-1]), 3),
                prefix_diff=round(mx2, 6),
                lcp_total=int(sum(bad.values())),
                offroute=";".join(off))


def main():
    out = []
    out.append(analyse("pc_a_3mm", "val_train_a_3mm", "er_a87", 83, 185,
                       B["brain_branch_51"]["length"]))
    out.append(analyse("pc_b_3mm", "val_train_b_3mm", "er_b87", 81, 174,
                       B["brain_branch_51"]["length"]))
    path = os.path.join(D, "analysis_summary.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    print("\nwrote", path)


if __name__ == "__main__":
    main()
