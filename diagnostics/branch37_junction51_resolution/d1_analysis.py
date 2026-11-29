#!/usr/bin/env python
"""D1 证据整理：控制器命令 vs 远端实际运动 vs LCP 时间线。"""
from __future__ import annotations

import csv
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import entry_criteria as EC  # noqa: E402

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

B = EC.load_branches()
OUT50 = B["brain_branch_50"].c[4] - B["brain_branch_50"].c[0]
OUT50 = OUT50 / np.linalg.norm(OUT50)
OUT51 = B["brain_branch_51"].c[4] - B["brain_branch_51"].c[0]
OUT51 = OUT51 / np.linalg.norm(OUT51)


def proj(p, name):
    b = B[name]
    a = b.c[:-1]
    ab = b.c[1:] - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0.0, 1.0)
    q = a + t[:, None] * ab
    return float(np.min(np.linalg.norm(p[None, :] - q, axis=1)))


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
    rows = []
    summaries = []
    for cid in ["d1_m135", "d1_p000", "d1_full_d"]:
        jf = os.path.join(HERE, "trajectories", f"{cid}.json")
        if not os.path.exists(jf):
            continue
        d = json.load(open(jf, encoding="utf-8"))
        lcp = lcp_per_step(cid)
        for r in d["records"]:
            t = r["step"]
            p = np.asarray(r["tip"], dtype=float)
            mv = np.asarray(r["move_vec"], dtype=float)
            n = float(np.linalg.norm(mv))
            mv = mv / n if n > 1e-9 else mv
            rows.append({
                "case_id": cid, "t": t, "s": round(float(r["path_s"]), 3),
                "d49": round(proj(p, "brain_branch_49"), 3),
                "d50": round(proj(p, "brain_branch_50"), 3),
                "d51": round(proj(p, "brain_branch_51"), 3),
                "move_dot_50": round(float(np.dot(mv, OUT50)), 3),
                "move_dot_51": round(float(np.dot(mv, OUT51)), 3),
                "v_w": round(float(r["action_req"][0][0]), 3),
                "omega_w": round(float(r["action_req"][0][1]), 3),
                "ins_w": round(float(r["ins"][0]), 3),
                "contacts": int(r["contacts_point"]),
                "lcp": int(lcp.get(t, 0)),
            })
        # 事件摘要
        ev, summary, _ = EC.classify_case(jf, EC.L.PathIndex(
            np.load(EC.L.PATH_FILE).astype(np.float64)), EC.BranchIndex(B, EC.L.PathIndex(
            np.load(EC.L.PATH_FILE).astype(np.float64))))
        t_lcp = min([k for k, v in lcp.items() if v > 0], default=None)
        t50 = next((e.t_start for e in ev if e.branch == "brain_branch_50"
                    and e.event.startswith(("sustained", "rapid"))), None)
        t_ret = next((e.t_start for e in ev if e.branch == "brain_branch_50"
                      and e.event == "retraction"), None)
        # 第一次 move_dot_50 > 0.8 且 move_dot_51 < 0.2（正在沿 50 深入）
        t_bias = None
        for r in d["records"]:
            p = np.asarray(r["tip"], dtype=float)
            mv = np.asarray(r["move_vec"], dtype=float)
            n = float(np.linalg.norm(mv))
            if n < 1e-9:
                continue
            mv = mv / n
            if (np.dot(mv, OUT50) > 0.8 and np.dot(mv, OUT51) < 0.2
                    and proj(p, "brain_branch_50") < 1.2):
                t_bias = r["step"]
                break
        summaries.append({
            "case_id": cid, "first_lcp_t": t_lcp, "first_50_entry_t": t50,
            "first_50_retraction_t": t_ret, "first_50_biased_motion_t": t_bias,
            "steps": d["steps_run"], "stopped_by": d["stopped_by"],
        })
        print(summaries[-1])

    with open(os.path.join(HERE, "d1_timeline.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    # 图：d50/d51 + 运动投影 + 命令 + LCP
    fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    for cid, color in [("d1_m135", "C0"), ("d1_p000", "C1"), ("d1_full_d", "C3")]:
        rr = [r for r in rows if r["case_id"] == cid]
        if not rr:
            continue
        t = [r["t"] for r in rr]
        axes[0].plot(t, [r["d50"] for r in rr], color=color, label=f"{cid} d50")
        axes[0].plot(t, [r["d51"] for r in rr], color=color, ls="--",
                     label=f"{cid} d51")
        axes[1].plot(t, [r["move_dot_50"] for r in rr], color=color, label="move·50")
        axes[1].plot(t, [r["move_dot_51"] for r in rr], color=color, ls="--",
                     label="move·51")
        axes[2].plot(t, [r["v_w"] for r in rr], color=color, label="v_w")
        axes[2].plot(t, [r["omega_w"] for r in rr], color=color, ls="--",
                     label="omega")
        axes[3].plot(t, [r["lcp"] for r in rr], color=color, label="LCP warnings")
    for ax in axes:
        ax.axvline(44, color="0.6", lw=0.8, ls=":")
        ax.axvline(76, color="0.6", lw=0.8, ls=":")
        ax.axvline(78, color="C3", lw=0.8, ls=":")
        ax.legend(fontsize=5, ncol=2)
        ax.grid(alpha=0.2)
    axes[0].set_ylabel("distance (mm)")
    axes[1].set_ylabel("move · branch")
    axes[2].set_ylabel("command")
    axes[3].set_ylabel("LCP / step")
    axes[3].set_xlabel("env step")
    axes[0].set_title("D1: 49/50/51 distances, motion, commands, LCP "
                      "(dotted: t=44, t=76; red: first 50 entry)")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "figures", "d1_junction51.png"), dpi=150)
    plt.close(fig)
    print("figure -> figures/d1_junction51.png")


if __name__ == "__main__":
    main()
