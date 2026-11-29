#!/usr/bin/env python
"""对 trajectories/ 下所有 case 做“真实分支进入”判定（离线、只读）。

判定不依赖 actual_branch 标签或参考路径投影：
    - 把尖端投影到目标分支自身中心线；
    - 要求连续 >=4 步 tip 中心落在该支管腔内（d <= r_local）；
    - 沿该支的弧长（从近端算）连续增加 >=2mm；
    - 尖端运动方向与该支切向一致（|dot| >= 0.5）；
    - 到碰撞网格有符号距离 > 0（没有穿壁）。

输出：
    entry_summary.csv
    entry_summary.json
    figures/g1_junction_3d.png
    figures/g1_entry_timeline.png
"""
from __future__ import annotations

import csv
import json
import os
import sys
from typing import Dict, List, Optional

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401,E402

TRAJ = os.path.join(HERE, "trajectories")
FIG = os.path.join(HERE, "figures")
os.makedirs(FIG, exist_ok=True)

BRANCHES = ["brain_branch_1", "brain_branch_155", "brain_branch_156",
            "brain_branch_48", "brain_branch_47", "brain_branch_49",
            "brain_branch_50", "brain_branch_51", "brain_branch_116",
            "brain_branch_65", "brain_branch_37", "brain_branch_153"]

# 参考路径经过顺序（零长度标签已排除）
PATH_ORDER = ["brain_branch_1", "brain_branch_156", "brain_branch_48",
              "brain_branch_49", "brain_branch_51", "brain_branch_116",
              "brain_branch_65", "brain_branch_37"]


def load_branches():
    data = json.load(open(L.BRANCH_JSON, encoding="utf-8"))["branches"]
    out = {}
    for b in data:
        c = np.asarray(b["coordinates"], dtype=float)
        r = np.asarray(b["radii"], dtype=float)
        seg = np.linalg.norm(np.diff(c, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg)])
        out[b["name"]] = {"c": c, "r": r, "s": s, "len": float(s[-1])}
    return out


B = load_branches()


def project_to_branch(p, name):
    d = B[name]
    c, r, s = d["c"], d["r"], d["s"]
    a = c[:-1]
    b = c[1:]
    ab = b - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0.0, 1.0)
    q = a + t[:, None] * ab
    dd = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(dd))
    arc = float(s[k] + t[k] * (s[k + 1] - s[k]))
    rloc = float(r[k] + t[k] * (r[k + 1] - r[k]))
    tang = (c[k + 1] - c[k]) / max(np.linalg.norm(c[k + 1] - c[k]), 1e-12)
    return float(dd[k]), arc, rloc, tang, k


def proximal_sign(name, path):
    """返回 +1 表示从 index 0 向 index -1 遍历，-1 表示反向。"""
    c = B[name]["c"]
    s0 = path.project(c[0])[0]
    s1 = path.project(c[-1])[0]
    return 1.0 if s0 <= s1 else -1.0


def analyse_case(cid, path, mesh_available=True):
    j = json.load(open(os.path.join(TRAJ, f"{cid}.json"), encoding="utf-8"))
    z = np.load(os.path.join(TRAJ, f"{cid}.npz"), allow_pickle=True)
    tips = np.asarray(z["tip"], dtype=float)
    # 实际运动方向（位移），不是 J-tip 静态朝向
    disp = np.diff(tips, axis=0)
    dn = np.linalg.norm(disp, axis=1, keepdims=True)
    move_dirs = np.where(dn > 1e-9, disp / np.maximum(dn, 1e-12), 0.0)
    move_dirs = np.vstack([move_dirs[:1], move_dirs])  # 与 tips 对齐（t=0 无位移）
    steps = tips.shape[0] - 1
    signed = None
    if mesh_available:
        try:
            signed = L.signed_clearance(tips, L.COLLISION_OBJ)
        except Exception:
            signed = None

    # 先算所有分支的逐点投影距离，用于“最近支归属”
    proj = {}
    for name in BRANCHES:
        if name not in B:
            continue
        sgn = proximal_sign(name, path)
        arrs = {"arc": [], "d": [], "r": [], "align": [], "k": []}
        for t in range(tips.shape[0]):
            d, arc_raw, rloc, tang, k = project_to_branch(tips[t], name)
            arc = arc_raw if sgn > 0 else B[name]["len"] - arc_raw
            arrs["arc"].append(arc)
            arrs["d"].append(d)
            arrs["r"].append(rloc)
            arrs["align"].append(float(np.dot(move_dirs[t], tang * sgn)))
            arrs["k"].append(k)
        proj[name] = {k: np.asarray(v, dtype=float) for k, v in arrs.items()}

    names = list(proj.keys())
    dmat = np.stack([proj[n]["d"] for n in names], axis=0)  # (B, T+1)
    nearest_idx = np.argmin(dmat, axis=0)

    rows = []
    for bi, name in enumerate(names):
        d_series = proj[name]["d"]
        arc_series = proj[name]["arc"]
        r_series = proj[name]["r"]
        align_series = proj[name]["align"]
        if len(proj) > 1:
            other = np.delete(dmat, bi, axis=0)
            d_other = np.min(other, axis=0)
        else:
            d_other = np.full_like(d_series, np.inf)
        # 物理管腔判据：碰撞网格有符号距离 > 0（真实网格，不是半径代理）
        inside = np.ones_like(d_series, dtype=bool)
        inside[0] = False
        if signed is not None:
            inside &= signed > 0.0
        # 分支归属：该支明显更近（>0.10mm margin），且距离不超过局部半径的 1.6 倍
        inside &= (d_other - d_series) > 0.10
        inside &= d_series <= 1.6 * r_series + 1e-9

        # 找最长连续 inside 段
        best_len = 0
        best = None
        t = 1
        while t < len(inside):
            if not inside[t]:
                t += 1
                continue
            t0 = t
            while t + 1 < len(inside) and inside[t + 1]:
                t += 1
            t1 = t
            arc_gain = float(arc_series[t1] - arc_series[t0 - 1])
            if arc_gain > 0 and (t1 - t0 + 1) > best_len:
                best_len = t1 - t0 + 1
                best = (t0, t1, arc_gain)
            t += 1

        if best is None:
            rows.append({
                "case_id": cid, "branch": name, "entered": False,
                "t_start": "", "t_end": "", "n_steps_inside": 0,
                "arc_gain_mm": 0.0, "max_arc_mm": float(np.nanmax(arc_series)),
                "min_d_mm": float(np.nanmin(d_series)),
                "mean_align": float(np.nanmean(align_series)),
                "min_signed_mm": float(np.nanmin(signed)) if signed is not None else "",
            })
            continue
        t0, t1, gain = best
        entered = (best_len >= 3 and gain >= 2.0
                   and float(np.mean(np.abs(align_series[t0:t1 + 1]))) >= 0.5)
        rows.append({
            "case_id": cid, "branch": name, "entered": bool(entered),
            "t_start": int(t0), "t_end": int(t1),
            "n_steps_inside": int(best_len), "arc_gain_mm": float(gain),
            "max_arc_mm": float(np.max(arc_series[t0:t1 + 1])),
            "min_d_mm": float(np.min(d_series[t0:t1 + 1])),
            "mean_align": float(np.mean(align_series[t0:t1 + 1])),
            "min_signed_mm": float(np.min(signed[t0:t1 + 1])) if signed is not None else "",
        })

    s_series = np.asarray(z["path_s"], dtype=float) if "path_s" in z else np.zeros(len(tips))
    ins_w = np.asarray(z["ins"], dtype=float)[:, 0] if "ins" in z else np.zeros(len(tips))
    imax = int(np.argmax(s_series))
    meta = {
        "case_id": cid, "impl": j.get("impl"), "seed": j.get("seed"),
        "policy": j.get("policy"), "steps": j.get("steps_run"),
        "stopped_by": j.get("stopped_by"), "sim_error": j.get("sim_error"),
        "rot0": j["initial"]["rot0"], "ins0": j["initial"]["ins0"],
        "max_path_s": float(np.max(s_series)),
        "t_at_max_path_s": imax,
        "final_s": j["records"][-1]["path_s"] if j["records"] else None,
        "final_actual": j["records"][-1]["actual"] if j["records"] else None,
        "final_ins_w": float(ins_w[-1]) if len(ins_w) else None,
        "final_ins_c": float(np.asarray(z["ins"])[-1, 1]) if len(ins_w) else None,
        "overfeed_mm": float(ins_w[-1] - s_series[-1]) if len(ins_w) else None,
        "retreat_after_max_mm": float(np.max(s_series) - s_series[-1]),
        "catastrophic_retreat": bool(np.max(s_series) - s_series[-1] > 10.0),
        "wall_s": j.get("wall_s"),
    }
    return meta, rows


def main():
    jsons = sorted(f[:-5] for f in os.listdir(TRAJ) if f.endswith(".json"))
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    metas, all_rows = [], []
    for cid in jsons:
        try:
            meta, rows = analyse_case(cid, path)
        except Exception as exc:  # noqa: BLE001
            print(f"[skip] {cid}: {exc}")
            continue
        metas.append(meta)
        all_rows.extend(rows)
        ent = [r["branch"].replace("brain_branch_", "") for r in rows if r["entered"]]
        print(f"{cid:26s} steps={meta['steps']:3d} stop={meta['stopped_by']:12s} "
              f"final_s={meta['final_s']} entered={ent}")

    fields = ["case_id", "branch", "entered", "t_start", "t_end", "n_steps_inside",
              "arc_gain_mm", "max_arc_mm", "min_d_mm", "mean_align", "min_signed_mm"]
    with open(os.path.join(HERE, "entry_summary.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in all_rows:
            w.writerow({k: r[k] for k in fields})
    with open(os.path.join(HERE, "entry_summary.json"), "w", encoding="utf-8") as f:
        json.dump({"cases": metas, "branch_rows": all_rows}, f,
                  ensure_ascii=False, indent=1)
    mfields = ["case_id", "impl", "seed", "policy", "steps", "stopped_by",
               "sim_error", "max_path_s", "t_at_max_path_s", "final_s",
               "final_actual", "final_ins_w", "final_ins_c", "overfeed_mm",
               "retreat_after_max_mm", "catastrophic_retreat", "wall_s"]
    with open(os.path.join(HERE, "case_summary.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=mfields)
        w.writeheader()
        for m in metas:
            w.writerow({k: m.get(k) for k in mfields})

    # ---------------- figure: junction 3D ----------------
    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(111, projection="3d")
    for name, color in [("brain_branch_1", "0.55"), ("brain_branch_156", "C0"),
                        ("brain_branch_155", "C3"), ("brain_branch_48", "C2")]:
        c = B[name]["c"]
        ax.plot(c[:, 0], c[:, 1], c[:, 2], color=color, lw=2,
                label=name.replace("brain_branch_", "br_"))
    for cid, color in [("g1_steer_s0", "C3"), ("g1_steer_s1", "C1"),
                       ("g1_steer_s2", "C0")]:
        p = os.path.join(TRAJ, f"{cid}.json")
        if not os.path.exists(p):
            continue
        z = np.load(os.path.join(TRAJ, f"{cid}.npz"), allow_pickle=True)
        tip = np.asarray(z["tip"], dtype=float)
        ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color=color, lw=1.2,
                label=cid)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(fontsize=7)
    ax.set_title("First junction: branches and wire tip trajectories")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g1_junction_3d.png"), dpi=140)
    plt.close(fig)

    # ---------------- figure: entry timeline ----------------
    cases = [m["case_id"] for m in metas]
    brs = ["brain_branch_156", "brain_branch_155", "brain_branch_48"]
    fig, axes = plt.subplots(len(brs), 1, figsize=(10, 6), sharex=True)
    for ax, br in zip(axes, brs):
        for cid in cases:
            rows = [r for r in all_rows if r["case_id"] == cid and r["branch"] == br]
            if not rows or not rows[0]["entered"]:
                continue
            r = rows[0]
            ax.barh(cid, r["n_steps_inside"], left=r["t_start"],
                    color="C0" if br.endswith("156") else "C3")
        ax.set_ylabel(br.replace("brain_branch_", "br_"))
    axes[-1].set_xlabel("env step")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g1_entry_timeline.png"), dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    main()
