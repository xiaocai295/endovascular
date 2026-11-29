#!/usr/bin/env python
"""G0 分析：重复性、MP/non-MP 对照、安全判据（只读，离线）。

输出：
    g0_report.json      结构化结论
    figures/g0_*.png    重复性 / MP 对照 / 三维轨迹 / 安全裕度
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

TRAJ = os.path.join(HERE, "trajectories")
FIG = os.path.join(HERE, "figures")
os.makedirs(FIG, exist_ok=True)


def load(cid):
    j = json.load(open(os.path.join(TRAJ, f"{cid}.json"), encoding="utf-8"))
    z = np.load(os.path.join(TRAJ, f"{cid}.npz"), allow_pickle=True)
    return j, z


def maxdiff(a, b):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    n = min(len(a), len(b))
    if a.shape[1:] != b.shape[1:]:
        return float("nan"), -1
    per = np.max(np.abs(a[:n] - b[:n]).reshape(n, -1), axis=1)
    bad = np.flatnonzero(per > 1e-12)
    return float(per.max()) if n else 0.0, int(bad[0]) if len(bad) else -1


def main():
    ids = ["g0a_r0", "g0a_r1", "g0a_r2", "g0b_mp"]
    J, Z = {}, {}
    for cid in ids:
        J[cid], Z[cid] = load(cid)

    report = {"g0a": {}, "g0b": {}, "g0c": {}}

    # ---------------- G0-A ----------------
    keys = ["dof", "ins", "rot", "tip", "actions_requested", "actions_executed",
            "path_s", "path_dist"]
    if "vel" in Z["g0a_r0"].files:
        keys.append("vel")
    for k in keys:
        report["g0a"][k] = {
            "r1_maxdiff": maxdiff(Z["g0a_r0"][k], Z["g0a_r1"][k])[0],
            "r2_maxdiff": maxdiff(Z["g0a_r0"][k], Z["g0a_r2"][k])[0],
            "first_diff_r1": maxdiff(Z["g0a_r0"][k], Z["g0a_r1"][k])[1],
            "first_diff_r2": maxdiff(Z["g0a_r0"][k], Z["g0a_r2"][k])[1],
        }
    report["g0a"]["initial"] = {
        cid: {k: J[cid]["initial"][k] for k in
              ("rot0", "ins0", "tip", "dir", "bend_deg", "bend_phase_rad", "path_s")}
        for cid in ids
    }
    report["g0a"]["substeps_per_env_step"] = J["g0a_r0"]["initial"]["substeps_per_env_step"]
    report["g0a"]["lcp"] = J["g0a_r0"]["lcp"]

    # ---------------- G0-B ----------------
    for k in keys:
        if k not in Z["g0a_r0"].files or k not in Z["g0b_mp"].files:
            report["g0b"][k] = {"maxdiff": None, "first_diff_step": None,
                                "note": "MP 代理不暴露该字段（不可观测，不是差异）"}
            continue
        d, first = maxdiff(Z["g0a_r0"][k], Z["g0b_mp"][k])
        report["g0b"][k] = {"maxdiff": d, "first_diff_step": first}
    # contact: MP 代理不可读 -> -1
    cp_nm = np.asarray(Z["g0a_r0"]["contacts_point"], dtype=float)
    cp_mp = np.asarray(Z["g0b_mp"]["contacts_point"], dtype=float)
    report["g0b"]["contacts_point"] = {
        "nonmp_first": float(cp_nm[0]) if len(cp_nm) else None,
        "nonmp_max": float(np.max(cp_nm)) if len(cp_nm) else None,
        "mp_unique": sorted({float(x) for x in cp_mp}),
        "note": "MP 代理不暴露 ContactListener；-1 表示不可观测，不是物理差异",
    }
    report["g0b"]["nonmp_ref"] = "g0a_r0"

    # ---------------- G0-C 安全判据 ----------------
    j0, z0 = J["g0a_r0"], Z["g0a_r0"]
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    vidx = None
    tips = np.asarray(z0["tip"], dtype=float)
    # 碰撞网格有符号距离
    signed_tip = L.signed_clearance(tips, L.COLLISION_OBJ)
    self_check = float(signed_tip[0])
    # 轴体：每步取 active 链（插入段）均匀 8 个节点
    shaft_min = []
    shaft_pts = []
    for t, dof in enumerate(np.asarray(z0["dof"], dtype=float)):
        seg = np.linalg.norm(np.diff(dof[:, :3], axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        total = float(cum[-1])
        if total < 1.0:
            continue
        idx = [int(np.searchsorted(cum, f * total)) for f in np.linspace(0.1, 1.0, 8)]
        idx = [min(max(i, 0), len(dof) - 1) for i in idx]
        pts = dof[idx, :3]
        sc = L.signed_clearance(pts, L.COLLISION_OBJ)
        shaft_min.append(float(np.min(sc)))
        shaft_pts.extend(pts.tolist())
    shaft_pts = np.asarray(shaft_pts) if shaft_pts else np.zeros((0, 3))
    raw_tip = L.mesh_distance(tips, L.RAW_STL) if os.path.exists(L.RAW_STL) else None
    # 中心线代理：最近中心线半径 - 距离
    branch_json = json.load(open(L.BRANCH_JSON, encoding="utf-8"))["branches"]
    from scipy.spatial import cKDTree
    pts, rad = [], []
    for b in branch_json:
        c = np.asarray(b["coordinates"], float)
        r = np.asarray(b["radii"], float)
        pts.append(c)
        rad.append(r)
    tree = cKDTree(np.vstack(pts))
    rad = np.concatenate(rad)
    dcl, icl = tree.query(tips)
    clr_center = rad[icl] - dcl

    report["g0c"] = {
        "sign_self_check_initial_mm": self_check,
        "sign_convention": "腔内为正；用入口点校准",
        "collision_mesh_signed_tip_min_mm": float(np.min(signed_tip)),
        "collision_mesh_signed_shaft_min_mm": float(np.min(shaft_min)) if shaft_min else None,
        "raw_stl_unsigned_tip_min_mm": float(np.min(raw_tip)) if raw_tip is not None else None,
        "collision_vs_raw_tip_max_abs_diff_mm": (
            float(np.max(np.abs(np.min(signed_tip) - np.min(raw_tip))))
            if raw_tip is not None else None
        ),
        "centerline_proxy_min_mm": float(np.min(clr_center)),
        "tip_radius_mm": 0.1015,
        "shaft_radius_mm": 0.1525,
        "tip_margin_mm": float(np.min(signed_tip) - 0.1015),
        "shaft_margin_conservative_mm": (
            float(np.min(shaft_min) - 0.1525) if shaft_min else None
        ),
        "triangle_point_contacts_max": int(np.max(np.asarray(z0["contacts_point"]))),
        "triangle_line_contacts_max": int(np.max(np.asarray(z0["contacts_line"]))),
        "line_listener_note": (
            "LMD 无 Triangle–Line 重载；vessel_triangles x instrument_lines 恒为 0，"
            "不代表轴体无接触。有效通道是 Triangle–Point。"
        ),
        "criteria": {
            "tip_signed_collision_mesh": "tip center 到碰撞网格有符号距离",
            "shaft_signed_collision_mesh": "active 链 8 点采样，取最小",
            "raw_stl": "到原始 1.8M 顶点 STL 的无符号表面距离（上界口径）",
            "centerline_proxy": "最近中心线半径 - 距离（历史代理口径，非物理）",
        },
    }

    with open(os.path.join(HERE, "g0_report.json"), "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=1)

    # ---------------- figures ----------------
    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    for cid, color in [("g0a_r0", "C0"), ("g0a_r1", "C1"), ("g0a_r2", "C2"),
                       ("g0b_mp", "k")]:
        s = np.asarray(Z[cid]["path_s"])
        ax[0].plot(range(len(s)), s, label=cid, color=color,
                   ls="-" if cid != "g0b_mp" else "--", lw=1.5)
        d = np.asarray(Z[cid]["path_dist"])
        ax[1].plot(range(len(d)), d, label=cid, color=color,
                   ls="-" if cid != "g0b_mp" else "--", lw=1.5)
    ax[0].set_ylabel("path arc s (mm)")
    ax[1].set_ylabel("distance to path (mm)")
    ax[1].set_xlabel("env step")
    ax[0].legend(fontsize=7)
    ax[0].set_title("G0-A/B: 3 non-MP cold starts vs MP (same seed/actions)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g0_repeat_mp.png"), dpi=140)
    plt.close(fig)

    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    p = path.path
    ax.plot(p[:, 0], p[:, 1], p[:, 2], color="0.7", lw=1, label="reference path")
    tp = np.asarray(z0["tip"])
    ax.plot(tp[:, 0], tp[:, 1], tp[:, 2], color="C3", lw=1.5, label="tip (g0a_r0)")
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(fontsize=7)
    ax.set_title("G0-A tip trajectory (vessel CS, mm)")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g0_tip_3d.png"), dpi=140)
    plt.close(fig)

    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax[0].plot(np.asarray(z0["path_s"]), label="s")
    ax[0].set_ylabel("path s (mm)")
    ax[1].plot(cp_nm, label="Triangle-Point contacts")
    ax[1].set_ylabel("contacts")
    ax[1].set_xlabel("env step")
    ax[0].set_title("G0-A contacts and progress")
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "g0_contacts_progress.png"), dpi=140)
    plt.close(fig)

    print(json.dumps(report, ensure_ascii=False, indent=1)[:4000])


if __name__ == "__main__":
    main()
