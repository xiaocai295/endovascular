"""长程导航结果后处理：分叉通过、动作记账、安全检查、构型图。

只读 run1/run_nav.json + run1/run_nav.npz，输出 analysis.json 与 figures/*.png。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import sys
HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
V1 = HERE.parent / "long_range_dual_nav_v1"
RUN = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else (HERE / "runB")
OUT_FIG = RUN / "figures"


def load():
    p = RUN / "run_nav.json"
    if p.exists():
        d = json.loads(p.read_text())
        z = np.load(RUN / "run_nav.npz", allow_pickle=True)
        return d, z
    # 运行被中断时的回退：只用增量 progress.json / progress.npz
    d = json.loads((RUN / "progress.json").read_text())
    z = np.load(RUN / "progress.npz", allow_pickle=True)
    recs = d["records"]
    gaps = [r["safety"].get("min_surface_gap") for r in recs
            if r["safety"].get("min_surface_gap") is not None]
    d["summary"] = {
        "case": "long_range_dual_nav_v1(partial)", "arrived": False, "arrival": None,
        "stop_reason": d.get("stop_reason"), "safety_stopped": False,
        "n_env_steps": len(recs), "n_substeps": None,
        "min_surface_gap_all_substeps_mm": float(min(gaps)) if gaps else None,
        "n_substeps_below_minus_tol": None, "n_refinement_substeps": None,
        "n_refinement_failed_substeps": None, "max_arc_mm": d.get("max_arc_mm"),
        "roll_by_stage_rad": None, "stall_events": None, "recovery_events": None,
        "controller_events": None, "timing": {}, "replay": {"max_delta": None},
    }
    return d, z


def branches():
    p = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
    return json.loads(p.read_text())["branches"]


def main():
    d, z = load()
    spec = json.loads((V1 / "path_spec.json").read_text())
    recs = [r for r in d["records"] if r["step"] >= 0]
    if "step" in z.files:
        m0 = (z["step"] >= 0)
    else:
        m0 = np.ones(len(ALL), bool)
    S = d["summary"]
    ref = np.load(V1 / "reference_path/brain_branch_131_smoothed.npy").astype(float) * 1000.0
    junctions = spec["task"]["junctions"]
    OUT_FIG.mkdir(exist_ok=True, parents=True)

    # ---------------- 分叉通过 ----------------
    crossings = []
    for j in junctions:
        a = float(j["arc_on_reference_mm"])
        first = next((r for r in recs if r["arc_mm"] >= a), None)
        if first is None:
            crossings.append({"junction": j["name"], "arc_mm": a, "crossed": False})
            continue
        crossings.append({
            "junction": j["name"], "arc_mm": a, "crossed": True,
            "step": int(first["step"]), "arc_at_step_mm": float(first["arc_mm"]),
            "lateral_mm": float(first["lateral_mm"]),
            "tip_mm": first["tip_pos_mm"],
            "branch_attribution": first["branch"],
            "min_gap_mm": first["safety"].get("min_surface_gap"),
            "safety_ok": bool(first["safety"].get("ok")),
            "exposure_material_mm": first["exposure_material_mm"],
            "cath_arc_mm": float(first["cath_arc_mm"]),
        })

    # ---------------- 动作记账 ----------------
    dt = 44 * 0.003
    ALL = d["records"]

    def _arr(key, fallback):
        if key in z.files and len(z[key]) == len(ALL):
            return z[key]
        return np.asarray(fallback)
    act = _arr("step_action", [[0.0, 0.0, 0.0, 0.0] if r["action"] is None else r["action"]
                               for r in ALL])
    modes = _arr("step_mode", [r["mode"] for r in ALL])
    trans_pos = float(np.sum(np.clip(act[:, 0], 0, None)) * dt)
    trans_neg = float(np.sum(np.clip(-act[:, 0], 0, None)) * dt)
    cath_pos = float(np.sum(np.clip(act[:, 2], 0, None)) * dt)
    roll_abs = float(np.sum(np.abs(act[:, 1])) * dt)
    by_mode = {}
    for m in sorted(set(modes.tolist())):
        sel = modes == m
        by_mode[m] = int(sel.sum())
    recover_modes = {k: v for k, v in by_mode.items() if "recover" in str(k) or "pre_align" in str(k)}
    njump = []
    for i in range(1, len(recs)):
        dp = np.linalg.norm(np.asarray(recs[i]["tip_pos_mm"]) - np.asarray(recs[i - 1]["tip_pos_mm"]))
        if dp > 2.5:
            njump.append({"step": recs[i]["step"], "d_tip_mm": float(dp)})

    # ---------------- 安全检查 ----------------
    gaps = [r["safety"].get("min_surface_gap") for r in recs
            if r["safety"].get("min_surface_gap") is not None]
    caps = [r["capsule"] for r in recs if r["capsule"] is not None]
    safety = {
        "min_surface_gap_mm": float(min(gaps)) if gaps else None,
        "min_capsule_gap_mm": float(min(caps)) if caps else None,
        "n_steps_below_tol": int(S.get("n_substeps_below_minus_tol") or 0),
        "n_substeps": int(S.get("n_substeps") or 0),
        "n_refinement_substeps": int(S.get("n_refinement_substeps") or 0),
        "n_refinement_failed": int(S.get("n_refinement_failed_substeps") or 0),
        "safety_stopped": bool(S["safety_stopped"]),
        "n_lcp_nonconverged_logged": None,
    }

    # ---------------- 到达 ----------------
    final = recs[-1]
    arrival = {
        "arrived": bool(S["arrived"]),
        "arrival_event": S.get("arrival"),
        "final_step": int(final["step"]),
        "final_arc_mm": float(final["arc_mm"]),
        "final_goal_distance_mm": float(final["goal_distance_mm"]),
        "final_tip_mm": final["tip_pos_mm"],
        "final_cath_tip_mm": final["cath_tip_pos_mm"],
        "final_branch": final["branch"],
        "final_safety": final["safety"],
        "stop_reason": S["stop_reason"],
        "reference_length_mm": float(spec["reference_path"]["length_mm"]),
        "remaining_path_mm": float(spec["reference_path"]["length_mm"] - final["arc_mm"]),
    }

    out = {
        "case": S["case"], "arrival": arrival, "crossings": crossings,
        "action_accounting": {
            "wire_translation_forward_mm": trans_pos,
            "wire_translation_backward_mm": trans_neg,
            "cath_translation_forward_mm": cath_pos,
            "wire_roll_total_rad": roll_abs,
            "roll_by_stage_rad": S.get("roll_by_stage_rad"),
            "modes": by_mode, "recovery_modes": recover_modes,
            "abnormal_tip_jumps": njump,
        },
        "safety": safety,
        "stalls": S.get("stall_events"), "recoveries": S.get("recovery_events"),
        "controller_events": S.get("controller_events"),
        "timing": S["timing"],
        "replay": S["replay"]["max_delta"],
        "n_env_steps": S["n_env_steps"],
        "max_arc_mm": S["max_arc_mm"],
    }
    (RUN / "analysis.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    print(json.dumps({k: out[k] for k in ("arrival", "safety", "action_accounting")},
                     ensure_ascii=False, indent=1)[:3000])

    # ================= 图 1：3D 血管骨架 + 参考路径 + 尖端轨迹 =================
    B = branches()
    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(111, projection="3d")
    for b in B:
        p = np.asarray(b["coordinates"], float)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color="0.75", lw=0.5, alpha=0.8)
    ax.plot(ref[:, 0], ref[:, 1], ref[:, 2], color="tab:green", lw=2.0,
            label="CA-DFR reference (branch_131)")
    tip = _arr("step_tip_pos_mm", [r["tip_pos_mm"] for r in ALL])[m0]
    ctip = _arr("step_cath_tip_pos_mm", [r["cath_tip_pos_mm"] for r in ALL])[m0]
    ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color="tab:red", lw=1.6, label="wire tip")
    ax.plot(ctip[:, 0], ctip[:, 1], ctip[:, 2], color="tab:blue", lw=1.4, label="catheter tip")
    for j in junctions:
        q = np.asarray(j["point_mm"], float)
        ax.scatter([q[0]], [q[1]], [q[2]], marker="o", s=40, color="k")
        ax.text(q[0], q[1], q[2], j["name"], fontsize=8)
    ax.scatter([ref[0, 0]], [ref[0, 1]], [ref[0, 2]], marker="s", s=40, color="tab:purple")
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT_FIG / "trajectory3d.png", dpi=150)
    plt.close(fig)

    # ---- 同一轨迹的局部放大（任务相关区域），便于判读分叉与终点 ----
    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(111, projection="3d")
    for b in B:
        p = np.asarray(b["coordinates"], float)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color="0.85", lw=0.6)
    ax.plot(ref[:, 0], ref[:, 1], ref[:, 2], color="tab:green", lw=2.2,
            label="CA-DFR reference (branch_131)")
    ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color="tab:red", lw=2.0, label="wire tip")
    ax.plot(ctip[:, 0], ctip[:, 1], ctip[:, 2], color="tab:blue", lw=1.8,
            label="catheter tip")
    ax.scatter([tip[0, 0]], [tip[0, 1]], [tip[0, 2]], marker="s", s=50,
               color="tab:purple", label="start")
    ax.scatter([tip[-1, 0]], [tip[-1, 1]], [tip[-1, 2]], marker="X", s=70,
               color="tab:red", label="final wire tip (safety latch)")
    for j in junctions:
        q = np.asarray(j["point_mm"], float)
        ax.scatter([q[0]], [q[1]], [q[2]], marker="o", s=45, color="k")
        ax.text(q[0], q[1], q[2] + 1.2, j["name"], fontsize=10)
    g = np.asarray(spec["task"]["final_goal_mm"], float)
    ax.scatter([g[0]], [g[1]], [g[2]], marker="*", s=220, color="tab:orange",
               label="frozen goal")
    ax.set_xlim(70, 90); ax.set_ylim(105, 132); ax.set_zlim(30, 50)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
    ax.view_init(elev=22, azim=-58)
    ax.legend(loc="upper left", fontsize=9)
    fig.tight_layout()
    fig.savefig(OUT_FIG / "trajectory3d_zoom.png", dpi=160)
    plt.close(fig)

    # ================= 图 2：弧长/横向/目标距离 =================
    st = np.arange(len(ALL))[m0] if ("step" not in z.files or len(z["step"]) != len(ALL)) else z["step"][m0]
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    arc_arr = _arr("step_arc_mm", [r["arc_mm"] for r in ALL])
    carc_arr = _arr("step_cath_arc_mm", [r["cath_arc_mm"] for r in ALL])
    gd_arr = _arr("step_goal_distance_mm", [r["goal_distance_mm"] for r in ALL])
    axes[0].plot(st, arc_arr[m0], label="wire arc on reference")
    axes[0].plot(st, carc_arr[m0], label="catheter arc")
    for j in junctions:
        axes[0].axvline(j["arc_on_reference_mm"] * 0 + 0, color="none")
    for j in junctions:
        idx = int(np.searchsorted(arc_arr[m0], j["arc_on_reference_mm"]))
        if idx < len(st):
            axes[0].axvline(st[idx], color="0.6", ls=":", lw=1)
            axes[0].text(st[idx], axes[0].get_ylim()[1], j["name"], fontsize=8, rotation=90,
                         va="top")
    axes[0].set_ylabel("arc (mm)"); axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)
    lat = np.array([r["lateral_mm"] for r in recs])
    axes[1].plot(st, lat, color="tab:orange")
    axes[1].axhline(0.65, color="r", ls="--", lw=1, label="0.65 mm (historical)")
    axes[1].set_ylabel("lateral to reference (mm)"); axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.3)
    axes[2].plot(st, gd_arr[m0], color="tab:red")
    axes[2].axhline(2.0, color="k", ls="--", lw=1, label="arrival radius 2 mm")
    axes[2].set_ylabel("distance to goal (mm)"); axes[2].set_xlabel("env step")
    axes[2].legend(fontsize=8); axes[2].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT_FIG / "progress.png", dpi=150)
    plt.close(fig)

    # ================= 图 3：关键阶段完整构型（真实碰撞点云） =================
    keys = [k for k in z.files if k.endswith("_coll")]
    labels = [k[len("cp_"):-len("_coll")] for k in keys]
    n = min(6, len(keys))
    picks = np.linspace(0, len(keys) - 1, n).astype(int)
    fig = plt.figure(figsize=(14, 8))
    for m, i in enumerate(picks):
        k = keys[i]
        coll = z[k]
        ids = z[k.replace("_coll", "_ids")]
        act = z[k.replace("_coll", "_active")]
        xpl = z[k.replace("_coll", "_xpl")]
        ax = fig.add_subplot(2, 3, m + 1, projection="3d")
        for b in B:
            p = np.asarray(b["coordinates"], float)
            ax.plot(p[:, 0], p[:, 1], p[:, 2], color="0.86", lw=0.4)
        ax.plot(ref[:, 0], ref[:, 1], ref[:, 2], color="tab:green", lw=1.6, alpha=0.85)
        for dev, col, nm in ((0, "tab:red", "wire"), (1, "tab:blue", "catheter")):
            sel = act & (ids == dev)
            if not np.any(sel):
                continue
            o = np.argsort(xpl[sel])
            q = coll[sel][o]
            ax.plot(q[:, 0], q[:, 1], q[:, 2], color=col, lw=2.2, label=nm)
            ax.scatter([q[-1, 0]], [q[-1, 1]], [q[-1, 2]], color=col, s=28, marker="o")
        g = np.asarray(spec["task"]["final_goal_mm"], float)
        ax.scatter([g[0]], [g[1]], [g[2]], marker="*", s=140, color="tab:orange")
        j3 = [j for j in junctions if j["name"] == "J3"][0]
        r3 = np.asarray(j3["point_mm"], float)
        ax.scatter([r3[0]], [r3[1]], [r3[2]], marker="o", s=30, color="k")
        ax.set_xlim(72, 92); ax.set_ylim(104, 132); ax.set_zlim(28, 50)
        ax.set_xlabel("x", fontsize=7); ax.set_ylabel("y", fontsize=7)
        ax.set_zlabel("z", fontsize=7)
        ax.tick_params(labelsize=6)
        ax.set_title(labels[i], fontsize=9)
        ax.view_init(elev=20, azim=-58)
        if m == 0:
            ax.legend(fontsize=7, loc="upper left")
    fig.tight_layout()
    fig.savefig(OUT_FIG / "configurations.png", dpi=150)
    plt.close(fig)

    # ================= 图 4：安全间隙 =================
    fig, ax = plt.subplots(figsize=(10, 4))
    gap_arr = _arr("step_min_gap_mm", [r["safety"].get("min_surface_gap")
                                       if r["safety"].get("min_surface_gap") is not None
                                       else np.nan for r in ALL])
    ax.plot(st, gap_arr[m0], color="tab:green", label="min sphere-wall gap (per step)")
    ax.axhline(0.0, color="k", lw=0.8)
    ax.axhline(-0.02, color="r", ls="--", lw=1, label="-0.02 mm tolerance")
    ax.set_xlabel("env step"); ax.set_ylabel("gap (mm)"); ax.legend(fontsize=8)
    ax.grid(alpha=0.3); fig.tight_layout()
    fig.savefig(OUT_FIG / "safety.png", dpi=150)
    plt.close(fig)
    print("figures ->", OUT_FIG)


if __name__ == "__main__":
    main()
