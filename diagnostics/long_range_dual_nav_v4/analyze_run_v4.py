"""v3 长程双器械导航结果后处理（只读运行产物）。

输出：
- analysis.json         结构化统计（到达/停止原因/安全/分叉/拓扑/末段恢复/力学）
- analysis_summary.md   可直接引用的数值摘要
- figures/*.png         轨迹、构型、全子步安全、末段力学、恢复时间线

用法：python analyze_run_v3.py [run_dir]
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
V1 = HERE.parent / "long_range_dual_nav_v1"
V2 = HERE.parent / "long_range_dual_nav_v2"
RUN = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else (HERE / "run_goal")
OUT = RUN / "figures"
TOL = 0.02


def _json(x):
    if isinstance(x, dict):
        return {k: _json(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_json(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return x.item()
    return x


def load_run():
    p = RUN / "run_nav.json"
    if p.exists():
        d = json.loads(p.read_text())
        z = np.load(RUN / "run_nav.npz", allow_pickle=True)
        return d, z, "run_nav"
    d = json.loads((RUN / "progress.json").read_text())
    z = np.load(RUN / "progress.npz", allow_pickle=True)
    recs = d["records"]
    gaps = [r["safety"].get("min_surface_gap") for r in recs
            if r["safety"].get("min_surface_gap") is not None]
    d["summary"] = {
        "case": "long_range_dual_nav_v3(partial)", "arrived": False, "arrival": None,
        "stop_reason": d.get("stop_reason"), "safety_stopped": False,
        "n_env_steps": len(recs), "n_substeps": None,
        "min_surface_gap_all_substeps_mm": float(min(gaps)) if gaps else None,
        "n_substeps_below_minus_tol": None, "n_refinement_substeps": None,
        "n_refinement_failed_substeps": None, "max_arc_mm": d.get("max_arc_mm"),
        "roll_by_stage_rad": None, "stall_events": None, "recovery_events": None,
        "controller_events": None, "endgame_events": None, "timing": {},
        "replay": {"max_delta": None}, "junctions": None, "topology_route": None,
        "lcp_solver": None, "final_safety": None, "args": None, "endgame_cfg": None,
    }
    return d, z, "progress"


def load_safety_csv():
    p = RUN / "safety_trace.csv"
    if not p.exists():
        return None
    rows = []
    with open(p, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            def f(k):
                v = r.get(k)
                try:
                    return float(v) if v not in (None, "", "None") else None
                except ValueError:
                    return None
            rows.append({
                "substep": r.get("substep"),
                "ok": r.get("ok") == "True",
                "reason": r.get("reason") or "",
                "gap": f("min_surface_gap"),
                "capsule": f("capsule_min_gap"),
                "max_slack": f("max_slack_mm"),
                "curve_stretch": f("curve_stretch"),
                "n_active": f("n_active"),
                "n_below_tol": f("n_below_tol"),
                "refined_pass": r.get("refined_pass") if r.get("refined_pass") not in
                                ("", "None") else None,
                "worst_material": f("worst_material_mm"),
                "worst_point": [f("worst_x"), f("worst_y"), f("worst_z")],
            })
    return rows


def branches():
    p = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
    return json.loads(p.read_text())["branches"]


def substep_stats(rows):
    gaps = [(i, r["gap"]) for i, r in enumerate(rows) if r["gap"] is not None]
    caps = [(i, r["capsule"]) for i, r in enumerate(rows) if r["capsule"] is not None]
    checked = [r for r in rows if r["capsule"] is not None]
    refined_pass = [r for r in rows if r["refined_pass"] == "True"]
    refined = [r for r in rows if r["refined_pass"] in ("True", "False")]
    out = {
        "n_substeps": len(rows),
        "n_gap_substeps": len(gaps),
        "min_gap_mm": float(min(g for _, g in gaps)) if gaps else None,
        "min_gap_substep_index": int(min(gaps, key=lambda t: t[1])[0]) if gaps else None,
        "n_gap_negative": int(sum(1 for _, g in gaps if g < 0)),
        "n_gap_below_minus_tol": int(sum(1 for _, g in gaps if g < -TOL)),
        "negative_gap_examples": [
            {"i": int(i), "substep": rows[i]["substep"], "gap_mm": float(g),
             "n_active": rows[i]["n_active"], "worst_material_mm": rows[i]["worst_material"],
             "worst_point": rows[i]["worst_point"]}
            for i, g in sorted(gaps, key=lambda t: t[1])[:10]],
        "min_capsule_gap_mm": float(min(g for _, g in caps)) if caps else None,
        "n_capsule_negative": int(sum(1 for _, g in caps if g < 0)),
        "n_capsule_below_minus_tol": int(sum(1 for _, g in caps if g < -TOL)),
        "n_capsule_checked": len(checked),
        "n_refined": len(refined),
        "n_refined_pass": len(refined_pass),
        "n_refined_fail": len(refined) - len(refined_pass),
        "reason_counts": {},
    }
    for r in rows:
        if r["reason"]:
            out["reason_counts"][r["reason"]] = out["reason_counts"].get(r["reason"], 0) + 1
    return out


def main():
    d, z, src = load_run()
    S = d["summary"]
    spec = json.loads((V1 / "path_spec.json").read_text())
    ref = np.load(V1 / "reference_path/brain_branch_131_smoothed.npy").astype(float) * 1000.0
    junctions = spec["task"]["junctions"]
    goal = np.asarray(spec["task"]["final_goal_mm"], float)
    recs = [r for r in d["records"] if r["step"] >= 0]
    OUT.mkdir(exist_ok=True, parents=True)
    ALL = d["records"]
    m0 = np.array([r["step"] >= 0 for r in ALL])

    def _arr(key, fallback):
        if key in z.files and len(z[key]) == len(ALL):
            return z[key]
        return np.asarray(fallback)

    acts = _arr("step_action", [[0.0, 0.0, 0.0, 0.0] if r["action"] is None else r["action"]
                               for r in ALL])
    modes = _arr("step_mode", [r["mode"] for r in ALL])
    dt = 44 * 0.003

    # ---------------- 全子步安全 ----------------
    rows = load_safety_csv()
    safety = substep_stats(rows) if rows else {
        "n_substeps": S.get("n_substeps"), "min_gap_mm": S.get("min_surface_gap_all_substeps_mm"),
        "n_gap_negative": S.get("n_substeps_negative_gap"),
        "n_gap_below_minus_tol": S.get("n_substeps_below_minus_tol")}

    # ---------------- 到达 ----------------
    final = recs[-1] if recs else {}
    arrival = {
        "arrived": bool(S.get("arrived")),
        "arrival_event": S.get("arrival"),
        "stop_reason": S.get("stop_reason"),
        "final_step": final.get("step"),
        "final_arc_mm": final.get("arc_mm"),
        "final_cath_arc_mm": final.get("cath_arc_mm"),
        "final_goal_distance_mm": final.get("goal_distance_mm"),
        "final_tip_mm": final.get("tip_pos_mm"),
        "final_cath_tip_mm": final.get("cath_tip_pos_mm"),
        "final_lateral_mm": final.get("lateral_mm"),
        "final_exposure_material_mm": final.get("exposure_material_mm"),
        "final_branch": final.get("branch"),
        "final_safety": final.get("safety"),
        "max_arc_mm": S.get("max_arc_mm"),
        "reference_length_mm": float(spec["reference_path"]["length_mm"]),
        "remaining_path_mm": (float(spec["reference_path"]["length_mm"])
                              - float(final.get("arc_mm") or 0.0)),
        "criteria": spec["arrival_criteria"],
    }

    # ---------------- 分叉 ----------------
    # 统一口径在分析侧重算：首次投影跨越 = 弧长首次 >= 分叉弧长；
    # 真实持续进入 = 目标支比兄弟支近 >=0.15 mm 连续 3 步（run 侧口径更严，此处按物理可判据放宽）
    jt = {"J1": ("b155", "b156"), "J2": ("b154", "b96"), "J3": ("b131", "b141")}
    jrep = []
    for j in junctions:
        a = float(j["arc_on_reference_mm"])
        name = j["name"]
        first = next((r for r in recs if float(r["arc_mm"]) >= a), None)
        ent = {"name": name, "junction_arc_mm": a,
               "first_projection_cross": None if first is None else {
                   "step": first["step"], "arc_mm": first["arc_mm"],
                   "lateral_mm": first["lateral_mm"],
                   "nearest": (first.get("branch") or {}).get("nearest")},
               "sustained_entry": None, "lead_series": []}
        tgt, sib = jt.get(name, (None, None))
        if tgt is not None:
            i0 = next((i for i, r in enumerate(recs)
                       if float(r["arc_mm"]) >= a - 0.5), len(recs))
            flags = []
            for r in recs[i0:]:
                dd = (r.get("branch") or {}).get("distances_mm") or {}
                dt_, ds_ = dd.get(tgt), dd.get(sib)
                ok = bool(dt_ is not None and ds_ is not None
                          and float(dt_) <= 1.0
                          and float(dt_) <= float(ds_) - 0.15)
                flags.append(ok)
                if a - 1.0 <= float(r["arc_mm"]) <= a + 3.5:
                    ent["lead_series"].append({
                        "step": r["step"], "arc_mm": round(float(r["arc_mm"]), 3),
                        "d_target_mm": None if dt_ is None else round(float(dt_), 3),
                        "d_sibling_mm": None if ds_ is None else round(float(ds_), 3),
                        "lead_mm": None if (dt_ is None or ds_ is None)
                        else round(float(ds_) - float(dt_), 3)})
            for i in range(max(0, len(flags) - 2)):
                if flags[i] and flags[i + 1] and flags[i + 2]:
                    j = i0 + i
                    dd = (recs[j].get("branch") or {}).get("distances_mm") or {}
                    ent["sustained_entry"] = {
                        "index": int(j), "step": int(recs[j]["step"]),
                        "arc_mm": float(recs[j]["arc_mm"]),
                        "lateral_mm": float(recs[j]["lateral_mm"]),
                        "d_target_mm": dd.get(tgt), "d_sibling_mm": dd.get(sib),
                        "lead_mm": (float(dd[sib]) - float(dd[tgt])
                                    if tgt in dd and sib in dd else None),
                        "consecutive_steps": 3}
                    break
            if ent["sustained_entry"] is not None:
                i0 = ent["sustained_entry"]["index"]
                hold, mx = 0, None
                for r in recs[i0:]:
                    if (r.get("branch") or {}).get("nearest") == tgt:
                        hold += 1
                        mx = max(mx if mx is not None else 0.0, float(r["arc_mm"]))
                ent["target_hold_steps"] = int(hold)
                ent["target_max_arc_mm"] = None if mx is None else float(mx)
        jrep.append(ent)
    if not jrep:
        jrep = S.get("junctions") or []

    # ---------------- 动作记账 ----------------
    trans_pos = float(np.sum(np.clip(acts[:, 0], 0, None)) * dt)
    trans_neg = float(np.sum(np.clip(-acts[:, 0], 0, None)) * dt)
    cath_pos = float(np.sum(np.clip(acts[:, 2], 0, None)) * dt)
    cath_neg = float(np.sum(np.clip(-acts[:, 2], 0, None)) * dt)
    roll_abs = float(np.sum(np.abs(acts[:, 1])) * dt)
    by_mode = {m: int((modes == m).sum()) for m in sorted(set(modes.tolist()))}
    jumps = []
    for i in range(1, len(recs)):
        dp = float(np.linalg.norm(np.asarray(recs[i]["tip_pos_mm"], float)
                                  - np.asarray(recs[i - 1]["tip_pos_mm"], float)))
        if dp > 2.5:
            jumps.append({"step": recs[i]["step"], "d_tip_mm": dp})

    # ---------------- 末段力学 ----------------
    mech = []
    for i in range(len(recs)):
        r = recs[i]
        prev = recs[i - 1] if i > 0 else None
        gain = None if prev is None else float(r["arc_mm"]) - float(prev["arc_mm"])
        feed = None if prev is None else float(r["material_mm"]) - float(prev["material_mm"])
        eff = (gain / feed) if (gain is not None and feed not in (None, 0.0)
                                and abs(feed) > 1e-9) else None
        fs = r.get("free_segment") or {}
        mech.append({
            "step": int(r["step"]), "mode": r["mode"], "arc_mm": float(r["arc_mm"]),
            "material_mm": float(r["material_mm"]),
            "cath_material_mm": float(r["cath_material_mm"]),
            "exposure_material_mm": float(r["exposure_material_mm"]),
            "arc_gain_mm": gain, "material_feed_mm": feed, "efficiency": eff,
            "lateral_mm": float(r["lateral_mm"]),
            "tip_angle_vs_path_deg": r.get("tip_angle_vs_path_deg"),
            "tip_motion_angle_deg": (r.get("tip_motion") or {}).get(
                "tip_motion_angle_vs_path_deg"),
            "min_gap_mm": (r.get("safety") or {}).get("min_surface_gap"),
            "free_rest_mm": fs.get("free_rest_mm"),
            "free_arc_mm": fs.get("free_arc_mm"),
            "free_arc_minus_rest_mm": fs.get("free_arc_minus_rest_mm"),
            "free_arc_over_chord": fs.get("free_arc_over_chord"),
            "free_turn_total_deg": fs.get("free_turn_total_deg"),
            "goal_distance_mm": float(r["goal_distance_mm"]),
        })

    out = {
        "run_dir": str(RUN), "source": src,
        "arrival": arrival, "safety_substeps": safety,
        "junctions": jrep,
        "topology_route": S.get("topology_route"),
        "lcp_solver": S.get("lcp_solver"),
        "action_accounting": {
            "wire_forward_mm": trans_pos, "wire_backward_mm": trans_neg,
            "cath_forward_mm": cath_pos, "cath_backward_mm": cath_neg,
            "wire_roll_rad": roll_abs, "roll_by_stage_rad": S.get("roll_by_stage_rad"),
            "modes": by_mode, "abnormal_tip_jumps": jumps},
        "endgame": {
            "cfg": S.get("endgame_cfg"), "cycles": S.get("endgame_cycles"),
            "cath_hold_steps": S.get("cath_hold_steps"),
            "cath_follow_steps": S.get("cath_follow_steps"),
            "events": S.get("endgame_events"),
            "stall_events": S.get("stall_events"),
            "recovery_events": S.get("recovery_events")},
        "timing": S.get("timing"), "args": S.get("args"),
        "max_safe_arc_mm": S.get("max_safe_arc_mm"),
        "max_arc_including_failing_substeps_mm": S.get(
            "max_arc_including_failing_substeps_mm"),
        "unsafe_env_steps": S.get("unsafe_env_steps"),
        "sign_fix": S.get("sign_fix"),
        "safety_layer": S.get("safety_layer"),
        "mechanics_tail": [m for m in mech if m["arc_mm"] >= 78.0],
        "n_env_steps": S.get("n_env_steps"), "max_arc_mm": S.get("max_arc_mm"),
    }
    (RUN / "analysis.json").write_text(json.dumps(_json(out), ensure_ascii=False, indent=1),
                                       encoding="utf-8")

    # ================= 图 1：3D 轨迹 =================
    B = branches()
    st = _arr("step", [r["step"] for r in ALL])
    arc_arr = _arr("step_arc_mm", [r["arc_mm"] for r in ALL])
    carc_arr = _arr("step_cath_arc_mm", [r["cath_arc_mm"] for r in ALL])
    tip = _arr("step_tip_pos_mm", [r["tip_pos_mm"] for r in ALL])
    ctip = _arr("step_cath_tip_pos_mm", [r["cath_tip_pos_mm"] for r in ALL])
    gd_arr = _arr("step_goal_distance_mm", [r["goal_distance_mm"] for r in ALL])
    gap_arr = _arr("step_min_gap_mm", [(r["safety"] or {}).get("min_surface_gap")
                                       if (r["safety"] or {}).get("min_surface_gap") is not None
                                       else np.nan for r in ALL])

    fig = plt.figure(figsize=(11, 9))
    ax = fig.add_subplot(111, projection="3d")
    for b in B:
        p = np.asarray(b["coordinates"], float)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color="0.78", lw=0.5, alpha=0.8)
    ax.plot(ref[:, 0], ref[:, 1], ref[:, 2], color="tab:green", lw=2.0,
            label="reference (branch_131, 99.704 mm)")
    ax.plot(tip[m0, 0], tip[m0, 1], tip[m0, 2], color="tab:red", lw=1.6, label="wire tip")
    ax.plot(ctip[m0, 0], ctip[m0, 1], ctip[m0, 2], color="tab:blue", lw=1.4,
            label="catheter tip")
    for j in junctions:
        q = np.asarray(j["point_mm"], float)
        ax.scatter([q[0]], [q[1]], [q[2]], marker="o", s=40, color="k")
        ax.text(q[0], q[1], q[2], j["name"], fontsize=8)
    ax.scatter([goal[0]], [goal[1]], [goal[2]], marker="*", s=220, color="tab:orange",
               label="frozen goal")
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout(); fig.savefig(OUT / "trajectory3d.png", dpi=150); plt.close(fig)

    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(111, projection="3d")
    for b in B:
        p = np.asarray(b["coordinates"], float)
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color="0.86", lw=0.6)
    ax.plot(ref[:, 0], ref[:, 1], ref[:, 2], color="tab:green", lw=2.2, label="reference")
    ax.plot(tip[m0, 0], tip[m0, 1], tip[m0, 2], color="tab:red", lw=2.0, label="wire tip")
    ax.plot(ctip[m0, 0], ctip[m0, 1], ctip[m0, 2], color="tab:blue", lw=1.8,
            label="catheter tip")
    ax.scatter([tip[m0][0, 0]], [tip[m0][0, 1]], [tip[m0][0, 2]], marker="s", s=50,
               color="tab:purple", label="start")
    ax.scatter([tip[m0][-1, 0]], [tip[m0][-1, 1]], [tip[m0][-1, 2]], marker="X", s=80,
               color="tab:red", label="final wire tip")
    ax.scatter([goal[0]], [goal[1]], [goal[2]], marker="*", s=220, color="tab:orange",
               label="frozen goal")
    ax.set_xlim(70, 92); ax.set_ylim(104, 132); ax.set_zlim(28, 52)
    ax.set_xlabel("x (mm)"); ax.set_ylabel("y (mm)"); ax.set_zlabel("z (mm)")
    ax.view_init(elev=22, azim=-58); ax.legend(loc="upper left", fontsize=9)
    fig.tight_layout(); fig.savefig(OUT / "trajectory3d_zoom.png", dpi=160); plt.close(fig)

    # ================= 图 2：进度 =================
    fig, axes = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    axes[0].plot(st[m0], arc_arr[m0], label="wire arc")
    axes[0].plot(st[m0], carc_arr[m0], label="catheter arc")
    for j in junctions:
        axes[0].axhline(j["arc_on_reference_mm"], color="0.7", ls=":", lw=0.8)
    axes[0].set_ylabel("arc (mm)"); axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)
    lat = np.array([r["lateral_mm"] for r in ALL])
    axes[1].plot(st[m0], lat[m0], color="tab:orange", label="lateral")
    axes[1].axhline(1.0, color="r", ls="--", lw=1, label="1.0 mm (arrival limit)")
    axes[1].set_ylabel("lateral (mm)"); axes[1].legend(fontsize=8); axes[1].grid(alpha=0.3)
    axes[2].plot(st[m0], gd_arr[m0], color="tab:red")
    axes[2].axhline(2.0, color="k", ls="--", lw=1, label="2 mm arrival radius")
    axes[2].set_ylabel("distance to goal (mm)"); axes[2].legend(fontsize=8)
    axes[2].grid(alpha=0.3)
    expo = np.array([r["exposure_material_mm"] for r in ALL])
    axes[3].plot(st[m0], expo[m0], color="tab:blue", label="material exposure")
    axes[3].axhline(10.0, color="0.5", ls="--", lw=1, label="endgame follow threshold")
    axes[3].set_ylabel("exposure (mm)"); axes[3].set_xlabel("env step")
    axes[3].legend(fontsize=8); axes[3].grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(OUT / "progress.png", dpi=150); plt.close(fig)

    # ================= 图 3：全子步安全 =================
    if rows:
        sg = np.array([r["gap"] if r["gap"] is not None else np.nan for r in rows])
        sc = np.array([r["capsule"] if r["capsule"] is not None else np.nan for r in rows])
        fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
        axes[0].plot(sg, color="tab:green", lw=0.8)
        axes[0].axhline(0.0, color="k", lw=0.8)
        axes[0].axhline(-TOL, color="r", ls="--", lw=1, label=f"-{TOL} mm tolerance")
        neg = np.flatnonzero(sg < 0)
        if len(neg):
            axes[0].scatter(neg, sg[neg], s=8, color="red", zorder=3,
                            label=f"negative ({len(neg)})")
        axes[0].set_ylabel("min sphere-wall gap (mm)")
        axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)
        axes[1].plot(sc, color="tab:purple", lw=0.8, label="capsule-bound min gap")
        axes[1].axhline(0.0, color="k", lw=0.8)
        axes[1].axhline(-TOL, color="r", ls="--", lw=1)
        axes[1].set_ylabel("capsule bound (mm)"); axes[1].set_xlabel("substep")
        axes[1].legend(fontsize=8); axes[1].grid(alpha=0.3)
        fig.tight_layout(); fig.savefig(OUT / "safety_substeps.png", dpi=150); plt.close(fig)

    # ================= 图 4：关键构型 =================
    keys = [k for k in z.files if k.endswith("_coll")]
    keys.sort(key=lambda k: str(k))
    picks = keys[:6] if len(keys) <= 6 else [
        keys[int(round(i))] for i in np.linspace(0, len(keys) - 1, 6)]
    fig = plt.figure(figsize=(14, 8))
    for m, k in enumerate(picks):
        base = k[:-len("_coll")]
        coll = z[k]; ids = z[base + "_ids"]; act = z[base + "_active"]
        xpl = z[base + "_xpl"]
        ax = fig.add_subplot(2, 3, m + 1, projection="3d")
        for b in B:
            p = np.asarray(b["coordinates"], float)
            ax.plot(p[:, 0], p[:, 1], p[:, 2], color="0.87", lw=0.4)
        ax.plot(ref[:, 0], ref[:, 1], ref[:, 2], color="tab:green", lw=1.6, alpha=0.85)
        # simplified_sphere_line_v1：碰撞链是一条按材料坐标分配半径的链
        # （半径 0.25 = 导管覆盖段，0.1015 = 裸露导丝段），另有一个独立导管尖球。
        for dev, col, nm in ((0, "tab:red", "wire"), (1, "tab:blue", "catheter tip")):
            sel = act & (ids == dev)
            if not np.any(sel):
                continue
            o = np.argsort(xpl[sel])
            q = coll[sel][o]
            r = z[base + "_radii"][sel][o]
            if dev == 0:
                fat = r > 0.20
                ax.plot(q[~fat, 0], q[~fat, 1], q[~fat, 2], color=col, lw=2.0,
                        label="wire (bare)")
                if np.any(fat):
                    ax.plot(q[fat, 0], q[fat, 1], q[fat, 2], color="tab:blue", lw=2.8,
                            label="catheter-covered segment")
            else:
                ax.scatter(q[:, 0], q[:, 1], q[:, 2], color=col, s=30, label=nm)
        ax.scatter([goal[0]], [goal[1]], [goal[2]], marker="*", s=140, color="tab:orange")
        ax.set_xlim(72, 92); ax.set_ylim(104, 132); ax.set_zlim(28, 52)
        ax.set_xlabel("x", fontsize=7); ax.set_ylabel("y", fontsize=7)
        ax.set_zlabel("z", fontsize=7); ax.tick_params(labelsize=6)
        ax.set_title(base.replace("cp_", ""), fontsize=9)
        ax.view_init(elev=20, azim=-58)
        if m == 0:
            ax.legend(fontsize=7, loc="upper left")
    fig.tight_layout(); fig.savefig(OUT / "configurations.png", dpi=150); plt.close(fig)

    # ================= 图 5：末段力学 =================
    tail = [m for m in mech if m["arc_mm"] >= 78.0 and m["arc_gain_mm"] is not None]
    if tail:
        ts = [m["step"] for m in tail]
        fig, axes = plt.subplots(4, 1, figsize=(11, 12), sharex=True)
        axes[0].plot(ts, [m["material_feed_mm"] for m in tail], label="material feed / step")
        axes[0].plot(ts, [m["arc_gain_mm"] for m in tail], label="distal arc gain / step")
        axes[0].axhline(0.0, color="k", lw=0.8)
        axes[0].set_ylabel("mm / step"); axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)
        axes[1].plot(ts, [m["efficiency"] if m["efficiency"] is not None else np.nan
                          for m in tail], color="tab:orange")
        axes[1].axhline(1.0, color="0.5", ls=":", lw=1)
        axes[1].axhline(0.0, color="k", lw=0.8)
        axes[1].set_ylabel("arc gain / material feed"); axes[1].grid(alpha=0.3)
        axes[2].plot(ts, [m["free_arc_minus_rest_mm"] if m["free_arc_minus_rest_mm"]
                          is not None else np.nan for m in tail],
                     label="free-segment arc − rest (axial strain)")
        axes[2].plot(ts, [m["free_arc_over_chord"] if m["free_arc_over_chord"]
                          is not None else np.nan for m in tail],
                     label="free-segment arc / chord")
        axes[2].set_ylabel("free segment"); axes[2].legend(fontsize=8); axes[2].grid(alpha=0.3)
        axes[3].plot(ts, [m["exposure_material_mm"] for m in tail], label="exposure")
        axes[3].plot(ts, [m["min_gap_mm"] if m["min_gap_mm"] is not None else np.nan
                          for m in tail], label="min gap")
        axes[3].set_ylabel("mm"); axes[3].set_xlabel("env step")
        axes[3].legend(fontsize=8); axes[3].grid(alpha=0.3)
        fig.tight_layout(); fig.savefig(OUT / "endgame_mechanics.png", dpi=150)
        plt.close(fig)

    # ================= 图 6：恢复时间线 =================
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(st[m0], arc_arr[m0], color="tab:red", lw=1.4, label="wire arc")
    ego_steps = [m["step"] for m in mech if str(m["mode"]).startswith("ego")]
    if ego_steps:
        ax.scatter(ego_steps, [arc_arr[np.flatnonzero(st == s)[0]] for s in ego_steps],
                   s=10, color="tab:blue", label="endgame protocol steps")
    stalls = [e.get("s_w") for e in (S.get("stall_events") or []) if "s_w" in e]
    for s0 in stalls:
        ax.axhline(float(s0), color="0.6", ls=":", lw=0.8)
    ax.axhline(97.7042, color="tab:green", ls="--", lw=1, label="arrival arc threshold")
    ax.set_xlabel("env step"); ax.set_ylabel("arc (mm)")
    ax.legend(fontsize=8); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(OUT / "recovery_timeline.png", dpi=150); plt.close(fig)

    # ---------------- 文本摘要 ----------------
    L = []
    L.append(f"# 运行数值摘要（{RUN.name}）\n")
    L.append(f"- 数据来源: {src}")
    L.append(f"- 到达: {arrival['arrived']}  停止原因: {arrival['stop_reason']}")
    L.append(f"- 最大安全进度（全程安全的环境步）: {S.get('max_safe_arc_mm')} mm")
    L.append(f"- 含失败子步的最大进度: "
             f"{S.get('max_arc_including_failing_substeps_mm')} mm / "
             f"{arrival['reference_length_mm']:.4f} mm")
    L.append(f"- 最终弧长: {arrival['final_arc_mm']} mm, 最终目标距离: "
             f"{arrival['final_goal_distance_mm']} mm, 剩余路径: "
             f"{arrival['remaining_path_mm']:.3f} mm")
    L.append(f"- 最终象限: {arrival['final_branch']}")
    L.append(f"- 全子步: n={safety.get('n_substeps')}, min_gap={safety.get('min_gap_mm')} mm, "
             f"负间隙子步={safety.get('n_gap_negative')}, "
             f"低于 -{TOL} 的子步={safety.get('n_gap_below_minus_tol')}, "
             f"连续界检查 {safety.get('n_capsule_checked')} 子步，"
             f"触发精化 {safety.get('n_refined')} 次（通过 "
             f"{safety.get('n_refined_pass')}，失败 {safety.get('n_refined_fail')}）")
    sf = S.get("sign_fix") or {}
    L.append(f"- 符号修复审计: 调用 {sf.get('n_calls')} 次 / 点 {sf.get('n_points')}，"
             f"面 {sf.get('n_face')} 棱 {sf.get('n_edge')} 顶点 {sf.get('n_vertex')} "
             f"退化 {sf.get('n_degenerate')}；射线复核 {sf.get('n_ray_checked')} 次"
             f"（内 {sf.get('n_ray_inside')} / 外 {sf.get('n_ray_outside')} / "
             f"不可判 {sf.get('n_ray_undecided')}）；相对面法向翻转 "
             f"{sf.get('n_flipped_vs_face_normal')} 次；歧义 {sf.get('n_ambiguous')}；"
             f"耗时 {sf.get('elapsed_s')} s")
    if S.get("unsafe_env_steps"):
        L.append(f"- 非安全环境步: {S.get('unsafe_env_steps')}")
    L.append(f"- 动作累计: 导丝前推 {trans_pos:.2f} mm / 回撤 {trans_neg:.2f} mm；"
             f"导管前推 {cath_pos:.2f} mm / 回撤 {cath_neg:.2f} mm；滚转 {roll_abs:.2f} rad")
    for j in jrep:
        fc = j.get("first_projection_cross")
        se = j.get("sustained_entry")
        L.append(f"- {j['name']}: 首次投影跨越="
                 f"{None if not fc else (fc['step'], round(fc['arc_mm'], 2), round(fc['lateral_mm'], 3), fc.get('nearest'))}"
                 f"；持续进入="
                 f"{None if not se else (se['step'], round(se['arc_mm'], 2), round(se['lateral_mm'], 3))}")
    L.append(f"- 拓扑最近分支序列: {[(r['branch'], r['step0'], r['step1'], round(r['s1'], 2)) for r in (S.get('topology_route') or [])]}")
    L.append(f"- LCP: {S.get('lcp_solver')}")
    eg = out["endgame"]
    L.append(f"- 末段协议: cycles={eg['cycles']}, cath_hold={eg['cath_hold_steps']}, "
             f"cath_follow={eg['cath_follow_steps']}")
    for e in (eg["events"] or []):
        L.append(f"  - {e}")
    (RUN / "analysis_summary.md").write_text("\n".join(L), encoding="utf-8")
    print("\n".join(L))
    print("\nfigures ->", OUT)


if __name__ == "__main__":
    main()
