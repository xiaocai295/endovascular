"""JX 运行分析：真实记录 → 表格 / 图件 / 对照 JSON（不修改任何运行产物）。"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RUNS = HERE / "runs"
FIGS = HERE / "figures"
MP = HERE.parent / "multi_path_long_range_validation_v1"
sys.path.insert(0, str(MP))
sys.path.insert(0, str(HERE.parent / "brain_first_bifurcation_navigation/candidate_env"))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

TOL = 0.02


def load_run(name: str):
    p = RUNS / name / "progress.json"
    if not p.exists():
        return None
    navp = RUNS / name / "run_nav.json"
    if navp.exists():
        nav = json.loads(navp.read_text())
        recs = [r for r in nav.get("records", []) if r["step"] >= 0]
    else:
        nav = None
        recs = [r for r in json.loads(p.read_text()).get("records", [])
                if r["step"] >= 0]
    return {"name": name, "dir": RUNS / name,
            "progress": json.loads(p.read_text()), "records": recs,
            "summary": (json.loads((RUNS / name / "jx_summary.json").read_text())
                        if (RUNS / name / "jx_summary.json").exists() else None),
            "nav": nav,
            "meta": (json.loads((RUNS / name / "jx_meta.json").read_text())
                     if (RUNS / name / "jx_meta.json").exists() else None)}


def series(run):
    rows = []
    for r in run["records"]:
        jx = r.get("jx") or {}
        ent = (jx.get("entry") or {}).get("J1", {}).get("proj", {}) or {}
        ctl = r.get("controller") or {}
        rows.append({
            "step": r["step"], "mode": r["mode"],
            "phase": jx.get("script_phase") or r["mode"],
            "arc": r["arc_mm"], "carc": r["cath_arc_mm"],
            "lateral": r["lateral_mm"],
            "xw": r["xtips_mm"][0], "xc": r["xtips_mm"][1],
            "expo": r["exposure_material_mm"],
            "d155": (ent.get("b155") or {}).get("depth_mm"),
            "d156": (ent.get("b156") or {}).get("depth_mm"),
            "i155": (ent.get("b155") or {}).get("inside"),
            "i156": (ent.get("b156") or {}).get("inside"),
            "hook_deg": jx.get("tip_turn_vs_axis_deg"),
            "hook_err": jx.get("hook_angle_vs_desired_rad"),
            "cath_axis_d": jx.get("wire_tip_to_cath_axis_mm"),
            "tip_pair": jx.get("tip_pair_distance_mm"),
            "roll_err": ctl.get("roll_error_rad"),
            "req": jx.get("requested_action"),
            "exe": jx.get("executed_action_last_substep"),
            "mod": jx.get("action_modified_by_sim"),
            "gap": (r.get("safety") or {}).get("min_surface_gap"),
            "ok": (r.get("safety") or {}).get("ok"),
            "free_valid": (r.get("free_segment") or {}).get("valid"),
            "free_turn": (r.get("free_segment") or {}).get("free_turn_total_deg"),
            "tip": r["tip_pos_mm"], "ctip": r["cath_tip_pos_mm"],
            "wall": r.get("step_wall_s"),
        })
    return rows


def phase_table(rows, prefix):
    out = []
    cur = None
    for r in rows:
        if r["step"] < prefix:
            continue
        if cur is None or cur["phase"] != r["phase"]:
            cur = {"phase": r["phase"], "step0": r["step"], "step1": r["step"],
                   "n": 0, "arc0": r["arc"], "arc1": r["arc"],
                   "carc0": r["carc"], "carc1": r["carc"],
                   "expo0": r["expo"], "expo1": r["expo"],
                   "xw0": r["xw"], "xw1": r["xw"],
                   "d155_max": 0.0, "d156_max": 0.0, "d155_end": None, "d156_end": None,
                   "hook0": r["hook_err"], "hook1": r["hook_err"],
                   "roll0": r["roll_err"], "roll1": r["roll_err"],
                   "tip0": r["tip"], "gap_min": None, "free_valid_end": r["free_valid"]}
            out.append(cur)
        cur["step1"] = r["step"]
        cur["n"] += 1
        cur["arc1"], cur["expo1"], cur["xw1"] = r["arc"], r["expo"], r["xw"]
        cur["carc1"] = r["carc"]
        cur["d155_max"] = max(cur["d155_max"], r["d155"] or 0.0)
        cur["d156_max"] = max(cur["d156_max"], r["d156"] or 0.0)
        cur["d155_end"], cur["d156_end"] = r["d155"], r["d156"]
        cur["hook1"], cur["roll1"] = r["hook_err"], r["roll_err"]
        cur["free_valid_end"] = r["free_valid"]
        g = r["gap"]
        cur["gap_min"] = g if cur["gap_min"] is None else min(cur["gap_min"], g)
        cur["tip1"] = r["tip"]
    for c in out:
        c["d_arc"] = c["arc1"] - c["arc0"]
        c["d_carc"] = c["carc1"] - c["carc0"]
        c["d_expo"] = c["expo1"] - c["expo0"]
        c["d_xw"] = c["xw1"] - c["xw0"]
        # 材料松弛 = 材料进给 − 尖端沿参考路径推进；>0 表示梁被压缩/屈曲
        c["d_slack"] = c["d_xw"] - c["d_arc"]
        c["d_roll_err"] = (None if c["roll0"] is None or c["roll1"] is None
                           else c["roll1"] - c["roll0"])
        c["d_hook_err"] = (None if c["hook0"] is None or c["hook1"] is None
                           else c["hook1"] - c["hook0"])
        c["tip_move"] = float(np.linalg.norm(np.asarray(c["tip1"], float)
                                             - np.asarray(c["tip0"], float)))
        c.pop("tip0", None)
        c.pop("tip1", None)
    return out


def safety_stats(run):
    p = run["dir"] / "safety_trace.csv"
    if not p.exists():
        return {}
    gaps, caps, ok, refn, reff = [], [], [], 0, 0
    with open(p, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            try:
                if r["min_surface_gap"] not in ("", "None", "nan"):
                    gaps.append(float(r["min_surface_gap"]))
                if r["capsule_min_gap"] not in ("", "None", "nan"):
                    caps.append(float(r["capsule_min_gap"]))
            except ValueError:
                pass
            ok.append(r["ok"] == "True")
            if r["refined_pass"] in ("True", "False"):
                refn += 1
                if r["refined_pass"] == "True":
                    reff += 1
    return {"n_substeps": len(ok), "all_ok": bool(all(ok)),
            "min_gap_mm": float(min(gaps)) if gaps else None,
            "n_below_tol": int(sum(1 for g in gaps if g < -TOL)),
            "n_negative": int(sum(1 for g in gaps if g < 0)),
            "capsule_min_gap_mm": float(min(caps)) if caps else None,
            "n_refined": refn, "n_refined_pass": reff}


def fig_timeseries(data):
    if not data:
        return
    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=False)
    for name, run in data.items():
        rows = run["rows"]
        pre = (run.get("meta") or {}).get("prefix_steps", 0)
        x = [r["step"] - pre for r in rows]
        axes[0].plot(x, [r["arc"] for r in rows], label=f"{name} arc")
        axes[0].plot(x, [r["carc"] for r in rows], "--", alpha=0.6,
                     label=f"{name} cath arc")
        axes[1].plot(x, [r["expo"] for r in rows], label=f"{name} exposure")
        axes[1].axhline(0, color="k", lw=0.5)
        axes[2].plot(x, [r["d155"] for r in rows], label=f"{name} d(b155)")
        axes[2].plot(x, [r["d156"] for r in rows], label=f"{name} d(b156)")
        axes[2].axhline(0.5, color="gray", lw=0.5, ls=":")
    axes[0].set_ylabel("reference arc (mm)")
    axes[1].set_ylabel("material exposure (mm)")
    axes[2].set_ylabel("J1 local depth (mm)")
    axes[2].set_xlabel("step - prefix")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7, ncol=2)
    fig.suptitle("JX: arc / exposure / J1 branch depth")
    fig.tight_layout()
    fig.savefig(FIGS / "fig_timeseries.png", dpi=150)
    plt.close(fig)


def fig_roll(data):
    runs = [(n, r) for n, r in data.items() if n.startswith("e1")]
    if not runs:
        return
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True)
    for name, run in runs:
        rows = run["rows"]
        pre = (run.get("meta") or {}).get("prefix_steps", 0)
        x = [r["step"] - pre for r in rows]
        axes[0].plot(x, [r["roll_err"] for r in rows], "o-", ms=3,
                     label=f"{name} roll_error (rad)")
        axes[1].plot(x, [r["hook_err"] for r in rows], "s-", ms=3,
                     label=f"{name} J-tip angle vs desired (rad)")
    for ax in axes:
        ax.axvline(0, color="k", lw=0.5)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    axes[0].set_ylabel("8/5 mm chord roll error")
    axes[1].set_ylabel("J-tip chord angle")
    axes[1].set_xlabel("step - prefix")
    fig.suptitle("E1: base roll -> distal response")
    fig.tight_layout()
    fig.savefig(FIGS / "fig_roll_response.png", dpi=150)
    plt.close(fig)


def fig_traj3d(data):
    if not data:
        return
    try:
        from reference_path import BranchSet
        task = json.loads((HERE / "tasks/task_A_branch_137.json").read_text())
        bs = BranchSet(task["branch_set"])
    except Exception as exc:
        print("3D 图跳过:", exc)
        return
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(111, projection="3d")
    for nm in ["brain_branch_1", "brain_branch_155", "brain_branch_156"]:
        if nm in bs.lines:
            P = np.asarray(bs.lines[nm].points, float)
            ax.plot(P[:, 0], P[:, 1], P[:, 2], color="0.6", lw=1.2)
            ax.text(P[len(P) // 2, 0], P[len(P) // 2, 1], P[len(P) // 2, 2],
                    nm.replace("brain_branch_", "b"), fontsize=7)
    for name, run in data.items():
        P = np.asarray([r["tip"] for r in run["rows"]], float)
        P = P[np.asarray([r["step"] for r in run["rows"]]) >= 100]
        if len(P):
            ax.plot(P[:, 0], P[:, 1], P[:, 2], label=name, lw=1.5)
    ax.legend(fontsize=7)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_zlabel("z (mm)")
    ax.set_title("JX: wire tip path near J1")
    fig.tight_layout()
    fig.savefig(FIGS / "fig_traj3d.png", dpi=150)
    plt.close(fig)


def fig_safety(data):
    fig, ax = plt.subplots(figsize=(10, 4))
    for name, run in data.items():
        p = run["dir"] / "safety_trace.csv"
        if not p.exists():
            continue
        gaps = []
        with open(p, newline="", encoding="utf-8") as fh:
            for r in csv.DictReader(fh):
                v = r["min_surface_gap"]
                if v not in ("", "None", "nan"):
                    gaps.append(float(v))
        ax.plot(np.arange(len(gaps)), gaps, lw=0.8, label=name)
    ax.axhline(-TOL, color="r", ls="--", lw=0.8, label="-0.02 mm tol")
    ax.set_yscale("symlog", linthresh=1e-3)
    ax.set_xlabel("substep")
    ax.set_ylabel("min surface gap (mm)")
    ax.legend(fontsize=7)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(FIGS / "fig_safety.png", dpi=150)
    plt.close(fig)


def main(names):
    FIGS.mkdir(exist_ok=True)
    data = {}
    for n in names:
        run = load_run(n)
        if run is None:
            print("missing run", n)
            continue
        run["rows"] = series(run)
        run["safety"] = safety_stats(run)
        pre = (run.get("meta") or {}).get("prefix_steps", 0)
        run["phases"] = phase_table(run["rows"], pre)
        data[n] = run
    out = {}
    for n, run in data.items():
        out[n] = {"meta": run.get("meta"), "summary": run.get("summary"),
                  "safety": run["safety"], "phases": run["phases"],
                  "stop_reason": (run.get("nav") or {}).get("summary", {}).get("stop_reason")
                  if run.get("nav") else run["progress"].get("stop_reason"),
                  "n_env_steps": len(run["rows"])}
    (HERE / "analysis_jx.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    fig_timeseries(data)
    fig_roll(data)
    fig_traj3d(data)
    fig_safety(data)
    for n, v in out.items():
        print(f"== {n} steps={v['n_env_steps']} stop={v['stop_reason']} "
              f"safety={v['safety'].get('min_gap_mm')} "
              f"below_tol={v['safety'].get('n_below_tol')}")
        for ph in v["phases"]:
            if ph["phase"] in ("push", "roll_probe"):
                continue
            print(f"   {ph['phase']:<24s} n={ph['n']:2d} d_arc={ph['d_arc']:+6.3f} "
                  f"d_expo={ph['d_expo']:+6.2f} d155max={ph['d155_max']:.2f} "
                  f"d156max={ph['d156_max']:.2f} hook {ph['hook0']}->{ph['hook1']}")


if __name__ == "__main__":
    main(sys.argv[1:])
