"""多路径长程导航统一对照与逐条分析（只读 run_nav.json / safety_trace.csv）。

用法: python analyze_runs.py [--with-baseline]
输出:
- comparison.json / comparison_table.md  统一对照表（含历史 v5 branch_131 基线）
- figures/<task>_progress.png   弧长/目标距离/横向偏差随步数
- figures/<task>_safety.png     全子步最小净空
- figures/<task>_trajectory.png 3D 参考路径 + 导丝/导管尖端轨迹
- figures/<task>_eta.png        逐 step 推进效率 eta_w
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
DIAG = HERE.parent
ENDO = HERE.parents[1]
TOL = 0.02

RUNS = {
    "A_branch_137": {"dir": HERE / "runs/A_branch_137", "role": "A",
                     "note": "90–120 mm 普通长程，远端拓扑 b156→b153→b137"},
    "B_branch_37": {"dir": HERE / "runs/B_branch_37", "role": "B",
                    "note": "90–130 mm 复杂长程，7 个分叉，含 49→51 历史困难分叉"},
    "C_branch_75": {"dir": HERE / "runs/C_branch_75", "role": "C",
                    "note": "90–130 mm 高曲率长程（kappa_p95=1.33）"},
    "A2_branch_137_guard": {"dir": HERE / "runs/A2_branch_137_guard", "role": "A2",
                            "note": "A 的修正后复跑（连续投影归属 + 有限重试预算）"},
    "BASELINE_v5_branch_131": {
        "dir": DIAG / "long_range_dual_nav_v5/run_goal", "role": "baseline",
        "note": "v5 历史成功基线（goal_reached）"},
}


def load_run(d: Path):
    p = d / "run_nav.json"
    partial = False
    if not p.exists():
        p = d / "run_nav_partial.json"
        partial = True
    if not p.exists():
        return None
    data = json.loads(p.read_text())
    if partial:
        s = data
        summary = {
            "task_id": s["task_id"], "route_declared": s.get("route"),
            "stop_reason": s["stop_reason"], "arrived": False,
            "n_env_steps": s["n_env_steps"], "n_substeps": s["n_substeps"],
            "max_safe_arc_mm": s.get("max_safe_arc_mm"),
            "final_arc_mm": s.get("final_arc_mm"),
            "final_goal_distance_mm": s.get("final_goal_distance_mm"),
            "preflight": {"reference_path_length_mm": s.get("length_mm")},
            "timing": {}, "resources": s.get("health_last"),
            "safety_layer": {},
            "junctions": [],
            "partial": True,
            "archive_limitations": s.get("archive_limitations"),
        }
        data = {"summary": summary, "records": s["records"]}
    s = data["summary"]
    recs = [r for r in data["records"] if int(r.get("step", -1)) >= 0]
    st = d / "safety_trace.csv"
    rows = []
    if st.exists():
        with open(st, newline="", encoding="utf-8") as fh:
            for r in csv.DictReader(fh):
                def f(k):
                    v = r.get(k)
                    try:
                        return float(v) if v not in (None, "", "None") else None
                    except ValueError:
                        return None
                rows.append({"gap": f("min_surface_gap"),
                             "cap": f("capsule_min_gap"),
                             "ok": r.get("ok") == "True",
                             "reason": r.get("reason") or "",
                             "samples": f("capsule_samples"),
                             "budget": f("capsule_budget")})
    return {"summary": s, "records": recs, "safety": rows, "dir": d}


def eta_stats(recs):
    mat = np.array([r["material_mm"] for r in recs], float)
    arc = np.array([r["arc_mm"] for r in recs], float)
    du = np.diff(mat, prepend=np.nan)
    ds = np.diff(arc, prepend=np.nan)
    fwd = du > 0.02
    eta = np.where(fwd, ds / np.where(fwd, du, np.nan), np.nan)
    e = eta[np.isfinite(eta)]
    low = int(np.sum(np.isfinite(eta) & (eta < 0.30)))
    return {"n_fwd": int(fwd.sum()),
            "eta_median": float(np.median(e)) if len(e) else None,
            "eta_p25": float(np.percentile(e, 25)) if len(e) else None,
            "eta_p75": float(np.percentile(e, 75)) if len(e) else None,
            "n_eta_below_0p3": low,
            "frac_eta_below_0p3": (float(low / max(int(np.isfinite(eta).sum()), 1)))}


def junction_summary(s):
    out = []
    for j in s.get("junctions") or []:
        se = j.get("sustained_entry")
        out.append({"name": j["name"], "arc": j["junction_arc_mm"],
                    "target": j["target"], "sibling": j["sibling"],
                    "first_cross": (j.get("first_projection_cross") or {}).get("arc_mm"),
                    "sustained": bool(se is not None),
                    "sustained_arc": (se or {}).get("arc_mm"),
                    "hold_steps": j.get("target_hold_steps"),
                    "left_target_after": j.get("left_target_after")})
    return out


def baseline_route():
    spec = DIAG / "long_range_dual_nav_v1/path_spec.json"
    if spec.exists():
        return json.loads(spec.read_text())["task"]["route"]
    return None


def summarize(name, cfg, run):
    s = run["summary"]
    recs = run["records"]
    L = float(s.get("preflight", {}).get("reference_path_length_mm")
              or (recs[-1].get("arc_mm") if recs else 0.0))
    gaps = [x["gap"] for x in run["safety"] if x["gap"] is not None]
    caps = [x["cap"] for x in run["safety"] if x["cap"] is not None]
    refined_pass = [x for x in run["safety"] if x.get("ok")]
    arrival = s.get("arrival") or {}
    juncs = junction_summary(s)
    t = s.get("timing") or {}
    st = (t.get("step_wall_s") or {})
    return {
        "run": name, "role": cfg["role"], "note": cfg["note"],
        "task_id": s.get("task_id"),
        "route": s.get("route_declared") or (baseline_route()
                                             if cfg["role"] == "baseline" else None),
        "length_mm": L,
        "stop_reason": s.get("stop_reason"),
        "arrived": bool(s.get("arrived")),
        "partial": bool(s.get("partial")),
        "n_env_steps": int(s.get("n_env_steps") or len(recs)),
        "n_substeps": int(s.get("n_substeps") or len(run["safety"])),
        "max_safe_arc_mm": s.get("max_safe_arc_mm"),
        "max_safe_frac": (float(s["max_safe_arc_mm"]) / L
                          if s.get("max_safe_arc_mm") and L else None),
        "final_arc_mm": s.get("final_arc_mm"),
        "final_goal_distance_mm": s.get("final_goal_distance_mm"),
        "final_lateral_mm": (recs[-1].get("lateral_mm") if recs else None),
        "final_branch": ((recs[-1].get("branch") or {}).get("nearest") if recs else None),
        "arrival": arrival,
        "junctions": juncs,
        "n_junctions_passed": int(sum(1 for j in juncs if j["sustained"])),
        "n_junctions": len(juncs),
        "safety": {
            "min_gap_mm": float(min(gaps)) if gaps else None,
            "n_negative": int(sum(1 for g in gaps if g < 0)),
            "n_below_tol": int(sum(1 for g in gaps if g < -TOL)),
            "min_capsule_gap_mm": float(min(caps)) if caps else None,
            "n_refinement_failed": s.get("n_refinement_failed_substeps"),
            "budget_aborts": int(sum(1 for x in run["safety"]
                                     if x.get("reason") == "capsule_sample_budget_exceeded")),
            "n_outside_wall": int(sum(int(r.get("safety", {}).get("n_outside_wall") or 0)
                                      for r in recs)),
        },
        "timing": {"run_s": t.get("run_s"), "mean_step_s": st.get("mean"),
                   "p95_step_s": st.get("p95"), "max_step_s": st.get("max")},
        "resources": s.get("resources"),
        "stalls": len(s.get("stall_events") or []),
        "ego_cycles": s.get("endgame_cycles"),
        "eta": eta_stats(recs),
        "peak_samples": (s.get("safety_layer", {}).get("capsule_budget_audit") or {}
                         ).get("peak_capsule_samples"),
        "control_modes": {},
    }


def reference_points(run_dir: Path):
    """从任务副本（新运行）或 v5 path_spec（历史基线）取参考路径点。"""
    tu = run_dir / "task_used.json"
    rel, units = None, None
    if tu.exists():
        t = json.loads(tu.read_text())
        rel = t["reference_path"]["file"]
        units = t["reference_path"].get("units")
    else:
        spec = DIAG / "long_range_dual_nav_v1/path_spec.json"
        if spec.exists():
            rel = json.loads(spec.read_text())["reference_path"]["file"]
            units = "m"
    if rel is None:
        return None
    p = ENDO / rel
    if not p.exists():
        return None
    arr = np.load(p).astype(float)
    if str(units) == "m":
        arr = arr * 1000.0
    return arr


def fmt(v, nd=3):
    if v is None:
        return "—"
    if isinstance(v, bool):
        return "是" if v else "否"
    if isinstance(v, int):
        return str(v)
    try:
        if not np.isfinite(v):
            return "—"
    except Exception:
        return str(v)
    return f"{float(v):.{nd}f}"


def comparison_table(items):
    head = ["任务", "路径", "L(mm)", "停止原因", "到达", "步数/子步",
            "最大安全进度(mm)", "占比", "最终弧长", "目标距离", "横向",
            "分叉通过", "最小净空", "负间隙步", "<−0.02步", "精化失败",
            "预算中止", "均步耗时(s)", "墙钟(h)", "eta中位", "低效步"]
    rows = []
    for it in items:
        rows.append([
            it["task_id"] or it["run"], "->".join(
                (x or "").replace("brain_branch_", "b") for x in (it["route"] or [])),
            fmt(it["length_mm"], 2), it["stop_reason"], fmt(it["arrived"]),
            f'{it["n_env_steps"]}/{it["n_substeps"]}',
            fmt(it["max_safe_arc_mm"], 3), fmt(it["max_safe_frac"], 3),
            fmt(it["final_arc_mm"], 3), fmt(it["final_goal_distance_mm"], 3),
            fmt(it["final_lateral_mm"], 3),
            ("—" if it.get("partial") else
             f'{it["n_junctions_passed"]}/{it["n_junctions"]}'),
            fmt(it["safety"]["min_gap_mm"], 4), str(it["safety"]["n_negative"]),
            str(it["safety"]["n_below_tol"]),
            fmt(it["safety"]["n_refinement_failed"]),
            str(it["safety"]["budget_aborts"]),
            fmt(it["timing"]["mean_step_s"], 1),
            fmt((it["timing"]["run_s"] or 0) / 3600.0, 2),
            fmt(it["eta"]["eta_median"], 3), str(it["eta"]["n_eta_below_0p3"]),
        ])
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in rows:
        lines.append("| " + " | ".join(r) + " |")
    return "\n".join(lines)


def figures(name, run, outdir: Path):
    recs = run["records"]
    if not recs:
        return
    outdir.mkdir(parents=True, exist_ok=True)
    step = np.array([r["step"] for r in recs], int)
    arc = np.array([r["arc_mm"] for r in recs], float)
    gd = np.array([r["goal_distance_mm"] for r in recs], float)
    lat = np.array([r["lateral_mm"] for r in recs], float)
    carc = np.array([r["cath_arc_mm"] for r in recs], float)
    mat = np.array([r["material_mm"] for r in recs], float)
    cmat = np.array([r["cath_material_mm"] for r in recs], float)
    du = np.diff(mat, prepend=np.nan)
    ds = np.diff(arc, prepend=np.nan)
    fwd = du > 0.02
    eta = np.where(fwd, ds / np.where(fwd, du, np.nan), np.nan)

    fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
    ax[0].plot(step, arc, label="wire arc")
    ax[0].plot(step, carc, label="catheter arc")
    ax[0].set_ylabel("arc along reference (mm)")
    ax[0].legend()
    ax[1].plot(step, gd, color="tab:red")
    ax[1].set_ylabel("goal distance (mm)")
    ax[2].plot(step, lat, color="tab:green")
    ax[2].set_ylabel("lateral deviation (mm)")
    ax[2].set_xlabel("env step")
    fig.suptitle(name)
    fig.tight_layout()
    fig.savefig(outdir / f"{name}_progress.png", dpi=120)
    plt.close(fig)

    if run["safety"]:
        g = np.array([x["gap"] if x["gap"] is not None else np.nan
                      for x in run["safety"]], float)
        fig, ax = plt.subplots(figsize=(10, 3.2))
        ax.plot(g, lw=0.6)
        ax.axhline(-TOL, color="r", ls="--", lw=0.8, label="-0.02 mm")
        ax.axhline(0.0, color="k", ls=":", lw=0.6)
        ax.set_xlabel("substep")
        ax.set_ylabel("min surface gap (mm)")
        ax.set_title(f"{name}: all substeps")
        ax.legend()
        fig.tight_layout()
        fig.savefig(outdir / f"{name}_safety.png", dpi=120)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 3.2))
    ax.plot(step, eta, ".", ms=2)
    ax.axhline(0.30, color="r", ls="--", lw=0.8, label="eta=0.30")
    ax.set_ylim(-1, 2.2)
    ax.set_xlabel("env step")
    ax.set_ylabel("eta_w = ds/du")
    ax.set_title(f"{name}: forward-input efficiency")
    ax.legend()
    fig.tight_layout()
    fig.savefig(outdir / f"{name}_eta.png", dpi=120)
    plt.close(fig)

    tip = np.array([r["tip_pos_mm"] for r in recs], float)
    ctip = np.array([r["cath_tip_pos_mm"] for r in recs], float)
    ref = reference_points(run["dir"])
    if ref is None:
        return
    fig = plt.figure(figsize=(7, 6))
    ax = fig.add_subplot(111, projection="3d")
    ax.plot(ref[:, 0], ref[:, 1], ref[:, 2], color="0.6", lw=1.2, label="reference")
    ax.plot(tip[:, 0], tip[:, 1], tip[:, 2], color="tab:red", lw=1.4, label="wire tip")
    ax.plot(ctip[:, 0], ctip[:, 1], ctip[:, 2], color="tab:blue", lw=1.2,
            label="catheter tip")
    ax.scatter(*tip[0], color="k", s=18, label="start")
    g = ref[-1]
    ax.scatter(*g, color="tab:green", s=30, marker="*", label="goal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_zlabel("z (mm)")
    ax.set_title(name)
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(outdir / f"{name}_trajectory.png", dpi=120)
    plt.close(fig)


def main():
    items, raw = [], {}
    for name, cfg in RUNS.items():
        run = load_run(cfg["dir"])
        if run is None:
            print(f"[skip] {name}: 未完成（无 run_nav.json）")
            continue
        it = summarize(name, cfg, run)
        items.append(it)
        raw[name] = it
        figures(name, run, HERE / "figures")
        print(f"[ok] {name}: {it['stop_reason']} arc={it['final_arc_mm']} "
              f"arrived={it['arrived']}")
    (HERE / "comparison.json").write_text(
        json.dumps(raw, ensure_ascii=False, indent=1), encoding="utf-8")
    tbl = comparison_table(items)
    (HERE / "comparison_table.md").write_text(
        "# 统一对照表（含历史 v5 branch_131 基线）\n\n" + tbl + "\n", encoding="utf-8")
    print("\n" + tbl)


if __name__ == "__main__":
    main()
