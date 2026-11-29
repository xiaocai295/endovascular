"""汇总 T1–T4 物理结果：可控性、实体间隙、接触、材料坐标、性能。

输入：results/{T1,T2,T3,T4}.json/.npz（run_baseline_case.py 输出）
输出：results/summary_metrics.json, results/summary_metrics.csv,
      results/phase_response.csv, results/fig_baseline.png
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
ENDO = BASE.parents[1]
OUT = BASE / "results"
sys.path.insert(0, str(BASE / "candidate_env"))

BRANCH1 = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"


def load_branch1():
    d = json.load(open(BRANCH1, encoding="utf-8"))
    for b in d["branches"]:
        if b["name"] == "brain_branch_1":
            return np.asarray(b["coordinates"], float)
    raise KeyError("brain_branch_1")


def arc_pos(P, C):
    """返回每个点沿中心线 C 的弧长投影与横向距离。"""
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(C, axis=0), axis=1))])
    # 细采样
    ss = np.arange(0.0, s[-1], 0.1)
    dense = np.stack([np.interp(ss, s, C[:, i]) for i in range(3)], axis=1)
    from scipy.spatial import cKDTree
    tr = cKDTree(dense)
    d, idx = tr.query(np.atleast_2d(P))
    return ss[idx], d


def device_tips(npz, lengths=(300.0, 300.0)):
    """从真实材料坐标/激活点推每台器械的远端位置（双器械必需）。"""
    coll = np.asarray(npz["coll"], dtype=float)
    ids = np.asarray(npz["ids"], dtype=int)
    act = np.asarray(npz["active"], dtype=bool)
    xpl = np.asarray(npz["xpl"], dtype=float)
    xt = np.asarray(npz["xtips"], dtype=float)
    F, N = coll.shape[0], coll.shape[1]
    n_dev = ids.shape[1] and int(ids.max()) + 1 if N else 1
    n_dev = max(n_dev, xt.shape[1], 1)
    tips = np.full((F, n_dev, 3), np.nan)
    for f in range(F):
        for j in range(n_dev):
            m = act[f] & (ids[f] == j)
            if not m.any():
                continue
            g = xpl[f] + (xt[f, j] - lengths[j])
            gm = np.where(m, g, -np.inf)
            tips[f, j] = coll[f][int(np.argmax(gm))]
    return tips


def per_phase(summary, records, C, tips=None):
    rows = []
    i = 1
    while i < len(records):
        ph = records[i]["phase"]
        j = i
        while j < len(records) and records[j]["phase"] == ph:
            j += 1
        rs = records[i:j]
        p0 = np.asarray(records[i - 1]["tip_pos"], float)
        p1 = np.asarray(records[j - 1]["tip_pos"], float)
        i0 = int(np.argmin(np.linalg.norm(C - p0[None, :], axis=1)))
        s0, _ = arc_pos(p0[None, :], C)
        s1, _ = arc_pos(p1[None, :], C)
        d = p1 - p0
        t = C[min(i0 + 1, len(C) - 1)] - C[max(i0 - 1, 0)]
        t = t / np.linalg.norm(t)
        row = {
            "case": summary["case"],
            "phase": ph,
            "n_steps": len(rs),
            "xtips_end": ";".join(f"{v:.4f}" for v in records[j - 1]["xtips"]),
            "rotations_end": ";".join(f"{v:.4f}" for v in records[j - 1]["rotations"]),
            "tip_disp_mm": round(float(np.linalg.norm(d)), 4),
            "disp": [round(float(v), 4) for v in d],
            "disp_along_centerline_tangent_mm": round(float(np.dot(d, t)), 4),
            "arc_advance_mm": round(float(s1[0] - s0[0]), 4),
            "lateral_to_centerline_mm": round(
                float(np.linalg.norm(p1 - C[i0]) - np.linalg.norm(p0 - C[i0])), 4),
            "min_gap_step_mm": min([r["min_surface_gap"] for r in rs
                                    if isinstance(r["min_surface_gap"], (int, float))
                                    and np.isfinite(r["min_surface_gap"])] or [float("nan")]),
            "max_contacts": max([max(r["contacts"].values()) for r in rs] or [0]),
        }
        if tips is not None and tips.shape[1] >= 2:
            tw0, tc0 = tips[i - 1, 0], tips[i - 1, 1]
            tw1, tc1 = tips[j - 1, 0], tips[j - 1, 1]
            row.update({
                "wire_tip_end": [round(float(v), 4) for v in tw1],
                "catheter_tip_end": [round(float(v), 4) for v in tc1],
                "wire_catheter_tip_gap_mm": round(float(np.linalg.norm(tw1 - tc1)), 4),
                "wire_protrusion_delta_mm": round(
                    float(np.linalg.norm(tw1 - tc1) - np.linalg.norm(tw0 - tc0)), 4),
            })
        rows.append(row)
        i = j
    return rows


def main():
    cases = [c for c in ("T1", "T2", "T3", "T4") if (OUT / f"{c}.json").exists()]
    C = load_branch1()
    summary_rows, phase_rows = [], []
    for c in cases:
        d = json.load(open(OUT / f"{c}.json", encoding="utf-8"))
        s = d["summary"]
        recs = d["records"]
        trace = d["safety_trace"]
        npz = np.load(OUT / f"{c}.npz", allow_pickle=True)
        gaps = [t["min_surface_gap"] for t in trace
                if isinstance(t.get("min_surface_gap"), (int, float)) and np.isfinite(t["min_surface_gap"])]
        radii_sets = set()
        for r in recs:
            for v in r["radii_active"]:
                radii_sets.add(round(float(v), 4))
        cons = [r["mapping_consistency"] for r in recs if r.get("mapping_consistency")]
        summary_rows.append({
            "case": c,
            "n_env_steps": s["n_env_steps"],
            "n_substeps": s["n_substeps"],
            "safety_stopped": s["safety_stopped"],
            "error": s["error"],
            "min_surface_gap_mm": (round(min(gaps), 6) if gaps else None),
            "n_substeps_gap_below_minus_0p02": int(sum(g < -0.02 for g in gaps)),
            "min_inactive_gap_mm": s["min_inactive_gap"],
            "inactive_violation_any": any(
                (t.get("inactive_violation") is True) for t in trace),
            "radius_values_active": sorted(radii_sets),
            "max_abs_radius_diff_mm": max((x["max_abs_radius_diff"] for x in cons), default=None),
            "max_abs_xpl_diff_vs_python_mm": max(
                (x.get("max_abs_xpl_diff_vs_python_reconstruction", 0.0) for x in cons),
                default=None),
            "n_id_mismatch_vs_python_max": max((x.get("n_id_mismatch_vs_python", 0) for x in cons),
                                              default=None),
            "max_contacts_tri_sphere": max((r["contacts"]["tri_sphere"] for r in recs), default=0),
            "max_contacts_line_sphere": max((r["contacts"]["line_sphere"] for r in recs), default=0),
            "max_contacts_tri_line": max((r["contacts"]["tri_line"] for r in recs), default=0),
            "final_xtips": ";".join(f"{v:.4f}" for v in recs[-1]["xtips"]),
            "final_tip": ";".join(f"{v:.4f}" for v in recs[-1]["tip_pos"]),
            "mean_step_wall_s": round(s["step_wall_s"]["mean"], 3) if s["step_wall_s"]["mean"] else None,
            "run_wall_s": s["run_wall_s"],
            "n_collision_spheres": s["n_collision_spheres"],
            "dt_simulation_s": s["dt_simulation_s"],
            "collision_model": s["meta"]["physics"]["collision_model"],
            "contact_distance_mm": s["meta"]["physics"]["contact_distance_mm"],
        })
        phase_rows += per_phase(s, recs, C,
                                tips=device_tips(npz) if npz["xtips"].shape[1] > 1 else None)

    fields = []
    for r in phase_rows:
        for k in r:
            if k not in fields:
                fields.append(k)
    for r in phase_rows:
        for k in fields:
            r.setdefault(k, "")
    with open(OUT / "phase_response.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(phase_rows)
    with open(OUT / "summary_metrics.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()))
        w.writeheader()
        w.writerows(summary_rows)
    out = {"cases": summary_rows, "phases": phase_rows}
    # T3：基端旋转是否改变后续推进方向
    for c in ("T3",):
        rows = {r["phase"]: r for r in phase_rows if r["case"] == c}
        if "advance_a" in rows and "advance_b" in rows:
            a = np.asarray(rows["advance_a"]["disp"], float)
            b = np.asarray(rows["advance_b"]["disp"], float)
            if np.linalg.norm(a) > 1e-9 and np.linalg.norm(b) > 1e-9:
                cos = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))
                out["rotation_effect"] = {
                    "case": c,
                    "advance_a_disp": a.tolist(),
                    "advance_b_disp": b.tolist(),
                    "angle_between_deg": round(float(np.degrees(np.arccos(np.clip(cos, -1, 1)))), 2),
                    "rotation_a_rad": round(3.14 * (1.0 / 7.5) * rows["rotate_a"]["n_steps"], 4),
                    "rotation_b_rad": round(3.14 * (1.0 / 7.5) * rows["rotate_b"]["n_steps"], 4),
                }
    # T1/T4 冷启动重复性：同配置、同 seed、同动作序列
    if (OUT / "T1.json").exists() and (OUT / "T4.json").exists():
        a = json.load(open(OUT / "T1.json", encoding="utf-8"))
        b = json.load(open(OUT / "T4.json", encoding="utf-8"))
        n = min(len(a["records"]), len(b["records"]))
        pa = np.array([r["tip_pos"] for r in a["records"][:n]])
        pb = np.array([r["tip_pos"] for r in b["records"][:n]])
        xa = np.array([r["xtips"] for r in a["records"][:n]])
        xb = np.array([r["xtips"] for r in b["records"][:n]])
        d = np.linalg.norm(pa - pb, axis=1)
        out["repeatability_T1_T4"] = {
            "n_compared_frames": int(n),
            "tip_pos_max_abs_diff_mm": round(float(d.max()), 6),
            "tip_pos_rms_diff_mm": round(float(np.sqrt(np.mean(d ** 2))), 6),
            "xtips_max_abs_diff_mm": round(float(np.abs(xa - xb).max()), 6),
            "min_gap_T1": a["summary"]["min_surface_gap_all_substeps"],
            "min_gap_T4": b["summary"]["min_surface_gap_all_substeps"],
            "safety_stopped_T1": a["summary"]["safety_stopped"],
            "safety_stopped_T4": b["summary"]["safety_stopped"],
        }
    (OUT / "summary_metrics.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")

    # 图：尖端轨迹（沿 branch_1 弧长）+ 最小间隙
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 2, figsize=(11, 4))
        for c in cases:
            d = json.load(open(OUT / f"{c}.json", encoding="utf-8"))
            recs = d["records"]
            tips = np.array([r["tip_pos"] for r in recs])
            arc, _ = arc_pos(tips, C)
            axes[0].plot(np.arange(len(recs)) / 7.5, arc, label=c)
            axes[1].plot(np.arange(len(recs)) / 7.5,
                         [r["min_surface_gap"] for r in recs], label=c, marker=".")
        axes[0].set_xlabel("time (s)"); axes[0].set_ylabel("wire tip arc along branch_1 (mm)")
        axes[0].legend(); axes[0].grid(alpha=.3)
        axes[1].axhline(-0.02, color="r", ls="--", lw=1)
        axes[1].set_xlabel("time (s)"); axes[1].set_ylabel("min solid gap (mm)")
        axes[1].legend(); axes[1].grid(alpha=.3)
        fig.tight_layout()
        fig.savefig(OUT / "fig_baseline.png", dpi=130)
    except Exception as exc:
        print("plot skipped:", exc)

    print(json.dumps(summary_rows, ensure_ascii=False, indent=1))
    for r in phase_rows:
        print(f"{r['case']} {r['phase']:22s} xtips={r['xtips_end']:>16s} "
              f"arc+={r['arc_advance_mm']:+.3f} disp={r['tip_disp_mm']:.3f} "
              f"along={r['disp_along_centerline_tangent_mm']:+.3f} gap={r['min_gap_step_mm']}")


if __name__ == "__main__":
    main()
