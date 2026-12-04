"""机制实验汇总：把 runs/*/mech_events.json 的试验级指标整理成表 + 响应曲线。

输出：
  analysis/mech_summary.json    全部试验的原始指标（含逐段动作）
  analysis/mech_summary.md      人读表
  analysis/fig_support.png      η_T / Δl_T / c_θ 对材料露出量的响应
  analysis/fig_ablation.png     消融各组 Δl_T 与 η_T 柱状图
只读 run 产物，不重算物理。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "analysis"))

import numpy as np                                                    # noqa: E402


def load_run(run_dir: Path) -> Dict:
    out = {"run": run_dir.name, "trials": [], "segments": [], "nav": None}
    rn = run_dir / "run_nav.json"
    if rn.exists():
        d = json.loads(rn.read_text(encoding="utf-8"))
        s = d["summary"]
        out["nav"] = {k: s.get(k) for k in (
            "stop_reason", "n_env_steps", "n_substeps", "max_arc_mm",
            "max_safe_arc_mm", "final_goal_distance_mm",
            "min_surface_gap_all_substeps_mm", "n_substeps_below_minus_tol",
            "n_refinement_failed_substeps", "final_exposure_material_mm")}
        out["nav"]["step_wall_mean_s"] = ((s.get("timing") or {}).get("step_wall_s")
                                          or {}).get("mean")
    f = run_dir / "mech_events.json"
    recs = []
    if rn.exists():
        recs = [r for r in json.loads(rn.read_text(encoding="utf-8"))["records"]
                if int(r["step"]) >= 0]
    if f.exists():
        for e in json.loads(f.read_text(encoding="utf-8")):
            ev = e.get("event")
            if ev == "trial_result":
                m = e["metrics"]
                lo = min(e["start"]["s_w"], e["end"]["s_w"]) - 0.15
                hi = max(e["start"]["s_w"], e["end"]["s_w"]) + 0.15
                gaps = [ (r.get("safety") or {}).get("min_surface_gap") for r in recs
                         if lo <= float(r["arc_mm"]) <= hi ]
                gaps = [g for g in gaps if g is not None]
                out["trials"].append({
                    "run": run_dir.name, "trial": e["trial"], "label": e["label"],
                    "expo0": round(m["expo0"], 2), "expo1": round(m["expo1"], 2),
                    "s_w0": round(e["start"]["s_w"], 3), "s_w1": round(e["end"]["s_w"], 3),
                    "l_T0": None if m["l_T0"] is None else round(m["l_T0"], 3),
                    "l_T1": None if m["l_T1"] is None else round(m["l_T1"], 3),
                    "dl_T": None if m["dl_T"] is None else round(m["dl_T"], 3),
                    "dx_w": round(m["dx_w"], 3), "dx_c": round(m["dx_c"], 3),
                    "ds_w": round(m["ds_w"], 3),
                    "d_d_T": None if m["d_d_T"] is None else round(m["d_d_T"], 3),
                    "d_d_C": None if m["d_d_C"] is None else round(m["d_d_C"], 3),
                    "eta_s": None if m["eta_s"] is None else round(m["eta_s"], 2),
                    "eta_T": None if m["eta_T"] is None else round(m["eta_T"], 2),
                    "c_theta": None if m["c_theta"] is None else round(m["c_theta"], 3),
                    "tip_motion_mm": round(m["tip_motion_mm"], 3),
                    "d_T1": None if m.get("d_T1") is None else round(m["d_T1"], 3),
                    "d_C1": None if m.get("d_C1") is None else round(m["d_C1"], 3),
                    "spatial0": None if m.get("spatial0") is None else round(m["spatial0"], 2),
                    "spatial1": None if m.get("spatial1") is None else round(m["spatial1"], 2),
                    "min_gap": m.get("min_gap"), "verdict": m["verdict"],
                    "min_gap_window": (min(gaps) if gaps else None),
                })
            elif ev == "seg_end":
                m = e["metrics"]
                out["segments"].append({
                    "run": run_dir.name, "seg": e["seg"], "kind": e["kind"],
                    "steps": e.get("steps"),
                    "dx_w": round(m["dx_w"], 3), "dx_c": round(m["dx_c"], 3),
                    "ds_w": round(m["ds_w"], 3),
                    "dl_T": None if m["dl_T"] is None else round(m["dl_T"], 3),
                    "expo0": round(m["expo0"], 2), "expo1": round(m["expo1"], 2),
                    "min_gap": m.get("min_gap"),
                })
    return out


def md_table(trials: List[Dict]) -> str:
    head = ("| run | trial | 露出量(前→后) | l_T 前→后 | Δl_T | Δx_w | η_s | η_T | c_θ | "
            "d_T 后 | d_C 后 | 间隙 | 判定 |\n"
            "|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    rows = [head]
    for t in trials:
        rows.append(
            f"| {t['run']} | {t['label']} | {t['expo0']}→{t['expo1']} | "
            f"{'-' if t['l_T0'] is None else t['l_T0']}→"
            f"{'-' if t['l_T1'] is None else t['l_T1']} | "
            f"{'-' if t['dl_T'] is None else t['dl_T']} | {t['dx_w']} | "
            f"{'-' if t['eta_s'] is None else t['eta_s']} | "
            f"{'-' if t['eta_T'] is None else t['eta_T']} | "
            f"{'-' if t['c_theta'] is None else t['c_theta']} | "
            f"{'-' if t['d_T1'] is None else t['d_T1']} | "
            f"{'-' if t['d_C1'] is None else t['d_C1']} | "
            f"{'-' if t['min_gap'] is None else round(t['min_gap'], 4)} | {t['verdict']} |")
    return "\n".join(rows)


def main() -> None:
    runs = sorted(p for p in (HERE / "runs").iterdir()
                  if p.is_dir() and not p.name.startswith("_"))
    data = [load_run(p) for p in runs]
    trials = [t for d in data for t in d["trials"]]
    segs = [s for d in data for s in d["segments"]]
    (HERE / "analysis/mech_summary.json").write_text(
        json.dumps({"runs": data, "trials": trials, "segments": segs},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    md = ["# 机制实验汇总（自动生成）", "", "## 运行总览", "",
          "| run | stop | steps | 子步 | max_safe_arc | 目标距离 | 最低间隙 | <−0.02 | 精化失败 | 单步(s) |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for d in data:
        n = d["nav"]
        if not n:
            continue
        md.append(f"| {d['run']} | {n['stop_reason']} | {n['n_env_steps']} | "
                  f"{n['n_substeps']} | "
                  f"{'-' if n['max_safe_arc_mm'] is None else round(n['max_safe_arc_mm'],3)} | "
                  f"{'-' if n['final_goal_distance_mm'] is None else round(n['final_goal_distance_mm'],3)} | "
                  f"{n['min_surface_gap_all_substeps_mm']} | {n['n_substeps_below_minus_tol']} | "
                  f"{n['n_refinement_failed_substeps']} | "
                  f"{'-' if not n['step_wall_mean_s'] else round(n['step_wall_mean_s'],1)} |")
    md += ["", "## 试验级指标", "", md_table(trials), ""]
    (HERE / "analysis/mech_summary.md").write_text("\n".join(md), encoding="utf-8")
    print("\n".join(md))

    # ---- 图：支撑阶梯 ----
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        lad = [t for t in trials if t["run"].startswith("R1")]
        if lad:
            fig, ax = plt.subplots(1, 3, figsize=(13, 3.6))
            ex = [t["expo1"] for t in lad]
            ax[0].plot(ex, [t["dl_T"] if t["dl_T"] is not None else 0 for t in lad],
                       "o-", label="dl_T")
            ax[0].set_xlabel("材料露出量 l_e (mm)"); ax[0].set_ylabel("Δl_T (mm)")
            ax[0].axhline(0, color="k", lw=0.6)
            ax[1].plot(ex, [t["eta_T"] if t["eta_T"] is not None else 0 for t in lad],
                       "s-", color="C1", label="eta_T")
            ax[1].axhline(0, color="k", lw=0.6)
            ax[1].set_xlabel("l_e (mm)"); ax[1].set_ylabel("eta_T = Δl_T/Δx_w")
            ax[2].plot(ex, [t["c_theta"] if t["c_theta"] is not None else 0 for t in lad],
                       "^-", color="C2")
            ax[2].axhline(0, color="k", lw=0.6)
            ax[2].set_xlabel("l_e (mm)"); ax[2].set_ylabel("c_theta")
            for a in ax:
                a.grid(alpha=0.3)
            fig.tight_layout()
            fig.savefig(HERE / "analysis/fig_support.png", dpi=130)
        ab = [t for t in trials if not t["run"].startswith("R1")]
        if ab:
            labels = [f"{t['run'][:2]}:{t['label']}" for t in ab]
            vals = [t["dl_T"] if t["dl_T"] is not None else 0 for t in ab]
            fig, ax = plt.subplots(figsize=(max(6, 0.55 * len(ab)), 3.6))
            ax.bar(range(len(ab)), vals, color="C0")
            ax.set_xticks(range(len(ab)))
            ax.set_xticklabels(labels, rotation=60, ha="right", fontsize=7)
            ax.axhline(0, color="k", lw=0.6)
            ax.set_ylabel("Δl_T (mm)")
            ax.set_title("ablation: depth gain per group")
            fig.tight_layout()
            fig.savefig(HERE / "analysis/fig_ablation.png", dpi=130)
        print("figures → analysis/fig_support.png, analysis/fig_ablation.png")
    except Exception as exc:                                          # noqa: BLE001
        print(f"[warn] figures skipped: {type(exc).__name__}: {exc}")


if __name__ == "__main__":
    main()
