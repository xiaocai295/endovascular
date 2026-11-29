"""汇总 branch_75 三臂执行结果 → CSV + Markdown 片段。"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results/pilot_branch75"
ARMS = ("coarse", "fixed", "cadfr")


def load(arm):
    f = RES / f"branch75_{arm}_s0.json"
    if not f.exists():
        return None
    d = json.load(open(f, encoding="utf-8"))
    return d["summary"], d["steps"]


def main() -> int:
    rows = []
    for arm in ARMS:
        got = load(arm)
        if got is None:
            print(f"[skip] {arm} 未完成")
            continue
        s, steps = got
        ds = np.array([r["ds_mm"] for r in steps])
        gaps = np.array([r["min_gap_mm"] for r in steps], float)
        tri = np.array([r["tri_sphere"] for r in steps], float)
        sarr = np.array([r["s_mm"] for r in steps])
        v = np.array([r["v_cmd"] for r in steps])
        w = np.array([r["omega_cmd"] for r in steps])
        # 归一到固定弧长预算内的可比口径
        kbud = int(np.argmax(sarr >= 55.0)) if (sarr >= 55.0).any() else len(sarr) - 1
        rows.append({
            "arm": arm,
            "steps": len(steps),
            "steps_to_55mm": kbud + 1,
            "s_at_55mm_step_mm": round(float(sarr[kbud]), 3),
            "sim_time_s": round(len(steps) * 0.133333, 3),
            "sim_time_to_55mm_s": round((kbud + 1) * 0.133333, 3),
            "wall_time_s": round(s["run_wall_s"], 1),
            "wall_time_to_55mm_s": round(float(np.sum([r["wall_s"] for r in steps[:kbud + 1]])), 1),
            "final_s_mm": round(float(sarr[-1]), 3),
            "stop_reason": s["stop_reason"],
            "mean_ds_mm_per_step": round(float(ds.mean()), 4),
            "median_ds_mm_per_step": round(float(np.median(ds)), 4),
            "effective_speed_mm_s": round(float(ds.mean() / 0.133333), 3),
            "stalled_steps_ds_lt_0.05": int((ds < 0.05).sum()),
            "mean_v_cmd_mm_s": round(float(v.mean()), 2),
            "mean_abs_omega_cmd_rad_s": round(float(np.abs(w).mean()), 3),
            "contact_steps_to_55mm": int((tri[:kbud + 1] > 0).sum()),
            "contact_step_ratio": round(float((tri > 0).mean()), 3),
            "mean_tri_contacts": round(float(tri.mean()), 2),
            "max_tri_contacts": int(tri.max()),
            "min_gap_mm": round(float(s["min_gap_mm"]), 5),
            "min_gap_to_55mm_mm": round(float(np.nanmin(gaps[:kbud + 1])), 5),
            "mean_gap_to_55mm_mm": round(float(np.nanmean(gaps[:kbud + 1])), 4),
            "mean_gap_mm": round(float(gaps.mean()), 4),
            "n_outside_wall_any": bool(s["n_outside_wall_any"]),
            "safety_latched": bool(s["safety_latched"]),
            "goal_dist_at_budget_mm": round(float(steps[-1]["goal_dist_mm"]), 3),
        })

    if not rows:
        print("no completed arms")
        return 2
    with open(OUT / "results/pilot_branch75_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    cols = ["arm", "steps", "steps_to_55mm", "wall_time_to_55mm_s", "final_s_mm",
            "stop_reason", "median_ds_mm_per_step", "effective_speed_mm_s",
            "stalled_steps_ds_lt_0.05", "mean_v_cmd_mm_s", "mean_abs_omega_cmd_rad_s",
            "contact_steps_to_55mm", "mean_tri_contacts", "max_tri_contacts",
            "min_gap_to_55mm_mm", "mean_gap_to_55mm_mm", "n_outside_wall_any",
            "safety_latched", "goal_dist_at_budget_mm"]
    print("| " + " | ".join(cols) + " |")
    print("|" + "---|" * len(cols))
    for r in rows:
        print("| " + " | ".join(str(r[c]) for c in cols) + " |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
