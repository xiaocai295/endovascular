"""沿路径的运动传递剖面（历史 + 新 run 通用）。

三件事：
1. 10 步窗口的 eta_s / eta_T 剖面：哪里"材料在进给但尖端不推进"；
2. 材料露出量 l_e 与真实自由段几何（free_arc / free_turn / free_max_kappa）的关系：
   l_e 是否真的等于"可转向的自由长度"；
3. 纯滚转窗口（v_w=0 且 |w|>0）的尖端响应：Δlateral / Δl_T / Δtip_angle 每 rad 基端滚转，
   用于说明"滚转传递率位置依赖"，而不是假定恒定传递比。

只读 run 记录。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "analysis"))
for _p in (ROOT, ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from entry_eval import junction_geoms                       # noqa: E402
from mech_metrics import step_table, jam_scan               # noqa: E402

TASK = ROOT / "diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json"


def windowed(rows: List[dict], win: int = 10, min_feed: float = 0.30) -> List[dict]:
    out = []
    for i in range(0, len(rows) - win, max(1, win // 2)):
        a, b = rows[i], rows[i + win]
        dxw = b["x_w"] - a["x_w"]
        if dxw < min_feed:
            continue
        dlT = (None if (a["l_T"] is None or b["l_T"] is None) else b["l_T"] - a["l_T"])
        out.append({"step0": a["step"], "step1": b["step"], "s_w0": round(a["s_w"], 2),
                    "s_w1": round(b["s_w"], 2), "dx_w": round(dxw, 3),
                    "ds_w": round(b["s_w"] - a["s_w"], 3),
                    "dl_T": None if dlT is None else round(dlT, 3),
                    "eta_s": round((b["s_w"] - a["s_w"]) / dxw, 3),
                    "eta_T": None if dlT is None else round(dlT / dxw, 3),
                    "expo0": round(a["expo"], 2), "expo1": round(b["expo"], 2),
                    "free_turn0": a["free_turn_deg"], "free_turn1": b["free_turn_deg"],
                    "free_arc0": a["free_arc_mm"], "free_arc1": b["free_arc_mm"]})
    return out


def roll_windows(rows: List[dict], min_roll: float = 0.15) -> List[dict]:
    out = []
    i = 0
    n = len(rows)
    while i < n - 1:
        a = rows[i]
        if (a.get("w_w") or 0.0) == 0.0 or (a.get("v_w") or 0.0) > 0.0:
            i += 1
            continue
        j = i
        while (j + 1 < n and rows[j + 1].get("w_w") not in (None, 0.0)
               and (rows[j + 1].get("v_w") or 0.0) == 0.0):
            j += 1
        b = rows[j]
        droll = sum(abs(rows[k]["w_w"]) * 0.132 for k in range(i, j + 1))
        if droll >= min_roll:
            dlT = (None if (a["l_T"] is None or b["l_T"] is None)
                   else b["l_T"] - a["l_T"])
            out.append({"step0": a["step"], "step1": b["step"],
                        "s_w0": round(a["s_w"], 2), "s_w1": round(b["s_w"], 2),
                        "d_roll_rad": round(droll, 3),
                        "dlateral_mm": round(b.get("lateral", 0) or 0, 3),
                        "ds_w": round(b["s_w"] - a["s_w"], 3),
                        "dl_T": None if dlT is None else round(dlT, 3),
                        "d_l_T_per_rad": (None if dlT is None else round(dlT / droll, 3)),
                        "expo": round(a["expo"], 2), "l_T0": a["l_T"]})
        i = j + 1
    return out


def main() -> None:
    task = json.loads(TASK.read_text())
    geoms = junction_geoms(task)
    runs = sys.argv[1:] or ["diagnostics/practical_long_range_navigation_v3/runs/D2_goal"]
    out = {}
    for rel in runs:
        run = ROOT / rel
        if not run.exists():
            print(f"skip {rel}")
            continue
        rows = step_table(run, task, geoms)
        prof = windowed(rows)
        rolls = roll_windows(rows)
        jam = jam_scan(rows)
        # 露出量分箱：自由段真实转角
        bins = {}
        for r in rows:
            if r["free_turn_deg"] is None or r["expo"] is None:
                continue
            b = round(r["expo"] * 2) / 2
            bins.setdefault(b, []).append((r["free_turn_deg"], r["free_arc_mm"]))
        fb = {str(k): {"n": len(v),
                       "turn_mean_deg": round(float(np.mean([x[0] for x in v])), 1),
                       "turn_max_deg": round(float(np.max([x[0] for x in v])), 1),
                       "arc_mean_mm": round(float(np.mean([x[1] for x in v
                                                           if x[1] is not None])), 2)}
              for k, v in sorted(bins.items())}
        out[run.name] = {"profile": prof, "roll_windows": rolls,
                         "jam_windows": jam, "expo_free_turn": fb}
        print(f"\n=== {run.name}: windows={len(prof)} pure_roll={len(rolls)} "
              f"jam4={len(jam)} ===")
        bad = [p for p in prof if p["eta_T"] is not None and p["eta_T"] <= 0.10
               and p["eta_s"] >= 0.30]
        print(f"低目标支传递窗口 (eta_T<=0.10 且 eta_s>=0.30): {len(bad)}")
        for p in bad[:8]:
            print("   ", p)
        print("纯滚转窗口（Δl_T/rad）：")
        for r in rolls[:10]:
            print("   ", r)
        print("露出量→真实自由段转角（分箱 0.5 mm）：")
        for k, v in fb.items():
            print(f"    l_e≈{k:>5s} mm  n={v['n']:3d}  turn_mean={v['turn_mean_deg']:6.1f}°  "
                  f"turn_max={v['turn_max_deg']:6.1f}°  arc_mean={v['arc_mean_mm']}")
    (HERE / "analysis/transmission_profile.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n→ analysis/transmission_profile.json")


if __name__ == "__main__":
    main()
