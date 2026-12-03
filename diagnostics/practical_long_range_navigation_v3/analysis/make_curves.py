#!/usr/bin/env python3
"""从 D2_goal 的 run_nav.json 生成三条曲线（只读真实记录）。"""
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

p = Path(__file__).resolve().parent.parent / "runs/D2_goal/run_nav.json"
d = json.loads(p.read_text())
rs = [r for r in d["records"] if r["step"] >= 0]
st = [r["step"] for r in rs]
fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
ax[0].plot(st, [r["arc_mm"] for r in rs], lw=1.4, label="reference arc")
for j, c in (("J1", "g"), ("J2", "orange"), ("J3", "r")):
    a = {"J1": 66.8229, "J2": 78.5282, "J3": 97.8615}[j]
    ax[0].axvline(rs[0]["step"] + 0, color=c, ls=":", lw=0.8)
    ax[0].annotate(j, (0, a), xycoords=("axes fraction", "data"), color=c,
                   fontsize=8, xytext=(2, 2), textcoords="offset points")
ax[0].axhline(117.084, color="k", ls="--", lw=0.8, label="arrival threshold")
ax[0].set_ylabel("arc (mm)"); ax[0].legend(fontsize=7); ax[0].grid(alpha=.3)

ax[1].plot(st, [r["goal_distance_mm"] for r in rs], lw=1.4, color="tab:red")
ax[1].axhline(2.0, color="k", ls="--", lw=0.8)
ax[1].set_ylabel("goal distance (mm)"); ax[1].grid(alpha=.3)

ax[2].plot(st, [r["material_mm"] for r in rs], lw=1.2, label="wire material")
ax[2].plot(st, [r["cath_material_mm"] for r in rs], lw=1.2, label="cath material")
ax2b = ax[2].twinx()
ax2b.plot(st, [r["tip_motion"]["tip_motion_mm"] if r.get("tip_motion") else 0 for r in rs],
          lw=0.8, color="gray", alpha=.7, label="tip motion / step")
ax[2].set_ylabel("material (mm)"); ax2b.set_ylabel("tip motion (mm)")
ax[2].legend(fontsize=7, loc="upper left"); ax[2].grid(alpha=.3)
ax[2].set_xlabel("environment step")
fig.suptitle("D2_goal: branch_137 navigation (goal_reached, gd=1.974 mm, arc=117.223 mm)")
fig.tight_layout()
out = Path(__file__).resolve().parent / "curves.png"
fig.savefig(out, dpi=130)
print("wrote", out)
