"""用真实记录的尖端轨迹判断 G2/A2 到底进了哪条支（只读 runs 记录）。

输出：逐 step 的 tip 位置、到 b155/b156 中心线的最近距离、以及沿支的弧长位置。
"""
from __future__ import annotations

import json
import os

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
BR = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json")
RUNS = {
    "g2": "diagnostics/junction_coupled_control_v1/runs/g2_controller",
    "A2": "diagnostics/multi_path_long_range_validation_v1/runs/A2_branch_137_guard",
    "C": "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75",
}


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def main():
    d = json.load(open(BR))
    br = {b["name"].replace("brain_branch_", "b"): (np.asarray(b["coordinates"], float),
                                                   np.asarray(b["radii"], float))
          for b in d["branches"]}
    c5, r5 = br["b155"]
    c6, r6 = br["b156"]
    s5, s6 = arc(c5), arc(c6)
    jp = np.asarray([79.73020935058594, 109.72022247314453, 35.061405181884766])
    print("b155 s:", np.round(s5, 2).tolist())
    print("b156 s:", np.round(s6, 2).tolist())

    for tag, rel in RUNS.items():
        p = os.path.join(ROOT, rel, "run_nav.json")
        if not os.path.exists(p):
            print(f"\n{tag}: missing")
            continue
        rec = json.load(open(p))
        rows = rec.get("records") or rec
        print(f"\n=== {tag} n={len(rows)} ===")
        print("step  arc    tip(x,y,z)                d155  d156  s155  s156  slat")
        for r in rows:
            if r.get("step") is None or r["step"] < 0:
                continue
            arc_mm = r.get("arc_mm")
            if arc_mm is None or arc_mm < 62.0:
                continue
            t = np.asarray(r["tip_pos_mm"], float)
            i5 = int(np.argmin(np.linalg.norm(c5 - t, axis=1)))
            i6 = int(np.argmin(np.linalg.norm(c6 - t, axis=1)))
            d5 = float(np.linalg.norm(c5[i5] - t))
            d6 = float(np.linalg.norm(c6[i6] - t))
            # 该点是否在支的管腔半径内
            print(f"{r['step']:4d} {arc_mm:6.2f} [{t[0]:7.3f},{t[1]:7.3f},{t[2]:7.3f}] "
                  f"{d5:5.2f} {d6:5.2f} {s5[i5]:6.2f} {s6[i6]:6.2f}  "
                  f"{'IN155' if d5 < r5[i5] else ''}{'IN156' if d6 < r6[i6] else ''}")


if __name__ == "__main__":
    main()
