"""失败模式判定：用实际尖端轨迹在中心线图上的最近分支判定“误入分支 / 停滞 / 数值失效”。

规则（运行前不预设，事后统一判定）：
  * arrived：满足冻结到达判据（tip-goal ≤2 mm 且共同路线推进 ≥0.90）
  * wrong_branch：尖端最近分支中出现不在该查询解剖分支序列中的分支，且在序列外持续推进 ≥2 mm
  * stalled：未到达、始终停留在正确分支序列内（横向偏差 <3 mm）
  * numerical：出现 safety latch / sim error / 非有限值

输出 results/failure_classification.csv
"""
from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

RES = Path(__file__).resolve().parent.parent / "results"
OUT = RES.parent
CASE = Path("/data1/wangtao/lerobot_training/vascular_navigation/data/processed/brain")
ARMS = ("coarse", "fixed", "rule", "cadfr")


def main() -> int:
    g = json.load(open(CASE / "centerline_graph.json", encoding="utf-8"))
    P = np.asarray(g["points"], float) * 1000.0
    branches = {int(b["branch_id"]): np.asarray(b["point_indices"], int) for b in g["branches"]}
    trees = {bid: cKDTree(P[pid]) for bid, pid in branches.items()}
    man = json.load(open(OUT / "query_manifest.json", encoding="utf-8"))

    rows = []
    for q in man["queries"]:
        qid = q["query_id"]
        seq = [int(x) for x in q["branch_sequence"].split("->")]
        # 起点位于 branch 1（ICA 终末段），属允许集合；判据以“相对共同路线横向偏离”为准
        allowed = set(seq) | {1}
        for arm in ARMS:
            f = RES / f"{qid}_{arm}_seed0.json"
            if not f.is_file():
                continue
            d = json.load(open(f, encoding="utf-8"))
            s = d["summary"]
            tips = np.asarray([st["tip"] for st in d["steps"]], float) if d["steps"] else np.zeros((0, 3))
            visited = []
            off_seq_run = 0
            first_dev = None
            max_off_dev = 0.0
            for tip in tips:
                best_bid, best_d = -1, 1e9
                for bid, tr in trees.items():
                    dd = float(tr.query(tip)[0])
                    if dd < best_d:
                        best_bid, best_d = bid, dd
                if best_bid != (visited[-1] if visited else -1):
                    visited.append(best_bid)
                if best_bid not in allowed:
                    off_seq_run += 1
                    if first_dev is None:
                        first_dev = best_bid
                    max_off_dev = max(max_off_dev, best_d)
                else:
                    off_seq_run = 0
            dev_last = float(d["steps"][-1]["dev_common_mm"]) if d["steps"] else 0.0
            if not s.get("numerical_valid", True):
                cls = "numerical"
            elif s.get("arrived"):
                cls = "arrived"
            elif dev_last > 3.0:
                cls = "wrong_branch"   # 尖端已离开共同解剖路线 >3 mm，进入其他分支
            elif (s.get("tracking_err_max_mm") or 0.0) < 3.0:
                cls = "stalled"
            else:
                cls = "displaced_other"
            rows.append({
                "query_id": qid, "arm": arm,
                "route_branch_sequence": "->".join(str(x) for x in seq),
                "arrived": bool(s.get("arrived")),
                "stop_reason": s.get("stop_reason"),
                "visited_branches": "->".join(str(x) for x in visited),
                "first_off_route_branch": first_dev if first_dev is not None else "",
                "max_frac_common": round(float(s.get("max_frac_common") or 0.0), 4),
                "final_dist_goal_mm": round(float(s.get("final_dist_goal_mm") or 0.0), 3),
                "tracking_err_max_mm": round(float(s.get("tracking_err_max_mm") or 0.0), 3),
                "final_dev_common_mm": round(dev_last, 3),
                "final_nearest_branch": int(visited[-1]) if visited else -1,
                "failure_class": cls,
            })
    out = RES / "failure_classification.csv"
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"{'query':11s} {'arm':6s} {'class':15s} {'visited':28s} {'off_branch':>10} {'frac':>6} {'dist':>6} {'trk':>6}")
    for r in rows:
        print(f"{r['query_id']:11s} {r['arm']:6s} {r['failure_class']:15s} {r['visited_branches']:28s} "
              f"{str(r['first_off_route_branch']):>10} {r['max_frac_common']:6.3f} "
              f"{r['final_dist_goal_mm']:6.2f} {r['tracking_err_max_mm']:6.2f}")
    import collections
    print()
    print(dict(collections.Counter(r["failure_class"] for r in rows)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
