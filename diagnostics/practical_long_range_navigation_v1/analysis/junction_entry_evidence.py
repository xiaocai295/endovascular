"""分叉进入证据：逐 step 判定“持续进入目标支 / 进入竞争支 / 未决”。

口径（与 branch_entry.JunctionEntryMonitor 一致的精神，但独立实现以便交叉核对）：
- 目标支局部深度：把尖端投到该支中心线，取沿支的弧长位置（从交汇点算起）；
- 连续 3 步 depth_target > depth_competitor + 0.15 mm 记为“持续进入目标支”。

只读 progress.json / run_nav.json，不写任何物理量。
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
PDIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BR = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json")
TASK = os.path.join(PDIR, "tasks/task_A_branch_137.json")


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def load(name):
    d = os.path.join(PDIR, "runs", name)
    for f in ("run_nav.json", "progress.json"):
        p = os.path.join(d, f)
        if os.path.exists(p):
            try:
                return json.load(open(p))["records"]
            except Exception:
                continue
    return []


def main(names):
    br = {b["name"].replace("brain_branch_", "b"):
          (np.asarray(b["coordinates"], float), np.asarray(b["radii"], float))
          for b in json.load(open(BR))["branches"]}
    task = json.load(open(TASK))
    out = {}
    for name in names:
        recs = [r for r in load(name) if r.get("step", -1) >= 0]
        if not recs:
            continue
        rows = []
        for j in task["junctions"]:
            jn = j["name"]
            jp = np.asarray(j["point_mm"], float)
            tgt = j["outgoing_branch"].replace("brain_branch_", "b")
            cmp_ = j["competitors"][0].replace("brain_branch_", "b")
            ct, rt = br[tgt]
            cc, rc = br[cmp_]
            st_, sc_ = arc(ct), arc(cc)
            best = None
            streak = 0
            for r in recs:
                if abs(float(r["arc_mm"]) - float(j["arc_on_reference_mm"])) > 12.0:
                    streak = 0
                    continue
                t = np.asarray(r["tip_pos_mm"], float)
                it = int(np.argmin(np.linalg.norm(ct - t, axis=1)))
                ic = int(np.argmin(np.linalg.norm(cc - t, axis=1)))
                # 沿支“离交汇点”的距离（支的另一端到该点）
                dt = float(np.linalg.norm(ct[it] - t))
                dc = float(np.linalg.norm(cc[ic] - t))
                # 深度用“相对交汇点的沿支位移”更稳（两支队起点都在交汇点）
                along_t = float(np.dot(t - jp, ct[it] - jp) / max(np.linalg.norm(ct[it] - jp), 1e-9))
                along_c = float(np.dot(t - jp, cc[ic] - jp) / max(np.linalg.norm(cc[ic] - jp), 1e-9))
                ok = (dt + 0.15 < dc) and (along_t > 0.30)
                streak = streak + 1 if ok else 0
                if streak >= 3 and best is None:
                    best = {"step": int(r["step"]), "arc_mm": float(r["arc_mm"]),
                            "d_target": round(dt, 3), "d_comp": round(dc, 3),
                            "along_target_mm": round(along_t, 3),
                            "along_comp_mm": round(along_c, 3),
                            "target_radius_mm": round(float(rt[it]), 3),
                            "lateral_mm": float(r["lateral_mm"])}
                # 记录该分叉的极值
                if rows and rows[-1].get("_jn") == jn:
                    rec = rows[-1]
                    rec["max_along_target_mm"] = max(rec["max_along_target_mm"], along_t)
                    rec["max_along_comp_mm"] = max(rec["max_along_comp_mm"], along_c)
                else:
                    rows.append({"_jn": jn, "junction": jn, "arc": j["arc_on_reference_mm"],
                                 "target": tgt, "competitor": cmp_,
                                 "max_along_target_mm": along_t,
                                 "max_along_comp_mm": along_c,
                                 "sustained_enter": None})
                if best is not None and rows[-1].get("_jn") == jn \
                        and rows[-1]["sustained_enter"] is None:
                    rows[-1]["sustained_enter"] = best
        for r in rows:
            r.pop("_jn", None)
        out[name] = {"n_steps": len(recs), "max_arc_mm": max(float(r["arc_mm"]) for r in recs),
                     "junctions": rows}
        print(f"\n== {name}  n={len(recs)}  max_arc={out[name]['max_arc_mm']:.2f} ==")
        for r in rows:
            se = r["sustained_enter"]
            print(f"  {r['junction']} arc={r['arc']:.2f} target={r['target']} "
                  f"comp={r['competitor']}  max_along_target={r['max_along_target_mm']:+.2f} "
                  f"max_along_comp={r['max_along_comp_mm']:+.2f}  "
                  f"sustained_enter={'YES step %d along=%.2f' % (se['step'], se['along_target_mm']) if se else 'NO'}")
    with open(os.path.join(PDIR, "analysis", "junction_entry_evidence.json"), "w") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main(sys.argv[1:] or ["p1_early_align", "p2_cath_coupled", "p3_straight_tip"])
