#!/usr/bin/env python3
"""分叉进入证据 v2：连续中心线段投影 + 自真实分叉端点的局部弧长（修正 v1 口径）。

v1 的 `junction_entry_evidence.py` 用“最近离散顶点 + 方向投影”，在共享交汇点附近会把
“参考路径投影越过分叉点”误判为进入目标支（p3 未通过 J1 却被判进入 J2）。本脚本统一改为：

1. 连续中心线线段投影（`branch_entry.BranchGeom.project`，逐段求最近点）；
2. 局部弧长 = 自真实分叉端点（junction.point_mm）起沿目标支的累计弧长；
3. 目标支 / 竞争支的**同时**距离关系与“走廊内（d <= 该处管腔半径）”；
4. 前序分支通过状态（必须 J(n-1) 已通过才承认 J(n)）；
5. 持续有效推进（连续 3 步满足 + 沿支累计推进 > 0.30 mm）。

输出 `analysis/entry_evidence_v2.json`。只读，不改任何 run 记录。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[2]
for _p in (_ROOT, _ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
           _ROOT / "diagnostics/multi_path_long_range_validation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import BranchSet                      # noqa: E402
from branch_entry import BranchGeom, build_junction_geoms  # noqa: E402

ENTER_DEPTH = 0.50      # 走廊内最小局部深度（mm）
ENTER_STEPS = 3         # 连续帧数
LEAD_MM = 0.15          # 目标支必须领先竞争支的距离
ADV_MM = 0.30           # 沿支累计推进下限


def key_of(name: str) -> str:
    return name.replace("brain_branch_", "b")


def junc_geoms(task):
    bs = BranchSet(task["branch_set"])
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    out = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"],
                "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []]}
        out[j["name"]] = (junc, build_junction_geoms(junc, lines, radii))
    return out


def analyze_run(run_dir: Path, task, geoms):
    rn = run_dir / "run_nav.json"
    if not rn.exists():
        return {"run": run_dir.name, "error": "missing run_nav.json"}
    d = json.loads(rn.read_text(encoding="utf-8"))
    recs = [r for r in d["records"] if r["step"] >= 0]
    out = {"run": run_dir.name, "n_steps": len(recs),
           "stop_reason": d["summary"].get("stop_reason"),
           "max_arc_mm": d["summary"].get("max_arc_mm"),
           "final_goal_distance_mm": d["summary"].get("final_goal_distance_mm"),
           "min_surface_gap_mm": d["summary"].get("min_surface_gap_all_substeps_mm"),
           "n_below_tol": d["summary"].get("n_substeps_below_minus_tol"),
           "junctions": {}}
    prev_ok = True
    for j in task["junctions"]:
        name = j["name"]
        junc, grp = geoms[name]
        tgt = junc["target"]
        comps = junc["competitors"]
        rows = []
        for r in recs:
            # 只看该分叉邻域（±12 mm 参考弧长），杜绝远离分叉的投影造成假阳性
            if abs(float(r["arc_mm"]) - float(j["arc_on_reference_mm"])) > 12.0:
                continue
            p = np.asarray(r["tip_pos_mm"], float)
            pr = {k: grp[k].project(p) for k in [tgt] + comps if k in grp}
            t = pr.get(tgt)
            if t is None:
                continue
            dt = float(t["d_mm"])
            inside = bool(t["inside_corridor"])
            depth = float(t["depth_mm"])
            lead = None
            cin = False
            for k in comps:
                if k in pr:
                    v = pr[k]
                    lead = (float(v["d_mm"]) - dt) if lead is None else min(
                        lead, float(v["d_mm"]) - dt)
                    cin = cin or bool(v["inside_corridor"]
                                      and float(v["depth_mm"]) >= ENTER_DEPTH)
            ok = (inside and depth >= ENTER_DEPTH and not cin
                  and (lead is None or lead >= LEAD_MM))
            rows.append({"step": int(r["step"]), "arc": float(r["arc_mm"]),
                         "depth": depth, "d_target": dt, "inside": inside,
                         "lead": lead, "comp_inside": cin, "ok": ok,
                         "safety_ok": (r.get("safety") or {}).get("ok")})
        # 持续进入 + 沿支有效推进
        sustained = None
        for i in range(max(0, len(rows) - ENTER_STEPS + 1)):
            w = rows[i:i + ENTER_STEPS]
            if all(x["ok"] for x in w):
                adv = w[-1]["depth"] - w[0]["depth"]
                if adv >= ADV_MM:
                    sustained = {"step": w[0]["step"], "arc": w[0]["arc"],
                                 "depth0": w[0]["depth"], "depth1": w[-1]["depth"],
                                 "adv_mm": adv, "lead": w[-1]["lead"],
                                 "criterion": f"{ENTER_STEPS}x(depth>={ENTER_DEPTH},"
                                              f"inside,lead>={LEAD_MM}),adv>={ADV_MM}"}
                    break
        max_t = max((x["depth"] for x in rows), default=0.0)
        passed = bool(sustained and prev_ok)
        out["junctions"][name] = {
            "arc": float(j["arc_on_reference_mm"]),
            "target": tgt, "competitors": comps,
            "sustained_entry": sustained,
            "max_target_depth_mm": float(max_t),
            "max_lead_mm": max((x["lead"] for x in rows
                                if x["lead"] is not None), default=None),
            "passed": passed,
            "prior_passed": bool(prev_ok),
            "n_ok_frames": int(sum(1 for x in rows if x["ok"])),
        }
        prev_ok = passed
    return out


def main():
    runs = sorted(p for p in (_HERE.parent / "runs").iterdir()
                  if p.is_dir() and not p.name.startswith("_"))
    task = json.loads((_HERE.parent / "tasks/task_A_branch_137.json").read_text())
    geoms = junc_geoms(task)
    res = [analyze_run(r, task, geoms) for r in runs]
    out = {"criterion": {"enter_depth_mm": ENTER_DEPTH, "enter_steps": ENTER_STEPS,
                         "lead_mm": LEAD_MM, "advance_mm": ADV_MM,
                         "note": "连续中心线段投影 + 自真实分叉端点的局部弧长；"
                                 "必须前序分叉已通过；不以参考路径投影越过分叉点作为依据"},
           "runs": res}
    p = _HERE / "entry_evidence_v3.json"
    p.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    for r in res:
        if "error" in r:
            print(f"{r['run']}: {r['error']}")
            continue
        line = [f"{r['run']}: stop={r['stop_reason']} max_arc={r['max_arc_mm']}"]
        for name, jj in r["junctions"].items():
            line.append(f"{name}={'PASS' if jj['passed'] else 'no'}"
                        f"(depth={jj['max_target_depth_mm']:.2f},"
                        f"ok={jj['n_ok_frames']})")
        print(" ".join(line))
    print(f"→ {p}")


if __name__ == "__main__":
    main()
