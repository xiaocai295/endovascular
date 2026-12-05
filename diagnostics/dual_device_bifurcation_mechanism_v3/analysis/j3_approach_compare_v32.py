"""P1-1：J3 接近阶段（s 93–99 mm）目标支/竞争支归属对比。

目的：定位 B2（进入 b85）与 D2_goal（正常进入 b137）在临界段的构型差异，
为目标分支引导与早期偏离识别提供可量化特征。

输出：analysis/j3_approach_compare_v32.json + 终端摘要。
只读既有 run_nav.json，不修改任何 run 产物。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V3 = HERE.parent
ROOT = V3.parents[1]
sys.path.insert(0, str(ROOT / "diagnostics/multi_path_long_range_validation_v1"))
from branch_entry import BranchGeom                     # noqa: E402

RUNS = {
    "D2_goal": ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/run_nav.json",
    "B2": V3 / "runs/B_full_b137_r2/run_nav.json",
    "A_phase": ROOT / "diagnostics/practical_long_range_navigation_v2/runs/A_phase/run_nav.json",
}
J = "J3"
LO, HI = 93.0, 99.0


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))["records"]


def geoms():
    task = json.loads((V3 / "tasks/task_A_branch_137.json").read_text())
    data = json.loads((ROOT / "repositories/stEVE_bench/data/cerebrovascular/"
                       "branches.json").read_text())
    by = {b["name"]: b for b in data["branches"]}
    j = [x for x in task["junctions"] if x["name"] == J][0]
    pt = np.asarray(j["point_mm"], float)
    out = {}
    for key, full in (("target", j["outgoing_branch"]),
                      *(("comp_" + c.replace("brain_branch_", "b"), c)
                        for c in (j.get("competitors") or []))):
        out[key] = BranchGeom.from_points(
            full.replace("brain_branch_", "b"),
            np.asarray(by[full]["coordinates"], float), pt,
            np.asarray(by[full]["radii"], float))
    out["_junc"] = j
    return out


def frame_metrics(g, r):
    p = np.asarray(r["tip_pos_mm"], float)
    m = {}
    for k, gg in g.items():
        if k.startswith("_"):
            continue
        pr = gg.project(p)
        m[k] = {"d": float(pr["d_mm"]), "depth": float(pr["depth_mm"]),
                "R": float(pr["radius_mm"]),
                "inside": bool(pr["inside_corridor"])}
    return m


def analyse(name, recs, g):
    sel = [r for r in recs
           if r.get("arc_mm") is not None and LO <= float(r["arc_mm"]) <= HI]
    rows = []
    first_comp = None
    for r in sel:
        m = frame_metrics(g, r)
        tgt = m["target"]
        comps = {k: v for k, v in m.items() if k.startswith("comp_")}
        cid = None
        cdep = 0.0
        for k, v in comps.items():
            if v["inside"] and v["depth"] >= 0.55 and v["depth"] > cdep:
                cid, cdep = k, v["depth"]
        row = {"step": int(r["step"]), "s_w": float(r["arc_mm"]),
               "lateral": float(r.get("lateral_mm") or 0.0),
               "angle_deg": float(r.get("tip_angle_vs_path_deg") or 0.0),
               "expo": float(r.get("exposure_material_mm") or 0.0),
               "curv": float(r.get("curvature_1_per_mm") or 0.0),
               "mode": r.get("mode"),
               "d_target": tgt["d"], "depth_target": tgt["depth"],
               "R_target": tgt["R"], "inside_target": tgt["inside"],
               "comp_inside": (None if cid is None else cid),
               "comp_depth": (0.0 if cid is None else cdep),
               "comps": comps}
        rows.append(row)
        if first_comp is None and cid is not None:
            first_comp = {"step": int(r["step"]), "s_w": float(r["arc_mm"]),
                          "comp": cid, "depth": cdep}
    return {"run": name, "n": len(rows), "first_compartment": first_comp,
            "rows": rows}


def summarize(a):
    rows = a["rows"]
    if not rows:
        return {}
    tail = [r for r in rows if r["s_w"] <= 97.6]
    def mean(k, src=tail):
        v = [r[k] for r in src if r[k] is not None]
        return float(np.mean(v)) if v else None
    # 目标支深度增长率（mm/步）在 s∈[94,97]
    grow = [r for r in rows if 94.0 <= r["s_w"] <= 97.0]
    dg = None
    if len(grow) >= 4:
        dg = float((grow[-1]["depth_target"] - grow[0]["depth_target"])
                   / max(len(grow) - 1, 1))
    return {"n_tail": len(tail),
            "lateral_mean": mean("lateral"), "angle_mean": mean("angle_deg"),
            "expo_mean": mean("expo"), "curv_mean": mean("curv"),
            "d_target_mean": mean("d_target"),
            "depth_target_mean": mean("depth_target"),
            "depth_growth_mm_per_step": dg,
            "first_compartment": a["first_compartment"]}


def main():
    g = geoms()
    out = {"junction": J, "band_mm": [LO, HI],
           "junctions": {J: {"arc": float(g["_junc"]["arc_on_reference_mm"]),
                             "target": g["_junc"]["outgoing_branch"],
                             "competitors": g["_junc"].get("competitors")}},
           "runs": {}}
    for name, p in RUNS.items():
        if not p.exists():
            continue
        a = analyse(name, load(p), g)
        out["runs"][name] = {"summary": summarize(a),
                             "first_compartment": a["first_compartment"],
                             "rows": a["rows"]}
        print(f"== {name}: n={a['n']} first_comp={a['first_compartment']}")
        s = out["runs"][name]["summary"]
        print("   " + " ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}"
                               for k, v in s.items() if k != "first_compartment"))
    (HERE / "j3_approach_compare_v32.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1, default=float),
        encoding="utf-8")
    print(f"\n[saved] {HERE / 'j3_approach_compare_v32.json'}")


if __name__ == "__main__":
    main()
