"""历史轨迹竞争支正样本扫描（只读，v3 计划书 §5.3）。

目的：用**统一几何口径**（BranchGeom：从分叉点定向的连续线段投影）重新核实
"历史是否真的进入过竞争支"。历史报告里的 4.43/4.44 mm 是 **d_target(b153) 距离**，
不是 b48 深度；本脚本给出每帧真实 depth/d/radius/inside。

输出：analysis/historical_wrongbranch_scan.json
用法：python analysis/scan_wrongbranch_samples.py [--glob PATTERN]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V3 = HERE.parent
ROOT = V3.parents[1]
sys.path.insert(0, str(ROOT / "diagnostics/multi_path_long_range_validation_v1"))

from branch_entry import BranchGeom, build_junction_geoms  # noqa: E402

BRANCHES_JSON = ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
TASK = V3 / "tasks/task_A_branch_137.json"


def key_of(name: str) -> str:
    return name.replace("brain_branch_", "b")


def load_geoms():
    task = json.loads(TASK.read_text(encoding="utf-8"))
    with open(BRANCHES_JSON, encoding="utf-8") as f:
        data = json.load(f)
    by = {b["name"]: b for b in data["branches"]}
    names = set()
    for j in task["junctions"]:
        names.add(j["outgoing_branch"])
        names.update(j.get("competitors") or [])
        names.add(j["incoming_branch"])
    lines = {n: np.asarray(by[n]["coordinates"], float) for n in names if n in by}
    radii = {n: np.asarray(by[n]["radii"], float) for n in names if n in by}
    out = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"], "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []]}
        grp = build_junction_geoms(junc, lines, radii)
        inc = key_of(j["incoming_branch"])
        if inc in lines:
            grp[inc] = BranchGeom.from_points(inc, lines[inc],
                                              np.asarray(j["point_mm"], float),
                                              radii.get(inc))
        out[j["name"]] = {"cfg": junc, "grp": grp, "incoming": inc}
    return task, out


def scan_run(path: Path, geoms) -> dict:
    d = json.loads(path.read_text(encoding="utf-8"))
    recs = d.get("records") or []
    res = {"run": str(path), "n_records": len(recs), "junctions": {},
           "summary": {k: v for k, v in (d.get("summary") or {}).items()
                       if k in ("stop_reason", "n_env_steps", "arrived")}}
    for jname, g in geoms.items():
        cfg, grp, inc = g["cfg"], g["grp"], g["incoming"]
        tgt = cfg["target"]
        best = {"max_depth_comp_inside": None, "max_depth_comp_any": None,
                "max_depth_target_inside": None, "n_frames_comp_inside_055": 0,
                "n_frames_consec_comp_inside_055": 0, "min_d_comp": None,
                "first_comp_inside_step": None, "deepest_step": None,
                "deepest_comp": None, "frames": []}
        consec = 0
        for r in recs:
            s_w = float(r.get("arc_mm", float("nan")))
            if not np.isfinite(s_w) or abs(s_w - cfg["arc"]) > 12.0:
                continue
            p = np.asarray(r["tip_pos_mm"], float)
            proj = {n: grp[n].project(p) for n in grp}
            t = proj[tgt]
            comps = {n: proj[n] for n in cfg["competitors"] if n in proj}
            if not comps:
                continue
            cbest = min(comps.items(), key=lambda kv: kv[1]["d_mm"])
            cn, cv = cbest
            inside = bool(cv["inside_corridor"])
            dep = float(cv["depth_mm"])
            if best["min_d_comp"] is None or cv["d_mm"] < best["min_d_comp"]:
                best["min_d_comp"] = float(cv["d_mm"])
            if inside:
                if (best["max_depth_comp_inside"] is None
                        or dep > best["max_depth_comp_inside"]):
                    best["max_depth_comp_inside"] = dep
                    best["deepest_step"] = int(r.get("step", -1))
                    best["deepest_comp"] = cn
                if dep > (best["max_depth_comp_any"] or -1):
                    best["max_depth_comp_any"] = dep
                if dep >= 0.55:
                    best["n_frames_comp_inside_055"] += 1
                    consec += 1
                    best["n_frames_consec_comp_inside_055"] = max(
                        best["n_frames_consec_comp_inside_055"], consec)
                    if best["first_comp_inside_step"] is None:
                        best["first_comp_inside_step"] = int(r.get("step", -1))
                else:
                    consec = 0
            else:
                consec = 0
                if dep > (best["max_depth_comp_any"] or -1):
                    best["max_depth_comp_any"] = dep
            if t["inside_corridor"]:
                if (best["max_depth_target_inside"] is None
                        or t["depth_mm"] > best["max_depth_target_inside"]):
                    best["max_depth_target_inside"] = float(t["depth_mm"])
            if len(best["frames"]) < 4000:
                best["frames"].append({
                    "step": int(r.get("step", -1)), "s_w": round(s_w, 3),
                    "comp": cn, "d_c": round(float(cv["d_mm"]), 4),
                    "depth_c": round(dep, 4), "R_c": round(float(cv["radius_mm"]), 4),
                    "inside_c": inside,
                    "d_t": round(float(t["d_mm"]), 4),
                    "depth_t": round(float(t["depth_mm"]), 4),
                    "R_t": round(float(t["radius_mm"]), 4),
                    "inside_t": bool(t["inside_corridor"])})
        res["junctions"][jname] = best
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(HERE / "historical_wrongbranch_scan.json"))
    args = ap.parse_args()
    task, geoms = load_geoms()
    paths = sorted(ROOT.glob("diagnostics/**/run_nav.json"))
    out = {"branches_json": str(BRANCHES_JSON),
           "task": str(TASK), "runs": []}
    for p in paths:
        try:
            r = scan_run(p, geoms)
        except Exception as exc:                      # noqa: BLE001
            r = {"run": str(p), "error": f"{type(exc).__name__}: {exc}"}
        out["runs"].append(r)
        js = r.get("junctions") or {}
        s = " | ".join(
            f"{jn}: depC_in={js[jn]['max_depth_comp_inside']} "
            f"any={None if js[jn]['max_depth_comp_any'] is None else round(js[jn]['max_depth_comp_any'], 2)} "
            f"n55={js[jn]['n_frames_comp_inside_055']}"
            for jn in js)
        print(f"{p.relative_to(ROOT)}: {s}", flush=True)
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    print(f"[scan] written {args.out}", flush=True)


if __name__ == "__main__":
    main()
