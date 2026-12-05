"""历史机制消融数据的统一重算（v3 §5.1 数据修正）。

问题（v2 `MECHANISM_ABLATION_REPORT.md`）：
- 表 1 的 B 组 Δl_T=−0.226 是**动作段差值之和**（retract +0.2824 + push −0.5083），
  不是"完整窗口"（mark→mark）值；完整窗口还必须计入段间零动作步的物理松弛。
- 动作段首条记录可能已经是执行该动作后的状态，直接首尾相减会漏掉第一个动作。

本脚本用**独立几何**（`BranchGeom` 目标支连续投影，与 v3 评价器同一实现）从
`run_nav.json` 的尖端三维位置逐步重算 l_T，采用统一时间语义：
    state_before_action[k] = 观测(step k-1)
    actual_action[k]        = records[k].action
    state_after_action[k]   = 观测(step k)
每步增量归属于该步实际执行的动作（按 mode 分段），并与完整窗口闭合。

用法：python analysis/recompute_ablation_v3.py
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
from branch_entry import BranchGeom, build_junction_geoms  # noqa: E402

BRANCHES = ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
RUNS = {
    "B": ROOT / "diagnostics/dual_device_bifurcation_mechanism_v2/runs/V2_B2",
    "D": ROOT / "diagnostics/dual_device_bifurcation_mechanism_v2/runs/V2_D2",
}


def geoms():
    task = json.loads((V3 / "tasks/task_A_branch_137.json").read_text(encoding="utf-8"))
    by = {b["name"]: b for b in json.loads(BRANCHES.read_text())["branches"]}
    j = [x for x in task["junctions"] if x["name"] == "J2"][0]
    junc = {"name": "J2", "arc": float(j["arc_on_reference_mm"]),
            "point_mm": j["point_mm"], "target": "b153", "competitors": ["b48"]}
    lines = {f"brain_branch_{n[1:]}": np.asarray(by[f"brain_branch_{n[1:]}"]["coordinates"],
                                                float) for n in ("b153", "b48")}
    radii = {f"brain_branch_{n[1:]}": np.asarray(by[f"brain_branch_{n[1:]}"]["radii"],
                                                float) for n in ("b153", "b48")}
    return build_junction_geoms(junc, lines, radii)


def is_window_mode(mode: str) -> bool:
    return str(mode).startswith("j2[")


def segment_of(mode: str) -> str:
    tail = str(mode).split(":")[-1]
    if "retract" in tail or "release" in tail:
        return "retract"
    if "roll" in tail:
        return "roll"
    if "push" in tail:
        return "push"
    if tail.startswith("mark") or "seg" in tail or "hold" in tail:
        return "zero"
    return tail


def recompute(run: Path, grp):
    d = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in d["records"] if r["step"] >= 0]
    lT = {}
    for r in recs:
        pr = grp["b153"].project(np.asarray(r["tip_pos_mm"], float))
        lT[int(r["step"])] = float(pr["depth_mm"])
    idx = [i for i, r in enumerate(recs) if is_window_mode(r["mode"])]
    if not idx:
        return {"run": str(run), "error": "intervention_window_not_found"}
    start, end = idx[0], idx[-1]
    per_seg, steps = {}, []
    for i in range(start, end + 1):
        r = recs[i]
        seg = segment_of(r["mode"])
        a, b = int(r["step"]) - 1, int(r["step"])
        if a not in lT or b not in lT:
            continue
        delta = lT[b] - lT[a]
        per_seg.setdefault(seg, {"n": 0, "dl_T": 0.0, "ds_w": 0.0,
                                 "dx_w": 0.0, "d_roll": 0.0})
        per_seg[seg]["n"] += 1
        per_seg[seg]["dl_T"] += delta
        per_seg[seg]["ds_w"] += float(r["arc_mm"]) - float(recs[i - 1]["arc_mm"])
        per_seg[seg]["dx_w"] += float(r["material_mm"]) - float(recs[i - 1]["material_mm"])
        per_seg[seg]["d_roll"] += abs(float(r["action"][1])) * 0.132 if r.get("action") else 0.0
        steps.append({"step": int(r["step"]), "mode": r["mode"], "seg": seg,
                      "dl_T": delta, "l_T_after": lT[b],
                      "x_w": float(r["material_mm"]),
                      "arc": float(r["arc_mm"])})
    s0, s1 = int(recs[start]["step"]) - 1, int(recs[end]["step"])
    full = lT[s1] - lT[s0]
    seg_sum = sum(v["dl_T"] for v in per_seg.values())
    return {"run": str(run.relative_to(ROOT)), "junction": "J2",
            "window_steps": [s0, s1],
            "l_T_before": lT[s0], "l_T_after": lT[s1],
            "full_window_dl_T": full, "segment_sum_dl_T": seg_sum,
            "closure_residual": full - seg_sum,
            "per_segment": per_seg, "steps": steps}


def main():
    grp = geoms()
    out = {"note": "l_T 由 BranchGeom(b153) 从 run_nav 尖端三维位置独立重算；"
                   "每步增量归实际动作；闭合残差=完整窗口−分项和",
           "runs": []}
    for k, run in RUNS.items():
        r = recompute(run, grp)
        r["group"] = k
        out["runs"].append(r)
        if "error" in r:
            print(k, r["error"])
            continue
        print(f"{k}: window={r['window_steps']} l_T {r['l_T_before']:.4f}->"
              f"{r['l_T_after']:.4f} full={r['full_window_dl_T']:+.4f} "
              f"seg_sum={r['segment_sum_dl_T']:+.4f} "
              f"residual={r['closure_residual']:+.2e}")
        print("   segs:", {a: (b["n"], round(b["dl_T"], 4), round(b["ds_w"], 4),
                              round(b["dx_w"], 4), round(b["d_roll"], 3))
                           for a, b in r["per_segment"].items()})
    (HERE / "ablation_recompute_v3.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[recompute] written {HERE / 'ablation_recompute_v3.json'}")


if __name__ == "__main__":
    main()
