"""V5 反事实决策回放（离线，不启动 SOFA）。

用途（研究计划 §6A）：在 V4 rev5 归档的**历史观测**上运行 V5 决策链，
定位"首个动作分歧步"与预对齐触发点。这是历史观测上的反事实决策，
**不是**新物理轨迹——分歧步之后的历史观测不再代表 V5 动作的物理后果。

用法：
  python tools/replay_counterfactual_v5.py \
    --run ../branch_recovery_research_v4/results/b3d_c1_b22_B \
    --task <tasks/task_branch_22.json> --prefix prefixes/b22_B_s280.json \
    --out results/_cf_b22B_v5
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
V5 = HERE.parent
ENDO = V5.parents[1]
UNIFIED = ENDO / "diagnostics/unified_long_range_navigation_v1"
for _p in (V5, V5 / "controller", UNIFIED,
           ENDO / "diagnostics/long_range_dual_nav_v3",
           ENDO / "diagnostics/multi_path_long_range_validation_v1",
           ENDO / "diagnostics/practical_long_range_navigation_v1",
           ENDO / "diagnostics/practical_long_range_navigation_v3",
           ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402

from branch_entry import (EntryLimits, JunctionEntryMonitor,  # noqa: E402
                          build_junction_geoms)
from controller_v4 import LRConfig  # noqa: E402
from reference_path import (BranchSet, Polyline, _arc_lengths,  # noqa: E402
                            _curvature, _tangents)
from v5_controller import V5Controller  # noqa: E402


def make_ctrl(task: dict):
    rp = task["reference_path"]
    arr = np.load(ENDO / rp["file"]).astype(float) * 1000.0
    s = _arc_lengths(arr)
    ref = Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))
    bs = BranchSet(list(task["branch_set"]))
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    mons = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"],
                "target": j["outgoing_branch"].replace("brain_branch_", "b"),
                "competitors": [c.replace("brain_branch_", "b")
                                for c in j.get("competitors") or []]}
        mons[j["name"]] = JunctionEntryMonitor(
            junc, build_junction_geoms(junc, lines, radii), EntryLimits())
    juncs = [(j["name"], j["arc_on_reference_mm"]) for j in task["junctions"]]
    old_i = os.environ.get("RESEARCH_V5_INTERVENTION")
    old_o = os.environ.get("RESEARCH_OUTDIR")
    os.environ["RESEARCH_V5_INTERVENTION"] = "C1"
    os.environ["RESEARCH_OUTDIR"] = tempfile.mkdtemp(prefix="v5_cf_")
    ctrl = V5Controller(ref, juncs, rp["goal_mm"], entry_monitors=mons,
                        limits=EntryLimits(), roll_sign=1.0, cfg=LRConfig(),
                        step_dt=0.132, junction_checks=task["junction_checks"])
    if old_i is None:
        os.environ.pop("RESEARCH_V5_INTERVENTION", None)
    else:
        os.environ["RESEARCH_V5_INTERVENTION"] = old_i
    if old_o is None:
        os.environ.pop("RESEARCH_OUTDIR", None)
    else:
        os.environ["RESEARCH_OUTDIR"] = old_o
    return ctrl


def _st(rows: dict, recs: dict, cs: int):
    """决策步 cs 的观测状态：动作前状态（来自 actions.csv before 字段）+ 尖端（records[cs-1]）。"""
    row = rows.get(cs)
    if row is None:
        return None
    prev = recs.get(cs - 1)
    tip = np.asarray(prev["tip_pos_mm"], float) if prev else np.zeros(3)
    rot = None
    if prev and prev.get("rotations_rad") is not None:
        rot = float(np.asarray(prev["rotations_rad"]).reshape(-1)[0])
    branch = (prev or {}).get("branch") or {}
    return {
        "s_w": float(row["arc_w_before"]),
        "lateral_w": float((prev or {}).get("lateral_mm") or 0.0),
        "s_c": float(row.get("arc_c_before") or float(row["arc_w_before"])),
        "tip_w": tip,
        "tip_c": (np.asarray(prev["cath_tip_pos_mm"], float)
                  if prev and prev.get("cath_tip_pos_mm") else np.zeros(3)),
        "xtip_w": float(row["xtip_w_before"]),
        "xtip_c": float(row["xtip_c_before"]),
        "safety_ok": bool((prev or {}).get("safety", {}).get("ok", True)),
        "attribution": dict(branch.get("distances_mm") or {}),
        "spatial": (prev or {}).get("tip_spatial_distance_mm"),
        "vessel_clearance_at": lambda s, l: 1.0,
        "tan_w": (np.asarray(prev["tip_tangent"], float)
                  if prev and prev.get("tip_tangent") is not None else None),
        "tan_c": (np.asarray(prev["cath_tip_tangent"], float)
                  if prev and prev.get("cath_tip_tangent") is not None else None),
        "axis": (np.asarray(prev["tip_tangent"], float)
                 if prev and prev.get("tip_tangent") else np.array([0.0, 1.0, 0.0])),
        "bend": np.array([1.0, 0.0, 0.0]),
        "pure_roll_budget": 0, "clearance": {},
        "tip_angle_deg": float((prev or {}).get("tip_angle_vs_path_deg") or 0.0), "probe_done": True,
        "control_step": int(cs), "rot_w_actual": rot,
        "mode": row.get("mode"),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--prefix", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-steps", type=int, default=441)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)

    run = Path(args.run)
    task = json.loads(Path(args.task).read_text(encoding="utf-8"))
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = {int(r["step"]): r for r in nav["records"]
            if r.get("step") is not None}
    rows = {int(float(r["step"])): r for r in csv.DictReader(
        open(run / "actions.csv", encoding="utf-8"))}
    prefix = json.loads(Path(args.prefix).read_text(encoding="utf-8"))
    n_prefix = int(prefix.get("n_prefix") or 0)

    os.environ["RESEARCH_PREFIX"] = str(Path(args.prefix).resolve())
    ctrl = make_ctrl(task)
    report = {"schema": "v5_counterfactual_replay",
              "archived_run": str(run), "prefix": str(args.prefix),
              "n_prefix": n_prefix, "steps": []}
    first_div = None
    prefix_max_err = 0.0
    for cs in range(1, args.max_steps + 1):
        st = _st(rows, recs, cs)
        if st is None:
            break
        try:
            outd = ctrl.step(st)
        except Exception as exc:  # noqa: BLE001
            report["steps"].append({"cs": cs, "error":
                                    f"{type(exc).__name__}: {exc}"})
            report["crash_step"] = cs
            break
        a = outd.get("action")
        if a is not None:
            a = np.asarray(a, float).reshape(2, 2)
        archived = np.asarray(
            [float(x) for x in np.asarray(recs[cs].get("action"), float)
             .reshape(-1)], float)
        if a is not None:
            diff = float(np.max(np.abs(a.reshape(-1) - archived)))
        else:
            diff = None
        if cs <= n_prefix:
            prefix_max_err = max(prefix_max_err, float(diff or 0.0))
        step_rec = {"cs": cs, "mode": (outd.get("log") or {}).get("mode"),
                    "v5_action": (None if a is None
                                  else np.round(a.reshape(-1), 6).tolist()),
                    "archived_action": np.round(archived, 6).tolist(),
                    "diff": None if diff is None else round(float(diff), 6)}
        if (first_div is None and cs > n_prefix and
                (a is None or diff > 1e-6)):
            first_div = cs
            step_rec["first_divergence"] = True
        report["steps"].append(step_rec)
        if ctrl.stop_reason and cs > n_prefix:
            report["stop_reason"] = ctrl.stop_reason
            report["stop_step"] = cs
            break
        if first_div is not None:
            break
    report["first_divergence_step"] = first_div
    report["prefix_max_action_err"] = round(prefix_max_err, 9)
    # 拷贝反事实事件（预对齐触发证据）
    events = []
    try:
        ctrl._v4_fh.flush()
    except Exception:
        pass
    import glob
    for p in glob.glob(os.path.join(ctrl._outdir, "v4_events.jsonl")):
        events = [json.loads(l) for l in open(p, encoding="utf-8")]
    report["candidate_events"] = [e for e in events if e.get("event") in ("exit_direction_decision", "progress_decision", "low_transmission_probe", "v4_target_recovered")]
    report["cf_events"] = [e for e in events if e.get("event", "").startswith(
        ("v4_prealign", "v4_exit_certified", "v4_competitor_captured",
         "v4_repeat_loop", "v4_after_release"))]
    (out / "counterfactual_v5.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({
        "first_divergence_step": first_div,
        "prefix_max_action_err": report["prefix_max_action_err"],
        "n_steps": len(report["steps"]),
        "prealign_events": [e.get("event") for e in report["cf_events"]],
        "out": str(out)}, ensure_ascii=False))
    return int("crash_step" in report or prefix_max_err > 1e-6)


if __name__ == "__main__":
    raise SystemExit(main())
