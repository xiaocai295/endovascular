"""统一离线重评价（v3 计划书 §5.2/§5.3）：同一评价器、同一参数处理全部可比历史记录。

对每个 run 的 run_nav.json 逐环境步重建：
  - 目标支首次进入 / 严格连续确认 / 控制容差确认
  - 竞争支首次进入 / 锁定 C* 的退出事件 / 恢复确认
  - 最大安全推进弧长 / 分叉真实通过顺序
输出：analysis/offline_reevaluation_v3.json + .md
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
sys.path.insert(0, str(V3 / "controllers"))

from branch_entry import BranchGeom, build_junction_geoms  # noqa: E402
from branch_state_v3 import (COMPETITOR, JUNCTION_UNKNOWN,  # noqa: E402
                             OBSERVATION_INVALID, OUTSIDE_LOCAL_REGION, TARGET,
                             JunctionStateEvaluatorV3)

BRANCHES_JSON = ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
TASK = V3 / "tasks/task_A_branch_137.json"
DEFAULT_RUNS = [
    "practical_long_range_navigation_v3/runs/D2_goal",
    "practical_long_range_navigation_v2/runs/D_p2exact",
    "practical_long_range_navigation_v2/runs/E_tol",
    "practical_long_range_navigation_v2/runs/A_phase",
    "practical_long_range_navigation_v2/runs/C_ratchet",
    "practical_long_range_navigation_v2/runs/B_long",
    "dual_device_bifurcation_mechanism_v1/runs/FSM_b137",
    "dual_device_bifurcation_mechanism_v2/runs/V2_TAL3",
    "dual_device_bifurcation_mechanism_v2/runs/V2_WRONG2",
]


def key_of(name: str) -> str:
    return name.replace("brain_branch_", "b")


def load_geoms(cfg=None):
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
                "competitors": [key_of(c) for c in j.get("competitors") or []],
                "incoming": key_of(j["incoming_branch"])}
        grp = build_junction_geoms(junc, lines, radii)
        inc = junc["incoming"]
        if inc in lines and inc not in grp:
            grp[inc] = BranchGeom.from_points(inc, lines[inc],
                                              np.asarray(j["point_mm"], float),
                                              radii.get(inc))
        out[j["name"]] = {"cfg": junc, "grp": grp,
                          "ev": JunctionStateEvaluatorV3(junc, grp, cfg)}
    return task, out


def reeval_run(run_dir: Path, geoms, cfg) -> dict:
    rn = run_dir / "run_nav.json"
    d = json.loads(rn.read_text(encoding="utf-8"))
    recs = d.get("records") or []
    out = {"run": str(run_dir.relative_to(ROOT)),
           "task_id": (d.get("summary") or {}).get("task_id"),
           "stop_reason": (d.get("summary") or {}).get("stop_reason"),
           "n_records": len(recs), "junctions": {}}
    max_arc_safe = None
    for r in recs:
        if not bool((r.get("safety") or {}).get("ok")):
            continue
        a = r.get("arc_mm")
        if a is None:
            continue
        max_arc_safe = float(a) if max_arc_safe is None else max(max_arc_safe, float(a))
    out["max_safe_arc_mm"] = max_arc_safe
    for jn, g in geoms.items():
        ev = g["ev"]
        hist = []
        first_target = None
        strict_confirm = None
        tol_confirm = None
        first_comp = None
        comp_id = None
        comp_max_depth = None
        comp_depth_at_first = None
        exit_ev = None
        reenter_target = None
        state_counts = {}
        series = []
        for r in recs:
            s_w = r.get("arc_mm")
            if s_w is None or abs(float(s_w) - ev.arc) > 12.0:
                continue
            tip = r.get("tip_pos_mm")
            safe = bool((r.get("safety") or {}).get("ok"))
            js = ev.evaluate(tip, float(s_w), safe, step=int(r.get("step", -1)))
            js["parent"] = ev.parent_membership(tip, float(s_w))
            hist.append(js)
            state_counts[js["state"]] = state_counts.get(js["state"], 0) + 1
            series.append({
                "step": js["step"], "s_w": round(float(s_w), 3),
                "state": js["state"],
                "d_t": None if js["d_target"] is None else round(js["d_target"], 4),
                "depth_t": (None if js["depth_target"] is None
                            else round(js["depth_target"], 4)),
                "comp": js["competitor_id"],
                "d_c": js["d_comp_min"],
                "adv_abs": None if js["adv_abs_best"] is None else round(js["adv_abs_best"], 3),
                "adv_norm": None if js["adv_norm_best"] is None else round(js["adv_norm_best"], 3),
                "parent_inside": bool(js["parent"].get("inside")),
                "reasons": js["reasons"]})
            if js["state"] == TARGET:
                if first_target is None:
                    first_target = js["step"]
                    tol_confirm = js["step"]
                if reenter_target is None and first_comp is not None:
                    reenter_target = js["step"]
                w = JunctionStateEvaluatorV3.window_all(
                    hist, TARGET, 4, require_safety=True)
                if strict_confirm is None and w.get("ok"):
                    adv = JunctionStateEvaluatorV3.advance(hist, 4, "depth_target")
                    if (adv is not None and adv >= 0.20
                            and (js["depth_target"] or 0.0) >= 1.0):
                        strict_confirm = js["step"]
            if js["state"] == COMPETITOR:
                if first_comp is None:
                    first_comp = js["step"]
                    comp_id = js["competitor_id"]
                    comp_depth_at_first = js["competitors"][comp_id]["depth_mm"]
                if comp_id is not None:
                    cv = js["competitors"].get(comp_id) or {}
                    dep = cv.get("depth_mm")
                    if dep is not None and (comp_max_depth is None or dep > comp_max_depth):
                        comp_max_depth = float(dep)
                if exit_ev is None and comp_id is not None:
                    ex = JunctionStateEvaluatorV3.window_exit(
                        hist, comp_id, 3, depth_max_mm=0.55, tol_mm=0.10)
                    if ex.get("ok"):
                        exit_ev = {"step": js["step"], "evidence": ex.get("evidence")}
        out["junctions"][jn] = {
            "arc": ev.arc, "target": ev.target, "competitors": ev.competitors,
            "state_counts": state_counts,
            "first_target_step": first_target,
            "tol_confirm_step": tol_confirm,
            "strict_confirm_step": strict_confirm,
            "first_competitor_step": first_comp,
            "competitor_id": comp_id,
            "competitor_depth_at_first_mm": comp_depth_at_first,
            "competitor_max_depth_mm": comp_max_depth,
            "competitor_exit": exit_ev,
            "target_reentry_after_competitor_step": reenter_target,
            "n_comp_frames": state_counts.get(COMPETITOR, 0),
            "n_unknown_frames": state_counts.get(JUNCTION_UNKNOWN, 0),
            "n_invalid_frames": state_counts.get(OBSERVATION_INVALID, 0),
            "n_outside_frames": state_counts.get(OUTSIDE_LOCAL_REGION, 0),
            "series": series,
        }
    # 通过顺序（按严格确认 step）
    order = []
    for jn, v in out["junctions"].items():
        st = v["strict_confirm_step"]
        if st is not None:
            order.append((st, jn))
    out["junction_pass_order"] = [jn for _, jn in sorted(order)]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cfg", default=None, help="JSON 覆盖评价参数")
    ap.add_argument("--out", default=str(HERE / "offline_reevaluation_v3.json"))
    ap.add_argument("--runs", nargs="*", default=None)
    args = ap.parse_args()
    cfg = None if args.cfg is None else json.loads(Path(args.cfg).read_text())
    task, geoms = load_geoms(cfg)
    runs = args.runs or [str(ROOT / "diagnostics" / r) for r in DEFAULT_RUNS]
    res = {"task": str(TASK), "cfg": (cfg or "DEFAULTS_V3"),
           "arcs": {jn: g["ev"].arc for jn, g in geoms.items()},
           "runs": []}
    for rd in runs:
        p = Path(rd)
        if not (p / "run_nav.json").exists():
            res["runs"].append({"run": str(rd), "error": "run_nav_missing"})
            continue
        res["runs"].append(reeval_run(p, geoms, cfg))
    Path(args.out).write_text(json.dumps(res, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    # 摘要
    lines = ["| run | stop | max_safe_arc | J1 strict | J2 entC(step/depth) | J2 exit | J2 strict | J3 strict |",
             "|---|---|---|---|---|---|---|---|"]
    for r in res["runs"]:
        if "error" in r:
            lines.append(f"| {r['run']} | {r['error']} | | | | | | |")
            continue
        j = r["junctions"]

        def f(jn, k):
            v = j[jn][k]
            return "—" if v is None else str(v)
        j2c = j["J2"]["first_competitor_step"]
        j2d = j["J2"]["competitor_max_depth_mm"]
        lines.append(
            f"| {Path(r['run']).name} | {r['stop_reason']} | "
            f"{'—' if r['max_safe_arc_mm'] is None else round(r['max_safe_arc_mm'], 2)} | "
            f"{f('J1','strict_confirm_step')} | "
            f"{'—' if j2c is None else str(j2c) + '/' + ('%.2f' % j2d if j2d else '?')} | "
            f"{f('J2','competitor_exit')} | "
            f"{f('J2','strict_confirm_step')} | {f('J3','strict_confirm_step')} |")
    md = HERE / "offline_reevaluation_v3.md"
    md.write_text("# 统一离线重评价（v3 评价器）\n\n" + "\n".join(lines) + "\n",
                  encoding="utf-8")
    print("\n".join(lines), flush=True)
    print(f"[reeval] written {args.out}", flush=True)


if __name__ == "__main__":
    main()
