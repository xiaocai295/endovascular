"""把 run 产物补齐为计划书要求的统一清单（只新增别名/派生文件，不修改原始产物）。

生成：
  controller_events.jsonl   ← tal_trace.jsonl（逐事件，含 legacy_blocked/交接/确认）
  branch_state_trace.jsonl  ← 由 run_nav 逐环境步 + v3 评价器离线重建（每个分叉每步一条）
  recovery_events.json      ← tal_episodes.json（回合级事件/链）
  resource_usage.csv        ← runs/_monitor/monitor_v3.csv 中该 run 的行
  stop_reason.json          ← run_nav.summary + STOP 文件（若存在）
"""
from __future__ import annotations

import csv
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
from branch_state_v3 import JunctionStateEvaluatorV3        # noqa: E402

BRANCHES = ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
TASK = V3 / "tasks/task_A_branch_137.json"


def key_of(n):
    return n.replace("brain_branch_", "b")


def geoms():
    task = json.loads(TASK.read_text(encoding="utf-8"))
    by = {b["name"]: b for b in json.loads(BRANCHES.read_text())["branches"]}
    out = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"], "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []],
                "incoming": key_of(j["incoming_branch"])}
        names = [j["outgoing_branch"], j["incoming_branch"]] + list(j.get("competitors") or [])
        lines = {n: np.asarray(by[n]["coordinates"], float) for n in names if n in by}
        radii = {n: np.asarray(by[n]["radii"], float) for n in names if n in by}
        grp = build_junction_geoms(junc, lines, radii)
        inc = junc["incoming"]
        if inc not in grp and j["incoming_branch"] in lines:
            grp[inc] = BranchGeom.from_points(inc, lines[j["incoming_branch"]],
                                              np.asarray(j["point_mm"], float),
                                              radii.get(j["incoming_branch"]))
        out[j["name"]] = JunctionStateEvaluatorV3(junc, grp)
    return out


def main(run_dirs):
    evs = geoms()
    mon = V3 / "runs/_monitor/monitor_v3.csv"
    mon_rows = []
    if mon.exists():
        with open(mon, newline="", encoding="utf-8") as f:
            mon_rows = list(csv.DictReader(f))
    for rd in run_dirs:
        run = Path(rd)
        if not run.is_absolute():
            run = V3 / "runs" / run
        name = run.name
        rn = run / "run_nav.json"
        if not rn.exists():
            print(f"[skip] {name}: no run_nav.json")
            continue
        d = json.loads(rn.read_text(encoding="utf-8"))
        recs = d.get("records") or []
        # ---- controller_events.jsonl ----
        tr = run / "tal_trace.jsonl"
        if tr.exists():
            (run / "controller_events.jsonl").write_text(
                tr.read_text(encoding="utf-8"), encoding="utf-8")
        # ---- branch_state_trace.jsonl（离线重建，逐分叉逐帧） ----
        lines = []
        for r in recs:
            sw = r.get("arc_mm")
            if sw is None:
                continue
            for jn, ev in evs.items():
                if abs(float(sw) - ev.arc) > 12.0:
                    continue
                js = ev.evaluate(r["tip_pos_mm"], float(sw),
                                 bool((r.get("safety") or {}).get("ok")),
                                 step=int(r["step"]))
                js["parent"] = ev.parent_membership(r["tip_pos_mm"], float(sw))
                js.pop("cfg", None)
                js.pop("tip", None)
                lines.append(json.dumps(js, ensure_ascii=False, default=float))
        (run / "branch_state_trace.jsonl").write_text("\n".join(lines),
                                                      encoding="utf-8")
        # ---- recovery_events.json ----
        ep = run / "tal_episodes.json"
        if ep.exists():
            (run / "recovery_events.json").write_text(ep.read_text(encoding="utf-8"),
                                                      encoding="utf-8")
        # ---- resource_usage.csv ----
        rows = [r for r in mon_rows if r.get("run") == name]
        if rows:
            with open(run / "resource_usage.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
        # ---- stop_reason.json ----
        stop = run / "STOP"
        info = {}
        if stop.exists():
            try:
                info = json.loads(stop.read_text(encoding="utf-8"))
            except Exception:
                info = {"raw": stop.read_text(encoding="utf-8", errors="ignore")}
        s = d.get("summary") or {}
        (run / "stop_reason.json").write_text(json.dumps({
            "run": name, "stop_reason": s.get("stop_reason"),
            "stop_file": info or None,
            "n_env_steps": s.get("n_env_steps"),
            "max_arc_mm": s.get("max_arc_mm"),
            "arrived": s.get("arrived"),
            "resource_snapshot": {k: rows[-1].get(k) for k in
                                  ("rss_mb", "threads", "avail_gb", "disk_gb")}
            if rows else None}, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[archive] {name}: branch_trace={len(lines)} lines, "
              f"resource_rows={len(rows)}, stop={s.get('stop_reason')}")


if __name__ == "__main__":
    main(sys.argv[1:] or ["A_wrong_exit_b137_r2", "B_full_b137_r2"])
