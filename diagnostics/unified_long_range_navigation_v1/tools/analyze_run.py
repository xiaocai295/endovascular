"""统一长程运行判定与 MULTI_PATH_RESULTS.csv 生成。

只读 run_nav.json / verification*.json，按冻结判据给出
PASS / FAIL / INCOMPLETE / UNVERIFIED / NOT_RUN / VERSION_MISMATCH。
不修改运行产物（verdict.json 仅在 --force 或不存在时写入）。

状态语义（本轮修正）
--------------------
- `PASS`：冻结到达判据 + 安全 + 独立认证全部成立；
- `FAIL`：控制决策明确失败（`j2_*` 搜索/预算耗尽、安全锁存、控制器停止），
  证据充分，且安全指标本身无违规；
- `INCOMPLETE`：预算或外部原因截断（`wall_budget`、`max_nav_steps`、
  `interrupted`、`step_timeout`、`exception`、`partial`）——证据不足，
  不等同于能力失败；
- `UNVERIFIED`：产物存在但缺少认证所需的关键字段（历史归档）；
- `NOT_RUN`：没有 run_nav.json；
- `VERSION_MISMATCH`：归档源码与当前工作区/可检出提交不一致，认证不可比。

控制步一律取 `n_control_steps`（只统计真实下发动作的周期），
`n_env_steps` 仅作为旧归档回退并标注来源。
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
RESULTS = UNIFIED / "results"

EXCLUDED_PREFIX = ("archive",)

BUDGET_STOPS = ("wall_budget", "max_nav_steps", "interrupted",
                "step_timeout", "budget")
FAIL_STOPS_PREFIX = ("j2_search_exhausted", "j2_no_progress", "j2_exit_unverified",
                     "j2_give_up", "recovery_budget", "safety_latch",
                     "safety_stop", "junction_entry_failed", "no_net_progress")

CSV_FIELDS = ["run", "task_id", "controller", "evidence_kind", "n_steps",
              "n_steps_source", "n_substeps", "final_arc_mm", "goal_distance_mm",
              "lateral_mm", "branch", "target_branch", "min_gap_mm",
              "stop_reason", "status", "failure_layer", "verification_status",
              "why"]

SAFETY_STOPS = ("safety_latch", "safety_stop", "capsule_refined")


def _failure_layer(stop: str) -> str:
    """失败层次：安全层（锁存/安全停止）与控制器决策分离，不混为“控制失败”。"""
    s = str(stop or "")
    if any(k in s for k in SAFETY_STOPS):
        return "safety_layer"
    if s == "goal_reached":
        return "none"
    if any(p in s for p in BUDGET_STOPS) or s.startswith("exception"):
        return "budget_or_infra"
    return "control_decision"


def _status_from_stop(stop: str) -> str:
    s = str(stop or "")
    if s == "goal_reached":
        return "PASS"
    if any(s.startswith(p) for p in FAIL_STOPS_PREFIX):
        return "FAIL"
    if any(p in s for p in BUDGET_STOPS):
        return "INCOMPLETE"
    if s.startswith("exception"):
        return "INCOMPLETE"
    return "FAIL"


def analyze(run_dir: Path, run_verify: bool = True) -> dict:
    p = run_dir / "run_nav.json"
    if not p.is_file():
        return {"run": run_dir.name, "status": "NOT_RUN",
                "why": "run_nav.json missing"}
    s = json.loads(p.read_text(encoding="utf-8"))["summary"]
    arr = s.get("arrival") or {}
    arrival_cfg = s.get("arrival_criteria") or {}
    target = (arrival_cfg.get("target_branch") or "").replace(
        "brain_branch_", "b")
    if not target:
        target = (arr.get("topology_evidence") or {}).get("target_branch") or ""
    n_steps = s.get("n_control_steps")
    n_steps_src = "n_control_steps"
    if n_steps is None:
        n_steps = s.get("n_env_steps")
        n_steps_src = "n_env_steps(fallback)"
    if not target:
        st = _status_from_stop(s.get("stop_reason"))
        return {
            "run": run_dir.name, "task_id": s.get("task_id"),
            "evidence_kind": ("current_run" if s.get("case")
                              == "unified_long_range_navigation_v1"
                              else "historical_artifact"),
            "status": "UNVERIFIED",
            "why": f"missing_target_branch_evidence;stop={s.get('stop_reason')}",
            "n_steps": n_steps, "n_steps_source": n_steps_src,
            "n_substeps": s.get("n_substeps"),
            "final_arc_mm": s.get("final_arc_mm"),
            "goal_distance_mm": s.get("final_goal_distance_mm"),
            "stop_reason": s.get("stop_reason"),
            "failure_layer": _failure_layer(s.get("stop_reason")),
            "derived_from_stop": st,
        }
    branch = (arr.get("branch") or {}).get("nearest")
    te = arr.get("topology_evidence") or {}
    topology_ok = (te.get("nearest") == target
                   and te.get("margin_mm") is not None
                   and float(te["margin_mm"]) >= 0.20)
    pre = s.get("preflight") or {}
    checks = {
        "goal_distance_ok": (s.get("final_goal_distance_mm") is not None
                             and float(s["final_goal_distance_mm"]) <= 2.0),
        "arc_progress_ok": (s.get("final_arc_mm") is not None
                            and pre.get("reference_path_length_mm") is not None
                            and float(s["final_arc_mm"])
                            >= float(pre["reference_path_length_mm"]) - 2.0),
        "lateral_ok": (arr.get("lateral_mm") is not None
                       and float(arr["lateral_mm"]) <= 1.0),
        "branch_ok": (target != "" and branch == target),
        "topology_ok": bool(topology_ok),
        "safety_ok": (int(s.get("n_substeps_below_minus_tol", 1)) == 0
                      and int(s.get("n_refinement_failed_substeps", 1)) == 0
                      and float(s.get("min_surface_gap_all_substeps_mm",
                                      -1) or -1) >= -0.02),
        "no_safety_latch": not bool(s.get("safety_stopped", False)),
        "no_sim_error": (not bool((s.get("preflight") or {}).get(
            "simulation_error", False))
            and not bool(s.get("exception"))
            and not bool(s.get("partial", False))),
        "goal_reached": s.get("stop_reason") == "goal_reached",
    }
    ok = all(checks.values()) and bool(s.get("arrived"))
    stop_status = _status_from_stop(s.get("stop_reason"))
    if ok:
        status = "PASS"
        why = ""
    elif stop_status == "INCOMPLETE":
        status = "INCOMPLETE"
        why = f"stop={s.get('stop_reason')}"
    else:
        status = "FAIL"
        why = ",".join(k for k, v in checks.items() if not v) \
            or f"stop={s.get('stop_reason')}"
    row = {
        "run": run_dir.name,
        "task_id": s.get("task_id"),
        "controller": s.get("controller_class"),
        "evidence_kind": ("current_run" if s.get("case")
                          == "unified_long_range_navigation_v1"
                          else "historical_artifact"),
        "n_steps": n_steps,
        "n_steps_source": n_steps_src,
        "n_substeps": s.get("n_substeps"),
        "final_arc_mm": s.get("final_arc_mm"),
        "goal_distance_mm": s.get("final_goal_distance_mm"),
        "lateral_mm": arr.get("lateral_mm"),
        "branch": branch,
        "target_branch": target,
        "min_gap_mm": s.get("min_surface_gap_all_substeps_mm"),
        "stop_reason": s.get("stop_reason"),
        "failure_layer": _failure_layer(s.get("stop_reason")),
        "state_counts": s.get("state_counts"),
        "checks": checks,
        "status": status,
        "why": why,
        "verification_status": None,
    }
    # 当前统一入口的运行必须通过独立认证工具（不信任自评字段）
    if run_verify and row["evidence_kind"] == "current_run":
        try:
            sys.path.insert(0, str(HERE))
            from verify_run import verify  # noqa: PLC0415
            v = verify(run_dir)
            row["verification_status"] = v["status"]
            row["verification_reasons"] = v["reasons"]
            row["verification_checks"] = {c["id"]: c["status"]
                                          for c in v["checks"]}
            if v["status"] == "VERSION_MISMATCH":
                row["status"] = "VERSION_MISMATCH"
                row["why"] = "verification:" + ",".join(v["reasons"])
            elif row["status"] == "PASS" and v["status"] != "PASS":
                # 自评 PASS 但独立认证未通过：以认证为准
                row["status"] = v["status"]
                row["why"] = "verification:" + ",".join(v["reasons"])
            # 非 PASS 的状态不被认证“升级”：预算截断仍是 INCOMPLETE，
            # 控制失败仍是 FAIL，不做跨类覆盖
        except Exception as exc:  # noqa: BLE001
            row["verification_status"] = "ERROR"
            row["verification_reasons"] = [f"{type(exc).__name__}: {exc}"]
            row["status"] = "INCOMPLETE"
            row["why"] = "verification_error"
    return row


def _iter_runs(root: Path):
    for d in sorted(root.iterdir()):
        if not d.is_dir() or d.name.startswith(EXCLUDED_PREFIX):
            continue
        yield d


def rebuild(root: Path, outdir: Path, include_dev: bool = True) -> list:
    rows = []
    for d in _iter_runs(root):
        name = d.name
        if not (name.startswith("final_") or name.startswith("formal_")
                or (include_dev and name.startswith("dev_branch_"))):
            continue
        try:
            rows.append(analyze(d))
        except Exception as exc:  # noqa: BLE001
            rows.append({"run": name, "status": "INCOMPLETE",
                         "why": f"analyze_error:{type(exc).__name__}: {exc}"})
    outs = []
    for r in rows:
        if r.get("evidence_kind") is None:
            continue
        outs.append({k: r.get(k) for k in CSV_FIELDS})
    with open(outdir / "MULTI_PATH_RESULTS.csv", "w", newline="",
              encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=CSV_FIELDS)
        w.writeheader()
        w.writerows(outs)
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", default=None)
    ap.add_argument("--outdir", default=str(UNIFIED))
    ap.add_argument("--rebuild", action="store_true",
                    help="扫描 results/ 下全部正式运行并重建 MULTI_PATH_RESULTS.csv")
    ap.add_argument("--force", action="store_true",
                    help="允许覆盖已存在的 verdict.json（默认不覆盖历史证据）")
    args = ap.parse_args(argv)
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    if args.rebuild:
        rows = rebuild(RESULTS, outdir)
        summary = {}
        for r in rows:
            summary[r["status"]] = summary.get(r["status"], 0) + 1
        print(json.dumps({"n_runs": len(rows), "by_status": summary},
                         ensure_ascii=False))
        return 0
    if not args.run_dir:
        print("需要 --run-dir 或 --rebuild")
        return 2
    run_dir = Path(args.run_dir)
    row = analyze(run_dir)
    vp = run_dir / "verdict.json"
    if args.force or not vp.exists():
        vp.write_text(json.dumps(row, ensure_ascii=False, indent=1),
                      encoding="utf-8")
    else:
        print(f"[skip] {vp} 已存在，未覆盖（--force 可覆盖）")
    csv_path = outdir / "MULTI_PATH_RESULTS.csv"
    rows = []
    if csv_path.is_file():
        with open(csv_path, encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
    rows = [r for r in rows if r.get("run") != row["run"]]
    rows.append({k: row.get(k) for k in CSV_FIELDS})
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(json.dumps({"run": row["run"], "status": row["status"],
                      "why": row["why"]}, ensure_ascii=False))
    return 0 if row["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
