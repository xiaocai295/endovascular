"""V5 收口：对所有正式运行生成一致性/分析/汇总产物，失败必须传播。

修复（指令 §7.4）：
- 不再调用不存在的 V4 脚本（analyze_v4 / check_gate_v4 / candidate_summary_v4
  / compare_methods_v4 均非 V5 工具）；
- 一致性、分析、原生 entry_eval 产物缺失或检查失败 → 外层返回非零；
- 所有含 run_nav.json 的运行全部进入汇总（禁止只汇总部分成功运行），
  不完整运行显式标记 INCOMPLETE 而非跳过。

用法：
  python tools/finalize_v5.py [--root results] [--only tag1,tag2] \
      [--expect tag1,tag2] [--out summary/finalize_v5.json]
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
V5 = HERE.parent
RESULTS = V5 / "results"
SUMMARY = V5 / "summary"

REQUIRED_FILES = ("run_nav.json", "v4_versions.json", "v4_manifest.json",
                  "entry_eval.json")


def _run(cmd):
    return subprocess.run([sys.executable] + cmd, capture_output=True,
                          text=True)


def _json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(RESULTS))
    ap.add_argument("--only", default="")
    ap.add_argument("--expect", default="")
    ap.add_argument("--out", default=str(SUMMARY / "finalize_v5.json"))
    args = ap.parse_args()
    root = Path(args.root)
    only = {x for x in args.only.split(",") if x}
    expect = {x for x in args.expect.split(",") if x}
    runs = sorted(p for p in root.iterdir() if p.is_dir()
                  and (p / "run_nav.json").is_file())
    if only:
        runs = [p for p in runs if p.name in only]
    SUMMARY.mkdir(parents=True, exist_ok=True)
    out = {"schema": "branch_recovery_research_v5_finalize",
           "root": str(root), "runs": {}, "errors": []}
    failed = False
    missing_expected = sorted(expect - {p.name for p in runs})
    if missing_expected:
        out["errors"].append(
            {"kind": "expected_run_missing", "runs": missing_expected})
        failed = True
    for run in runs:
        row = {"run": run.name}
        miss = [f for f in REQUIRED_FILES if not (run / f).is_file()]
        row["missing_files"] = miss
        if miss:
            row["complete"] = False
            out["errors"].append(
                {"kind": "missing_result_files", "run": run.name,
                 "files": miss})
            failed = True
        else:
            row["complete"] = True
        nav = _json(run / "run_nav.json", {}) or {}
        summ = nav.get("summary") or {}
        row["task_id"] = summ.get("task_id")
        row["stop_reason"] = summ.get("stop_reason")
        row["arrived"] = bool(summ.get("arrived"))
        row["n_control_steps"] = summ.get("n_control_steps")
        row["executed_substeps"] = summ.get("executed_substeps")
        c = _run([str(HERE / "check_consistency_v5.py"), "--run-dir", str(run)])
        row["consistency_rc"] = c.returncode
        if c.returncode != 0:
            out["errors"].append({"kind": "consistency_failed",
                                  "run": run.name,
                                  "detail": c.stdout.strip()[-400:]})
            failed = True
        a = _run([str(HERE / "analyze_v5.py"), "--root", str(run)])
        row["analyze_rc"] = a.returncode
        if a.returncode != 0:
            out["errors"].append({"kind": "analyze_failed",
                                  "run": run.name,
                                  "detail": a.stdout.strip()[-400:]})
            failed = True
        analysis = _json(run / "analysis_v4.json", {}) or {}
        strict = analysis.get("strict_sustained") or []
        row["strict_sustained"] = [
            {"entry_step": s.get("entry_step"), "junction": s.get("junction"),
             "target_branch": s.get("target_branch"),
             "status": s.get("status"), "why": s.get("why")}
            for s in strict]
        native = analysis.get("native_entry_eval") or {}
        row["native_entry_eval_summary"] = (
            native.get("summary") if isinstance(native, dict) else None)
        out["runs"][run.name] = row
    # 汇总（仅从 run 内归档读取，不依赖任何外部脚本）
    events = {"schema": "v5_recovery_events", "runs": {}}
    for run in runs:
        p = run / "v4_events.jsonl"
        ev = []
        if p.is_file():
            for line in p.read_text(encoding="utf-8").splitlines():
                try:
                    e = json.loads(line)
                except Exception:
                    continue
                if str(e.get("event", "")).startswith(("v4_competitor",
                                                       "v4_exit",
                                                       "v4_release",
                                                       "v4_over_retract",
                                                       "v4_reapproach",
                                                       "v4_search",
                                                       "v4_phase_search",
                                                       "v4_target",
                                                       "v4_stop")):
                    ev.append(e)
        events["runs"][run.name] = ev
    (SUMMARY / "recovery_events.json").write_text(
        json.dumps(events, ensure_ascii=False, indent=1, default=str),
        encoding="utf-8")
    src = V5 / "audit/reapproach_candidate_starts.csv"
    dst = SUMMARY / "reapproach_metrics.csv"
    if src.is_file():
        dst.write_text(src.read_text(encoding="utf-8"), encoding="utf-8")
    idx = SUMMARY / "run_index_v5.csv"
    with idx.open("w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["run", "task_id", "stop_reason", "arrived",
                    "n_control_steps", "executed_substeps", "complete",
                    "consistency_rc", "analyze_rc", "strict_sustained"])
        for run in runs:
            row = out["runs"][run.name]
            w.writerow([run.name, row.get("task_id"), row.get("stop_reason"),
                        row.get("arrived"), row.get("n_control_steps"),
                        row.get("executed_substeps"), row.get("complete"),
                        row.get("consistency_rc"), row.get("analyze_rc"),
                        json.dumps(row.get("strict_sustained") or [],
                                   ensure_ascii=False)])
    out["exit"] = "FAIL" if failed else "OK"
    out["n_runs"] = len(runs)
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1,
                                         default=str), encoding="utf-8")
    print(json.dumps({"n_runs": len(runs), "exit": out["exit"],
                      "errors": out["errors"][:8]}, ensure_ascii=False,
                     default=str))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
