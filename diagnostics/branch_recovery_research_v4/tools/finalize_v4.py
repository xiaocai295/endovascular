"""V4 收口：对所有已完成运行生成一致性/分析/候选/对照与汇总产物。

用法：
  python tools/finalize_v4.py [--root results] [--only tag1,tag2]
"""
from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
V4 = HERE.parent
RESULTS = V4 / "results"
SUMMARY = V4 / "summary"


def _run(cmd):
    return subprocess.run([sys.executable] + cmd, capture_output=True,
                          text=True)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(RESULTS))
    ap.add_argument("--only", default="")
    args = ap.parse_args()
    root = Path(args.root)
    only = set(x for x in args.only.split(",") if x)
    runs = sorted(p for p in root.iterdir() if p.is_dir()
                  and (p / "run_nav.json").is_file())
    if only:
        runs = [p for p in runs if p.name in only]
    SUMMARY.mkdir(parents=True, exist_ok=True)
    out = {"runs": {}}
    for run in runs:
        c = _run([str(HERE / "check_consistency_v4.py"), "--run-dir", str(run)])
        a = _run([str(HERE / "analyze_v4.py"), "--root", str(run)])
        g = None
        if run.name.startswith(("b1", "b2", "b3", "b4", "b5")):
            g = _run([str(HERE / "check_gate_v4.py"), "--run-dir", str(run)])
        out["runs"][run.name] = {
            "consistency_rc": c.returncode,
            "analyze_rc": a.returncode,
            "gate_rc": None if g is None else g.returncode,
            "consistency_stdout": c.stdout.strip()[-500:],
        }
    # 汇总候选生命周期（覆盖所有运行的 v4_events）
    _run([str(HERE / "candidate_summary_v4.py"), "--root", str(root),
          "--out", str(SUMMARY / "candidates_v4.json")])
    _run([str(HERE / "compare_methods_v4.py"), "--v4-root", str(root),
          "--out-dir", str(SUMMARY)])
    # 恢复事件汇总
    events = {"schema": "v4_recovery_events", "runs": {}}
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
    # 相位响应与重新接近指标
    cand = SUMMARY / "candidates_v4.csv"
    if cand.is_file():
        (SUMMARY / "phase_response.csv").write_text(
            cand.read_text(encoding="utf-8"), encoding="utf-8")
    src = V4 / "audit/reapproach_candidate_starts.csv"
    dst = SUMMARY / "reapproach_metrics.csv"
    if src.is_file():
        dst.write_text(src.read_text(encoding="utf-8"), encoding="utf-8")
    print(json.dumps({k: v for k, v in out["runs"].items()},
                     ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
