"""V3 批次收口：一致性、七项指标、候选统计、对比、指纹。

只读运行归档；不修改原始 run_nav/actions/safety。
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
TOOLS = HERE / "tools"
RESULTS = HERE / "results"
SUMMARY = HERE / "summary"


def run(cmd):
    p = subprocess.run([sys.executable] + cmd, capture_output=True, text=True)
    return p.returncode, p.stdout, p.stderr


def main() -> int:
    SUMMARY.mkdir(parents=True, exist_ok=True)
    runs = sorted(p for p in RESULTS.iterdir()
                  if p.is_dir() and p.name.startswith("v3_"))
    for run_dir in runs:
        tag = run_dir.name
        rc, out, err = run([
            str(TOOLS / "check_consistency.py"), "--run-dir", str(run_dir),
            "--out", str(SUMMARY / f"consistency_{tag}.json")])
        print(f"[consistency] {tag} rc={rc} {out.strip()[:200]} {err[-200:]}")
        rc, out, err = run([
            str(TOOLS / "analyze_local.py"), "--run-dir", str(run_dir),
            "--out", str(SUMMARY / f"analysis_{tag}.json")])
        print(f"[analysis] {tag} rc={rc} {err[-200:]}")
    rc, out, err = run([
        str(TOOLS / "candidate_summary.py"), "--root", str(RESULTS),
        "--out-csv", str(SUMMARY / "candidate_actions.csv"),
        "--out-summary", str(SUMMARY / "candidate_summary.json")])
    print(f"[candidates] rc={rc} {out[:500]} {err[-300:]}")
    rc, out, err = run([
        str(TOOLS / "compare_interventions.py"), "--root", str(RESULTS),
        "--out-json", str(SUMMARY / "compare_interventions.json"),
        "--out-csv", str(SUMMARY / "compare_interventions.csv")])
    print(f"[compare] rc={rc} {out[:800]} {err[-300:]}")
    rc, out, err = run([str(TOOLS / "fingerprints.py")])
    print(f"[fingerprints] rc={rc} {out[:500]} {err[-300:]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
