#!/usr/bin/env python
"""并行运行 51→116 最小补充验证；每 case 独立进程 + 独立日志。"""
from __future__ import annotations

import argparse
import csv
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed

HERE = os.path.dirname(os.path.abspath(__file__))
RUNNER = os.path.join(HERE, "run_complete.py")
ENV_KEYS = ["COMPLETE_REF", "COMPLETE_SPLIT", "COMPLETE_PRE_HOLD",
            "COMPLETE_PULSE_MM", "COMPLETE_HOLD", "COMPLETE_MAX_PULSES",
            "COMPLETE_REF_PATH", "COMPLETE_CASE"]


def cmd(case, out_dir):
    return [sys.executable, "-u", RUNNER,
            "--case-id", case["case_id"],
            "--impl", "nonmp",
            "--seed", str(case.get("seed", 2)),
            "--policy", "multi_stage",
            "--steps", str(case["steps"]),
            "--stop-s-mm", str(case.get("stop_s_mm", 120.0)),
            "--wall-min", str(case.get("wall_min", 90.0)),
            "--out-dir", out_dir,
            "--markers"]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cases", required=True)
    p.add_argument("--workers", type=int, default=2)
    p.add_argument("--out-dir", default=os.path.join(HERE, "trajectories"))
    p.add_argument("--log-dir", default=os.path.join(HERE, "logs"))
    p.add_argument("--manifest", default=os.path.join(HERE, "manifest.csv"))
    a = p.parse_args()
    cases = json.load(open(a.cases, encoding="utf-8"))
    os.makedirs(a.out_dir, exist_ok=True)
    os.makedirs(a.log_dir, exist_ok=True)

    def run(c):
        env = os.environ.copy()
        for k in ENV_KEYS:
            if k in c:
                env[k] = str(c[k])
        env["COMPLETE_CASE"] = c["case_id"]
        log_path = os.path.join(a.log_dir, f"{c['case_id']}.log")
        env["CASE_LOG"] = log_path
        log = open(log_path, "w")
        t0 = time.time()
        rc = subprocess.call(cmd(c, a.out_dir), stdout=log,
                             stderr=subprocess.STDOUT, env=env)
        log.close()
        return c, rc, time.time() - t0

    rows = []
    with ThreadPoolExecutor(max_workers=a.workers) as ex:
        for fut in as_completed([ex.submit(run, c) for c in cases]):
            c, rc, wall = fut.result()
            jp = os.path.join(a.out_dir, f"{c['case_id']}.json")
            cp = os.path.join(a.out_dir, f"{c['case_id']}.complete.json")
            row = {"case_id": c["case_id"], "ref": c.get("COMPLETE_REF", ""),
                   "split": c.get("COMPLETE_SPLIT", ""),
                   "pulse_mm": c.get("COMPLETE_PULSE_MM", ""),
                   "steps_run": "", "stopped_by": "", "wall_s": round(wall, 1),
                   "status": "missing", "rc": rc,
                   "pulses_done": "", "pulses_planned": "",
                   "marker_hit": "", "stop_reason": "",
                   "success": "", "json": jp}
            if os.path.exists(jp):
                d = json.load(open(jp, encoding="utf-8"))
                row.update({"steps_run": d.get("steps_run"),
                            "stopped_by": d.get("stopped_by"),
                            "status": "ok" if not d.get("sim_error") else "sim_error"})
            if os.path.exists(cp):
                q = json.load(open(cp, encoding="utf-8"))
                row.update({"pulses_done": q.get("pulses_done"),
                            "pulses_planned": q.get("pulses_planned"),
                            "marker_hit": q.get("marker_hit"),
                            "stop_reason": q.get("stop_reason") or "",
                            "success": any(e.get("kind") == "success_116"
                                           for e in q.get("events", []))})
            rows.append(row)
            print(row, flush=True)

    rows.sort(key=lambda x: x["case_id"])
    write_header = not os.path.exists(a.manifest)
    with open(a.manifest, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if write_header:
            w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
