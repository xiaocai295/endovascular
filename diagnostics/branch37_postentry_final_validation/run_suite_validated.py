#!/usr/bin/env python
"""并行运行仪表化/探针 case；每个 case 从 spec 读取独立环境变量。"""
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
RUNNER = os.path.join(HERE, "run_validated.py")
ENV_KEYS = ["PROBE_REF", "PROBE_MODE", "PROBE_SPLIT", "PROBE_PRE_HOLD",
            "PROBE_PULSE_MM", "PROBE_HOLD_AFTER", "PROBE_REF_PATH",
            "TRAIN_REF", "TRAIN_SPLIT", "TRAIN_PRE_HOLD", "TRAIN_PULSE_MM",
            "TRAIN_HOLD", "TRAIN_MAX_PULSES", "TRAIN_ARC_GOAL",
            "TRAIN_EXIT_DROP", "TRAIN_REF_PATH"]


def cmd(case, out_dir):
    c = [sys.executable, "-u", RUNNER,
         "--case-id", case["case_id"],
         "--impl", "nonmp",
         "--seed", str(case.get("seed", 2)),
         "--policy", "multi_stage",
         "--steps", str(case.get("steps", 100)),
         "--stop-s-mm", str(case.get("stop_s_mm", 120.0)),
         "--out-dir", out_dir]
    if case.get("markers", True):
        c += ["--markers"]
    return c


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cases", required=True)
    p.add_argument("--workers", type=int, default=4)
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
        log = open(os.path.join(a.log_dir, f"{c['case_id']}.log"), "w")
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
            row = {"case_id": c["case_id"], "ref": c.get("PROBE_REF", ""),
                   "mode": c.get("PROBE_MODE", ""), "split": c.get("PROBE_SPLIT", ""),
                   "pulse_mm": c.get("PROBE_PULSE_MM", ""),
                   "steps_run": "", "stopped_by": "", "wall_s": round(wall, 1),
                   "status": "missing", "rc": rc, "json": jp}
            if os.path.exists(jp):
                d = json.load(open(jp, encoding="utf-8"))
                row.update({"steps_run": d.get("steps_run"),
                            "stopped_by": d.get("stopped_by"),
                            "status": "ok" if not d.get("sim_error") else "sim_error"})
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
