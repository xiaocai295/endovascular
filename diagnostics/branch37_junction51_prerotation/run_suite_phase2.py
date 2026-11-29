#!/usr/bin/env python
"""并行运行 Phase 2（导管 delta_ref 变体），每个 case 设置 CATH_DELTA_REF。"""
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
RUNNER = os.path.join(HERE, "run_case_phase2.py")


def cmd(case, out_dir, runner=RUNNER):
    c = [sys.executable, "-u", runner,
         "--case-id", case["case_id"],
         "--impl", "nonmp",
         "--seed", str(case.get("seed", 2)),
         "--policy", "multi_stage",
         "--hold-steps", str(case.get("hold_steps", 6)),
         "--v-w", str(case.get("v_w", 15.0)),
         "--v-c", str(case.get("v_c", 12.0)),
         "--stages", json.dumps(case["stages"]),
         "--steps", str(case.get("steps", 125)),
         "--stop-s-mm", str(case.get("stop_s_mm", 100.0)),
         "--out-dir", out_dir]
    if case.get("markers"):
        c += ["--markers"]
    return c


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cases", required=True)
    p.add_argument("--workers", type=int, default=3)
    p.add_argument("--out-dir", default=os.path.join(HERE, "trajectories"))
    p.add_argument("--log-dir", default=os.path.join(HERE, "raw_logs"))
    p.add_argument("--manifest", default=os.path.join(HERE, "run_manifest.csv"))
    p.add_argument("--runner", default=RUNNER)
    a = p.parse_args()
    cases = json.load(open(a.cases, encoding="utf-8"))
    os.makedirs(a.out_dir, exist_ok=True)
    os.makedirs(a.log_dir, exist_ok=True)

    def run(c):
        env = os.environ.copy()
        env["CATH_DELTA_REF"] = str(c.get("delta_ref", 10.0))
        log = open(os.path.join(a.log_dir, f"{c['case_id']}.log"), "w")
        t0 = time.time()
        rc = subprocess.call(cmd(c, a.out_dir, a.runner), stdout=log,
                             stderr=subprocess.STDOUT, env=env)
        log.close()
        return c, rc, time.time() - t0

    rows = []
    with ThreadPoolExecutor(max_workers=a.workers) as ex:
        for fut in as_completed([ex.submit(run, c) for c in cases]):
            c, rc, wall = fut.result()
            jp = os.path.join(a.out_dir, f"{c['case_id']}.json")
            row = {"case_id": c["case_id"], "delta_ref": c.get("delta_ref", 10.0),
                   "steps_run": "", "stopped_by": "", "max_s_mm": "",
                   "final_s_mm": "", "overfeed_mm": "", "wall_s": round(wall, 1),
                   "status": "missing", "trajectory_json": jp}
            if os.path.exists(jp):
                d = json.load(open(jp, encoding="utf-8"))
                recs = d.get("records", [])
                import numpy as np
                z = np.load(os.path.join(a.out_dir, f"{c['case_id']}.npz"),
                            allow_pickle=True)
                s = np.asarray(z["path_s"], float)
                ins = np.asarray(z["ins"], float)
                row.update({
                    "steps_run": d.get("steps_run"),
                    "stopped_by": d.get("stopped_by"),
                    "max_s_mm": round(float(np.max(s)), 2),
                    "final_s_mm": round(float(s[-1]), 2),
                    "overfeed_mm": round(float(ins[-1, 0] - s[-1]), 2),
                    "status": "ok",
                })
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
