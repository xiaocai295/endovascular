#!/usr/bin/env python
"""并行运行 run_case_v2.py 的 case 列表，并追加到指定 manifest。"""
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
RUNNER = os.path.join(HERE, "run_case_v2.py")


def cmd(case, out_dir, runner=RUNNER):
    c = [sys.executable, "-u", runner,
         "--case-id", case["case_id"],
         "--seed", str(case.get("seed", 2)),
         "--controller", case["controller"],
         "--stages", json.dumps(case.get("stages", [])),
         "--hold-steps", str(case.get("hold_steps", 6)),
         "--v-w", str(case.get("v_w", 15.0)),
         "--v-c", str(case.get("v_c", 12.0)),
         "--steps", str(case.get("steps", 120)),
         "--stop-s-mm", str(case.get("stop_s_mm", 115.0)),
         "--out-dir", out_dir]
    if case["controller"] == "C0":
        c += ["--policy", "multi_stage"]
    for k, flag in [("guard_slow", "--guard-slow"),
                    ("guard_stall_steps", "--guard-stall-steps"),
                    ("guard_stop_steps", "--guard-stop-steps"),
                    ("guard_from_s", "--guard-from-s"),
                    ("max_overfeed_mm", "--max-overfeed-mm"),
                    ("rec_retract_v", "--rec-retract-v"),
                    ("rec_retract_max", "--rec-retract-max"),
                    ("rec_roll_deg", "--rec-roll-deg"),
                    ("rec_probe_v", "--rec-probe-v"),
                    ("rec_probe_steps", "--rec-probe-steps"),
                    ("rec_max_attempts", "--rec-max-attempts")]:
        if k in case:
            c += [flag, str(case[k])]
    if case.get("markers"):
        c += ["--markers"]
    if case.get("rec_continue"):
        c += ["--rec-continue"]
    return c


def row(case, out_dir, wall):
    jp = os.path.join(out_dir, f"{case['case_id']}.json")
    r = {"case_id": case["case_id"], "group": case.get("group", ""),
         "controller": case["controller"], "seed": case.get("seed", 2),
         "stages": json.dumps(case.get("stages", [])),
         "rot0_wire": "", "rot0_cath": "",
         "steps_run": "", "stopped_by": "", "stop_reason": "",
         "sim_error": "", "max_s_mm": "", "final_s_mm": "",
         "final_actual": "", "final_ins_w": "", "final_ins_c": "",
         "overfeed_mm": "", "wall_s": round(wall, 1),
         "trajectory_json": jp,
         "trajectory_npz": os.path.join(out_dir, f"{case['case_id']}.npz"),
         "note": case.get("note", ""), "status": "missing"}
    if os.path.exists(jp):
        d = json.load(open(jp, encoding="utf-8"))
        r["controller"] = d.get("controller", case["controller"])
        recs = d.get("records", [])
        import numpy as np
        z = np.load(os.path.join(out_dir, f"{case['case_id']}.npz"), allow_pickle=True)
        s = np.asarray(z["path_s"], float)
        ins = np.asarray(z["ins"], float)
        last = recs[-1] if recs else {}
        r.update({
            "rot0_wire": round(float(d["initial"]["rot0"][0]), 4),
            "rot0_cath": round(float(d["initial"]["rot0"][1]), 4),
            "steps_run": d.get("steps_run"), "stopped_by": d.get("stopped_by"),
            "stop_reason": d.get("stop_reason", ""), "sim_error": d.get("sim_error"),
            "max_s_mm": round(float(np.max(s)), 3) if len(s) else "",
            "final_s_mm": round(float(last.get("path_s", 0.0)), 3) if last else "",
            "final_actual": last.get("actual", ""),
            "final_ins_w": round(float(ins[-1, 0]), 3) if len(ins) else "",
            "final_ins_c": round(float(ins[-1, 1]), 3) if len(ins) else "",
            "overfeed_mm": (round(float(ins[-1, 0] - s[-1]), 3) if len(ins) else ""),
            "status": "ok",
        })
    return r


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cases", required=True)
    p.add_argument("--workers", type=int, default=6)
    p.add_argument("--out-dir", default=os.path.join(HERE, "trajectories"))
    p.add_argument("--log-dir", default=os.path.join(HERE, "raw_logs"))
    p.add_argument("--manifest", default=os.path.join(HERE, "run_manifest.csv"))
    p.add_argument("--runner", default=RUNNER)
    p.add_argument("--only", default="")
    a = p.parse_args()
    cases = json.load(open(a.cases, encoding="utf-8"))
    if a.only:
        keep = {x.strip() for x in a.only.split(",") if x.strip()}
        cases = [c for c in cases if c["case_id"] in keep]
    os.makedirs(a.out_dir, exist_ok=True)
    os.makedirs(a.log_dir, exist_ok=True)

    def run(c):
        log = open(os.path.join(a.log_dir, f"{c['case_id']}.log"), "w")
        t0 = time.time()
        rc = subprocess.call(cmd(c, a.out_dir, a.runner), stdout=log,
                             stderr=subprocess.STDOUT, env=os.environ.copy())
        log.close()
        return c, rc, time.time() - t0

    rows = []
    with ThreadPoolExecutor(max_workers=a.workers) as ex:
        for fut in as_completed([ex.submit(run, c) for c in cases]):
            c, rc, wall = fut.result()
            r = row(c, a.out_dir, wall)
            r["returncode"] = rc
            if rc != 0 and r["status"] == "ok":
                r["status"] = "error"
            rows.append(r)
            print(f"[{r['status']:7s}] {c['case_id']:20s} "
                  f"ctrl={c['controller']} stop={r['stopped_by']} "
                  f"s={r['final_s_mm']} over={r['overfeed_mm']} wall={r['wall_s']}",
                  flush=True)

    rows.sort(key=lambda x: x["case_id"])
    write_header = not os.path.exists(a.manifest)
    with open(a.manifest, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if write_header:
            w.writeheader()
        w.writerows(rows)
    print(f"manifest -> {a.manifest} (+{len(rows)})")


if __name__ == "__main__":
    main()
