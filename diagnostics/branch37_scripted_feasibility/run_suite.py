#!/usr/bin/env python
"""并行运行一组 run_case.py case，并把结果追加到 run_manifest.csv。

用例文件（JSON）:
[
  {"case_id": "g0a_r0", "impl": "nonmp", "seed": 0, "policy": "fixed",
   "v_w": 10, "v_c": 8, "steps": 55, "note": "G0-A repeat 0"},
  ...
]

用 `--extra '{"--no-internals": true}'` 可以给所有 case 追加固定参数。
"""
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
RUNNER = os.path.join(HERE, "run_case.py")


def _cmd(case: dict) -> list:
    cmd = [sys.executable, "-u", RUNNER,
           "--case-id", str(case["case_id"]),
           "--impl", str(case.get("impl", "nonmp")),
           "--seed", str(case.get("seed", 0)),
           "--policy", str(case.get("policy", "fixed")),
           "--steps", str(case.get("steps", 55)),
           "--v-w", str(case.get("v_w", 10.0)),
           "--v-c", str(case.get("v_c", 0.0)),
           "--stop-s-mm", str(case.get("stop_s_mm", 200.0)),
           "--wall-min", str(case.get("wall_min", 60.0)),
           "--out-dir", str(case["out_dir"])]
    if "phase_deg" in case:
        cmd += ["--phase-deg", str(case["phase_deg"])]
    if "phase_at" in case:
        cmd += ["--phase-at", str(case["phase_at"])]
    if "pre_s_mm" in case:
        cmd += ["--pre-s-mm", str(case["pre_s_mm"])]
    if "phase_v_w" in case:
        cmd += ["--phase-v-w", str(case["phase_v_w"])]
    if "omega" in case:
        cmd += ["--omega", str(case["omega"])]
    if "lookahead_mm" in case:
        cmd += ["--lookahead-mm", str(case["lookahead_mm"])]
    if "steer_v_push" in case:
        cmd += ["--steer-v-push", str(case["steer_v_push"])]
    if "hold_steps" in case:
        cmd += ["--hold-steps", str(case["hold_steps"])]
    if "stages" in case:
        cmd += ["--stages", json.dumps(case["stages"])]
    if case.get("recover"):
        cmd += ["--recover"]
    if case.get("replay"):
        cmd += ["--replay", str(case["replay"])]
    if case.get("stop_on_branch"):
        cmd += ["--stop-on-branch", str(case["stop_on_branch"])]
    if case.get("no_internals"):
        cmd += ["--no-internals"]
    if case.get("markers"):
        cmd += ["--markers"]
    return cmd


def _manifest_row(case: dict, out_dir: str, wall: float) -> dict:
    jp = os.path.join(out_dir, f"{case['case_id']}.json")
    row = {
        "case_id": case["case_id"], "group": case.get("group", ""),
        "impl": case.get("impl", "nonmp"), "seed": case.get("seed", 0),
        "policy": case.get("policy", "fixed"),
        "phase_deg": case.get("phase_deg", ""),
        "phase_at": case.get("phase_at", ""),
        "pre_s_mm": case.get("pre_s_mm", ""),
        "v_w": case.get("v_w", 10.0), "v_c": case.get("v_c", 0.0),
        "steps_requested": case.get("steps", 55),
        "steps_run": "", "stopped_by": "", "sim_error": "",
        "final_s_mm": "", "final_actual": "", "final_d156_mm": "",
        "final_ins_w": "", "final_ins_c": "",
        "wall_s": round(wall, 1), "trajectory_json": jp,
        "trajectory_npz": os.path.join(out_dir, f"{case['case_id']}.npz"),
        "note": case.get("note", ""),
        "status": "missing",
    }
    if os.path.exists(jp):
        d = json.load(open(jp, encoding="utf-8"))
        recs = d.get("records", [])
        last = recs[-1] if recs else {}
        row.update({
            "steps_run": d.get("steps_run", ""),
            "stopped_by": d.get("stopped_by", ""),
            "sim_error": d.get("sim_error", ""),
            "final_s_mm": round(float(last.get("path_s", 0.0)), 3) if last else "",
            "final_actual": last.get("actual", ""),
            "final_d156_mm": round(float(last.get("d_branches", {}).get(
                "brain_branch_156", float("nan"))), 3) if last else "",
            "final_ins_w": round(float(last.get("ins", [float("nan")])[0]), 3) if last else "",
            "final_ins_c": round(float(last.get("ins", [float("nan"), float("nan")])[1]), 3) if last else "",
            "status": "ok",
        })
    return row


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--cases", required=True)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--out-dir", default=os.path.join(HERE, "trajectories"))
    p.add_argument("--log-dir", default=os.path.join(HERE, "raw_logs"))
    p.add_argument("--manifest", default=os.path.join(HERE, "run_manifest.csv"))
    p.add_argument("--only", default="", help="逗号分隔的 case_id 过滤")
    args = p.parse_args()

    cases = json.load(open(args.cases, encoding="utf-8"))
    only = {x.strip() for x in args.only.split(",") if x.strip()}
    if only:
        cases = [c for c in cases if c["case_id"] in only]
    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.log_dir, exist_ok=True)

    for c in cases:
        c["out_dir"] = args.out_dir
    results = []

    def run(c):
        cmd = _cmd(c)
        log = open(os.path.join(args.log_dir, f"{c['case_id']}.log"), "w")
        t0 = time.time()
        rc = subprocess.call(cmd, stdout=log, stderr=subprocess.STDOUT,
                             env=os.environ.copy())
        log.close()
        return c, rc, time.time() - t0

    with ThreadPoolExecutor(max_workers=args.workers) as ex:
        futs = [ex.submit(run, c) for c in cases]
        for fut in as_completed(futs):
            c, rc, wall = fut.result()
            row = _manifest_row(c, args.out_dir, wall)
            row["returncode"] = rc
            if rc != 0 and row["status"] == "ok":
                row["status"] = "error"
            results.append(row)
            print(f"[{row['status']:7s}] {c['case_id']:28s} "
                  f"steps={row['steps_run']} stop={row['stopped_by']} "
                  f"s={row['final_s_mm']} act={row['final_actual']} "
                  f"wall={row['wall_s']}s", flush=True)

    results.sort(key=lambda r: r["case_id"])
    write_header = not os.path.exists(args.manifest)
    fields = list(results[0].keys()) if results else []
    with open(args.manifest, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        if write_header:
            w.writeheader()
        for r in results:
            w.writerow(r)
    print(f"manifest -> {args.manifest} (+{len(results)})")


if __name__ == "__main__":
    main()
