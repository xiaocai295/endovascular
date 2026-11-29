#!/usr/bin/env python
"""合并 D1/D2/D3 的 per-step LCP 警告与分支事件，生成 lcp_timeline.csv。

- 新目录 raw_logs 中带 [MARK] 的运行：精确到 step；
- 旧目录 3 条 marker 运行：从 lcp_by_step.json 复制；
- 其余旧运行：只有总警告数，标记 lcp_step_available=false。
"""
from __future__ import annotations

import csv
import glob
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, HERE)
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402
import entry_criteria as EC  # noqa: E402

MARK_RE = re.compile(r"\[MARK\] case=(\S+) step=(\d+) s=([-\d.]+)")
ERR_RE = re.compile(r"No convergence in unbuilt nlcp gaussseidel function\s*:\s*error\s*=([\d.eE+-]+)")


def parse_marker_log(path):
    per_step = {}
    cur = None
    for line in open(path, encoding="utf-8", errors="ignore"):
        m = MARK_RE.search(line)
        if m:
            cur = int(m.group(2))
            per_step.setdefault(cur, {"s": float(m.group(3)), "n": 0, "errs": []})
            continue
        e = ERR_RE.search(line)
        if e and cur is not None:
            per_step[cur]["n"] += 1
            per_step[cur]["errs"].append(float(e.group(1)))
    return per_step


def total_warnings(path):
    return sum(1 for line in open(path, encoding="utf-8", errors="ignore")
               if "No convergence" in line)


def main():
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    bindex = EC.BranchIndex(EC.load_branches(), path)
    rows = []

    # 旧 marker 运行
    old_per, old_total = {}, {}
    p = os.path.join(OLD, "lcp_by_step.json")
    if os.path.exists(p):
        d = json.load(open(p, encoding="utf-8"))
        old_per = d.get("per_run", {})
        old_total = d.get("total_by_case", {})

    new_jsons = sorted(glob.glob(os.path.join(HERE, "trajectories", "*.json")))
    old_jsons = sorted(glob.glob(os.path.join(OLD, "trajectories", "*.json")))
    for cid, pr in old_per.items():
        for step in pr["per_step"]:
            rows.append({
                "case_id": cid, "t": step["step"], "kind": "step", "event": "",
                "lcp_warnings": step["n_lcp"],
                "lcp_errors": ";".join(f"{x:.6g}" for x in step["errors"]),
                "s_mm": step.get("s", ""), "actual": step.get("actual", ""),
                "lcp_step_available": True, "note": "old marker run",
            })

    for jf in new_jsons:
        cid = os.path.basename(jf)[:-5]
        log = os.path.join(HERE, "raw_logs", f"{cid}.log")
        if not os.path.exists(log):
            continue
        per = parse_marker_log(log)
        total = total_warnings(log)
        events, summary, _ = EC.classify_case(jf, path, bindex)
        if per:
            for t, d in sorted(per.items()):
                if d["n"] == 0:
                    continue
                rows.append({
                    "case_id": cid, "t": t, "kind": "step", "event": "",
                    "lcp_warnings": d["n"],
                    "lcp_errors": ";".join(f"{x:.6g}" for x in d["errs"]),
                    "s_mm": d["s"], "actual": "", "lcp_step_available": True,
                    "note": "D1/D2/D3 marker run",
                })
        else:
            rows.append({
                "case_id": cid, "t": "", "kind": "summary", "event": "",
                "lcp_warnings": total, "lcp_errors": "", "s_mm": "",
                "actual": "", "lcp_step_available": False,
                "note": "no marker in this run",
            })
        for e in events:
            if e.branch not in ("brain_branch_49", "brain_branch_50",
                                "brain_branch_51", "brain_branch_153",
                                "brain_branch_156", "brain_branch_48"):
                continue
            rows.append({
                "case_id": cid, "t": e.t_start, "kind": "event",
                "event": e.event, "lcp_warnings": "",
                "lcp_errors": "", "s_mm": "", "actual": e.branch,
                "lcp_step_available": bool(per),
                "note": f"branch={e.branch} n={e.n_steps} arc_gain={e.arc_gain_mm:.2f} depth={e.max_depth_mm:.2f}",
            })

    # 旧的非 marker 运行：聚合 + 事件
    for jf in old_jsons:
        cid = os.path.basename(jf)[:-5]
        if cid in old_per:
            continue
        log = os.path.join(OLD, "raw_logs", f"{cid}.log")
        total = old_total.get(cid, total_warnings(log) if os.path.exists(log) else 0)
        rows.append({
            "case_id": cid, "t": "", "kind": "summary", "event": "",
            "lcp_warnings": total, "lcp_errors": "", "s_mm": "", "actual": "",
            "lcp_step_available": False,
            "note": "old run without per-step marker",
        })

    with open(os.path.join(HERE, "lcp_timeline.csv"), "w", newline="",
              encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"wrote lcp_timeline.csv ({len(rows)} rows)")

    # 关键时间线摘要
    for cid in ["d1_m135", "d1_p000", "d1_full_d"]:
        ev = [r for r in rows if r["case_id"] == cid and r["kind"] == "event"
              and r["actual"] in ("brain_branch_50", "brain_branch_51")]
        lcp = [r for r in rows if r["case_id"] == cid and r["kind"] == "step"]
        print(f"\n{cid}: first LCP step = "
              f"{lcp[0]['t'] if lcp else 'n/a'}, total steps with LCP = {len(lcp)}")
        for r in ev:
            print("  event", r["t"], r["event"], r["note"])


if __name__ == "__main__":
    main()
