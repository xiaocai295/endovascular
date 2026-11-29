#!/usr/bin/env python
"""把 SOFA 的 LCP 不收敛警告定位到外层 step（只读）。

SOFA 日志只给 error 和迭代数，没有子步编号；本脚本报告：
    - 每个外层 step 的警告数、error 值；
    - 首个/最后一个有警告的 step；
    - 无法定位到子步（明确报告，不伪造）。
"""
from __future__ import annotations

import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
LOGD = os.path.join(HERE, "raw_logs")

MARK_RE = re.compile(r"\[MARK\] case=(\S+) step=(\d+) s=([-\d.]+) actual=(\S+)")
ERR_RE = re.compile(r"No convergence in unbuilt nlcp gaussseidel function\s*:\s*error\s*=([\d.eE+-]+)")


def parse_log(path):
    cur = None
    rows = []
    orphan = 0
    for line in open(path, encoding="utf-8", errors="ignore"):
        m = MARK_RE.search(line)
        if m:
            cur = {"step": int(m.group(2)), "s": float(m.group(3)),
                   "actual": m.group(4), "n_lcp": 0, "errors": []}
            rows.append(cur)
            continue
        e = ERR_RE.search(line)
        if e:
            if cur is None:
                orphan += 1
            else:
                cur["n_lcp"] += 1
                cur["errors"].append(float(e.group(1)))
    return rows, orphan


def main():
    out = {}
    total_by_case = {}
    for f in sorted(os.listdir(LOGD)):
        if not f.endswith(".log"):
            continue
        cid = f[:-4]
        n_total = sum(1 for line in open(os.path.join(LOGD, f), encoding="utf-8",
                                         errors="ignore") if "No convergence" in line)
        total_by_case[cid] = n_total
        rows, orphan = parse_log(os.path.join(LOGD, f))
        if not rows:
            continue
        bad = [r for r in rows if r["n_lcp"] > 0]
        out[cid] = {
            "total_warnings": n_total,
            "steps_with_warnings": len(bad),
            "first_step": bad[0]["step"] if bad else None,
            "last_step": bad[-1]["step"] if bad else None,
            "first_s": bad[0]["s"] if bad else None,
            "last_s": bad[-1]["s"] if bad else None,
            "orphan_before_first_marker": orphan,
            "per_step": bad,
        }
    with open(os.path.join(HERE, "lcp_by_step.json"), "w", encoding="utf-8") as f:
        json.dump({"per_run": out, "total_by_case": total_by_case}, f,
                  ensure_ascii=False, indent=1)
    for cid, d in out.items():
        print(f"{cid:24s} total={d['total_warnings']:5d} "
              f"steps={d['steps_with_warnings']:3d} "
              f"first=s{d['first_s']:.2f}@t{d['first_step']} "
              f"last=s{d['last_s']:.2f}@t{d['last_step']} orphan={d['orphan_before_first_marker']}")
    print(json.dumps({k: v for k, v in total_by_case.items()}, ensure_ascii=False))


if __name__ == "__main__":
    main()
