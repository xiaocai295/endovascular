"""BSF 资源记账守护（只读）：每分钟把 queue.json 中的 running 条目资源快照
追加到 resource_ledger.jsonl。不修改 queue.json、不向任何进程发信号。

与 sched_bsf.py 互补（后者负责启动/完结状态），两者都以 queue.json 为准。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BSF = HERE.parent
QUEUE = BSF / "ledger/queue.json"
LEDGER = BSF / "ledger/resource_ledger.jsonl"


def _proc_stats(pid: int):
    wall = cpu = rss = None
    try:
        stat = Path(f"/proc/{pid}/stat").read_text()
        rp = stat.rindex(")")
        f = stat[rp + 2:].split()
        ticks = os.sysconf("SC_CLK_TCK")
        start_ticks = int(f[19]) if len(f) > 19 else None
        if start_ticks:
            wall = time.time() - start_ticks / ticks
        cpu = (int(f[11]) + int(f[12])) / ticks if len(f) > 12 else None
    except Exception:
        pass
    try:
        rss = int(Path(f"/proc/{pid}/status").read_text()
                  .split("VmRSS:")[1].split()[0])
    except Exception:
        pass
    return wall, cpu, rss


def _progress(run_dir: Path):
    p = run_dir / "progress.json"
    try:
        pr = json.loads(p.read_text(encoding="utf-8"))
        return pr.get("step"), pr.get("max_arc_mm")
    except Exception:
        return None, None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--interval-s", type=float, default=60.0)
    ap.add_argument("--once", action="store_true")
    args = ap.parse_args()
    while True:
        q = {}
        try:
            q = json.loads(QUEUE.read_text(encoding="utf-8"))
        except Exception:
            pass
        for e in (q.get("runs") or []):
            if e.get("status") != "running":
                continue
            pid = int(e.get("pid") or 0)
            if not os.path.exists(f"/proc/{pid}"):
                continue
            wall, cpu, rss = _proc_stats(pid)
            step, arc = _progress(Path(e["outdir"]))
            started = e.get("started_at")
            wall_h = (None if started is None
                      else round((time.time() - float(started)) / 3600, 3))
            rec = {"t": time.time(), "id": e.get("id"),
                   "wall_h": wall_h,
                   "proc_h": None if cpu is None else round(cpu / 3600, 3),
                   "rss_kb": rss, "step": step, "arc_mm": arc}
            with open(LEDGER, "a", encoding="utf-8") as fh:
                fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
        if args.once:
            return 0
        time.sleep(args.interval_s)


if __name__ == "__main__":
    sys.exit(main())
