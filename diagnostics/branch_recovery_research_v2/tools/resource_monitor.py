"""批量资源采样（只读 /proc 与系统负载），用于资源使用报告。

用法：
  python tools/resource_monitor.py --root results --interval-s 60 \
      --out results/resource_samples.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import time
from pathlib import Path


def _read(path: str, default=None):
    try:
        return Path(path).read_text(encoding="utf-8").strip()
    except Exception:
        return default


def _proc(pid: int):
    status = _read(f"/proc/{pid}/status")
    stat = _read(f"/proc/{pid}/stat")
    if status is None or stat is None:
        return None
    d = {}
    for line in status.splitlines():
        if ":" in line:
            k, v = line.split(":", 1)
            d[k.strip()] = v.strip()
    rss_kb = 0
    try:
        rss_kb = int(d.get("VmRSS", "0 kB").split()[0])
    except Exception:
        pass
    threads = d.get("Threads")
    # utime+stime (fields 14,15 in /proc/pid/stat, 1-indexed)
    parts = stat.split()
    cpu_ticks = 0
    try:
        cpu_ticks = int(parts[13]) + int(parts[14])
    except Exception:
        pass
    return {"rss_mb": rss_kb / 1024.0,
            "threads": int(threads) if threads else None,
            "cpu_ticks": cpu_ticks}


def _system():
    load = os.getloadavg()
    mem = {}
    for line in (_read("/proc/meminfo") or "").splitlines():
        if ":" in line:
            k, v = line.split(":", 1)
            mem[k.strip()] = int(v.strip().split()[0])
    return {"load1": load[0], "load5": load[1], "load15": load[2],
            "mem_total_mb": mem.get("MemTotal", 0) / 1024.0,
            "mem_avail_mb": mem.get("MemAvailable", 0) / 1024.0}


def _pid_map(root: Path):
    logs = root.parent / "logs"
    out = {}
    for p in sorted(logs.glob("*.pid")):
        tag = p.stem
        if tag.endswith(".watchdog") or tag == "resource_monitor":
            continue
        try:
            out[tag] = int(p.read_text().strip())
        except Exception:
            pass
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="results")
    ap.add_argument("--interval-s", type=float, default=60.0)
    ap.add_argument("--out", default="results/resource_samples.csv")
    ap.add_argument("--duration-min", type=float, default=0.0)
    args = ap.parse_args()
    root = Path(args.root).resolve()
    dest = Path(args.out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    write_header = not dest.exists()
    t0 = time.time()
    with open(dest, "a", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        if write_header:
            w.writerow(["ts", "tag", "pid", "alive", "rss_mb", "threads",
                        "cpu_ticks", "load1", "load5", "load15",
                        "mem_total_mb", "mem_avail_mb"])
        while True:
            sysd = _system()
            pids = _pid_map(root)
            now = time.strftime("%Y-%m-%d %H:%M:%S")
            for tag, pid in pids.items():
                info = _proc(pid)
                w.writerow([now, tag, pid, int(info is not None),
                            None if info is None else round(info["rss_mb"], 1),
                            None if info is None else info["threads"],
                            None if info is None else info["cpu_ticks"],
                            round(sysd["load1"], 2), round(sysd["load5"], 2),
                            round(sysd["load15"], 2),
                            round(sysd["mem_total_mb"], 1),
                            round(sysd["mem_avail_mb"], 1)])
            fh.flush()
            if args.duration_min and \
                    (time.time() - t0) > args.duration_min * 60.0:
                break
            time.sleep(max(5.0, float(args.interval_s)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
