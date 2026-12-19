"""V4 资源采样（按实际 PID / 进程组绑定，不依赖目录名前缀）。

每 `--interval-s` 秒记录一次：时间、PID、进程组 RSS/线程数/CPU 累计、
系统可用内存、/data1 剩余空间。只读 /proc，不修改任何进程。
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import time
from pathlib import Path


def _proc_tree(pid: int):
    pids = [pid]
    try:
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            try:
                stat = (entry / "stat").read_text()
                ppid = int(stat.rsplit(")", 1)[1].split()[1])
            except Exception:
                continue
            if ppid == pid:
                pids.append(int(entry.name))
    except Exception:
        pass
    return pids


def _rss_kb(pid: int) -> int:
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("VmRSS:"):
                return int(line.split()[1])
    except Exception:
        pass
    return 0


def _threads(pid: int) -> int:
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("Threads:"):
                return int(line.split()[1])
    except Exception:
        pass
    return 0


def _cpu_ticks(pid: int) -> int:
    try:
        stat = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
        return int(stat[11]) + int(stat[12])
    except Exception:
        return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pid", type=int, action="append", required=True)
    ap.add_argument("--interval-s", type=float, default=60.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    exists = out.is_file()
    fh = out.open("a", newline="", encoding="utf-8")
    w = csv.writer(fh)
    if not exists:
        w.writerow(["t", "pid", "pgid", "rss_mb", "threads", "cpu_s",
                    "mem_avail_gb", "disk_free_gb", "procs"])
    while True:
        t = time.strftime("%Y-%m-%dT%H:%M:%S")
        tree = []
        for pid in args.pid:
            if os.path.exists(f"/proc/{pid}"):
                tree += _proc_tree(pid)
        tree = sorted(set(tree))
        rss = sum(_rss_kb(p) for p in tree) / 1024.0
        th = sum(_threads(p) for p in tree)
        cpu = sum(_cpu_ticks(p) for p in tree) / os.sysconf("SC_CLK_TCK")
        mem = 0.0
        try:
            for line in Path("/proc/meminfo").read_text().splitlines():
                if line.startswith("MemAvailable:"):
                    mem = int(line.split()[1]) / 1024.0 / 1024.0
                    break
        except Exception:
            pass
        disk = 0.0
        try:
            st = os.statvfs("/data1")
            disk = st.f_bavail * st.f_frsize / (1024 ** 3)
        except Exception:
            pass
        w.writerow([t, "|".join(str(p) for p in args.pid),
                    "|".join(str(p) for p in tree), round(rss, 1), th,
                    round(cpu, 1), round(mem, 1), round(disk, 1), len(tree)])
        fh.flush()
        print(json.dumps({"t": t, "rss_mb": round(rss, 1), "threads": th,
                          "mem_avail_gb": round(mem, 1),
                          "disk_free_gb": round(disk, 1)}), flush=True)
        time.sleep(args.interval_s)


if __name__ == "__main__":
    raise SystemExit(main())
