"""长程运行守护：严重异常时立即终止并保留证据。

监控项：
- 进程消失但未写出 run_nav.json；
- 控制步长时间无进展（默认 900 s）；
- 最新记录 safety_stopped / simulation_error 且进程未自行退出；
- RSS 超过上限（默认 4 GB）；
- 磁盘可用空间过低（默认 10 GB）。

异常时写 `watchdog_stop.json`，先 SIGTERM，10 s 后仍未退出则 SIGKILL。
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path


def _read_json(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return None


def _rss_mb(pid: int):
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("VmRSS:"):
                return float(line.split()[1]) / 1024.0
    except Exception:  # noqa: BLE001
        return None
    return None


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--interval-s", type=float, default=120.0)
    ap.add_argument("--max-stall-s", type=float, default=900.0)
    ap.add_argument("--max-rss-mb", type=float, default=4096.0)
    ap.add_argument("--min-free-gb", type=float, default=10.0)
    args = ap.parse_args(argv)
    run = Path(args.run_dir)
    log = run / "watchdog.log"
    meta = _read_json(run / "run_meta.json") or {}
    pid = int(meta.get("pid") or 0)
    if pid <= 0:
        print("no valid pid in run_meta.json")
        return 2
    last_step = None
    last_change = time.time()
    serious = None
    while True:
        now = time.time()
        nav = run / "run_nav.json"
        if nav.is_file():
            serious = "finalized"
            break
        if not _alive(pid):
            serious = "process_gone_without_run_nav"
            break
        prog = _read_json(run / "progress.json") or {}
        step = prog.get("step")
        if step != last_step:
            last_step = step
            last_change = now
        records = prog.get("records") or []
        last = records[-1] if records else {}
        if last.get("safety_stopped") or last.get("simulation_error"):
            serious = "runtime_error_flag"
            break
        rss = _rss_mb(pid)
        free_gb = shutil.disk_usage(str(run)).free / (1024 ** 3)
        line = {
            "ts": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "step": step, "arc": last.get("arc_mm"),
            "mode": last.get("mode"), "rss_mb": rss,
            "free_gb": round(free_gb, 1),
            "stall_s": round(now - last_change, 1),
        }
        with open(log, "a", encoding="utf-8") as f:
            f.write(json.dumps(line, ensure_ascii=False) + "\n")
        if now - last_change > args.max_stall_s:
            serious = f"no_progress>{args.max_stall_s}s"
            break
        if rss is not None and rss > args.max_rss_mb:
            serious = f"rss>{args.max_rss_mb}MB"
            break
        if free_gb < args.min_free_gb:
            serious = f"free_disk<{args.min_free_gb}GB"
            break
        time.sleep(args.interval_s)

    payload = {"serious": serious, "pid": pid,
               "ts": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
               "step": last_step}
    if serious not in ("finalized",):
        (run / "watchdog_stop.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
        for _ in range(20):
            if not _alive(pid):
                break
            time.sleep(0.5)
        if _alive(pid):
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
    print(json.dumps(payload, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
