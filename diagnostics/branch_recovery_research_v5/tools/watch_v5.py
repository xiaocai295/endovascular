"""V4 运行守护：绑定实际 PID + 心跳年龄 + 独立 STOP 文件（只读监控）。

停止策略（与冻结 runner 一致）：
- 进程已退出 → 只记录，不重复处理；
- 心跳超过 `--max-stall-s` → 写 <run-dir>/STOP（runner 在下一个控制步内干净停止）；
- 写 STOP 后 `--grace-s` 仍未退出 → SIGTERM 整个进程组，并记录原因；
- 不修改任何归档文件。
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--pid", type=int, required=True)
    ap.add_argument("--tag", default="")
    ap.add_argument("--interval-s", type=float, default=60.0)
    ap.add_argument("--max-stall-s", type=float, default=1800.0)
    ap.add_argument("--grace-s", type=float, default=1500.0)
    args = ap.parse_args()
    run = Path(args.run_dir)
    hb = run / "heartbeat.jsonl"
    stop = run / "STOP"
    t0 = time.time()
    stopped_at = None
    while True:
        time.sleep(args.interval_s)
        if not _alive(args.pid):
            print(json.dumps({"event": "proc_exit", "pid": args.pid,
                              "tag": args.tag,
                              "elapsed_s": round(time.time() - t0, 1)}),
                  flush=True)
            return 0
        age = None
        try:
            age = time.time() - hb.stat().st_mtime
        except Exception:
            age = None
        print(json.dumps({"event": "tick", "pid": args.pid,
                          "tag": args.tag, "heartbeat_age_s": (
                              None if age is None else round(age, 1)),
                          "stop_exists": stop.exists()}), flush=True)
        if stopped_at is not None:
            if time.time() - stopped_at > args.grace_s:
                try:
                    os.killpg(os.getpgid(args.pid), signal.SIGTERM)
                    print(json.dumps({"event": "sigterm_pg",
                                      "pid": args.pid, "tag": args.tag}),
                          flush=True)
                except Exception as exc:  # noqa: BLE001
                    print(json.dumps({"event": "sigterm_failed",
                                      "error": str(exc)}), flush=True)
                return 0
            continue
        if age is not None and age > args.max_stall_s:
            try:
                stop.write_text("watchdog_stall\n", encoding="utf-8")
                print(json.dumps({"event": "stop_written",
                                  "reason": "heartbeat_stall",
                                  "age_s": round(age, 1)}), flush=True)
            except Exception as exc:  # noqa: BLE001
                print(json.dumps({"event": "stop_write_failed",
                                  "error": str(exc)}), flush=True)
            stopped_at = time.time()


if __name__ == "__main__":
    sys.exit(main())
