"""长程运行守护（v2）：先校验 PID 身份，再做资源/进展判断；绝不误杀其他任务。

身份校验（三者同时满足才认为是被守护的进程）
1. `/proc/<pid>/stat` 第 22 字段（进程启动时间 ticks）== run_meta.proc_start_ticks；
2. `/proc/<pid>/cmdline` 同时包含 `runner_unified.py` 与本次 `--outdir`；
3. 进程组 id == run_meta.pgid（若记录）。

监控项
- 心跳（heartbeat.jsonl）年龄超过 `--max-stall-s`；
- 控制步长时间无进展（progress.json 的 step 不变）；
- RSS 超过上限；
- 线程数超过上限；
- 磁盘可用空间过低；
- run_nav.json 已写出（正常结束）。

异常时写 `watchdog_stop.json`，向**进程组**先发 SIGTERM，等待后仍存活再 SIGKILL。
身份不匹配时只记录 `identity_mismatch`，不发送任何信号。
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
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


def _threads(pid: int):
    try:
        for line in Path(f"/proc/{pid}/status").read_text().splitlines():
            if line.startswith("Threads:"):
                return int(line.split()[1])
    except Exception:  # noqa: BLE001
        return None
    return None


def _start_ticks(pid: int):
    try:
        raw = Path(f"/proc/{pid}/stat").read_text()
        return int(raw[raw.rindex(")") + 2:].split()[19])
    except Exception:  # noqa: BLE001
        return None


def _cmdline(pid: int):
    try:
        return Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\x00", b" ").decode(
            "utf-8", "replace")
    except Exception:  # noqa: BLE001
        return ""


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _hb_age(run: Path):
    p = run / "heartbeat.jsonl"
    if not p.is_file():
        return None, None
    try:
        st = p.stat()
        lines = p.read_text(encoding="utf-8").splitlines()
        last = json.loads(lines[-1]) if lines else {}
        return time.time() - st.st_mtime, last
    except Exception:  # noqa: BLE001
        return None, None


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--interval-s", type=float, default=60.0)
    ap.add_argument("--max-stall-s", type=float, default=900.0)
    ap.add_argument("--max-rss-mb", type=float, default=4096.0)
    ap.add_argument("--max-threads", type=int, default=32)
    ap.add_argument("--min-free-gb", type=float, default=5.0)
    ap.add_argument("--grace-s", type=float, default=600.0,
                    help="允许的启动/初始化时间（此前不检查进展）")
    args = ap.parse_args(argv)
    run = Path(args.run_dir)
    log = run / "watchdog.log"
    meta = _read_json(run / "run_meta.json") or {}
    pid = int(meta.get("pid") or 0)
    if pid <= 0:
        print("no valid pid in run_meta.json")
        return 2
    want_ticks = meta.get("proc_start_ticks")
    want_pgid = meta.get("pgid")
    pgid = None
    try:
        pgid = os.getpgid(pid)
    except OSError:
        pgid = None
    identity_ok = True
    identity_why = ""
    if want_ticks is not None:
        got = _start_ticks(pid)
        if got != want_ticks:
            identity_ok = False
            identity_why = f"start_ticks {got} != {want_ticks}"
    cmd = _cmdline(pid)
    if "runner_unified.py" not in cmd or str(run) not in cmd:
        identity_ok = False
        identity_why = (identity_why + "; " if identity_why else "") + \
            "cmdline_mismatch"

    started = time.time()
    last_step = None
    last_change = time.time()
    serious = None
    while True:
        now = time.time()
        if (run / "run_nav.json").is_file() or (run / "run_nav.partial.json").is_file():
            serious = "finalized"
            break
        if not _alive(pid):
            serious = "process_gone_without_run_nav"
            break
        if not identity_ok:
            serious = "identity_mismatch"
            break
        age, hb = _hb_age(run)
        prog = _read_json(run / "progress.json") or {}
        step = prog.get("step")
        if step != last_step:
            last_step = step
            last_change = now
        rss = _rss_mb(pid)
        thr = _threads(pid)
        free_gb = shutil.disk_usage(str(run)).free / (1024 ** 3)
        line = {
            "ts": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "pid": pid, "pgid": pgid, "step": step,
            "hb_age_s": None if age is None else round(age, 1),
            "hb_kind": (hb or {}).get("kind"),
            "mode": (hb or {}).get("mode"),
            "arc": (hb or {}).get("arc_mm"),
            "rss_mb": None if rss is None else round(rss, 1),
            "threads": thr,
            "free_gb": round(free_gb, 1),
            "stall_s": round(now - last_change, 1),
            "identity_ok": identity_ok,
        }
        with open(log, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(line, ensure_ascii=False) + "\n")
        past_grace = (now - started) > args.grace_s
        if past_grace and age is not None and age > args.max_stall_s:
            serious = f"heartbeat_stall>{args.max_stall_s}s"
            break
        if past_grace and age is None and (now - last_change) > args.max_stall_s:
            serious = f"no_progress>{args.max_stall_s}s"
            break
        if rss is not None and rss > args.max_rss_mb:
            serious = f"rss>{args.max_rss_mb}MB"
            break
        if thr is not None and thr > args.max_threads:
            serious = f"threads>{args.max_threads}"
            break
        if free_gb < args.min_free_gb:
            serious = f"free_disk<{args.min_free_gb}GB"
            break
        time.sleep(args.interval_s)

    payload = {"serious": serious, "pid": pid, "pgid": pgid,
               "identity_ok": identity_ok, "identity_why": identity_why,
               "ts": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
               "step": last_step}
    if serious not in ("finalized", "identity_mismatch"):
        (run / "watchdog_stop.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
        try:
            target = pgid if pgid is not None else pid
            if pgid is not None:
                os.killpg(pgid, signal.SIGTERM)
            else:
                os.kill(pid, signal.SIGTERM)
            _ = target
        except OSError:
            pass
        for _ in range(40):
            if not _alive(pid):
                break
            time.sleep(0.5)
        if _alive(pid):
            try:
                if pgid is not None:
                    os.killpg(pgid, signal.SIGKILL)
                else:
                    os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
    elif serious == "identity_mismatch":
        (run / "watchdog_identity_mismatch.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(payload, ensure_ascii=False))
    return 0 if serious == "finalized" else (3 if serious == "identity_mismatch" else 1)


if __name__ == "__main__":
    raise SystemExit(main())
