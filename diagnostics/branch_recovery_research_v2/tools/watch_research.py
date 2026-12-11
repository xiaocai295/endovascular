"""长程运行守护（v3）：只在身份被重复确认后才发信号；绝不误杀其他任务。

身份校验（全部满足才认为是被守护的进程）
1. `/proc/<pid>/stat` 第 22 字段（进程启动时间 ticks）== run_meta.proc_start_ticks；
2. `/proc/<pid>/cmdline` 同时包含 `runner_research.py` 与本次 `--outdir`；
3. 进程组 id == run_meta.pgid（若记录），且不等于 watchdog 自身进程组。

v3 修复
-------
- **信号前二次身份复核**：SIGTERM / SIGKILL 之前都重新校验 PID+启动时间+命令行+
  进程组，任一项不符即只记录 `identity_mismatch`，不发任何信号；
- 僵尸进程（state=Z）视为已退出，不再当作“仍存活”而升级 SIGKILL；
- 进程已退出（`process_exited`）不再写 `watchdog_stop.json`，也不尝试 kill；
- 归档余量：`run_nav.json` / `run_nav.partial.json` 出现后立即判 finalized，
  且允许 `--finalize-grace-s` 内进程继续写归档（不因心跳停止而误判 stall）；
- 只对“身份确认 + 已过 grace + 真正 stall/资源超限”的情形终止。

监控项
- 心跳（heartbeat.jsonl）年龄超过 `--max-stall-s`；
- 控制步长时间无进展（progress.json 的 step 不变）；
- RSS / 线程数 / 磁盘可用空间；
- run_nav.json 已写出（正常结束）。

用法：
  python tools/watch_run.py --run-dir <dir> [--interval-s 60]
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
    """存活且非僵尸。"""
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    try:
        raw = Path(f"/proc/{pid}/stat").read_text()
        state = raw[raw.rindex(")") + 2:].split()[0]
        return state != "Z"
    except Exception:  # noqa: BLE001
        return True


def _check_identity(pid: int, meta: dict, run: Path):
    """PID 身份复核：启动时间 + 命令行 + 进程组；返回 (ok, why, pgid)。"""
    why = []
    want_ticks = meta.get("proc_start_ticks")
    if want_ticks is not None:
        got = _start_ticks(pid)
        if got != want_ticks:
            why.append(f"start_ticks {got} != {want_ticks}")
    cmd = _cmdline(pid)
    if "runner_research.py" not in cmd or str(run) not in cmd:
        why.append("cmdline_mismatch")
    try:
        pgid = os.getpgid(pid)
    except OSError:
        pgid = None
    want_pgid = meta.get("pgid")
    if want_pgid is not None and pgid != want_pgid:
        why.append(f"pgid {pgid} != {want_pgid}")
    if pgid is not None and pgid == os.getpgid(0):
        why.append("pgid_is_watchdog_group")
    return (not why), "; ".join(why), pgid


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
    ap.add_argument("--finalize-grace-s", type=float, default=300.0,
                    help="已出现 run_nav* 或心跳 run_end 后允许的归档余量")
    args = ap.parse_args(argv)
    run = Path(args.run_dir)
    log = run / "watchdog.log"
    meta = _read_json(run / "run_meta.json") or {}
    pid = int(meta.get("pid") or 0)
    if pid <= 0:
        print("no valid pid in run_meta.json")
        return 2
    identity_ok, identity_why, pgid = _check_identity(pid, meta, run)

    started = time.time()
    last_step = None
    last_change = time.time()
    serious = None
    while True:
        now = time.time()
        if (run / "run_nav.json").is_file() or (run / "run_nav.partial.json").is_file():
            serious = "finalized"
            break
        # 正常退出（含归档后自然结束）不写 stop 文件、不发信号
        if not _alive(pid):
            serious = "process_exited"
            break
        # 身份复核：每次循环重查，避免 PID 复用后继续监控/误杀
        identity_ok, identity_why, pgid_now = _check_identity(pid, meta, run)
        if pgid_now is not None:
            pgid = pgid_now
        if not identity_ok:
            serious = "identity_mismatch"
            break
        age, hb = _hb_age(run)
        hb_kind = (hb or {}).get("kind")
        prog = _read_json(run / "progress.json") or {}
        step = prog.get("step")
        if step != last_step:
            last_step = step
            last_change = now
        # 归档余量：已进入收尾（run_end 心跳 / 部分归档已写出）时放宽 stall 上限，
        # 给归档写盘留出时间，不因收尾期的短暂无心跳而误杀
        finalizing = bool(hb_kind == "run_end"
                          or (run / "run_nav.partial.json").is_file())
        stall_limit = (args.max_stall_s + args.finalize_grace_s
                       if finalizing else args.max_stall_s)
        rss = _rss_mb(pid)
        thr = _threads(pid)
        free_gb = shutil.disk_usage(str(run)).free / (1024 ** 3)
        line = {
            "ts": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "pid": pid, "pgid": pgid, "step": step,
            "hb_age_s": None if age is None else round(age, 1),
            "hb_kind": hb_kind,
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
        if (past_grace and age is not None and age > stall_limit):
            serious = f"heartbeat_stall>{stall_limit:.0f}s"
            break
        if (past_grace and age is None
                and (now - last_change) > stall_limit):
            serious = f"no_progress>{stall_limit:.0f}s"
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
    if serious in ("finalized", "identity_mismatch", "process_exited"):
        # 正常结束 / 身份不符 / 已退出：只记录，不发信号
        if serious == "identity_mismatch":
            (run / "watchdog_identity_mismatch.json").write_text(
                json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
        print(json.dumps(payload, ensure_ascii=False))
        return 0 if serious in ("finalized", "process_exited") else 3
    # ---- 真正需要终止：信号前**再次**复核身份 ----
    ok2, why2, pgid2 = _check_identity(pid, meta, run)
    payload["identity_before_signal"] = {"ok": ok2, "why": why2,
                                         "pgid": pgid2}
    if not ok2:
        payload["serious"] = f"{serious};aborted_identity_changed"
        (run / "watchdog_identity_mismatch.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
        print(json.dumps(payload, ensure_ascii=False))
        return 3
    (run / "watchdog_stop.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
    try:
        if pgid2 is not None:
            os.killpg(pgid2, signal.SIGTERM)
        else:
            os.kill(pid, signal.SIGTERM)
    except OSError:
        pass
    for _ in range(40):
        if not _alive(pid):
            break
        time.sleep(0.5)
    if _alive(pid):
        ok3, why3, pgid3 = _check_identity(pid, meta, run)
        payload["identity_before_kill"] = {"ok": ok3, "why": why3,
                                           "pgid": pgid3}
        (run / "watchdog_stop.json").write_text(
            json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
        if not ok3:
            print(json.dumps(payload, ensure_ascii=False))
            return 3
        try:
            if pgid3 is not None:
                os.killpg(pgid3, signal.SIGKILL)
            else:
                os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    print(json.dumps(payload, ensure_ascii=False))
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
