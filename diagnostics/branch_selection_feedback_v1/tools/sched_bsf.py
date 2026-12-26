"""BSF 独立可恢复调度与监控（§7）。

队列文件 queue.json（人工/脚本写入后本守护消费）：
  {"runs": [{"id", "group", "task", "outdir", "max_steps", "max_wall_min",
             "modules", "prefix"(可选), "status"(pending/queued/running/
             done/failed/stopped/infra), "retries", ...}]}

职责：
- 按并发上限启动 queued 运行（默认 max_parallel=3；smoke 建议 1）；
- 每分钟更新：心跳年龄、最新完成动作、累计子步、wall/进程小时、资源；
- 进程退出后按真实退出码/结果完整性归档（不把后台存活当成功）；
- 结果目录非空/已完成 → 不重复启动；重复执行按版本与运行编号新建输出。

本守护只管理能核验归属的本轮任务（queue.json 内），不触碰其他进程。
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
BSF = HERE.parent
LAUNCH = BSF / "launch/start_run_bsf.sh"
QUEUE = BSF / "ledger/queue.json"
LEDGER = BSF / "ledger/resource_ledger.jsonl"

STATUS_ACTIVE = ("queued", "running")
STATUS_TERMINAL = ("done", "failed", "stopped", "infra")


def _read(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _write(p: Path, data) -> None:
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    os.replace(tmp, p)


def _alive(pid: int) -> bool:
    try:
        if not os.path.exists(f"/proc/{pid}"):
            return False
        stat = Path(f"/proc/{pid}/stat").read_text()
        rp = stat.rindex(")")
        state = stat[rp + 2:].split()[0] if len(stat) > rp + 2 else "?"
        if state == "Z":   # 僵尸进程视为已退出
            return False
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def _proc_stats(pid: int):
    """(wall_s, cpu_s, rss_kb) 进程与子进程树累计。"""
    wall = cpu = rss = None
    try:
        stat = Path(f"/proc/{pid}/stat").read_text()
        rp = stat.rindex(")")
        f = stat[rp + 2:].split()
        ticks = os.sysconf("SC_CLK_TCK")
        wall = (time.time() - int(f[19]) / ticks) if len(f) > 19 else None
        cpu = (int(f[11]) + int(f[12])) / ticks if len(f) > 12 else None
    except Exception:
        pass
    try:
        rss = int(Path(f"/proc/{pid}/status").read_text()
                  .split("VmRSS:")[1].split()[0])
    except Exception:
        pass
    # 子进程（SOFA 线程同进程；spawn 子进程罕见，按需累加）
    return wall, cpu, rss


def _progress(run_dir: Path):
    pr = _read(run_dir / "progress.json", {}) or {}
    try:
        step = int(pr.get("step"))
    except (TypeError, ValueError):
        step = None
    try:
        arc = float(pr.get("max_arc_mm"))
    except (TypeError, ValueError):
        arc = None
    return step, arc, pr.get("stop_reason")


def _heartbeat_age(run_dir: Path):
    hb = run_dir / "heartbeat.jsonl"
    if not hb.is_file():
        return None
    return time.time() - hb.stat().st_mtime


def _launch(entry: dict) -> bool:
    out = Path(entry["outdir"])
    if out.exists() and any(out.iterdir()):
        return False
    out.mkdir(parents=True, exist_ok=True)
    cmd = ["bash", str(LAUNCH), entry["task"], str(out),
           str(entry["max_steps"]), str(entry["max_wall_min"]),
           entry["id"], entry.get("modules", "none"),
           entry.get("prefix") or ""]
    env = dict(os.environ)
    env["BSF_MODULES"] = str(entry.get("modules", "none")).upper()
    log = BSF / "logs" / f"{entry['id']}.sched.log"
    with open(log, "a", encoding="utf-8") as fh:
        proc = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT,
                                env=env, start_new_session=True)
    # 启动脚本会写 logs/<id>.pid（真实 python 进程 pid；$! 是 bash 包装进程）
    real_pid = None
    for _ in range(50):
        pf = BSF / "logs" / f"{entry['id']}.pid"
        if pf.is_file():
            try:
                real_pid = int(pf.read_text().strip())
                break
            except Exception:
                pass
        time.sleep(0.2)
    entry["pid"] = int(real_pid or proc.pid)
    entry["status"] = "running"
    entry["started_at"] = time.time()
    entry["launch_cmd"] = " ".join(cmd)
    return True


def _finalize(entry: dict) -> None:
    out = Path(entry["outdir"])
    nav = _read(out / "run_nav.json", {}) or {}
    summary = nav.get("summary") or {}
    wf = _read(out / "watchdog_final.json", {}) or {}
    versions = _read(out / "bsf_versions.json", {}) or {}
    entry["stop_reason"] = summary.get("stop_reason")
    entry["arrived"] = bool(summary.get("arrived"))
    entry["n_steps"] = summary.get("n_control_steps")
    entry["exit_code"] = versions.get("exit_code")
    entry["watchdog_ok"] = bool(wf.get("ok"))
    entry["policy_hash_bsf"] = versions.get("policy_hash_bsf")
    entry["finished_at"] = time.time()
    ec = versions.get("exit_code")
    if summary.get("arrived") or ec == 0:
        entry["status"] = "done"
    elif ec == 10:
        entry["status"] = "failed"
    elif ec in (2, 12, 15) or str(entry.get("stop_reason") or "").startswith(
            "exception"):
        entry["status"] = "infra"
    else:
        entry["status"] = "stopped"  # LIMIT(13)/SAFETY(11)/CANCELLED(14)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--max-parallel", type=int, default=3)
    ap.add_argument("--interval-s", type=float, default=60.0)
    ap.add_argument("--once", action="store_true")
    args = ap.parse_args()
    QUEUE.parent.mkdir(parents=True, exist_ok=True)
    if not QUEUE.is_file():
        _write(QUEUE, {"runs": []})
    while True:
        q = _read(QUEUE, {"runs": []}) or {"runs": []}
        changed = False
        running = [e for e in q["runs"] if e.get("status") == "running"]
        for e in running:
            pid = int(e.get("pid") or 0)
            out = Path(e["outdir"])
            if _alive(pid):
                wall, cpu, rss = _proc_stats(pid)
                step, arc, stop_r = _progress(out)
                e.update({"last_step": step, "last_arc_mm": arc,
                          "heartbeat_age_s": _heartbeat_age(out),
                          "wall_h": None if wall is None else round(wall / 3600, 3),
                          "proc_h": None if cpu is None else round(cpu / 3600, 3),
                          "rss_kb": rss, "stop_reason_seen": stop_r})
                changed = True   # 运行中状态也按分钟落盘（§7 台账要求）
            else:
                _finalize(e)
                changed = True
        n_running = sum(1 for e in q["runs"] if e.get("status") == "running")
        for e in q["runs"]:
            if e.get("status") != "queued":
                continue
            if n_running >= args.max_parallel:
                break
            if _launch(e):
                n_running += 1
                changed = True
        if changed:
            _write(QUEUE, q)
        for e in q["runs"]:
            if e.get("status") in STATUS_TERMINAL:
                rec = {"t": time.time(), "id": e.get("id"),
                       "status": e.get("status"),
                       "wall_h": e.get("wall_h"),
                       "proc_h": e.get("proc_h"),
                       "n_steps": e.get("n_steps"),
                       "stop_reason": e.get("stop_reason"),
                       "arrived": e.get("arrived")}
                with open(LEDGER, "a", encoding="utf-8") as fh:
                    fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
        if args.once:
            return 0
        time.sleep(args.interval_s)


if __name__ == "__main__":
    sys.exit(main())
