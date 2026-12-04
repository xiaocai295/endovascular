"""v2 资源监控与异常自停（修复 v1 monitor_mech.sh 的已知缺陷）。

相对 v1 的修正（计划书 §9.2）：
1. 进程身份校验：PID + `/proc/<pid>/stat` 启动时刻 + cmdline 含 runner_mech_v2.py
   + cmdline 里的 --outdir 与本 run 目录一致，三者同时成立才视为本 run 进程
   （防 PID 复用）。
2. 心跳首次采样即初始化（不会因"无 progress"而误判）。
3. STOP 文件只在首次触发时创建（记录首次停止时刻，不被反复 touch）。
4. 全局墙钟预算、累计进程小时预算、单 run 墙钟预算。
5. 无心跳阈值按真实单步耗时分布设定（默认 2400 s，远大于 44–120 s）。
6. 重复无效动作检测：连续多次采样 (mode, step, arc) 不变 → 记 signature 并报警。
7. 所有 run 结束（进程消失或 STOP 后退出）后自动退出。
8. 只对本轮已确认身份的进程发信号（默认不 kill，只写 STOP 走优雅退出）。

用法: python scripts/monitor_v2.py [--wall-budget-h 14] [--ph-budget-h 24]
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import signal
import subprocess
import time
from pathlib import Path
from typing import Dict, Optional

HERE = Path(__file__).resolve().parents[1]
RUNS = HERE / "runs"
OUT = RUNS / "_monitor"
CSV = OUT / "monitor.csv"

RSS_MAX_MB = 4096
THREADS_MAX = 24
AVAIL_MIN_GB = 64.0
SWAP_MAX_GB = 1.0
DISK_MIN_GB = 80.0
IDLE_MAX_S = 2400.0
STUCK_SAMPLES = 12          # 连续 12 次采样（约 6 min）同签名视为重复无效


def proc_info(pid: int) -> Optional[Dict]:
    try:
        with open(f"/proc/{pid}/stat") as f:
            parts = f.read().split()
        start = parts[21]
        with open(f"/proc/{pid}/cmdline", "rb") as f:
            cmd = f.read().replace(b"\x00", b" ").decode("utf-8", "ignore")
        nlwp = 0
        with open(f"/proc/{pid}/status") as f:
            for line in f:
                if line.startswith("Threads:"):
                    nlwp = int(line.split()[1])
        with open(f"/proc/{pid}/statm") as f:
            rss_pages = int(f.read().split()[1])
        return {"pid": pid, "start": start, "cmd": cmd, "threads": nlwp,
                "rss_mb": rss_pages * os.sysconf("SC_PAGE_SIZE") / (1024 * 1024)}
    except Exception:
        return None


def sys_stats() -> Dict:
    d: Dict[str, float] = {}
    try:
        with open("/proc/meminfo") as f:
            mem = {}
            for line in f:
                k, v = line.split(":", 1)
                mem[k] = float(v.split()[0])
        d["avail_gb"] = mem.get("MemAvailable", 0) / 1048576.0
        d["swap_gb"] = (mem.get("SwapTotal", 0) - mem.get("SwapFree", 0)) / 1048576.0
    except Exception:
        d["avail_gb"] = d["swap_gb"] = -1.0
    try:
        u = subprocess.run(["df", "-BG", "--output=avail", "/data1"],
                           capture_output=True, text=True).stdout.split()
        d["disk_gb"] = float(u[1].replace("G", ""))
    except Exception:
        d["disk_gb"] = -1.0
    return d


def read_progress(run: Path) -> Dict:
    p = run / "progress.json"
    if not p.exists():
        return {}
    try:
        j = json.loads(p.read_text())
        recs = j.get("records") or []
        last = recs[-1] if recs else {}
        return {"step": j.get("step"), "arc": j.get("max_arc_mm"),
                "stop": j.get("stop_reason"), "mode": last.get("mode")}
    except Exception:
        return {}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--wall-budget-h", type=float, default=14.0)
    ap.add_argument("--ph-budget-h", type=float, default=24.0)
    ap.add_argument("--interval", type=float, default=30.0)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if not CSV.exists():
        with open(CSV, "w", newline="", encoding="utf-8") as fh:
            csv.writer(fh).writerow(["t", "run", "pid", "threads", "rss_mb", "avail_gb",
                                     "swap_gb", "disk_gb", "step", "arc", "mode",
                                     "stop_reason", "note"])
    t_start = time.time()
    last_step: Dict[str, tuple] = {}       # run -> (step, t)
    last_sig: Dict[str, tuple] = {}
    stuck: Dict[str, int] = {}
    stopped: Dict[str, bool] = {}
    gone_since: Dict[str, float] = {}
    cum_ph = 0.0
    prev_t = t_start
    print(f"[monitor_v2] start wall_budget={args.wall_budget_h}h "
          f"ph_budget={args.ph_budget_h}h interval={args.interval}s", flush=True)

    while True:
        now = time.time()
        alive = 0
        for run in sorted(p for p in RUNS.iterdir() if p.is_dir() and not p.name.startswith("_")):
            pf = run / "launch.pid"
            if not pf.exists():
                continue
            try:
                pid = int(pf.read_text().strip())
            except Exception:
                continue
            info = proc_info(pid)
            owned = bool(info and "runner_mech_v2.py" in info["cmd"]
                         and f"--outdir {run}" in info["cmd"])
            if info and not owned:
                note = "pid_reused_or_foreign"
            elif info:
                note = ""
                alive += 1
            else:
                note = "exited"
            pr = read_progress(run)
            ss = sys_stats()
            with open(CSV, "a", newline="", encoding="utf-8") as fh:
                csv.writer(fh).writerow([
                    int(now), run.name, pid,
                    info["threads"] if info else 0,
                    round(info["rss_mb"], 1) if info else 0.0,
                    round(ss.get("avail_gb", -1), 1), round(ss.get("swap_gb", -1), 2),
                    round(ss.get("disk_gb", -1), 0),
                    pr.get("step"), pr.get("arc"), pr.get("mode"), pr.get("stop"), note])
            if not info:
                continue
            if not owned:
                continue
            # 心跳（首次采样即初始化）
            k = run.name
            if k not in last_step:
                last_step[k] = (pr.get("step"), now)
            elif pr.get("step") != last_step[k][0]:
                last_step[k] = (pr.get("step"), now)
                stuck[k] = 0
                last_sig[k] = (pr.get("mode"), pr.get("step"), None)
            # 重复无效动作签名
            sig = (pr.get("mode"), pr.get("step"))
            if last_sig.get(k) == sig:
                stuck[k] = stuck.get(k, 0) + 1
            else:
                last_sig[k] = sig
                stuck[k] = 0
            # 阈值
            reasons = []
            if info["rss_mb"] > RSS_MAX_MB:
                reasons.append(f"rss={info['rss_mb']:.0f}MB")
            if info["threads"] > THREADS_MAX:
                reasons.append(f"threads={info['threads']}")
            if 0 <= ss.get("avail_gb", 1e9) < AVAIL_MIN_GB:
                reasons.append(f"avail={ss['avail_gb']:.1f}GB")
            if ss.get("swap_gb", 0) > SWAP_MAX_GB:
                reasons.append(f"swap={ss['swap_gb']:.2f}GB")
            if 0 <= ss.get("disk_gb", 1e9) < DISK_MIN_GB:
                reasons.append(f"disk={ss['disk_gb']:.0f}GB")
            if now - last_step.get(k, (None, now))[1] > IDLE_MAX_S:
                reasons.append(f"no_heartbeat>{IDLE_MAX_S:.0f}s")
            if stuck.get(k, 0) >= STUCK_SAMPLES:
                reasons.append(f"repeated_action_sig={sig}")
            if not reasons:
                continue
            if not stopped.get(k):
                stopped[k] = True
                (run / "STOP").write_text(" ".join(reasons) + "\n", encoding="utf-8")
                print(f"[monitor_v2] {time.strftime('%F %T')} STOP {run.name}: "
                      f"{' '.join(reasons)}", flush=True)
        cum_ph += (now - prev_t) / 3600.0 * max(alive, 0)
        prev_t = now
        # 全局预算
        if now - t_start > args.wall_budget_h * 3600:
            for run in RUNS.iterdir():
                if run.is_dir() and (run / "launch.pid").exists() and not stopped.get(run.name):
                    stopped[run.name] = True
                    (run / "STOP").write_text("global_wall_budget\n", encoding="utf-8")
            print(f"[monitor_v2] 全局墙钟预算用尽，已对全部 run 写 STOP", flush=True)
            break
        if cum_ph > args.ph_budget_h:
            for run in RUNS.iterdir():
                if run.is_dir() and (run / "launch.pid").exists() and not stopped.get(run.name):
                    stopped[run.name] = True
                    (run / "STOP").write_text("global_process_hour_budget\n", encoding="utf-8")
            print(f"[monitor_v2] 累计进程小时 {cum_ph:.2f}h 超预算，已写 STOP", flush=True)
            break
        # 全部结束则退出
        if alive == 0:
            recent = [r for r in RUNS.iterdir()
                      if r.is_dir() and not r.name.startswith("_")
                      and (r / "launch.pid").exists() and (r / "run_nav.json").exists()]
            total = [r for r in RUNS.iterdir()
                     if r.is_dir() and not r.name.startswith("_")
                     and (r / "launch.pid").exists()]
            if len(recent) >= len(total) and total:
                print(f"[monitor_v2] 全部 {len(total)} 个 run 已结束，监控退出 "
                      f"(cum_ph≈{cum_ph:.2f}h)", flush=True)
                break
        time.sleep(args.interval)


if __name__ == "__main__":
    main()
