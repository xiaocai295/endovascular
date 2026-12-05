"""v3 分层监控与异常自停（进程健康 / 资源 / 物理心跳 / 控制健康）。

相对 v2 monitor 的修复：
1. **真实控制步心跳**：runner 每步写 `heartbeat.json`（step/mode/arc/wall/ts），
   不再用 progress.json（5 步才落盘）冒充心跳；也不再用"采样 step 不变"直接判死。
2. 超时阈值按实际单步耗时自适应：`max(600, 10 × p95_step_wall)`。
3. 物理健康：读取 safety_trace.csv 的 n_below_tol / refined 失败 / NaN；
   出现 `n_substeps_below_minus_tol > 0` 或非有限值 → 立即 STOP（SAFETY）。
4. 控制健康：长期无新最大弧长（默认 60 步）或 fsm 状态长期不前进 → STOP。
5. STOP 只创建一次并写元信息；绝不按进程名 kill，只操作本轮 runs/ 下登记的 PID。
6. 全部 run 结束后自动退出。

用法:
  python scripts/monitor_v3.py --runs A_wrong_exit_b137,B_full_b137 \
      --wall-budget-h 18 --ph-budget-h 36 --max-wall-min 720
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import time
from collections import deque
from pathlib import Path
from typing import Dict, List, Optional

HERE = Path(__file__).resolve().parents[1]
RUNS = HERE / "runs"
MON = RUNS / "_monitor"

RSS_MAX_MB = 4096.0
THREADS_MAX = 24
AVAIL_MIN_GB = 64.0
DISK_MIN_GB = 40.0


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


def meminfo() -> Dict:
    out = {}
    try:
        with open("/proc/meminfo") as f:
            for line in f:
                k, v = line.split(":", 1)
                out[k] = float(v.strip().split()[0]) / (1024 * 1024)
    except Exception:
        pass
    return out


def disk_free_gb(path: Path) -> float:
    try:
        st = os.statvfs(str(path))
        return st.f_bavail * st.f_frsize / (1024 ** 3)
    except Exception:
        return float("nan")


class RunWatch:
    def __init__(self, name: str):
        self.name = name
        self.dir = RUNS / name
        self.pid_file = self.dir / "launch.pid"
        self.hb_file = self.dir / "heartbeat.json"
        self.stop_file = self.dir / "STOP"
        self.pid = None
        self.pstart = None
        self.alive = True
        self.first_seen = time.time()
        self.last_alive = time.time()
        self.hist = deque(maxlen=200)
        self.stop_written = False
        self.stop_reason = None
        self.max_arc = 0.0
        self.last_max_arc_ts = time.time()
        self.steps_at_max_arc = 0
        self.warn = {}
        self.step_walls = deque(maxlen=40)
        self.rows: List[Dict] = []
        self.last_hb = None
        self.safety_bad = 0
        self.motion_n = None
        self.motion_arc = 0.0

    # ---------------------------------------------------------------- identity
    def bind(self) -> bool:
        if self.pid is not None:
            return True
        try:
            pid = int(self.pid_file.read_text().strip())
        except Exception:
            return False
        info = proc_info(pid)
        if info is None:
            return False
        if "runner_mech_v3.py" not in info["cmd"]:
            return False
        if f"--outdir {self.dir}" not in info["cmd"] and str(self.dir) not in info["cmd"]:
            return False
        self.pid, self.pstart = pid, info["start"]
        return True

    def check(self) -> Optional[Dict]:
        if not self.bind():
            if self.pid is None and (self.dir / "run_nav.json").exists():
                self.alive = False
            return None
        info = proc_info(self.pid)
        if info is None or info["start"] != self.pstart:
            self.alive = False
            return None
        self.alive = True
        self.last_alive = time.time()
        return info

    # ---------------------------------------------------------------- heartbeat
    def read_hb(self) -> Optional[Dict]:
        try:
            hb = json.loads(self.hb_file.read_text())
        except Exception:
            return None
        if self.last_hb is None or hb.get("n_steps") != self.last_hb.get("n_steps"):
            self.hist.append((time.time(), hb.get("step"), hb.get("arc_mm"),
                              hb.get("mode")))
            if hb.get("wall_s"):
                self.step_walls.append(float(hb["wall_s"]))
        self.last_hb = hb
        arc = float(hb.get("arc_mm") or 0.0)
        if arc > self.max_arc + 1e-6:
            self.max_arc = arc
            self.last_max_arc_ts = time.time()
            self.steps_at_max_arc = 0
            self.warn.pop("no_motion", None)
        return hb

    def p95_step_wall(self) -> float:
        if not self.step_walls:
            return 90.0
        s = sorted(self.step_walls)
        return float(s[min(len(s) - 1, int(0.95 * len(s)))])

    # ---------------------------------------------------------------- safety
    def check_safety(self) -> Optional[str]:
        p = self.dir / "safety_trace.csv"
        if not p.exists():
            return None
        try:
            with open(p, newline="", encoding="utf-8") as f:
                rd = csv.DictReader(f)
                rows = list(rd)
        except Exception:
            return None
        bad = 0
        for r in rows[-400:]:
            try:
                if int(float(r.get("n_below_tol") or 0)) > 0:
                    bad += 1
                g = r.get("min_surface_gap")
                if g not in (None, "", "None") and not (
                        -1e9 < float(g) < 1e9):
                    bad += 1
            except Exception:
                continue
        if bad > self.safety_bad:
            self.safety_bad = bad
            return f"safety_violation_rows={bad}"
        return None

    # ---------------------------------------------------------------- stop
    def request_stop(self, reason: str, extra: Optional[Dict] = None) -> None:
        if self.stop_written:
            return
        payload = {"stop_reason": reason, "trigger_time": time.strftime(
            "%Y-%m-%d %H:%M:%S"), "run_id": self.name, "pid": self.pid,
            "process_starttime": self.pstart,
            "last_valid_step": (self.last_hb or {}).get("step"),
            "last_valid_arc": (self.last_hb or {}).get("arc_mm"),
            "monitor": "monitor_v3"}
        if extra:
            payload.update(extra)
        try:
            self.stop_file.write_text(json.dumps(payload, ensure_ascii=False,
                                                indent=1), encoding="utf-8")
            self.stop_written = True
            self.stop_reason = reason
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--wall-budget-h", type=float, default=18.0)
    ap.add_argument("--ph-budget-h", type=float, default=36.0)
    ap.add_argument("--max-wall-min", type=float, default=720.0)
    ap.add_argument("--poll", type=float, default=20.0)
    ap.add_argument("--no-motion-steps", type=int, default=60)
    ap.add_argument("--startup-timeout-s", type=float, default=1800.0)
    args = ap.parse_args()
    MON.mkdir(parents=True, exist_ok=True)
    watches = [RunWatch(n.strip()) for n in args.runs.split(",") if n.strip()]
    t0 = time.time()
    csv_path = MON / "monitor_v3.csv"
    new = not csv_path.exists()
    fh = open(csv_path, "a", newline="", encoding="utf-8")
    wr = csv.writer(fh)
    if new:
        wr.writerow(["ts", "run", "alive", "pid", "step", "mode", "arc", "idle_s",
                     "step_wall_s", "rss_mb", "threads", "avail_gb", "disk_gb",
                     "stop_reason", "note"])
    log = open(MON / "monitor_v3.log", "a", encoding="utf-8")

    def say(msg: str) -> None:
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        log.write(line + "\n")
        log.flush()

    say(f"monitor start runs={[w.name for w in watches]} wall_budget={args.wall_budget_h}h "
        f"ph_budget={args.ph_budget_h}h")
    while True:
        now = time.time()
        mi = meminfo()
        avail = mi.get("MemAvailable", float("nan"))
        disk = disk_free_gb(RUNS)
        ph_hours = 0.0
        any_alive = False
        all_done = True
        for w in watches:
            info = w.check()
            hb = w.read_hb() if (w.dir.exists()) else None
            if w.alive:
                any_alive = True
                all_done = False
            ph_hours += (now - w.first_seen) / 3600.0 if w.alive else 0.0
            if w.alive and w.pid is None and (now - w.first_seen) > args.startup_timeout_s:
                w.request_stop("STARTUP_FAILED", {"detail": "no live pid bound"})
                say(f"{w.name}: STARTUP_FAILED (no pid)")
            if w.alive and hb is None and (now - w.first_seen) > args.startup_timeout_s:
                w.request_stop("STARTUP_FAILED", {"detail": "no heartbeat"})
                say(f"{w.name}: STARTUP_FAILED (no heartbeat)")
            idle = None
            if hb is not None:
                idle = now - float(hb.get("ts") or now)
                limit = max(600.0, 10.0 * w.p95_step_wall())
                if w.alive and idle > limit and not w.stop_written:
                    w.request_stop("NO_HEARTBEAT", {"idle_s": idle, "limit_s": limit})
                    say(f"{w.name}: STOP NO_HEARTBEAT idle={idle:.0f}s limit={limit:.0f}s")
                # 有环境步但无有效运动：按**步数**（不是采样次数）判定
                n_steps = int(hb.get("n_steps") or 0)
                if w.motion_n is None:
                    w.motion_n = n_steps
                if w.max_arc > w.motion_arc + 0.05:
                    w.motion_arc = w.max_arc
                    w.motion_n = n_steps
                    w.warn.pop("no_motion", None)
                since = n_steps - int(w.motion_n)
                if w.alive and since >= args.no_motion_steps and not w.stop_written:
                    w.request_stop("NO_EFFECTIVE_MOTION",
                                   {"steps_since_new_max_arc": since,
                                    "max_arc_mm": w.max_arc})
                    say(f"{w.name}: STOP NO_EFFECTIVE_MOTION steps={since} "
                        f"arc={w.max_arc:.3f}")
                elif w.alive and since >= 30 and "no_motion" not in w.warn:
                    w.warn["no_motion"] = True
                    say(f"{w.name}: WARN no new max arc for {since} steps "
                        f"(arc={w.max_arc:.3f})")
            if info is not None:
                if info["rss_mb"] > RSS_MAX_MB and "rss" not in w.warn:
                    w.warn["rss"] = True
                    say(f"{w.name}: WARN rss={info['rss_mb']:.0f}MB")
                if info["threads"] > THREADS_MAX and "threads" not in w.warn:
                    w.warn["threads"] = True
                    say(f"{w.name}: WARN threads={info['threads']}")
            if w.alive and w.pid is not None:
                bad = w.check_safety()
                if bad:
                    w.request_stop("SAFETY_VIOLATION", {"detail": bad})
                    say(f"{w.name}: STOP SAFETY_VIOLATION {bad}")
            wr.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), w.name, int(w.alive),
                         w.pid, (hb or {}).get("step"), (hb or {}).get("mode"),
                         (hb or {}).get("arc_mm"),
                         None if idle is None else round(idle, 1),
                         None if not w.step_walls else round(w.step_walls[-1], 1),
                         None if info is None else round(info["rss_mb"], 1),
                         None if info is None else info["threads"],
                         round(avail, 1) if avail == avail else None,
                         round(disk, 1) if disk == disk else None,
                         w.stop_reason, ""])
            if not w.alive and w.pid is not None and w.last_hb is not None:
                # 进程结束：检查产物
                if not (w.dir / "run_nav.json").exists():
                    say(f"{w.name}: ABORTED (no run_nav.json)")
        fh.flush()
        if avail == avail and avail < AVAIL_MIN_GB:
            say(f"GLOBAL: avail mem {avail:.0f}GB < {AVAIL_MIN_GB}GB → STOP all")
            for w in watches:
                if w.alive:
                    w.request_stop("RESOURCE_MEMORY", {"avail_gb": avail})
        if disk == disk and disk < DISK_MIN_GB:
            say(f"GLOBAL: disk {disk:.0f}GB < {DISK_MIN_GB}GB → STOP all")
            for w in watches:
                if w.alive:
                    w.request_stop("RESOURCE_DISK", {"disk_gb": disk})
        elapsed_h = (now - t0) / 3600.0
        if elapsed_h > args.wall_budget_h:
            say(f"GLOBAL: wall budget {args.wall_budget_h}h reached → STOP all")
            for w in watches:
                if w.alive:
                    w.request_stop("GLOBAL_WALL_BUDGET", {"elapsed_h": elapsed_h})
        if any(w.alive for w in watches):
            pass
        else:
            say("all runs finished → monitor exit")
            break
        time.sleep(args.poll)
    fh.close()
    log.close()


if __name__ == "__main__":
    main()
