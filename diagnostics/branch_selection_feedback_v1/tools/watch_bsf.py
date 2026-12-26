"""V5 运行守护：心跳/首心跳/推进停滞/恢复循环/结果完整性/预算（只读监控）。

修复（指令 §7.5）——可处理：
- 启动后一直没有第一条心跳（初始化卡死）→ 超时写 STOP；
- 运行中心跳长期不更新（卡死）→ 超时写 STOP；
- 心跳新鲜但 progress.json 的控制步长期不前进（无新物理子步）→ 超时写 STOP；
- 恢复状态反复循环（同分岔 release_begin 大量重复且弧长无进展）→ 写 STOP；
- 子进程异常退出 → 校验结果文件完整性，缺失写 watchdog_final.json 并返回非零；
- 预算耗尽 / 停止原因出现 → 记录事件（不误杀收尾阶段）。

不误判：单次动作执行缓慢（心跳年龄 < 阈值）不会触发停止；阈值（默认
1800 s）远大于正常单步耗时（约 60–70 s）。

停止策略（与冻结 runner 一致）：
- 写 <run-dir>/STOP（runner 在下一个控制步内干净停止）；
- 写 STOP 后 `--grace-s` 仍未退出 → SIGTERM 整个进程组。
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


def _json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _events(run: Path):
    p = run / "v4_events.jsonl"
    out = []
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def _emit(event: dict) -> None:
    print(json.dumps(event, ensure_ascii=False, default=float), flush=True)


def _progress_state(run: Path):
    pr = _json(run / "progress.json", None)
    if isinstance(pr, dict):
        step = pr.get("step")
        try:
            step = int(step)
        except (TypeError, ValueError):
            step = None
        try:
            arc = float(pr.get("max_arc_mm"))
        except (TypeError, ValueError):
            arc = None
        return step, arc, pr.get("stop_reason")
    return None, None, None


def _release_cycle_count(run: Path):
    """同分岔 release_begin 计数（多次发布周期检测）。"""
    counts = {}
    first_arc = {}
    for e in _events(run):
        if e.get("event") != "v4_release_begin":
            continue
        j = str(e.get("junction") or "?")
        counts[j] = counts.get(j, 0) + 1
        if j not in first_arc:
            first_arc[j] = (e.get("s_w"), e.get("control_step"))
    return counts, first_arc


def _final_check(run: Path, tag: str) -> int:
    need = ["run_nav.json", "bsf_versions.json", "v4_manifest.json"]
    missing = [n for n in need if not (run / n).is_file()]
    nav = _json(run / "run_nav.json", {}) or {}
    summary_ok = isinstance(nav.get("summary"), dict)
    ok = not missing and summary_ok
    (run / "watchdog_final.json").write_text(
        json.dumps({"ok": bool(ok), "missing": missing,
                    "summary_ok": bool(summary_ok), "tag": tag},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    _emit({"event": "final_check", "tag": tag, "ok": ok,
           "missing": missing})
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--pid", type=int, required=True)
    ap.add_argument("--tag", default="")
    ap.add_argument("--interval-s", type=float, default=60.0)
    ap.add_argument("--max-stall-s", type=float, default=1800.0)
    ap.add_argument("--grace-s", type=float, default=1500.0)
    ap.add_argument("--max-cycles", type=int, default=10)
    ap.add_argument("--loop-arc-gain-mm", type=float, default=0.5)
    args = ap.parse_args()
    run = Path(args.run_dir)
    hb = run / "heartbeat.jsonl"
    stop = run / "STOP"
    t0 = time.time()
    stopped_at = None
    last_prog = None  # (step, arc) 上次快照
    last_prog_t = None
    while True:
        time.sleep(args.interval_s)
        elapsed = time.time() - t0
        if not _alive(args.pid):
            _emit({"event": "proc_exit", "pid": args.pid, "tag": args.tag,
                   "elapsed_s": round(elapsed, 1)})
            return _final_check(run, args.tag)
        hb_exists = hb.is_file()
        age = None
        try:
            if hb_exists:
                age = time.time() - hb.stat().st_mtime
        except Exception:
            age = None
        _emit({"event": "tick", "pid": args.pid, "tag": args.tag,
               "heartbeat_age_s": (None if age is None else round(age, 1)),
               "heartbeat_exists": hb_exists,
               "stop_exists": stop.exists()})
        if stopped_at is not None:
            if time.time() - stopped_at > args.grace_s:
                try:
                    os.killpg(os.getpgid(args.pid), signal.SIGTERM)
                    _emit({"event": "sigterm_pg", "pid": args.pid,
                           "tag": args.tag})
                except Exception as exc:  # noqa: BLE001
                    _emit({"event": "sigterm_failed", "error": str(exc)})
                return _final_check(run, args.tag)
            continue
        reason = None
        if not hb_exists and elapsed > args.max_stall_s:
            reason = "no_first_heartbeat"
        elif age is not None and age > args.max_stall_s:
            reason = "heartbeat_stall"
        else:
            step, arc, stop_reason = _progress_state(run)
            if stop_reason:
                _emit({"event": "stop_reason_seen", "tag": args.tag,
                       "stop_reason": str(stop_reason)})
            if step is not None:
                if last_prog is None or (step, arc) != last_prog:
                    last_prog = (step, arc)
                    last_prog_t = time.time()
                elif (last_prog_t is not None
                        and time.time() - last_prog_t > args.max_stall_s):
                    reason = "no_new_substeps"
            counts, first_arc = _release_cycle_count(run)
            for j, n in counts.items():
                if n >= args.max_cycles:
                    f0 = first_arc.get(j)
                    arc0 = None
                    try:
                        arc0 = float(f0[0])
                    except (TypeError, ValueError):
                        arc0 = None
                    arc_now = None
                    _, arc_now, _ = _progress_state(run)
                    gain = (None if arc0 is None or arc_now is None
                            else float(arc_now) - float(arc0))
                    if gain is None or gain < args.loop_arc_gain_mm:
                        reason = f"recovery_loop:{j}"
                        _emit({"event": "loop_detected", "junction": j,
                               "release_begins": n, "arc_gain_mm": gain,
                               "tag": args.tag})
        if reason is not None:
            try:
                stop.write_text(f"watchdog:{reason}\n", encoding="utf-8")
                _emit({"event": "stop_written", "reason": reason,
                       "age_s": None if age is None else round(age, 1)})
            except Exception as exc:  # noqa: BLE001
                _emit({"event": "stop_write_failed", "error": str(exc)})
            stopped_at = time.time()


if __name__ == "__main__":
    sys.exit(main())
