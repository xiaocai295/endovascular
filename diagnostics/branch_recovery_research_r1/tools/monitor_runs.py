#!/usr/bin/env python3
"""R1 独立运行监控（脱离对话）：每 5 分钟刷新状态与台账，检测完成并落账。

- 对 r1c/r1d/r1e 三条无前缀 C1 长程：检测 run_nav.json(含 summary) 或
  watchdog_final.json 是否出现，出现即视为完成，回填 rc/stop_reason/arrived/步数。
- 更新 STATUS.md（人可读摘要）。
- 全部完成后写 COMPLETE 标记并退出。异常不杀进程（守护已独立负责 STOP）。
"""
import json
import os
import time
from pathlib import Path

R1 = Path("/data1/wangtao/lerobot_training/endovascular/"
          "diagnostics/branch_recovery_research_r1")
RES = R1 / "results"
LED = R1 / "ledger"
QUEUE = LED / "queue.json"
TL = LED / "tasks_ledger.json"
STATUS = R1 / "STATUS.md"
WATCH_TAGS = ["r1c_b22_nopfx_c1", "r1d_b137_nopfx_c1", "r1e_b116_nopfx_c1"]
MAX_STEPS = 540
INTERVAL = 300


def _json(p, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _atomic(p, obj):
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    os.replace(tmp, p)


def _now():
    return time.strftime("%Y-%m-%d %H:%M:%S")


def _run_state(tag):
    d = RES / tag
    nav = _json(d / "run_nav.json", {})
    summary = nav.get("summary") if isinstance(nav, dict) else None
    wf = _json(d / "watchdog_final.json", None)
    done = isinstance(summary, dict) or wf is not None
    return d, nav, summary, wf, done


def _finalize(tag):
    d, nav, summary, wf, done = _run_state(tag)
    if not done:
        return False
    arrived = bool((summary or {}).get("arrived"))
    stop_reason = (summary or {}).get("stop_reason") or (
        wf or {}).get("stop_reason") or "unknown"
    steps = (summary or {}).get("n_control_steps")
    arc = (summary or {}).get("max_arc_mm")
    ledger = _json(TL, {"entries": []})
    queue = _json(QUEUE, {"tasks": []})
    changed = False
    for e in ledger.get("entries", []):
        if e.get("tag") == tag and e.get("status") != "done":
            e["status"] = "done"
            e["rc"] = (summary or {}).get("exit_code")
            e["stop_reason"] = stop_reason
            e["arrived"] = arrived
            e["n_control_steps"] = steps
            e["max_arc_mm"] = arc
            e["updated_at"] = _now()
            changed = True
    for q in queue.get("tasks", []):
        if q.get("tag") == tag and q.get("status") != "done":
            q["status"] = "done"
            q["stop_reason"] = stop_reason
            q["arrived"] = arrived
            q["n_control_steps"] = steps
            changed = True
    if changed:
        _atomic(TL, ledger)
        _atomic(QUEUE, queue)
    return True


def _write_status():
    lines = ["# R1 STATUS（自动生成，每 5 分钟更新）", "",
             f"更新时间: {_now()}", "", "## 运行"]
    for tag in WATCH_TAGS:
        d, nav, summary, wf, done = _run_state(tag)
        pr = _json(d / "progress.json", {})
        step = pr.get("step")
        arc = pr.get("max_arc_mm")
        phase = pr.get("phase")
        arrived = pr.get("arrived")
        sr = pr.get("stop_reason") or (summary or {}).get("stop_reason")
        state = "完成" if done else "运行中"
        lines.append(f"- **{tag}** [{state}] step={step}/{MAX_STEPS} "
                     f"phase={phase} arc={arc} arrived={arrived} "
                     f"stop={sr}")
    lines += ["", "## 台账"]
    for e in _json(TL, {"entries": []}).get("entries", []):
        lines.append(f"- {e.get('tag')} [{e.get('status')}] "
                     f"stop={e.get('stop_reason')} "
                     f"steps={e.get('n_control_steps')}")
    STATUS.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    while True:
        all_done = True
        for tag in WATCH_TAGS:
            _, _, _, _, done = _run_state(tag)
            if not done:
                all_done = False
            else:
                _finalize(tag)
        _write_status()
        if all_done:
            (R1 / "COMPLETE").write_text(_now() + "\n", encoding="utf-8")
            print(f"[{_now()}] all done", flush=True)
            return 0
        print(f"[{_now()}] monitoring...", flush=True)
        time.sleep(INTERVAL)


if __name__ == "__main__":
    main()
