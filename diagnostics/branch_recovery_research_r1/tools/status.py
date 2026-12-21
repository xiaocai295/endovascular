#!/usr/bin/env python3
"""R1 运行状态摘要：读取各 results/ 目录的 progress.json / heartbeat.jsonl，
打印 step / arc / phase / arrived / stop_reason / 单步耗时 / 预估剩余。
只读，不启动/停止任何实验。
"""
import json
import time
from pathlib import Path

R1 = Path("/data1/wangtao/lerobot_training/endovascular/"
          "diagnostics/branch_recovery_research_r1")
RES = R1 / "results"


def _json(p, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _last_step_end(run: Path):
    hb = run / "heartbeat.jsonl"
    if not hb.is_file():
        return None
    last = None
    for line in hb.read_text(encoding="utf-8").splitlines():
        try:
            e = json.loads(line)
        except Exception:
            continue
        if e.get("kind") == "step_end":
            last = e
    return last


def main():
    print(f"{'tag':28} {'step':>5} {'arc':>8} {'phase':>12} "
          f"{'arrived':>7} {'wall_s':>7} {'stop':>16} {'eta_h':>6}")
    now = time.time()
    for d in sorted(RES.iterdir()):
        if not d.is_dir():
            continue
        pr = _json(d / "progress.json", {})
        step = pr.get("step")
        arc = pr.get("max_arc_mm")
        phase = pr.get("phase")
        arrived = pr.get("arrived")
        stop = pr.get("stop_reason")
        se = _last_step_end(d)
        wall_s = se.get("wall_s") if se else None
        eta = None
        if se and step:
            t_start = se.get("t")
            if t_start:
                # 用最近一次 step_end 的时间戳与 step 估算总时长
                pass
        # 用首末心跳估算
        hb = d / "heartbeat.jsonl"
        if hb.is_file():
            ts = []
            for line in hb.read_text(encoding="utf-8").splitlines():
                try:
                    e = json.loads(line)
                except Exception:
                    continue
                if e.get("kind") == "step_end":
                    ts.append(e.get("t"))
            if len(ts) >= 2 and step:
                rate = (ts[-1] - ts[0]) / max(1, step - 1)
                remain = max(0, 540 - step) * rate
                eta = remain / 3600.0
        print(f"{d.name:28} {str(step):>5} {str(arc):>8} "
              f"{str(phase):>12} {str(arrived):>7} "
              f"{str(wall_s):>7} {str(stop):>16} "
              f"{('%.1f' % eta) if eta is not None else '?':>6}")


if __name__ == "__main__":
    main()
