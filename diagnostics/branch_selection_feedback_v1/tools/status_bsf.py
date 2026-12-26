"""V4 运行状态一览（只读日志与归档）。"""
from __future__ import annotations

import argparse
import json
import os
import re
import time
from pathlib import Path

NAV = re.compile(r"^\[nav (\d+)\]\s+(\S+)\s+arc=\s*([\d.]+).*?wall=\s*([\d.]+)s")
START = re.compile(r"max_steps=(\d+)\s+max_wall_min=([\d.]+)")


def status(run: Path, log: Path) -> dict:
    out = {"run": run.name, "log": str(log)}
    if log.is_file():
        txt = log.read_text(encoding="utf-8", errors="ignore").splitlines()
        last = None
        max_steps = None
        wall = None
        for line in txt:
            m = NAV.match(line)
            if m:
                last = {"step": int(m.group(1)), "mode": m.group(2),
                        "arc_mm": float(m.group(3)),
                        "wall_s": float(m.group(4))}
            s = START.search(line)
            if s:
                max_steps = int(s.group(1))
                wall = float(s.group(2))
        out.update({"last_nav": last, "max_steps": max_steps,
                    "max_wall_min": wall,
                    "log_age_s": round(time.time() - log.stat().st_mtime, 1)})
    hb = run / "heartbeat.jsonl"
    if hb.is_file():
        try:
            lines = hb.read_text(encoding="utf-8").splitlines()
            if lines:
                e = json.loads(lines[-1])
                out["heartbeat"] = e
                out["heartbeat_age_s"] = round(
                    time.time() - hb.stat().st_mtime, 1)
        except Exception:
            pass
    out["stop_requested"] = (run / "STOP").is_file()
    pidf = Path(str(log).replace(".log", ".pid"))
    if pidf.is_file():
        try:
            pid = int(pidf.read_text().strip())
            out["pid"] = pid
            out["alive"] = os.path.exists(f"/proc/{pid}")
        except Exception:
            pass
    for name in ("consistency_v4.json", "gate_batch1.json", "analysis_v4.json"):
        if (run / name).is_file():
            out[name] = True
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=str(
        Path(__file__).resolve().parents[1] / "results"))
    ap.add_argument("--logs", default=str(
        Path(__file__).resolve().parents[1] / "logs"))
    args = ap.parse_args()
    root = Path(args.root)
    logs = Path(args.logs)
    rows = []
    for run in sorted(p for p in root.iterdir() if p.is_dir()):
        if not (run / "run_nav.json").is_file() and not (run / "heartbeat.jsonl").is_file():
            continue
        log = logs / f"{run.name}.log"
        rows.append(status(run, log))
    print(json.dumps(rows, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
