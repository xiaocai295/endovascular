"""一次调用完成的状态巡检（只读）：进度 / 回放偏差 / 与冻结基线逐位比对 / 安全。"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V3 = HERE.parent
ROOT = V3.parents[1]


def load(p, d=None):
    try:
        return json.loads(Path(p).read_text(encoding="utf-8"))
    except Exception:
        return d


def hb(run):
    return load(V3 / "runs" / run / "heartbeat.json", {}) or {}


def progress(run):
    return load(V3 / "runs" / run / "progress.json", {}) or {}


def cmp_records(recs, ref_path, label):
    ref = {int(r["step"]): r for r in (load(ref_path, {}) or {}).get("records", [])}
    mx, worst = 0.0, None
    n = 0
    for r in recs:
        s = int(r.get("step", -999))
        if s < 1 or s not in ref:
            continue
        d = float(np.linalg.norm(np.asarray(r["tip_pos_mm"], float)
                                 - np.asarray(ref[s]["tip_pos_mm"], float)))
        n += 1
        if d > mx:
            mx, worst = d, s
    return f"{label}: n={n} max_dev={mx:.6f}mm@{worst}"


def main():
    A = progress("A_wrong_exit_b137_r2")
    B = progress("B_full_b137_r2")
    print("A2 hb:", {k: hb("A_wrong_exit_b137_r2").get(k) for k in
                     ("step", "mode", "arc_mm", "wall_s", "n_steps")})
    print("B2 hb:", {k: hb("B_full_b137_r2").get(k) for k in
                     ("step", "mode", "arc_mm", "wall_s", "n_steps")})
    if A.get("records"):
        print(cmp_records(A["records"],
                          ROOT / "diagnostics/practical_long_range_navigation_v2/runs/A_phase/run_nav.json",
                          "A2 vs A_phase"))
    if B.get("records"):
        print(cmp_records(B["records"],
                          ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/run_nav.json",
                          "B2 vs D2_goal"))
        own = sorted({r["mode"] for r in B["records"] if str(r["mode"]).startswith("tal[")})
        print("B2 TAL modes so far:", own[:14])
    for run in ("A_wrong_exit_b137_r2", "B_full_b137_r2"):
        run_dir = V3 / "runs" / run
        stop = (run_dir / "STOP").exists()
        nav = (run_dir / "run_nav.json").exists()
        print(f"{run}: STOP={stop} run_nav={nav}")


if __name__ == "__main__":
    main()
