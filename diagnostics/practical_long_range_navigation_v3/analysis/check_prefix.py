#!/usr/bin/env python3
"""前缀校验：把本轮 run 与 D_p2exact 的逐位记录比对（只读）。

用途：D2_goal 启动后每隔一段时间跑一次，尽早发现 J1/J2 前的前缀漂移，
而不是数小时后才发现。输出首个分歧步与关键检查点数值。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_RUNS = _HERE.parent / "runs"
_D = (_HERE.parents[1] / "practical_long_range_navigation_v2/runs/D_p2exact/"
      "run_nav.json")
TOL = 1e-9
CKPT = (106, 107, 140, 175, 187, 188, 200, 226, 255, 290, 300, 320, 333)


def load(path: Path):
    d = json.loads(path.read_text(encoding="utf-8"))
    return {int(r["step"]): r for r in d["records"] if int(r["step"]) >= 0}


def dmax(a, b):
    return {
        "arc": abs(float(a["arc_mm"]) - float(b["arc_mm"])),
        "xw": abs(float(a["material_mm"]) - float(b["material_mm"])),
        "xc": abs(float(a["cath_material_mm"]) - float(b["cath_material_mm"])),
        "rot": abs(float(a["rotation_rad"]) - float(b["rotation_rad"])),
        "tip": float(np.max(np.abs(np.asarray(a["tip_pos_mm"], float)
                                   - np.asarray(b["tip_pos_mm"], float)))),
    }


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "D2_goal"
    f = _RUNS / name / "run_nav.json"
    if not f.exists():
        f = _RUNS / name / "progress.json"
    ref = load(_D)
    cur = load(f)
    common = sorted(set(ref) & set(cur))
    first = None
    for s in common:
        d = dmax(ref[s], cur[s])
        if max(d.values()) > TOL:
            first = (s, {k: float(f"{v:.3e}") for k, v in d.items()})
            break
    print(f"[{name}] records={len(cur)} common={len(common)} "
          f"first_divergence={first}")
    for s in CKPT:
        if s in cur:
            r, c = ref.get(s), cur[s]
            if r is None:
                print(f"  step {s}: (D 无此步) arc={c['arc_mm']:.4f} "
                      f"mode={c['mode']}")
                continue
            d = dmax(r, c)
            flag = "OK " if max(d.values()) <= TOL else "DIFF"
            print(f"  step {s}: {flag} arc {r['arc_mm']:.6f}/{c['arc_mm']:.6f} "
                  f"xw {r['material_mm']:.4f}/{c['material_mm']:.4f} "
                  f"rot {r['rotation_rad']:.4f}/{c['rotation_rad']:.4f} "
                  f"tipmax {d['tip']:.2e}")


if __name__ == "__main__":
    main()
