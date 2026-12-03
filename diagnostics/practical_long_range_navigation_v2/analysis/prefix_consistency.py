#!/usr/bin/env python3
"""前缀一致性核查：v2 各 run 与 p2 逐位比较（J1 前后、J2 接管点）。

判据：同一 seed / 同一物理 / 同一任务下，v2 在接管前应与 p2 逐位一致。
输出 `analysis/prefix_consistency.json`，列出每个 run 的第一个分歧步与分歧量。
只读历史 run，不修改任何记录。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_RUNS = _HERE.parent / "runs"
_REF = (_HERE.parents[1] / "practical_long_range_navigation_v1/runs/"
        "p2_cath_coupled/run_nav.json")
TOL = 1e-9


def load(path):
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    return {r["step"]: r for r in d["records"] if r["step"] >= 0}, d["summary"]


def diff(a, b):
    return {
        "arc": abs(float(a["arc_mm"]) - float(b["arc_mm"])),
        "xw": abs(float(a["material_mm"]) - float(b["material_mm"])),
        "xc": abs(float(a["cath_material_mm"]) - float(b["cath_material_mm"])),
        "rot": abs(float(a["rotation_rad"]) - float(b["rotation_rad"])),
        "tip": float(np.max(np.abs(np.asarray(a["tip_pos_mm"], float)
                                   - np.asarray(b["tip_pos_mm"], float)))),
        "ctip": float(np.max(np.abs(np.asarray(a["cath_tip_pos_mm"], float)
                                    - np.asarray(b["cath_tip_pos_mm"], float)))),
    }


def main():
    ref, ref_sum = load(_REF)
    out = {"reference": str(_REF), "reference_stop": ref_sum.get("stop_reason"),
           "tol": TOL, "runs": {}}
    for rd in sorted(p for p in _RUNS.iterdir() if p.is_dir()):
        f = rd / "run_nav.json"
        if not f.exists() or rd.name == "p2_cath_coupled":
            continue
        try:
            rec, summ = load(f)
        except Exception as exc:                      # noqa: BLE001
            out["runs"][rd.name] = {"error": f"{type(exc).__name__}: {exc}"}
            continue
        common = sorted(set(rec) & set(ref))
        first = None
        maxd = {"arc": 0.0, "xw": 0.0, "xc": 0.0, "rot": 0.0, "tip": 0.0, "ctip": 0.0}
        for s in common:
            d = diff(ref[s], rec[s])
            for k in maxd:
                maxd[k] = max(maxd[k], d[k])
            if first is None and max(maxd.values()) > TOL:
                first = {"step": int(s), **{k: float(f"{v:.3e}") for k, v in d.items()}}
        # 分歧步之前最后一个一致步的真实状态（材料/旋转/安全）
        last_ok = None
        if first is not None:
            prev = [s for s in common if s < first["step"]]
            if prev:
                s = max(prev)
                r = rec[s]
                last_ok = {"step": int(s), "arc_mm": float(r["arc_mm"]),
                           "material_mm": float(r["material_mm"]),
                           "cath_material_mm": float(r["cath_material_mm"]),
                           "rotation_rad": float(r["rotation_rad"]),
                           "cath_rotation_rad": float(r["cath_rotation_rad"]),
                           "lateral_mm": float(r["lateral_mm"]),
                           "safety_ok": bool((r.get("safety") or {}).get("ok")),
                           "min_surface_gap": (r.get("safety") or {}).get(
                               "min_surface_gap")}
        out["runs"][rd.name] = {
            "n_steps": len(rec), "stop_reason": summ.get("stop_reason"),
            "max_arc_mm": summ.get("max_arc_mm"),
            "common_steps": len(common),
            "first_divergence": first,
            "last_identical_step": last_ok,
            "max_abs_diff_over_common": {k: float(f"{v:.3e}") for k, v in maxd.items()},
            "identical_over_common": bool(first is None),
        }
    p = _HERE / "prefix_consistency.json"
    p.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    for name, r in out["runs"].items():
        if "error" in r:
            print(f"{name}: {r['error']}")
            continue
        fd = r["first_divergence"]
        print(f"{name}: steps={r['n_steps']} stop={r['stop_reason']} "
              f"identical_until={None if fd is None else fd['step']} "
              f"maxdiff={r['max_abs_diff_over_common']}")
    print(f"→ {p}")


if __name__ == "__main__":
    main()
