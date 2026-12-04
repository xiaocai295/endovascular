"""全字段前缀比对（修正历史 check_prefix 只比 5 个标量的宽松点）。

逐 step 比较：arc、lateral、cath_arc、cath_lateral、x_w、x_c、exposure、rotation、
cath_rotation、tip_pos(3)、cath_tip_pos(3)、tip_tangent(3)、cath_tip_tangent(3)、
goal_distance、exposure、free_segment 的有效子字段、min_surface_gap、n_active、
action(4)。任一字段超过 tol 即报告首个分歧并列出全部超差字段。

用法：python prefix_fullcheck.py <runA> <runB> [--tol 1e-9] [--limit N]
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
V3 = ROOT / "diagnostics/practical_long_range_navigation_v3/runs"
ME = HERE / "runs"


def load(path: Path):
    f = path / "run_nav.json"
    if not f.exists():
        f = path / "progress.json"
    d = json.loads(f.read_text(encoding="utf-8"))
    return {int(r["step"]): r for r in d["records"] if int(r["step"]) >= 0}


def flat(rec: dict) -> dict:
    out = {}
    for k in ("arc_mm", "lateral_mm", "cath_arc_mm", "cath_lateral_mm",
              "material_mm", "cath_material_mm", "exposure_material_mm",
              "rotation_rad", "cath_rotation_rad", "goal_distance_mm",
              "curvature_1_per_mm"):
        v = rec.get(k)
        if isinstance(v, (int, float)):
            out[k] = float(v)
    for k in ("tip_pos_mm", "cath_tip_pos_mm", "tip_tangent", "cath_tip_tangent",
              "xtips_mm", "rotations_rad"):
        v = rec.get(k)
        if v is not None:
            for i, x in enumerate(np.asarray(v, float).reshape(-1)):
                out[f"{k}[{i}]"] = float(x)
    a = rec.get("action")
    if a is not None:
        for i, x in enumerate(np.asarray(a, float).reshape(-1)):
            out[f"action[{i}]"] = float(x)
    sf = rec.get("safety") or {}
    for k in ("min_surface_gap", "n_active", "n_below_tol"):
        v = sf.get(k)
        if isinstance(v, (int, float)):
            out[f"safety.{k}"] = float(v)
    fs = rec.get("free_segment") or {}
    for k in ("free_arc_mm", "free_chord_mm", "free_turn_total_deg",
              "free_max_kappa_1_per_mm"):
        v = fs.get(k)
        if isinstance(v, (int, float)):
            out[f"free.{k}"] = float(v)
    return out


def main() -> None:
    a_name, b_name = sys.argv[1], sys.argv[2]
    tol = float(sys.argv[sys.argv.index("--tol") + 1]) if "--tol" in sys.argv else 1e-9
    roots = [ROOT / a_name if (ROOT / a_name).exists() else ME / a_name,
             ROOT / b_name if (ROOT / b_name).exists() else ME / b_name]
    A, B = load(roots[0]), load(roots[1])
    common = sorted(set(A) & set(B))
    first = None
    worst = 0.0
    nfields = 0
    for s in common:
        fa, fb = flat(A[s]), flat(B[s])
        keys = sorted(set(fa) & set(fb))
        d = {k: abs(fa[k] - fb[k]) for k in keys}
        nfields += len(keys)
        mx = max(d.values()) if d else 0.0
        worst = max(worst, mx)
        if first is None and mx > tol:
            bad = {k: v for k, v in d.items() if v > tol}
            first = (s, {k: float(f"{v:.3e}") for k, v in
                         sorted(bad.items(), key=lambda kv: -kv[1])[:8]})
    print(f"A={a_name} B={b_name} common_steps={len(common)} "
          f"fields_compared={nfields}")
    print(f"  identical_until = {'end(all)' if first is None else first[0] - 1}")
    print(f"  first_divergence = {first}")
    print(f"  max_abs_diff_all = {worst:.3e}")


if __name__ == "__main__":
    main()
