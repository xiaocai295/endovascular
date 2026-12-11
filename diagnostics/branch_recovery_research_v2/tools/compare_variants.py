"""比较同一路径下 M2-R / flip / geometry / support 四组实验。"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

VARIANTS = ("M2R", "M2R_FLIP", "M2R_GEOMETRY", "M2R_SUPPORT")


def _j(p: Path):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return {}


def _crit(a, key):
    return ((a.get("criteria") or {}).get(key) or {})


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="results")
    ap.add_argument("--out-json", default="results/compare_variants.json")
    ap.add_argument("--out-csv", default="results/variant_summary.csv")
    args = ap.parse_args()
    root = Path(args.root).resolve()
    out = {"schema": "branch_recovery_variants_v1", "paths": {}}
    rows = []
    for path in ("b116", "b22"):
        base = None
        path_out = {}
        for v in VARIANTS:
            run = root / f"v2_{path}_{v}"
            a = _j(run / "analysis.json")
            c = a.get("criteria") or {}
            e1 = _crit(a, "1_target_first_entry")
            e2 = _crit(a, "2_competitor_topology_exit")
            e3 = _crit(a, "3_effective_push_recovery")
            e4 = _crit(a, "4_target_reentry")
            e6 = _crit(a, "6_full_target_arrival")
            e7 = _crit(a, "7_safety_recovery_cost")
            init = a.get("initial_state") or {}
            if base is None:
                base = init
            arc_delta = None
            tip_delta = None
            try:
                arc_delta = abs(float(init["arc_mm"]) - float(base["arc_mm"]))
            except Exception:
                pass
            try:
                tip_delta = sum((float(x) - float(y)) ** 2 for x, y in zip(
                    init["tip_pos_mm"], base["tip_pos_mm"])) ** 0.5
            except Exception:
                pass
            rec = {
                "variant": v,
                "mode": a.get("mode"),
                "variant_manifest": a.get("variant"),
                "stop_reason": (a.get("status") or {}).get("stop_reason"),
                "target_class": (e1 or {}).get("class"),
                "competitor_last": e2.get("last_competitor_record_step"),
                "exit": e2.get("exit_confirmed_record_step"),
                "resume": e3.get("record_step"),
                "reenter": e4.get("record_step"),
                "reentry_after_last": e4.get("after_last_competitor"),
                "arrived": e6.get("arrived"),
                "goal_distance_mm": e6.get("goal_distance_mm"),
                "arc_gain_mm": e6.get("experiment_arc_gain_mm"),
                "min_gap_mm": e7.get("min_surface_gap_all_substeps_mm"),
                "below_tol": e7.get("n_substeps_below_minus_tol"),
                "wire_retract_mm": e7.get("wire_retract_mm"),
                "roll_rad": e7.get("roll_rad"),
                "init_arc_delta_vs_first": arc_delta,
                "init_tip_delta_vs_first": tip_delta,
            }
            path_out[v] = rec
            rows.append({"path": path, **rec})
        reentered = [v for v in VARIANTS
                     if path_out[v].get("reenter") is not None]
        path_out["_summary"] = {
            "reentered_variants": reentered,
            "any_reentry": bool(reentered),
            "initial_state_consistent": all(
                (path_out[v].get("init_arc_delta_vs_first") or 0) <= 0.05
                and (path_out[v].get("init_tip_delta_vs_first") or 0) <= 0.10
                for v in VARIANTS),
        }
        out["paths"][path] = path_out
    Path(args.out_json).write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    dest = Path(args.out_csv)
    with open(dest, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()) if rows else ["path"])
        w.writeheader()
        for r in rows:
            w.writerow(r)
    print(json.dumps(out, ensure_ascii=False)[:5000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
