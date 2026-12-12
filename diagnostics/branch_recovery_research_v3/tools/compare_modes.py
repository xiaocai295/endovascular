"""同初始状态下的 M1 vs M2 局部对照（只读 analysis.json / run_nav.json）。

用法：
  python tools/compare_modes.py --label b116_A \
    --m1 results/m1_b116_A_s195 --m2 results/m2_b116_A_s195 \
    --out results/compare_b116_A.json

判定（任务 §8）：
- 初始状态必须一致：arc 差 ≤0.05 mm、tip 差 ≤0.10 mm，否则对照无效；
- 分别报告七项指标，不用“退出竞争支”或“单次试探成功”替代目标支恢复；
- M2 只有在“重进入目标支”或“持续目标支推进”上可重复优于 M1 才算改进；
- 两者相同或 M2 更差时，结论为 M1 足够或 M2 无增益。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def _load(p: Path) -> dict:
    return json.loads(p.read_text(encoding="utf-8"))


def _fn(analysis: dict, key: str):
    return ((analysis.get("criteria") or {}).get(key) or {})


def _init_delta(a: dict, b: dict):
    ia = a.get("initial_state") or {}
    ib = b.get("initial_state") or {}
    da = None
    dtip = None
    try:
        da = abs(float(ia["arc_mm"]) - float(ib["arc_mm"]))
    except Exception:
        pass
    try:
        ta = ia.get("tip_pos_mm")
        tb = ib.get("tip_pos_mm")
        if ta is not None and tb is not None:
            dtip = sum((float(x) - float(y)) ** 2
                       for x, y in zip(ta, tb)) ** 0.5
    except Exception:
        pass
    return da, dtip


def _first_divergence(a: dict, b: dict):
    ra = (a.get("initial_state") or {}).get("step")
    rb = (b.get("initial_state") or {}).get("step")
    if ra is None or rb is None or int(ra) != int(rb):
        return None
    # 只在 analysis 里保存了首条实验记录；完整逐动作对照需读 actions.csv
    return {"same_initial_step": int(ra)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", required=True)
    ap.add_argument("--m1", required=True)
    ap.add_argument("--m2", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    d1 = Path(args.m1)
    d2 = Path(args.m2)
    a1 = _load(d1 / "analysis.json")
    a2 = _load(d2 / "analysis.json")
    da, dtip = _init_delta(a1, a2)
    valid = (da is not None and da <= 0.05
             and dtip is not None and dtip <= 0.10)

    keys = ["1_target_first_entry", "2_competitor_topology_exit",
            "3_effective_push_recovery", "4_target_reentry",
            "5_continued_push", "6_full_target_arrival",
            "7_safety_recovery_cost"]
    rows = {}
    for k in keys:
        rows[k] = {"m1": _fn(a1, k), "m2": _fn(a2, k)}

    def _score(a):
        c = a.get("criteria") or {}
        re = (c.get("4_target_reentry") or {}).get("record_step")
        ar = (c.get("6_full_target_arrival") or {}).get("arrived")
        ex = (c.get("2_competitor_topology_exit") or {}).get(
            "exit_confirmed_record_step")
        return {"exit": ex is not None, "reentry": re is not None,
                "arrived": bool(ar)}

    s1, s2 = _score(a1), _score(a2)
    if not valid:
        verdict = "INVALID_INITIAL_STATE_MISMATCH"
    elif s2["arrived"] and not s1["arrived"]:
        verdict = "M2_IMPROVED_ARRIVAL"
    elif s2["reentry"] and not s1["reentry"]:
        verdict = "M2_IMPROVED_REENTRY"
    elif s1["reentry"] and not s2["reentry"]:
        verdict = "M2_WORSE"
    elif s1 == s2:
        verdict = "NO_DIFFERENCE"
    else:
        verdict = "MIXED"

    out = {
        "schema": "branch_recovery_mode_compare_v1",
        "label": args.label,
        "initial_state": {"arc_delta_mm": da, "tip_delta_mm": dtip,
                          "valid": valid},
        "first_divergence": _first_divergence(a1, a2),
        "m1_scores": s1, "m2_scores": s2,
        "criteria": rows,
        "verdict": verdict,
        "note": ("重进入/持续推进必须晚于最后一次竞争支；退出竞争支本身"
                 "不等于目标支恢复；单次试探成功不认证恢复"),
    }
    dest = Path(args.out)
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1),
                    encoding="utf-8")
    print(json.dumps(out, ensure_ascii=False)[:4000])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
