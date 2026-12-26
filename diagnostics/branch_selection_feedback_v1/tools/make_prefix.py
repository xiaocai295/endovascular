"""从归档 run_nav.json 生成局部实验前缀 JSON（确定性重放）。

口径（与 V5Controller._load_prefix/_prefix_check 一致）：
- actions: {control_step: [v_w, w_w, v_c, w_c]}，取归档 records["action"]
  （runner 校验后的真实动作）；runner 自主的 roll_probe 步（mode=roll_probe）
  不进字典（重放时由 runner 确定性重现）；
- before: {control_step: {"arc_mm", "xtip_w", "tip_pos_mm"}} =
  records[step−1] 的后执行状态（该步决策前的物理状态）；
- handover_expected = records[n_prefix] 的后执行状态（第 n_prefix+1 步决策前状态）；
- n_prefix / handover_step / sha256（canonical actions 的 SHA256）。

用法：
  python tools/make_prefix.py --run-dir <归档> --n-prefix 140 --out <prefix.json>
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path


def _sha_actions(actions: dict) -> str:
    payload = json.dumps({str(k): [float(x) for x in v]
                          for k, v in actions.items()},
                         sort_keys=True, ensure_ascii=False)
    return hashlib.sha256(payload.encode()).hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--n-prefix", type=int, required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    run = Path(args.run_dir)
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in nav["records"] if r.get("step") is not None
            and int(r["step"]) >= 0]
    by_step = {int(r["step"]): r for r in recs}
    actions = {}
    before = {}
    for step in range(1, args.n_prefix + 1):
        r = by_step.get(step)
        if r is None:
            print(f"missing record step {step}", file=sys.stderr)
            return 2
        a = r.get("action")
        if a is None:
            # runner 自主步（如 roll_probe）：不进字典，由 runner 重放
            continue
        actions[str(step)] = [float(x) for x in a]
        prev = by_step.get(step - 1)
        if prev is None:
            print(f"missing record step {step-1}", file=sys.stderr)
            return 2
        before[str(step)] = {
            "arc_mm": float(prev["arc_mm"]),
            "xtip_w": float(prev["material_mm"]),
            "tip_pos_mm": [float(x) for x in prev["tip_pos_mm"]]}
    tail = by_step.get(args.n_prefix)
    if tail is None:
        print(f"missing record step {args.n_prefix}", file=sys.stderr)
        return 2
    handover_expected = {
        "arc_mm": float(tail["arc_mm"]),
        "xtip_w": float(tail["material_mm"]),
        "tip_pos_mm": [float(x) for x in tail["tip_pos_mm"]]}
    out = {
        "schema": "bsf_prefix_v1",
        "source_run": str(run),
        "source_run_stop_reason": (nav.get("summary") or {}).get("stop_reason"),
        "n_prefix": int(args.n_prefix),
        "handover_step": int(args.n_prefix) + 1,
        "actions": actions,
        "before": before,
        "handover_expected": handover_expected,
        "action_sha256": _sha_actions(actions),
    }
    out["sha256"] = _sha_actions(actions)
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    print(json.dumps({"n_prefix": args.n_prefix, "n_actions": len(actions),
                      "out": args.out, "sha256": out["sha256"]},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
