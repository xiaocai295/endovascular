"""从真实归档运行构建“冷启动 + 历史动作前缀”（V4 版）。

与 v3.1 的差异：
- 前缀 manifest 显式区分**动作执行前**的接管观测与**动作执行后**的物理记录；
  `check_consistency_v4.py` 分别校验，避免一步错位；
- 保留 `handover_expected`（= pre_action）以兼容旧工具；
- 记录构建时的源码/任务指纹，便于策略审计。

用法：
  python tools/make_prefix_v4.py --run-dir <归档运行> --steps 188 \
      --out prefixes/b137_s188.json --label b137_before_first_divergence
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path


def _sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _num(x):
    if x is None or x == "":
        return None
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--steps", type=int, required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="")
    args = ap.parse_args()
    run = Path(args.run_dir).resolve()
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    records = nav.get("records") or []
    rec_by_step = {int(r["step"]): r for r in records
                   if r.get("step") is not None}
    n_max = max(rec_by_step) if rec_by_step else -1
    if int(args.steps) > n_max:
        raise SystemExit(f"prefix steps {args.steps} > 归档最后控制步 {n_max}")
    rows = list(csv.DictReader(open(run / "actions.csv", encoding="utf-8")))
    act_by_step = {int(float(r["step"])): r for r in rows}

    actions = {}
    before = {}
    for s in range(1, int(args.steps) + 1):
        rec = rec_by_step.get(s)
        if rec is None or rec.get("action") is None:
            raise SystemExit(f"归档缺少控制步 {s} 的已验证动作")
        actions[str(s)] = [float(x) for x in rec["action"]]
        row = act_by_step.get(s)
        if row is None:
            raise SystemExit(f"actions.csv 缺少控制步 {s}")
        prev = rec_by_step.get(s - 1)
        tip = (rec.get("tip_pos_mm") if prev is None
               else prev.get("tip_pos_mm"))
        if tip is None:
            raise SystemExit(f"无法确定控制步 {s} 的期望尖端位置")
        before[str(s)] = {"arc_mm": _num(row.get("arc_w_before")),
                          "xtip_w": _num(row.get("xtip_w_before")),
                          "tip_pos_mm": [float(x) for x in tip],
                          "mode": row.get("mode")}

    hs = int(args.steps) + 1
    prev = rec_by_step.get(int(args.steps))
    post = rec_by_step.get(hs)
    hrow = act_by_step.get(hs)
    if prev is None:
        raise SystemExit("归档缺少接管前一步记录")
    pre_action = {
        "arc_mm": (_num(hrow.get("arc_w_before")) if hrow is not None
                   else prev.get("arc_mm")),
        "xtip_w": (_num(hrow.get("xtip_w_before")) if hrow is not None
                   else _num((prev.get("xtips_mm") or [None])[0])),
        "tip_pos_mm": ([float(x) for x in prev["tip_pos_mm"]]
                       if prev.get("tip_pos_mm") is not None else None),
        "source": ("actions.csv[handover].before + record[handover-1].tip"),
    }
    post_action = (None if post is None else {
        "arc_mm": _num(post.get("arc_mm")),
        "xtip_w": _num((post.get("xtips_mm") or [None])[0]),
        "tip_pos_mm": ([float(x) for x in post["tip_pos_mm"]]
                       if post.get("tip_pos_mm") is not None else None),
        "source": "record[handover] post-state",
    })
    payload = {
        "schema": "branch_recovery_prefix_v2",
        "source_run": str(run),
        "source_task_sha256": (nav.get("summary") or {}).get("task_sha256"),
        "source_policy_hash": (nav.get("summary") or {}).get("policy_hash"),
        "label": args.label,
        "n_prefix": int(args.steps),
        "handover_step": hs,
        "actions": actions,
        "before": before,
        "handover_expected": pre_action,
        "handover": {"step": hs, "pre_action": pre_action,
                     "post_action": post_action},
        "action_sha256": hashlib.sha256(json.dumps(
            actions, sort_keys=True).encode("utf-8")).hexdigest(),
        "policy": ("cold_start + replay archived validated actions; "
                   "controller decisions are shadowed and discarded; "
                   "handover resets decision state but not physical state"),
        "tolerances": {"arc_mm": 0.05, "xtip_mm": 0.10, "tip_mm": 0.10},
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    payload["sha256"] = _sha(out)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(json.dumps({"out": str(out), "n_prefix": payload["n_prefix"],
                      "handover_step": hs,
                      "action_sha256": payload["action_sha256"]},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
