"""从真实归档运行构建“冷启动 + 历史动作前缀”实验配置。

前缀不是 checkpoint：研究进程从同一 seed 冷启动，逐步回放归档 run 的
**已验证动作**（run_nav.json 的 `action`），到达与归档一致的物理状态后
由 M1/M2 接管。每一步都带 `before` 期望值，运行期做 arc≤0.05 mm、
xtip≤0.10 mm、tip≤0.10 mm 的逐步校验。

用法：
  python tools/make_prefix.py \
    --run-dir ../unified_long_range_navigation_v1/results/final_b116_v9 \
    --steps 195 --out prefixes/b116_A_s195.json
"""
from __future__ import annotations

import argparse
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
    ap.add_argument("--steps", type=int, required=True,
                    help="回放的历史控制步数 N；接管发生在决策步 N+1")
    ap.add_argument("--out", required=True)
    ap.add_argument("--label", default="")
    args = ap.parse_args()

    run = Path(args.run_dir).resolve()
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    records = nav.get("records") or []
    rec_by_step = {int(r["step"]): r for r in records if r.get("step") is not None}
    n_max = max(rec_by_step) if rec_by_step else -1
    if int(args.steps) > n_max:
        raise SystemExit(f"prefix steps {args.steps} > 归档最后控制步 {n_max}")
    # actions.csv：before/after 物理量按控制步记录
    import csv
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
        before[str(s)] = {
            "arc_mm": _num(row.get("arc_w_before")),
            "xtip_w": _num(row.get("xtip_w_before")),
            "tip_pos_mm": [float(x) for x in tip],
            "mode": row.get("mode"),
        }

    # 接管时刻（决策步 N+1）的期望物理状态
    hs = int(args.steps) + 1
    hrow = act_by_step.get(hs)
    hrec_prev = rec_by_step.get(int(args.steps))
    if hrow is not None:
        h_exp = {"arc_mm": _num(hrow.get("arc_w_before")),
                 "xtip_w": _num(hrow.get("xtip_w_before")),
                 "tip_pos_mm": ([float(x) for x in hrec_prev["tip_pos_mm"]]
                                if hrec_prev is not None
                                and hrec_prev.get("tip_pos_mm") is not None
                                else None),
                 "mode": hrow.get("mode"),
                 "source": "actions.csv[handover].before + record[N].tip"}
    elif hrec_prev is not None:
        h_exp = {"arc_mm": hrec_prev.get("arc_mm"),
                 "xtip_w": (hrec_prev.get("xtips_mm") or [None])[0],
                 "tip_pos_mm": hrec_prev.get("tip_pos_mm"),
                 "mode": hrec_prev.get("mode"),
                 "source": "record[N] post-state"}
    else:
        raise SystemExit("无法确定接管期望状态")

    payload = {
        "schema": "branch_recovery_prefix_v1",
        "source_run": str(run),
        "source_task_sha256": (json.loads((run / "run_nav.json").read_text(
            encoding="utf-8")).get("summary") or {}).get("task_sha256"),
        "label": args.label,
        "n_prefix": int(args.steps),
        "handover_step": hs,
        "actions": actions,
        "before": before,
        "handover_expected": h_exp,
        "action_sha256": hashlib.sha256(json.dumps(
            actions, sort_keys=True).encode("utf-8")).hexdigest(),
        "policy": ("cold_start + replay archived validated actions; "
                   "controller decisions are shadowed and discarded; "
                   "handover resets decision state"),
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
