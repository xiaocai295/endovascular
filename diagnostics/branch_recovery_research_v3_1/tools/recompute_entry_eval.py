"""用 V3 评价器复算已有运行（原始产物不覆盖）。

输出独立文件 `entry_eval_v3.json`，保留原 `entry_eval.json` 不变。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parent
ROOT = RESEARCH.parents[1]
for _p in (RESEARCH, ROOT / "diagnostics/unified_long_range_navigation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import entry_eval_research as EE  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    run = Path(args.run_dir).resolve()
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in nav.get("records") or []
            if int(r.get("step", -1)) >= 0]
    task = json.loads((run / "task_used.json").read_text(encoding="utf-8"))
    junctions = [(j["name"], float(j["arc_on_reference_mm"]))
                 for j in task.get("junctions") or []]
    rows = [json.loads(line) for line in
            (run / "entry_states.jsonl").read_text(
                encoding="utf-8").splitlines() if line.strip()]
    ev = EE.evaluate_entry_log(
        rows, junctions, enter_depth_mm=0.5, enter_steps=3,
        exit_depth_mm=0.4, deep_depth_mm=2.0, records=recs)
    dest = Path(args.out) if args.out else run / "entry_eval_v3.json"
    dest.write_text(json.dumps(ev, ensure_ascii=False, indent=1),
                    encoding="utf-8")
    summary = {}
    for name, r in (ev.get("junctions") or {}).items():
        summary[name] = {
            "entry_class": r.get("entry_class"),
            "certified_at_record_step": r.get("certified_at_record_step"),
            "reenter_record_step": (r.get("events") or {}).get(
                "reenter_record_step"),
            "exit_confirmed_record_step": (r.get("events") or {}).get(
                "exit_confirmed_record_step"),
            "sustained_progress": r.get("sustained_progress"),
        }
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
