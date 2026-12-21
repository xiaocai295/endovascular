#!/usr/bin/env python3
"""R1 结果分析：读取 run_nav.json，提取最终状态 + 各任务原预算下的中间成绩。

中间成绩：在 records 中取 step <= 原预算 的最大记录，报 arc_mm / 最近支 / goal_distance /
phase / mode。最终状态取 summary。
只读，不启动/停止任何实验。
"""
import json
from pathlib import Path

R1 = Path("/data1/wangtao/lerobot_training/endovascular/"
          "diagnostics/branch_recovery_research_r1")
RES = R1 / "results"

# tag -> 原任务 JSON 预算（步数）
ORIG_BUDGET = {
    "r1c_b22_nopfx_c1": 375,
    "r1d_b137_nopfx_c1": 457,
    "r1e_b116_nopfx_c1": 425,
}


def _json(p, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _rec_at(records, step_limit):
    """取 step <= step_limit 的最大 step 记录（step 可能为 -1/0 初始）。"""
    best = None
    for r in records:
        s = r.get("step")
        if s is None:
            continue
        try:
            s = int(s)
        except (TypeError, ValueError):
            continue
        if s <= step_limit and (best is None or s > int(best.get("step") or -99)):
            best = r
    return best


def main():
    for tag in ["r1c_b22_nopfx_c1", "r1d_b137_nopfx_c1", "r1e_b116_nopfx_c1"]:
        d = RES / tag
        nav = _json(d / "run_nav.json", {})
        if not isinstance(nav, dict) or "summary" not in nav:
            print(f"=== {tag}: 尚未完成（无 run_nav.json summary）===")
            continue
        s = nav["summary"]
        records = nav.get("records", [])
        print(f"=== {tag} ===")
        print(f"  task_id={s.get('task_id')} "
              f"final: arrived={s.get('arrived')} "
              f"stop={s.get('stop_reason')} steps={s.get('n_control_steps')}")
        print(f"  final_arc_mm={s.get('final_arc_mm')} "
              f"final_goal_dist_mm={s.get('final_goal_distance_mm')}")
        fb = s.get("final_branch") or {}
        print(f"  final_nearest={fb.get('nearest')} margin_mm={fb.get('margin_mm')}")
        ob = ORIG_BUDGET[tag]
        r = _rec_at(records, ob)
        if r is not None:
            print(f"  @原预算{ob}步: step={r.get('step')} phase={r.get('phase')} "
                  f"mode={r.get('mode')} arc_mm={r.get('arc_mm')} "
                  f"branch={r.get('branch')} "
                  f"goal_dist_mm={r.get('goal_distance_mm')}")
        else:
            print(f"  @原预算{ob}步: 无记录")
        # 关键哈希
        print(f"  policy_hash={s.get('policy_hash')} "
              f"physical={ (s.get('research_fingerprints') or {}).get('physical_config_hash') }")
        print()


if __name__ == "__main__":
    main()
