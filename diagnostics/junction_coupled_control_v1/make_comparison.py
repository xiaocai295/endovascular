"""把本轮所有 run 的真实记录汇总为 EXPERIMENT_COMPARISON.json。

明确区分四类证据：
- local_initialization：本轮**未使用**（没有通过写 DOF 构造近 J1 状态）；
- full_prefix_replay：E1/E2/E3E4 —— 从合法入口冷启动、由未修改的 MPController
  逐步驱动到 step 123，再切换脚本动作（前缀逐位可复现，见 prefix 对照）；
- offline_replay：仅用于控制层回归（tests/），不作为物理成功证据；
- real_closed_loop：G2 —— 从 step 0 起由 JXController 闭环控制，冻结物理。
"""
from __future__ import annotations

import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
RUNS = HERE / "runs"


def load(name):
    d = RUNS / name
    out = {"name": name, "dir": str(d)}
    for fn, key in (("jx_summary.json", "summary"), ("run_nav.json", "nav"),
                    ("jx_meta.json", "jx_meta"), ("preflight.json", "preflight"),
                    ("run_meta.json", "run_meta")):
        p = d / fn
        out[key] = json.loads(p.read_text()) if p.exists() else None
    return out


def main():
    ana = {}
    p = HERE / "analysis_jx.json"
    if p.exists():
        ana = json.loads(p.read_text())
    runs = [load(n) for n in ("e1_coupling", "e2_support", "e3e4_entry_recovery",
                              "g2_controller")]
    res = {}
    for r in runs:
        if r["nav"] is None and r["summary"] is None:
            continue
        s = r["summary"] or {}
        nav = (r["nav"] or {}).get("summary", {})
        mode = "real_closed_loop" if (r["jx_meta"] or {}).get("jx_mode") == "controller" \
            else "full_prefix_replay"
        res[r["name"]] = {
            "evidence_class": mode,
            "protocol": (r["jx_meta"] or {}).get("protocol"),
            "prefix_steps": (r["jx_meta"] or {}).get("prefix_steps"),
            "stop_reason": s.get("stop_reason") or nav.get("stop_reason"),
            "n_env_steps": s.get("n_env_steps") or nav.get("n_env_steps"),
            "n_substeps": s.get("n_substeps") or nav.get("n_substeps"),
            "safety": (ana.get(r["name"], {}) or {}).get("safety") or {
                "min_gap_mm": nav.get("min_surface_gap_all_substeps_mm"),
                "n_below_tol": nav.get("n_substeps_below_minus_tol"),
                "n_refined_failed": nav.get("n_refinement_failed_substeps")},
            "phases": (ana.get(r["name"], {}) or {}).get("phases") or s.get("phases"),
            "g2": s.get("g2"),
            "align_events": s.get("align_events"),
            "calib": s.get("calib_summary"),
            "jr_events": s.get("jr_events"),
            "roll_steps_used": s.get("roll_steps_used"),
            "final": s.get("final"),
            "wall_s": (nav.get("timing") or {}).get("run_s"),
            "resources": nav.get("resources"),
        }
    out = {
        "schema": "junction_coupled_control_v1/experiment_comparison",
        "git_head": "6e2221c763c1bc5bc350d57c17eed1e041dddb34",
        "frozen_baseline": {
            "v5_branch_131": "见 baseline_verification.json",
            "C_branch_75": "见 baseline_verification.json",
            "note": "两条历史成功基线在本轮开始前已用原始记录复核（181848 面、0 子步低于容差）",
        },
        "evidence_classes": {
            "local_initialization": "未使用（未写 DOF / 未读取历史 DOF 快照）",
            "full_prefix_replay": "E1/E2/E3E4：未修改 MPController 驱动 0..123，前缀与 A2 逐位一致",
            "offline_replay": "仅 tests/test_offline.py 的控制层回归，不作为物理证据",
            "real_closed_loop": "G2：JXController 从 step 0 闭环控制，冻结物理",
        },
        "runs": res,
    }
    (HERE / "EXPERIMENT_COMPARISON.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    for k, v in res.items():
        print(f"{k}: class={v['evidence_class']} stop={v['stop_reason']} "
              f"steps={v['n_env_steps']} safety={v['safety']}")


if __name__ == "__main__":
    main()
