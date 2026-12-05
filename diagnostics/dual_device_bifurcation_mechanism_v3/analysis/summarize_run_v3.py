"""run 结果摘要（供报告引用；只读 run 目录，不改任何产物）。

用法：python analysis/summarize_run_v3.py runs/A_wrong_exit_b137 [runs/B_full_b137 ...]
输出：<run>/summary_v3.json + 屏幕摘要
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V3 = HERE.parent


def load(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def summarize(run: Path) -> dict:
    d = load(run / "run_nav.json", {}) or {}
    s = d.get("summary") or {}
    recs = d.get("records") or []
    out = {"run": run.name, "stop_reason": s.get("stop_reason"),
           "n_env_steps": s.get("n_env_steps"), "n_substeps": s.get("n_substeps"),
           "max_arc_mm": s.get("max_arc_mm"),
           "final_goal_distance_mm": s.get("final_goal_distance_mm"),
           "min_surface_gap_all_substeps_mm": s.get(
               "min_surface_gap_all_substeps_mm"),
           "n_substeps_below_minus_tol": s.get("n_substeps_below_minus_tol"),
           "n_refinement_failed_substeps": s.get("n_refinement_failed_substeps"),
           "arrived": s.get("arrived")}
    vf = load(run / "versions_final_v3.json", {}) or {}
    co = load(run / "control_ownership_final.json", {}) or {}
    ep = load(run / "tal_episodes.json", {}) or {}
    ho = load(run / "handoff_state.json", {}) or {}
    out.update({
        "legacy_calls_final": vf.get("legacy_calls_final") or co.get("legacy_calls_final"),
        "legacy_effective_total": co.get("legacy_effective_total"),
        "owner_counts_final": vf.get("owner_counts_final") or co.get("owner_counts_final"),
        "junction_progress_final": vf.get("junction_progress_final")
        or co.get("junction_progress_final"),
        "episodes": ep.get("episodes"),
        "done": ep.get("done"),
        "handoff": ho.get("handoff") or ep.get("handoff"),
        "tal_cfg": ep.get("tal_cfg"),
    })
    # 分叉真实通过（按 monitor 进度 + tal done）
    if recs:
        arcs = np.array([r["arc_mm"] for r in recs], float)
        out["arc_final"] = float(arcs[-1])
        out["steps"] = int(recs[-1]["step"])
        modes = {}
        for r in recs:
            m = str(r.get("mode"))
            modes[m] = modes.get(m, 0) + 1
        out["mode_counts"] = dict(sorted(modes.items(), key=lambda kv: -kv[1])[:14])
        out["n_tal_steps"] = sum(v for k, v in modes.items() if k.startswith("tal["))
        out["n_replay_steps"] = modes.get("replay_prefix", 0)
        # 关键事件时间线
        key = [r for r in recs if str(r.get("mode")).startswith("tal[")
               or r.get("mode") in ("tal_restore", "stopped_tal_failed")]
        if key:
            out["tal_timeline"] = [(r["step"], r["mode"], round(r["arc_mm"], 3))
                                   for r in key[:80]]
    return out


def main():
    for arg in sys.argv[1:]:
        run = Path(arg)
        r = summarize(run)
        (run / "summary_v3.json").write_text(
            json.dumps(r, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"=== {r['run']} ===")
        for k in ("stop_reason", "steps", "n_substeps", "arc_final", "max_arc_mm",
                  "final_goal_distance_mm", "min_surface_gap_all_substeps_mm",
                  "n_substeps_below_minus_tol", "arrived", "legacy_effective_total",
                  "junction_progress_final", "n_tal_steps", "n_replay_steps"):
            print(f"  {k}: {r.get(k)}")
        print(f"  owners: {r.get('owner_counts_final')}")
        print(f"  episodes: {json.dumps(r.get('episodes'), ensure_ascii=False)[:600]}")
        print(f"  handoff: {json.dumps(r.get('handoff'), ensure_ascii=False)[:400]}")


if __name__ == "__main__":
    main()
