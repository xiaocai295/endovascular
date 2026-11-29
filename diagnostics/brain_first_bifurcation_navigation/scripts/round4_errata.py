"""Round 4 ERRATA：把状态记录/推进效率改成“动作真实执行后”的口径。

只读取 Round 4 已保存的 run_round4.json，不重跑物理。

输出（每个 run 目录下 errata/）：
- dual_actions_corrected.csv：一行动作一行；动作响应取该动作执行后的状态差，
  与控制器在**下一条决策**时的反馈 ds 明确分列；
- stage_boundaries_corrected.json：观察/导管推进/保持/试探的真实起止状态与增量；
- stage_boundaries_corrected.csv：同上，表格形式；
- errata.md：逐条列出与 Round 4 报告的差异。
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _load(run_dir: Path):
    data = json.loads((run_dir / "run_round4.json").read_text())
    return data["summary"], data["records"]


def _state(r):
    return {
        "step": int(r["step"]),
        "arc_w": float(r["arc_mm"]),
        "arc_c": float(r["cath_arc_mm"]),
        "xtip_w": float(r["material_mm"]),
        "xtip_c": float(r["cath_material_mm"]),
        "exposure": None if r.get("exposure_material_mm") is None
        else float(r["exposure_material_mm"]),
        "exposure_arc": r.get("exposure_arc_mm"),
        "spatial": r.get("tip_spatial_distance_mm"),
        "tip_angle": r.get("tip_angle_vs_path_deg"),
        "gap": (r.get("safety") or {}).get("min_surface_gap"),
        "capsule": r.get("capsule"),
    }


def _action_table(records):
    rows = []
    prev = records[0] if records and records[0]["step"] == -1 else None
    for r in records:
        if r["step"] < 0:
            continue
        before = prev if prev is not None else r
        a = r.get("action") or [None, None, None, None]
        ds_decision = r.get("ds_mm")            # 上一条动作的响应（决策时反馈）
        dmat = float(r["material_mm"]) - float(before["material_mm"])
        row = {
            "step": int(r["step"]),
            "mode": r["mode"],
            "stage_dual": (r.get("controller") or {}).get("stage_dual"),
            "iv_index": (r.get("controller") or {}).get("intervention_index"),
            "v_w_cmd": a[0], "w_w_cmd": a[1], "v_c_cmd": a[2], "w_c_cmd": a[3],
            "xtip_w_before": float(before["material_mm"]),
            "xtip_w_after": float(r["material_mm"]),
            "d_xtip_w": dmat,
            "xtip_c_before": float(before["cath_material_mm"]),
            "xtip_c_after": float(r["cath_material_mm"]),
            "d_xtip_c": float(r["cath_material_mm"]) - float(before["cath_material_mm"]),
            "arc_w_before": float(before["arc_mm"]),
            "arc_w_after": float(r["arc_mm"]),
            "response_ds_w": float(r["arc_mm"]) - float(before["arc_mm"]),
            "arc_c_before": float(before["cath_arc_mm"]),
            "arc_c_after": float(r["cath_arc_mm"]),
            "response_ds_c": float(r["cath_arc_mm"]) - float(before["cath_arc_mm"]),
            "exposure_before": before.get("exposure_material_mm"),
            "exposure_after": r.get("exposure_material_mm"),
            "spatial_after": r.get("tip_spatial_distance_mm"),
            "tip_angle_after": r.get("tip_angle_vs_path_deg"),
            "decision_ds_w_reported": ds_decision,
            "action_efficiency_w": (float(r["arc_mm"]) - float(before["arc_mm"])) / dmat
            if abs(dmat) > 1e-12 else None,
        }
        rows.append(row)
        prev = r
    return rows


def _stage_boundaries(records):
    """按实际动作 mode 划分阶段；阶段终点用该阶段最后一条动作执行后的状态。"""
    # 动作阶段序列（只针对干预）
    stages = ["dual_observe", "dual_cath_follow", "dual_hold", "dual_trial"]
    idx = {}
    for name in stages:
        steps = [int(r["step"]) for r in records if r["mode"] == name]
        if steps:
            idx[name] = steps
    out = []
    order = [s for s in stages if s in idx]
    for name in order:
        steps = idx[name]
        first, last = steps[0], steps[-1]
        # 起点 = 该阶段第一条动作执行前的状态 = 上一条记录
        before = None
        for r in records:
            if int(r["step"]) == first - 1:
                before = r
                break
        after = None
        for r in records:
            if int(r["step"]) == last:
                after = r
                break
        if before is None or after is None:
            continue
        b, a = _state(before), _state(after)
        d_arc_w = a["arc_w"] - b["arc_w"]
        d_arc_c = a["arc_c"] - b["arc_c"]
        d_xw = a["xtip_w"] - b["xtip_w"]
        d_xc = a["xtip_c"] - b["xtip_c"]
        out.append({
            "stage": name,
            "action_steps": [int(first), int(last)],
            "n_actions": int(len(steps)),
            "start_state": b, "end_state": a,
            "d_arc_w_mm": d_arc_w, "d_arc_c_mm": d_arc_c,
            "d_xtip_w_mm": d_xw, "d_xtip_c_mm": d_xc,
            "wire_efficiency": (d_arc_w / d_xw) if abs(d_xw) > 1e-12 else None,
        })
    return out


def main(run_dir: Path):
    summary, records = _load(run_dir)
    outdir = run_dir / "errata"
    outdir.mkdir(exist_ok=True)
    rows = _action_table(records)
    with open(outdir / "dual_actions_corrected.csv", "w", newline="",
              encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    stages = _stage_boundaries(records)
    (outdir / "stage_boundaries_corrected.json").write_text(
        json.dumps({"run_dir": str(run_dir), "stages": stages,
                    "env_actions": int(summary.get("n_env_steps")),
                    "substeps": int(summary.get("n_substeps"))},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    with open(outdir / "stage_boundaries_corrected.csv", "w", newline="",
              encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["stage", "first_step", "last_step", "n_actions",
                    "arc_w_start", "arc_w_end", "d_arc_w_mm",
                    "arc_c_start", "arc_c_end", "d_arc_c_mm",
                    "xtip_w_start", "xtip_w_end", "d_xtip_w_mm",
                    "xtip_c_start", "xtip_c_end", "d_xtip_c_mm",
                    "wire_efficiency"])
        for s in stages:
            w.writerow([s["stage"], s["action_steps"][0], s["action_steps"][1],
                        s["n_actions"],
                        s["start_state"]["arc_w"], s["end_state"]["arc_w"],
                        s["d_arc_w_mm"],
                        s["start_state"]["arc_c"], s["end_state"]["arc_c"],
                        s["d_arc_c_mm"],
                        s["start_state"]["xtip_w"], s["end_state"]["xtip_w"],
                        s["d_xtip_w_mm"],
                        s["start_state"]["xtip_c"], s["end_state"]["xtip_c"],
                        s["d_xtip_c_mm"], s["wire_efficiency"]])
    # 最后一条动作的实际执行量
    last = records[-1]
    prev = records[-2]
    last_action = {
        "step": int(last["step"]),
        "n_env_actions": int(summary.get("n_env_steps")),
        "n_substeps": int(summary.get("n_substeps")),
        "last_action_substeps": int(summary.get("n_substeps")) % 44,
        "last_action_material_mm": float(last["material_mm"]) - float(prev["material_mm"]),
        "last_action_response_arc_mm": float(last["arc_mm"]) - float(prev["arc_mm"]),
        "note": "该动作只执行了安全锁存前的部分子步；不能当作完整 44 子步动作",
    }
    (outdir / "last_action.json").write_text(
        json.dumps(last_action, ensure_ascii=False, indent=1), encoding="utf-8")
    return rows, stages, last_action


if __name__ == "__main__":
    for name in sys.argv[1:] or ["round4_dual_support_run1_unbudgeted_roll",
                                 "round4_dual_support"]:
        d = ROOT / "results" / name
        if not d.exists():
            print(f"skip {d}")
            continue
        rows, stages, last = main(d)
        print(f"== {name}: actions={len(rows)}")
        for s in stages:
            print(f"  {s['stage']}: steps {s['action_steps']} "
                  f"dArcW={s['d_arc_w_mm']:+.5f} dArcC={s['d_arc_c_mm']:+.5f} "
                  f"dMatW={s['d_xtip_w_mm']:+.5f} dMatC={s['d_xtip_c_mm']:+.5f} "
                  f"effW={s['wire_efficiency']}")
        print(f"  last action: {json.dumps(last, ensure_ascii=False)}")
