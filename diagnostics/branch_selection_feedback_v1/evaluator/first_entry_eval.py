"""独立评价器：逐分岔首次事件表 + 归档交叉核对（只读，不参与控制）。

口径（protocol.md §3 冻结）：
- 每个分岔只计一次「首次接近」；首次结局互斥分类：
  strict_target / strict_competitor / timeout_without_selection /
  safety_stop / evidence_insufficient；
- 仅穿越证据（深度越限但监测器未确认）单列，不冒充持续进入；
- 后续纠正（退出/再入/恢复）分列，不抹掉先前误入；
- 同一步事件冲突时记录冲突并用独立几何复核（branch_entry 几何 + BranchSet）；
- 归档交叉核对：actions.csv ↔ run_nav records、entry_states 对齐、
  safety_trace 行数、task_used 一致性、timing 与 wall、缺失一律标记，
  不伪造历史。
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_NEW = _HERE.parent
_ENDO = _HERE.parents[2]
_MP = _ENDO / "diagnostics/multi_path_long_range_validation_v1"
_CAND = _ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
_UNI = _ENDO / "diagnostics/unified_long_range_navigation_v1"
for _p in (_MP, _CAND, _UNI):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from entry_eval import align_control_steps  # noqa: E402
from branch_entry import build_junction_geoms  # noqa: E402
from reference_path import BranchSet  # noqa: E402

SCHEMA = "bsf_first_entry_eval_v1"

OUTCOMES = ("strict_target", "strict_competitor", "timeout_without_selection",
            "safety_stop", "evidence_insufficient")

ENTER_DEPTH_MM = 0.50
ENTER_FRAMES = 3
EXIT_DEPTH_MM = 0.40
PASS_ARC_MM = 3.5
LEAD_MM = 0.05


def _finite(x):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if np.isfinite(v) else None


def load_records(run: Path):
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in nav.get("records") or [] if r.get("step") is not None
            and int(r["step"]) >= 0]
    return nav, recs


def load_entry_rows(run: Path):
    rows = []
    p = run / "entry_states.jsonl"
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                rows.append(json.loads(line))
            except Exception:
                pass
    return rows


def load_v4_events(run: Path):
    out = []
    p = run / "v4_events.jsonl"
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def _consec_enter(rows, key_state, need: int):
    """rows 已按监测器内部 step 排序；返回首个满足连续 need 帧状态的索引。"""
    cnt = 0
    first_i = None
    for i, o in enumerate(rows):
        if str(o.get("state")) == key_state:
            cnt += 1
            if first_i is None:
                first_i = i
            if cnt >= need:
                return first_i
        else:
            cnt = 0
            first_i = None
    return None


def first_approach(rows, arc_mm, recs_by_step, stop_reason, safety_stopped,
                   arrived):
    """确定首次接近段与首次结局（互斥）。

    结束条件（首个命中者）：连续 enter_frames 帧 entered_target /
    entered_competitor；s_w ≥ arc+PASS_ARC 未选入；运行终止；
    监测观测终止。返回 dict。
    """
    out = {"outcome": None, "first_approach_row_i0": 0,
           "end_row_i": None, "end_reason": None, "warnings": [],
           "crossing_only": None, "conflicts": []}
    if not rows:
        out.update({"outcome": "evidence_insufficient", "end_reason": "no_observation"})
        return out
    i_t = _consec_enter(rows, "entered_target", ENTER_FRAMES)
    i_c = _consec_enter(rows, "entered_competitor", ENTER_FRAMES)
    # 逐行推进：每行检查冲突与结束条件
    end = None
    for i, o in enumerate(rows):
        s_w = _finite(o.get("s_w"))
        st = str(o.get("state"))
        # 同一步冲突：状态与几何/深度证据不一致
        if st == "entered_competitor" and bool(o.get("target_inside")) \
                and _finite(o.get("depth_target_mm")) is not None \
                and float(o["depth_target_mm"]) >= ENTER_DEPTH_MM:
            out["conflicts"].append({"row": i, "step": o.get("step"),
                                     "kind": "competitor_state_vs_target_geometry"})
        if i_t is not None and i >= i_t:
            end = ("strict_target", i, "entered_target_x3")
            break
        if i_c is not None and i >= i_c:
            end = ("strict_competitor", i, "entered_competitor_x3")
            break
        if s_w is not None and float(s_w) >= float(arc_mm) + PASS_ARC_MM:
            end = ("timeout_without_selection", i, "arc_passed_without_selection")
            break
    if end is not None:
        out["outcome"], out["end_row_i"], out["end_reason"] = end
    else:
        last = rows[-1]
        if safety_stopped:
            out.update({"outcome": "safety_stop", "end_row_i": len(rows) - 1,
                        "end_reason": "safety_stopped"})
        elif stop_reason in ("goal_reached", "max_nav_steps", "wall_budget") \
                or arrived:
            out.update({"outcome": "timeout_without_selection",
                        "end_row_i": len(rows) - 1,
                        "end_reason": f"run_end:{stop_reason}"})
        elif last.get("aligned_record_step") is None and \
                last.get("alignment_valid") is not True:
            out.update({"outcome": "evidence_insufficient",
                        "end_row_i": len(rows) - 1,
                        "end_reason": "alignment_invalid"})
        else:
            out.update({"outcome": "timeout_without_selection",
                        "end_row_i": len(rows) - 1,
                        "end_reason": f"obs_end:{stop_reason}"})
    return out


def crossing_evidence(rows, arc_mm, recs_by_step, target):
    """仅穿越证据：目标深度 ≥2.0 且同帧领先竞争支 ≥lead 且越过弧长 ≥1.0 且
    当步拓扑归属目标支（监测器未确认进入时）。"""
    best = None
    for i, o in enumerate(rows):
        dep = _finite(o.get("depth_target_mm"))
        dT = _finite(o.get("d_target_mm"))
        if dep is None or dT is None or float(dep) < 2.0:
            continue
        comps = o.get("competitors") or {}
        ds = [_finite(v.get("d_mm")) for v in comps.values()]
        ds = [d for d in ds if d is not None]
        if not ds or float(dT) > min(ds) - LEAD_MM:
            continue
        s_w = _finite(o.get("s_w"))
        if s_w is None or float(s_w) < float(arc_mm) + 1.0:
            continue
        rs = o.get("aligned_record_step")
        near = None
        if rs is not None:
            r = recs_by_step.get(int(rs))
            if r is not None:
                near = (r.get("branch") or {}).get("nearest")
        if near is None or str(near) != str(target):
            continue
        best = {"row": i, "step": o.get("step"), "record_step": rs,
                "depth_mm": float(dep), "d_target_mm": float(dT),
                "s_w": float(s_w), "nearest": near}
        break
    return best


def warnings_for(events, junction, outcome_end_row_step):
    """控制器预警/事件（分列：误入、退出、再入、持续通过、最终到达）。"""
    out = {"capture_warnings": [], "bsf_g_triggers": [], "bsf_f_interventions": [],
           "exit_events": [], "entry_frames": [], "prealign": []}
    for e in events:
        if str(e.get("junction")) != junction:
            continue
        ev = e.get("event")
        if ev == "v4_competitor_captured":
            out["capture_warnings"].append({
                "control_step": e.get("control_step"),
                "competitor": e.get("competitor")})
        elif ev == "bsf_g_trigger":
            out["bsf_g_triggers"].append({
                "control_step": e.get("control_step"), "s_w": e.get("s_w"),
                "lead_mm": e.get("lead_mm"), "competitor": e.get("competitor")})
        elif ev == "bsf_f_intervene":
            out["bsf_f_interventions"].append({
                "control_step": e.get("control_step"), "s_w": e.get("s_w"),
                "classification": e.get("classification")})
        elif ev == "v4_exit_certified":
            out["exit_events"].append({"control_step": e.get("control_step")})
        elif ev == "v4_entry_frame":
            out["entry_frames"].append({"control_step": e.get("control_step"),
                                        "frame": e.get("frame")})
        elif ev in ("v4_prealign_begin", "bsf_g_prealign_begin"):
            out["prealign"].append({"control_step": e.get("control_step"),
                                    "event": ev})
    return out


def cross_check(run: Path, recs, task_id) -> Dict:
    """归档交叉核对：actions.csv、safety_trace、task_used、timing、版本文件。"""
    out = {"actions_csv": {"rows": None, "mismatch": 0, "checked": 0,
                           "present": False},
           "safety_trace": {"present": False, "rows": None},
           "task_used": {"present": False, "match": None},
           "timing": {"present": False},
           "versions": {"c1": False, "bsf": False}}
    p = run / "actions.csv"
    if p.is_file():
        out["actions_csv"]["present"] = True
        by_step = {int(r["step"]): r for r in recs}
        with open(p, newline="", encoding="utf-8") as fh:
            rd = list(csv.reader(fh))
        hdr = rd[0] if rd else []
        idx = {h: i for i, h in enumerate(hdr)}
        rows = rd[1:]
        out["actions_csv"]["rows"] = len(rows)
        for row in rows:
            try:
                st = int(row[0])
            except (ValueError, IndexError):
                continue
            r = by_step.get(st)
            if r is None:
                continue
            out["actions_csv"]["checked"] += 1
            a = (r.get("action") or [None] * 4)[:4]
            want = [None if v in ("", None) else float(v)
                    for v in row[3:7]]
            for k, (wv, av) in enumerate(zip(want, a)):
                if wv is None or av is None:
                    if not (wv is None and av is None):
                        out["actions_csv"]["mismatch"] += 1
                        break
                elif abs(wv - float(av)) > 1e-6:
                    out["actions_csv"]["mismatch"] += 1
                    break
    p = run / "safety_trace.csv"
    if p.is_file():
        out["safety_trace"]["present"] = True
        try:
            out["safety_trace"]["rows"] = sum(
                1 for _ in open(p, encoding="utf-8"))
        except Exception:
            pass
    p = run / "task_used.json"
    if p.is_file():
        out["task_used"]["present"] = True
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
            out["task_used"]["match"] = str(d.get("task_id")) == str(task_id)
        except Exception:
            out["task_used"]["match"] = False
    p = run / "timing.json"
    out["timing"]["present"] = p.is_file()
    out["versions"]["c1"] = (run / "v4_versions.json").is_file()
    out["versions"]["bsf"] = (run / "bsf_versions.json").is_file()
    return out


def geometry_recheck(run_junction, branch_set, tip_pos):
    """独立几何复核：用 BranchSet 最近距离复核归属（冲突事件时使用）。"""
    if tip_pos is None:
        return None
    d = branch_set.attribution(np.asarray(tip_pos, float), list(branch_set.lines))
    return d


def evaluate_run(run: Path, task: Path) -> Dict:
    nav, recs = load_records(run)
    summary = nav.get("summary") or {}
    task_d = json.loads(task.read_text(encoding="utf-8"))
    rows = load_entry_rows(run)
    by_step = {int(r["step"]): r for r in recs}
    align = align_control_steps(rows, recs)
    events = load_v4_events(run)
    junctions = [(j["name"], float(j["arc_on_reference_mm"]),
                  j["outgoing_branch"].replace("brain_branch_", "b"))
                 for j in task_d["junctions"]]
    branch_set = BranchSet(list(task_d["branch_set"]))
    out = {"schema": SCHEMA, "run_dir": str(run), "task_id": task_d["task_id"],
           "alignment": align, "cross_check": cross_check(
               run, recs, task_d["task_id"]),
           "junctions": {}, "summary": {
               "n_first_approach_exposed": 0,
               "outcomes": {k: 0 for k in OUTCOMES},
               "n_not_exposed": [], "crossing_only_junctions": []}}
    for name, arc, target in junctions:
        jrows = [o for o in rows if o.get("junction") == name]
        jrows.sort(key=lambda o: (int(o.get("step") or 10 ** 9), 0))
        fa = first_approach(jrows, arc, by_step,
                            str(summary.get("stop_reason") or ""),
                            bool(summary.get("safety_stopped")),
                            bool(summary.get("arrived")))
        ce = crossing_evidence(jrows, arc, by_step, target)
        end_row = None if fa.get("end_row_i") is None else jrows[fa["end_row_i"]]
        wrn = warnings_for(events, name, None)
        rec = {"junction": name, "target": target, "arc_mm": arc,
               "n_obs": len(jrows), "outcome": fa["outcome"],
               "end_reason": fa["end_reason"],
               "first_obs_step": jrows[0].get("step") if jrows else None,
               "first_record_step": (jrows[0].get("aligned_record_step")
                                      if jrows else None),
               "end_obs_step": None if end_row is None else end_row.get("step"),
               "end_record_step": (None if end_row is None
                                   else end_row.get("aligned_record_step")),
               "end_s_w": None if end_row is None else end_row.get("s_w"),
               "end_depth_target": (None if end_row is None
                                    else end_row.get("depth_target_mm")),
               "end_competitors": (None if end_row is None
                                   else end_row.get("competitors")),
               "conflicts": fa.get("conflicts") or [],
               "crossing_only": ce, "warnings": wrn,
               "sustained_pass": None, "final_arrival": bool(summary.get("arrived"))}
        # 持续通过：首次结局后仍出现 entered_target x3
        i_after = (fa.get("end_row_i") or 0) + 1
        tail = jrows[i_after:] if fa.get("outcome") != "strict_target" else jrows
        i_t = _consec_enter(tail, "entered_target", ENTER_FRAMES)
        if i_t is not None:
            rec["sustained_pass"] = {"step": tail[i_t].get("step"),
                                     "record_step": tail[i_t].get("aligned_record_step")}
        if not jrows:
            out["summary"]["n_not_exposed"].append(name)
        else:
            out["summary"]["n_first_approach_exposed"] += 1
            out["summary"]["outcomes"][rec["outcome"]] += 1
        if ce is not None and rec["outcome"] not in ("strict_target",):
            out["summary"]["crossing_only_junctions"].append(name)
        out["junctions"][name] = rec
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--task", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    out = evaluate_run(Path(args.run_dir), Path(args.task))
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    print(json.dumps(out["summary"], ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
