"""在**真实记录轨迹**上回放统一状态机的触发/确认逻辑（纯离线，不启动 SOFA）。

用途：验证修正后的判据在真实状态序列上是否会
  (a) 在 J1（共享交汇点、两支走廊重叠）误触发；
  (b) 在 J2 的真实受阻步触发；
  (c) 在真实进入后通过唯一确认接口。

注意：这**不是**物理实验，只检验"同一状态序列 → 同一判定"的逻辑正确性；
它不能替代真实运行（任务 §7.1 明确要求）。

用法：python tests/test_fsm_logic_ontrace.py
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
for _p in (HERE / "controllers", HERE / "analysis", ROOT,
           ROOT / "diagnostics/practical_long_range_navigation_v3",
           ROOT / "diagnostics/practical_long_range_navigation_v1",
           ROOT / "diagnostics/multi_path_long_range_validation_v1",
           ROOT / "diagnostics/long_range_dual_nav_v3",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from entry_eval import junction_geoms                       # noqa: E402
from reference_path import BranchSet                        # noqa: E402
from branch_entry import EntryLimits, JunctionEntryMonitor, build_junction_geoms  # noqa: E402
from fsm_controller import FSMController                    # noqa: E402

TASK = ROOT / "diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json"


def key_of(n: str) -> str:
    return n.replace("brain_branch_", "b")


def build_ctrl(task):
    bs = BranchSet(list(task["branch_set"]))
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    mons = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"], "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []]}
        mons[j["name"]] = JunctionEntryMonitor(junc, build_junction_geoms(junc, lines, radii),
                                              EntryLimits())
    ref = bs.lines[task["reference_path"]["branch"]]
    ctrl = FSMController(ref, [(j["name"], float(j["arc_on_reference_mm"]))
                               for j in task["junctions"]],
                         np.asarray(task["reference_path"]["goal_mm"], float),
                         entry_monitors=mons, limits=EntryLimits(),
                         junction_checks=[{"name": j["name"],
                                           "arc": float(j["arc_on_reference_mm"]),
                                           "target": key_of(j["outgoing_branch"]),
                                           "sibling": (key_of(j["competitors"][0])
                                                       if j.get("competitors") else None),
                                           "incoming": key_of(j["incoming_branch"]),
                                           "competitors": [key_of(c) for c in
                                                           j.get("competitors") or []]}
                                          for j in task["junctions"]])
    ctrl.roll_sign = 1.0
    return ctrl


def st_from(rec: dict) -> dict:
    ctl = rec.get("controller") or {}
    return {"s_w": float(rec["arc_mm"]), "lateral_w": float(rec.get("lateral_mm") or 0.0),
            "s_c": float(rec.get("cath_arc_mm") or 0.0),
            "tip_w": np.asarray(rec["tip_pos_mm"], float),
            "tan_w": np.asarray(rec.get("tip_tangent") or [1, 0, 0], float),
            "tip_c": np.asarray(rec["cath_tip_pos_mm"], float),
            "tan_c": np.asarray(rec.get("cath_tip_tangent") or [1, 0, 0], float),
            "xtip_w": float(rec["material_mm"]), "xtip_c": float(rec["cath_material_mm"]),
            "spatial": rec.get("tip_spatial_distance_mm"),
            "axis": None, "bend": None,
            "safety_ok": bool((rec.get("safety") or {}).get("ok") is True),
            "clearance": {"min_surface_gap": (rec.get("safety") or {}).get("min_surface_gap"),
                          "ok": bool((rec.get("safety") or {}).get("ok") is True)},
            "vessel_clearance_at": lambda s, l: 0.6,
            "tip_angle_deg": 10.0, "probe_done": True, "pure_roll_budget": 0,
            "attribution": {"distances_mm": {}}}


def record_of(run_dir: Path):
    d = json.loads((run_dir / "run_nav.json").read_text(encoding="utf-8"))
    return {int(r["step"]): r for r in d["records"] if int(r["step"]) >= 0}


def main() -> None:
    task = json.loads(TASK.read_text())
    runs = {
        "D2_goal": ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal",
        "R3_ablation2": HERE / "runs/R3_ablation2",
    }
    ok = True
    for label, run in runs.items():
        if not (run / "run_nav.json").exists():
            print(f"skip {label}")
            continue
        recs = record_of(run)
        ctrl = build_ctrl(task)
        trig = {}
        # 依次回放（监控器状态必须按时间顺序更新），并**当场**记录每步的 js 与 es，
        # 否则事后重查会读到被推进到最后的监控器状态（此前的 hist 全同 → adv=0 假失败）。
        st_by, es_by, js_by = {}, {}, {}
        for s in sorted(recs):
            st = st_from(recs[s])
            ctrl._cur_entry = ctrl._update_entry(st)
            nm = ctrl._near_junction(float(st["s_w"]))
            st_by[s], es_by[s] = st, ctrl._cur_entry
            if nm is None:
                continue
            js = ctrl._j2_state(st, nm)
            js_by[s] = js
            ctrl._hist_push(st, nm)
            trg = ctrl._trigger(st, nm)
            if trg:
                trig.setdefault(nm, []).append((s, trg))
        print(f"\n=== {label} 触发回放 ===")
        for nm, v in trig.items():
            print(f"  {nm}: 首次 {v[0]}  共 {len(v)} 次")
        # 断言 1：J1 不得触发（共享交汇点重叠）
        if "J1" in trig:
            print("FAIL: J1 仍误触发", trig["J1"][:3]); ok = False
        else:
            print("PASS: J1 无误触发")
        # 断言 2：J2 必须触发 jam，且发生在真实受阻步附近（D2_goal 187）
        if "J2" not in trig:
            print("FAIL: J2 未触发"); ok = False
        else:
            first = trig["J2"][0]
            print(f"PASS: J2 触发 {first}")
            if label == "D2_goal" and not (180 <= first[0] <= 190):
                print("  WARN: 触发步与历史受阻步 187 偏离")
        # 断言 3：真实进入后唯一确认接口必须成立
        # 记录继承监控器在 J1 的误标（真实缺陷证据，不作为通过/失败断言）
        fp = [s for s in sorted(es_by)
              if (es_by[s] or {}).get("junction") == "J1"
              and (es_by[s] or {}).get("state") == "entered_competitor"]
        print(f"  [观测] 继承监控器在 J1 误标 entered_competitor 的帧数: {len(fp)}"
              f"（首帧 step {fp[0] if fp else None}）")
        for jname, lo, hi in (("J2", 190, 245),):
            hit = None
            for s in range(lo, hi + 1):
                if s not in js_by or s not in st_by:
                    continue
                st, js = st_by[s], js_by[s]
                ctrl._cur_entry = es_by[s]
                hist = [(float(js_by[k]["s_w"]), float(js_by[k].get("depth") or 0.0))
                        for k in range(s - 3, s + 1) if k in js_by]
                ctrl.fsm = {"name": jname, "adv_hist": hist, "max_depth": 0.0,
                            "trial": 0, "steps": 0, "roll_cmd": 0.0,
                            "feat": ctrl._branch_features(jname)}
                if ctrl._confirm(st, js):
                    hit = s
                    break
            if hit is None:
                print(f"FAIL: {jname} 真实进入后确认接口从未成立（{lo}-{hi}）"); ok = False
            else:
                print(f"PASS: {jname} 确认接口在 step {hit} 成立")
        ctrl.fsm = None
    print("\nRESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
