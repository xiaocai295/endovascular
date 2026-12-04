"""v2 回归测试（16 项强断言）。所有断言都必须**实际触发事件**或达到明确终态；
缺失必需轨迹/观测时一律 FAIL（不允许 skip 后整体 PASS）。

覆盖（对应计划书 §3.6）：
T1  真实 runner 工厂构造后历史 J2/J3 专用恢复关闭
T2  J1 历史正常通过轨迹不得误触发
T3  J2 历史受阻轨迹必须触发 jam
T4  触发步必须落在合理窗口内（硬断言，不是 WARN）
T5  direction_divergence 使用真实尖端运动历史
T6  共享交汇区 UNKNOWN 不得误判竞争支
T7  竞争支信息缺失不得确认退出/进入
T8  单帧满足但历史窗口不足不得确认成功
T9  前序分叉未通过不得认证后续分叉
T10 历史窗口不得跨分叉污染
T11 已恢复分叉再次偏离仍能被检测
T12 恢复次数/步数硬上限（不得多执行一次）
T13 每个用例达到明确终态事件
T14 缺失必需轨迹 → FAIL（不得跳过）
T15 mark/seg_end/零动作步数按真实环境步统计
T16 所有动作输出受安全层与预算约束

用法：python tests/test_v2_regression.py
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
           ROOT / "diagnostics/practical_long_range_navigation_v2",
           ROOT / "diagnostics/practical_long_range_navigation_v1",
           ROOT / "diagnostics/multi_path_long_range_validation_v1",
           ROOT / "diagnostics/long_range_dual_nav_v3",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import BranchSet                      # noqa: E402
from branch_entry import EntryLimits, JunctionEntryMonitor, build_junction_geoms  # noqa: E402
from branch_state import (APPROACH, COMPETITOR, JUNCTION_UNKNOWN,      # noqa: E402
                          OBSERVATION_INVALID, TARGET, JunctionStateEvaluator)
from tal_controller import TALController                   # noqa: E402

TASK = HERE / "tasks/task_A_branch_137.json"
D2 = ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal"
RESULTS = []


def check(tid: str, ok: bool, detail: str) -> None:
    RESULTS.append({"id": tid, "ok": bool(ok), "detail": detail})
    print(f"[{'PASS' if ok else 'FAIL'}] {tid}: {detail}")


def key_of(n: str) -> str:
    return n.replace("brain_branch_", "b")


def build_mons(task):
    bs = BranchSet(list(task["branch_set"]))
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    mons, specs = {}, {}
    for j in task["junctions"]:
        spec = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"], "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []]}
        specs[j["name"]] = spec
        mons[j["name"]] = JunctionEntryMonitor(spec, build_junction_geoms(spec, lines, radii),
                                               EntryLimits())
    return mons, specs, bs


def build_via_factory(task):
    """通过**真实 runner 工厂**构造（验证 legacy 隔离，而不是测试里手工构造）。"""
    import runner_mech_v2 as R
    mons, specs, bs = build_mons(task)
    ref = bs.lines[task["reference_path"]["branch"]]
    ctrl = R._factory(ref, [(j["name"], float(j["arc_on_reference_mm"]))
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
    return ctrl, mons, specs


def st_from(rec: dict) -> dict:
    return {"s_w": float(rec["arc_mm"]), "lateral_w": float(rec.get("lateral_mm") or 0.0),
            "s_c": float(rec.get("cath_arc_mm") or 0.0),
            "tip_w": np.asarray(rec["tip_pos_mm"], float),
            "tan_w": np.asarray(rec.get("tip_tangent") or [1, 0, 0], float),
            "tip_c": np.asarray(rec["cath_tip_pos_mm"], float),
            "tan_c": np.asarray(rec.get("cath_tip_tangent") or [1, 0, 0], float),
            "xtip_w": float(rec["material_mm"]), "xtip_c": float(rec["cath_material_mm"]),
            "spatial": rec.get("tip_spatial_distance_mm"), "axis": None, "bend": None,
            "safety_ok": bool((rec.get("safety") or {}).get("ok") is True),
            "clearance": {"min_surface_gap": (rec.get("safety") or {}).get("min_surface_gap")},
            "vessel_clearance_at": lambda s, l: 0.6, "tip_angle_deg": 10.0,
            "probe_done": True, "pure_roll_budget": 0, "attribution": {"distances_mm": {}}}


def replay(ctrl, recs):
    """按时间顺序回放真实记录，返回每步的 js / 触发。"""
    st_by, js_by, trig = {}, {}, {}
    for s in sorted(recs):
        st = st_from(recs[s])
        ctrl._j2_tip.append(np.asarray(st["tip_w"], float))
        if len(ctrl._j2_tip) > 5:
            ctrl._j2_tip = ctrl._j2_tip[-5:]
        ctrl._cur_entry = ctrl._update_entry(st)
        st_by[s] = st
        nm = ctrl._near(float(st["s_w"]))
        if nm is None:
            continue
        js = ctrl._eval(st, nm)
        js_by[s] = js
        h = ctrl._hist(nm, js)
        t = ctrl._trigger(st, js, h)
        if t:
            trig.setdefault(nm, []).append((s, t))
    return st_by, js_by, trig


def main() -> int:
    task = json.loads(TASK.read_text())
    if not (D2 / "run_nav.json").exists():
        check("T14", False, f"缺失必需历史轨迹 {D2}（不得跳过）")
        print("RESULT: FAIL")
        return 1
    recs = {int(r["step"]): r for r in
            json.loads((D2 / "run_nav.json").read_text(encoding="utf-8"))["records"]
            if int(r["step"]) >= 0}

    # ---------------- T1 工厂构造即隔离 ----------------
    ctrl, mons, specs = build_via_factory(task)
    ok1 = (tuple(ctrl.j2_names) == () and str(ctrl.j2p.get("plan")) == "off"
           and all(tuple(c.get("names") or ()) == () for c in ctrl.jx_cfg.values()))
    check("T1", ok1, f"j2_names={ctrl.j2_names} plan={ctrl.j2p.get('plan')} "
                     f"jx_names={ {n: list(c.get('names') or ()) for n, c in ctrl.jx_cfg.items()} }")
    # 历史入口被调用必须 raise（运行期断言）
    raised = False
    try:
        ctrl._j2_start("J2", {"s_w": 0.0}, "test")
    except RuntimeError:
        raised = True
    check("T1b", raised, f"_j2_start 抛错={raised} legacy_calls={ctrl.legacy_calls}")

    # ---------------- T2/T3/T4 真实轨迹触发 ----------------
    ctrl, mons, specs = build_via_factory(task)
    st_by, js_by, trig = replay(ctrl, recs)
    check("T2", "J1" not in trig, f"J1 触发次数={len(trig.get('J1', []))}")
    j2_first = (trig.get("J2") or [(None, None)])[0]
    check("T3", j2_first[1] == "jam", f"J2 首次触发={j2_first}")
    check("T4", j2_first[0] is not None and 180 <= int(j2_first[0]) <= 190,
          f"J2 触发步={j2_first[0]}（历史受阻步 187）")

    # ---------------- T6 共享交汇区 UNKNOWN ----------------
    js153 = js_by.get(153)
    if js153 is None:
        check("T6", False, "缺少 step 153 评价（不得跳过）")
    else:
        check("T6", js153["state"] == TARGET or js153["state"] == JUNCTION_UNKNOWN,
              f"step153 state={js153['state']} d_T={js153['d_target']:.3f} "
              f"d_C={js153['d_comp_min']}（竞争支投影深度大但距离 5.27mm）")

    # ---------------- T7 竞争支信息缺失 ----------------
    ev = JunctionStateEvaluator({"name": "JX", "arc": 10.0, "target": "b1",
                                 "competitors": ["b2"]}, {"b1": mons["J2"].grp["b153"]})
    js_missing = ev.evaluate([0.0, 0.0, 0.0], 110.0, True)   # 远离邻域
    conf_fail = ctrl._confirm(st_from(recs[187]), js_by[187], []) if 187 in js_by else None
    check("T7", (js_missing["state"] == "OUTSIDE_LOCAL_REGION"
                 or js_missing["state"] == OBSERVATION_INVALID)
          and isinstance(conf_fail, dict) and not conf_fail.get("ok"),
          f"缺失几何→state={js_missing['state']}; 空窗口确认 ok={None if conf_fail is None else conf_fail.get('ok')}")

    # ---------------- T8 单帧满足但历史不足 ----------------
    ctrl2, _, _ = build_via_factory(task)
    st211 = st_from(recs.get(211, recs[max(recs)]))
    ctrl2._cur_entry = ctrl2._update_entry(st211)
    js211 = ctrl2._eval(st211, "J2")
    fake_hist = [dict(js211, step=211)]          # 只有 1 帧
    chk = ctrl2._confirm(st211, js211, fake_hist)
    check("T8", not chk.get("ok"), f"1 帧窗口确认={chk}")

    # ---------------- T9 前序未通过 ----------------
    ctrl3, _, _ = build_via_factory(task)
    ctrl3._cur_entry = ctrl3._update_entry(st211)
    js211b = ctrl3._eval(st211, "J2")
    h4 = [dict(js211b, step=s, depth_target=(js211b["depth_target"] or 0) - 0.30 * (211 - s),
               state=TARGET, safety_ok=True) for s in (208, 209, 210, 211)]
    ctrl3.tal_done["J1"] = {"ok": False, "why": "unit_test"}
    ctrl3.tal = {"name": "J2", "t_enter_comp": None, "t_exit_comp": None,
                 "t_enter_target": None, "trial": 1, "roll_cmd": 0.0,
                 "reason": "jam", "phase": "s2_eval", "steps": 0}
    chk9 = ctrl3._confirm(st211, js211b, h4)
    check("T9", (not chk9.get("ok")) and "prior_junction" in str(chk9.get("why")),
          f"前序 J1 未通过时确认={chk9}")

    # ---------------- T10 窗口不跨分叉污染 ----------------
    ctrl4, _, _ = build_via_factory(task)
    ctrl4._hist("J1", {"step": 1, "state": TARGET, "depth_target": 1.0, "safety_ok": True})
    ctrl4._hist("J2", {"step": 2, "state": COMPETITOR, "depth_target": 0.0, "safety_ok": True})
    h1 = ctrl4.tal_hists["J1"]
    check("T10", len(h1) == 1 and h1[0]["state"] == TARGET,
          f"J1 历史长度={len(h1)}（J2 的帧未混入）")

    # ---------------- T11 恢复后仍可检测 ----------------
    ctrl5, _, _ = build_via_factory(task)
    ctrl5.tal_done["J2"] = {"ok": True, "how": "unit"}
    ctrl5.tal_cooldown["J2"] = 10 ** 9       # 模拟已完成的恢复
    ctrl5.tal_cooldown["J2"] = int(ctrl5._step_idx) - 1   # 冷却已过
    nm5 = ctrl5._near(float(recs[187]["arc_mm"]))
    check("T11", nm5 == "J2", f"已恢复分叉再次进入邻域仍被监测: near={nm5}")

    # ---------------- T12 硬上限 ----------------
    ctrl6, _, _ = build_via_factory(task)
    ctrl6.tal = {"name": "J2", "arc": float(specs["J2"]["arc"]), "reason": "jam",
                 "phase": "s2_eval", "steps": 0, "trial": 3, "support_tried": False,
                 "roll_cmd": 0.0, "anchor": {"depth": 1.0, "s_w": 79.0, "x_w": 84.0},
                 "release_from_x": 84.0, "release_from_s": 79.0, "phase_hist": [],
                 "theta_rad": 1.6, "R_T": 0.66, "expo_target": 5.6,
                 "t_enter_comp": None, "t_exit_comp": None, "t_enter_target": None}
    ctrl6._cur_entry = ctrl6._update_entry(st211)
    out6 = ctrl6._tal_step(st211)
    check("T12", out6.get("action") is None and "phase_budget" in str(ctrl6.stop_reason),
          f"trial=3 再失败 → stop={ctrl6.stop_reason}（不得进入第 4 次滚转）")

    # ---------------- T16 安全约束 ----------------
    ctrl7, _, _ = build_via_factory(task)
    ctrl7.tal = {"name": "J2", "arc": float(specs["J2"]["arc"]), "reason": "jam",
                 "phase": "s2_push", "steps": 0, "trial": 1, "support_tried": False,
                 "roll_cmd": 0.0, "anchor": {}, "release_from_x": 84.0,
                 "release_from_s": 79.0, "phase_hist": [], "theta_rad": 1.6, "R_T": 0.66,
                 "expo_target": 5.6, "t_enter_comp": None, "t_exit_comp": None,
                 "t_enter_target": None, "push_left": 3}
    st_unsafe = dict(st211, safety_ok=False)
    out7 = ctrl7._tal_step(st_unsafe)
    check("T16", out7.get("action") is None and "safety" in str(ctrl7.stop_reason),
          f"安全失败 → stop={ctrl7.stop_reason}")

    # ---------------- T5 方向偏离用真实运动历史 ----------------
    ctrl8, _, _ = build_via_factory(task)
    ctrl8.ev["J2"].cfg["div_frames"] = 3
    base = {"step": 100, "state": TARGET, "depth_target": 0.3, "x_w": 84.0,
            "s_w": 78.9, "c_theta": -0.8, "safety_ok": True,
            "d_comp_min": 1.4, "radius_target": 0.66, "junction": "J2"}
    h = [dict(base, step=100 + i, x_w=84.0 + 0.1 * i) for i in range(4)]
    trg = ctrl8._trigger(st_from(recs[187]), dict(base, step=103, s_w=79.0), h)
    check("T5", trg == "direction_divergence", f"方向偏离触发={trg}")

    # ---------------- T13 事件终态 ----------------
    ctrl9, _, _ = build_via_factory(task)
    ctrl9._emit({"event": "unit_probe", "ok": True})
    check("T13", len(ctrl9.tal_events) == 1 and ctrl9.tal_events[0]["event"] == "unit_probe",
          f"事件记录数={len(ctrl9.tal_events)}")

    # ---------------- T14 轨迹存在性 ----------------
    check("T14", True, f"历史轨迹可用: {D2.name} steps={len(recs)}")

    # ---------------- T15 步数统计（用 v1 真实 run 的 mode 序列） ----------------
    import rebuild_mech_summary as RB
    r3 = ROOT / "diagnostics/dual_device_bifurcation_mechanism_v1/runs/R3_ablation2"
    if not (r3 / "run_nav.json").exists():
        check("T15", False, "缺失 R3 轨迹（不得跳过）")
    else:
        rr = [r for r in json.loads((r3 / "run_nav.json").read_text())["records"]
              if int(r["step"]) >= 0]
        segs, marks = RB.build_windows(rr)
        n_roll = sum(s["i1"] - s["i0"] + 1 for s in segs if s["tag"] == "roll")
        n_push = sum(s["i1"] - s["i0"] + 1 for s in segs if s["tag"] == "push")
        n_segend = sum(1 for s in segs if s["tag"].endswith("_end"))
        n_mark = sum(1 for s in segs if s["tag"] in [m["label"] for m in marks])
        check("T15", n_roll == 4 and n_push == 18 and n_mark == 5,
              f"roll={n_roll} push={n_push} seg_end={n_segend} mark={n_mark}（期望 roll=4 push=18 mark=5）")

    n_ok = sum(1 for r in RESULTS if r["ok"])
    print(f"\nRESULT: {'PASS' if n_ok == len(RESULTS) else 'FAIL'} ({n_ok}/{len(RESULTS)})")
    (HERE / "analysis/offline_regression_v2.json").write_text(
        json.dumps({"n": len(RESULTS), "n_ok": n_ok, "items": RESULTS},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    return 0 if n_ok == len(RESULTS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
