"""M1/M2 离线负向测试（不启动 SOFA）。

运行：
  python tests/test_research_offline.py

每个用例都先在**冻结 v9 实现**上复现缺陷，再断言研究版修复后的行为；
输出 JSON 与终端摘要，PASS 表示研究版满足契约。
"""
from __future__ import annotations

import json
import os
import sys
import tempfile
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parent
ROOT = RESEARCH.parents[1]
UNIFIED = ROOT / "diagnostics/unified_long_range_navigation_v1"
for _p in (RESEARCH, UNIFIED,
           ROOT / "diagnostics/long_range_dual_nav_v3",
           ROOT / "diagnostics/practical_long_range_navigation_v1",
           ROOT / "diagnostics/practical_long_range_navigation_v3",
           ROOT / "diagnostics/multi_path_long_range_validation_v1",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402

import entry_eval_research as EE  # noqa: E402
from branch_entry import EntryLimits, JunctionEntryMonitor, build_junction_geoms  # noqa: E402
from controller_unified import UnifiedController  # noqa: E402
from controller_v4 import LRConfig  # noqa: E402
from reference_path import BranchSet, Polyline, _arc_lengths, _curvature, _tangents  # noqa: E402
from research_controller import (  # noqa: E402
    M1_DEFAULTS, ResearchController, ResearchControllerM2,
    ResearchControllerM3,
)
from research_monitor import ResearchEntryMonitor  # noqa: E402

RESULTS = {"schema": "branch_recovery_research_offline_v1", "checks": []}


def check(cid, name, cond, detail=""):
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "detail": str(detail)})
    print(f"[{st}] {cid} {name} {detail}")


def load_task(name="task_branch_116.json"):
    return json.loads((UNIFIED / "tasks" / name).read_text(encoding="utf-8"))


def build_ref(task):
    rp = task["reference_path"]
    arr = np.load(ROOT / rp["file"]).astype(float) * 1000.0
    s = _arc_lengths(arr)
    ref = Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))
    names = list(task["branch_set"])
    bs = BranchSet(names)
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    mons = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"],
                "target": j["outgoing_branch"].replace("brain_branch_", "b"),
                "competitors": [c.replace("brain_branch_", "b")
                                for c in j.get("competitors") or []]}
        mons[j["name"]] = JunctionEntryMonitor(
            junc, build_junction_geoms(junc, lines, radii), EntryLimits())
    juncs = [(j["name"], j["arc_on_reference_mm"]) for j in task["junctions"]]
    return ref, juncs, mons


def make_ctrl(cls, task_name="task_branch_116.json", **kw):
    task = load_task(task_name)
    ref, juncs, mons = build_ref(task)
    kw.setdefault("step_dt", 0.132)
    ctrl = cls(ref, juncs, task["reference_path"]["goal_mm"],
               entry_monitors=mons, limits=EntryLimits(),
               roll_sign=1.0, cfg=LRConfig(),
               junction_checks=task["junction_checks"], **kw)
    return ctrl


def force_entry(ctrl, junction, target_depth, comps, d_target=1.7,
                state="transition", complete=True):
    ctrl._cur_entry = {
        "junction": junction, "state": state, "s_w": 78.6,
        "target": "b48", "d_target_mm": float(d_target),
        "depth_target_mm": target_depth,
        "target_inside": bool(target_depth and target_depth > 0),
        "competitors": comps,
        "observation_complete": bool(complete),
        "competitor_entered": [], "cnt_target": 0, "cnt_comp": 0,
        "enter_depth_mm": 0.5, "enter_steps": 3,
    }


def make_j2(ctrl, phase, name="J2", **over):
    arc = next(a for n, a in ctrl.junctions if n == name)
    j = {"name": name, "arc": float(arc), "phase": phase, "plan": "phase",
         "left": 5, "trial": 1, "steps": 0, "release_from": float(arc),
         "max_depth": 2.0, "jam_depth": 0.0, "entry_ok": 0,
         "deep_retract": False, "why": "test", "anchor": None,
         "probe": False, "cum_retract_mm": 0.0, "cum_roll_rad": 0.0,
         "deep_cycles": 0, "reapproach": 0, "retract_layer": 1,
         "exit_verified": False, "last_exit": None, "adv_hist": [],
         "roll_cmd": 0.0, "half_roll": False, "pushed_more": False,
         "release_reason": "test", "_last_phase": phase}
    j.update(over)
    ctrl.j2 = j
    return j


def make_st(s_w=78.6, xtip_w=84.0, xtip_c=80.5, lateral=0.3):
    return {"s_w": float(s_w), "lateral_w": float(lateral), "s_c": 78.0,
            "tip_w": np.zeros(3), "tip_c": np.zeros(3),
            "xtip_w": float(xtip_w), "xtip_c": float(xtip_c),
            "safety_ok": True, "attribution": {}, "spatial": 3.0,
            "vessel_clearance_at": lambda s, l: 1.0,
            "tan_w": np.array([0.0, 1.0, 0.0]),
            "tan_c": np.array([0.0, 1.0, 0.0]),
            "axis": np.array([0.0, 1.0, 0.0]),
            "bend": np.array([1.0, 0.0, 0.0]),
            "pure_roll_budget": 0, "clearance": {}, "tip_angle_deg": 0.0,
            "probe_done": True, "control_step": 100}


# ----------------------------------------------------------------------
def t01_threshold_hysteresis():
    base = make_ctrl(UnifiedController)
    force_entry(base, "J2", 0.0, {"b153": {"d_mm": 0.30,
                                           "depth_mm": 0.52, "inside": True}})
    cap_b, _n, _w = base._competitor_captured()
    clear_b, _i = base._competitors_clear("J2")
    m1 = make_ctrl(ResearchController)
    force_entry(m1, "J2", 0.0, {"b153": {"d_mm": 0.30,
                                         "depth_mm": 0.52, "inside": True}})
    cap_m, _n2, _w2 = m1._competitor_captured()
    clear_m, info_m = m1._competitors_clear("J2")
    check("T01", "竞争支进入/退出阈值不重叠",
          bool(cap_b and clear_b and cap_m and not clear_m),
          {"v9": {"captured": cap_b, "clear": clear_b},
           "M1": {"captured": cap_m, "clear": clear_m,
                  "why": info_m.get("why")}})


def t02_clear_streak():
    ctrl = make_ctrl(ResearchController)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.20, "inside": False}})
    ctrl._step_idx = 0
    ok1, i1 = ctrl._competitors_clear("J2")
    ctrl._step_idx = 1
    ok2, i2 = ctrl._competitors_clear("J2")
    ctrl._step_idx = 2
    ok3, i3 = ctrl._competitors_clear("J2")
    check("T02", "竞争支退出需连续 3 帧",
          (not ok1 and not ok2 and ok3),
          {"streaks": [i1.get("exit_streak"), i2.get("exit_streak"),
                       i3.get("exit_streak")]})


def t03_observation_incomplete():
    ctrl = make_ctrl(ResearchController)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.20, "inside": False}},
                complete=False)
    ok, info = ctrl._competitors_clear("J2")
    check("T03", "观测不完整不得认证清空",
          (not ok and info.get("why") == "observation_incomplete"),
          info)


def t04_approach_gate():
    ctrl = make_ctrl(ResearchController)
    make_j2(ctrl, "approach")
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 0.30,
                                           "depth_mm": 2.00, "inside": True}})
    out = ctrl._j2_step(make_st())
    mode = (out.get("log") or {}).get("mode", "")
    v_w = float(np.asarray(out["action"]).reshape(2, 2)[0, 0]) \
        if out.get("action") is not None else None
    check("T04", "竞争支未退出时 approach 不得正向推进",
          bool(out.get("action") is not None and v_w is not None
               and v_w <= 0.0 and "release" in mode),
          {"mode": mode, "v_w": v_w, "phase": ctrl.j2.get("phase")})


def t05_single_frame_entry():
    ctrl = make_ctrl(ResearchController)
    make_j2(ctrl, "release")
    force_entry(ctrl, "J2", 2.00, {"b153": {"d_mm": 1.5,
                                            "depth_mm": 0.10, "inside": False}})
    ctrl._cur_entry["target_inside"] = True
    ctrl._clear_streak["J2"] = 3
    ctrl._clear_streak_step["J2"] = ctrl._step_idx
    ctrl.j2["release_from"] = 78.6 + 1.0
    out = ctrl._j2_step(make_st())
    mode = (out.get("log") or {}).get("mode", "")
    check("T05", "释放阶段不得单帧认证进入",
          ("entry_pending" in mode and ctrl.j2 is not None
           and ctrl.j2.get("phase") == "enter"),
          {"mode": mode, "phase": None if ctrl.j2 is None
           else ctrl.j2.get("phase"), "entry_ok":
           None if ctrl.j2 is None else ctrl.j2.get("entry_ok")})


def t06_jam_mouth():
    base = make_ctrl(UnifiedController)
    m1 = make_ctrl(ResearchController)
    for c in (base, m1):
        force_entry(c, "J2", 0.375, {"b153": {"d_mm": 0.55,
                                              "depth_mm": 0.0,
                                              "inside": False}},
                    d_target=0.84)
        arc = next(a for n, a in c.junctions if n == "J2")
        c._hist_by["J2"] = []
        for k in range(5):
            c._hist_by["J2"].append({
                "step": k, "s_w": arc - 0.20 + 0.012 * k,
                "xtip_w": 80.0 + 0.075 * k, "xtip_c": 70.0,
                "depth": 0.375, "d_target": 0.84, "d_sib": 0.55,
                "sib_depth": 0.0, "radius": 0.75, "inside": False,
                "obs_complete": True})
        c._step_idx = 4
    b = base._jam_now("J2")
    m = m1._jam_now("J2")
    check("T06", "口部受阻盲区可被判出",
          (not b and m), {"v9": b, "M1": m})


def t07_budget_account():
    ctrl = make_ctrl(ResearchController)
    before = dict(ctrl._rec_cum)
    ctrl._account_action([[-2.5, 0.0], [0.0, 0.0]])
    d = ctrl._rec_cum["retract_mm"] - before["retract_mm"]
    check("T07", "script/jr 回撤计入恢复预算",
          abs(d - 2.5 * ctrl.step_dt) < 1e-9,
          {"delta_retract_mm": d, "expect": 2.5 * ctrl.step_dt})


def t08_no_progress_phase():
    ctrl = make_ctrl(ResearchController)
    j = make_j2(ctrl, "release")
    j["max_depth"] = 1.0
    j["last_best_depth"] = 1.0
    j["_last_phase"] = "release"
    for _ in range(4):
        ctrl._account_progress(j)
    push_after_exit = int(j["no_progress_by_phase"]["push"])
    j["_last_phase"] = "push"
    for _ in range(3):
        ctrl._account_progress(j)
    push_after_push = int(j["no_progress_by_phase"]["push"])
    check("T08", "无进展统计区分退出/推进相位",
          push_after_exit == 0 and push_after_push == 3,
          {"push_after_exit": push_after_exit,
           "push_after_push": push_after_push,
           "by_phase": j["no_progress_by_phase"]})


def t09_fast_traversal():
    class FakeBase:
        name = "J1"
        arc = 60.0
        target = "b156"
        competitors = ["b155"]
        grp = {}
        lim = EntryLimits()
        state = "transition"
        cnt_target = 0
        cnt_not_target = 0

        def update(self, step, tip, s_w):
            return {"junction": "J1", "state": self.state, "step": step,
                    "s_w": s_w, "target": "b156",
                    "depth_target_mm": self.depth, "d_target_mm": 0.5,
                    "target_inside": self.inside,
                    "competitors": {"b155": {"d_mm": 2.0,
                                             "depth_mm": 0.0,
                                             "inside": False}},
                    "competitor_entered": [], "cnt_target": 0,
                    "cnt_comp": 0}

    fb = FakeBase()
    mon = ResearchEntryMonitor(fb, dict(M1_DEFAULTS))
    seq = [(0.60, False), (1.00, True), (1.40, False), (1.80, True)]
    out = None
    for i, (dep, inside) in enumerate(seq):
        fb.depth = dep
        fb.inside = inside
        out = mon.update(i, np.zeros(3), 60.0 + 0.4 * i)
    check("T09", "快速穿越累计深度通道",
          (out is not None and out.get("state") == "entered_target"
           and out.get("traversal_confirmed") is True),
          {"state": out.get("state") if out else None,
           "travelled_mm": out.get("traversal_mm") if out else None})


def _records(n=20, start_arc=0.0):
    recs = []
    for s in range(n):
        recs.append({"step": s, "arc_mm": start_arc + 0.5 * s,
                     "executed_substeps": 44, "action": [0.7, 0.0, 0.0, 0.0],
                     "material_delta_mm": [0.1, 0.0],
                     "arc_delta_mm": [0.05, 0.0],
                     "branch": {"nearest": "b48", "distances_mm": {
                         "b48": 0.5, "b153": 2.0}}})
    return recs


def _row(step, state, depth, comp_depth=0.0, comp_inside=False,
         d_target=0.8, s_w=0.0, complete=True):
    comps = ({"b153": {"d_mm": 2.0, "depth_mm": comp_depth,
                       "inside": comp_inside}} if complete else {})
    return {"junction": "J2", "state": state, "step": step,
            "decision_step": step + 1, "control_step": step + 1,
            "s_w": s_w, "target": "b48", "d_target_mm": d_target,
            "depth_target_mm": depth, "target_inside": depth >= 0.5,
            "competitors": comps,
            "observation_complete": complete,
            "competitor_entered": [], "cnt_target": 0, "cnt_comp": 0}


def t10_confirmation_timestamp():
    recs = _records(12)
    rows = []
    states = ["transition", "transition", "entered_target",
              "entered_target", "entered_target", "transition"]
    for i, s in enumerate(states):
        rows.append(_row(i, s, 1.0 + 0.2 * i, s_w=recs[i]["arc_mm"]))
    ev = EE.evaluate_entry_log(rows, [("J2", 2.0)], records=recs)
    r = ev["junctions"]["J2"]
    check("T10", "三帧确认时间戳取第 3 帧",
          (r.get("certified_at_record_step") == 4
           and r.get("confirmation_frames") == 3),
          {"certified_at_record_step": r.get("certified_at_record_step"),
           "expected": 4, "frames": r.get("confirmation_frames")})


def t11_reentry_after_last_competitor():
    recs = _records(20)
    rows = []
    for i in range(20):
        if 2 <= i <= 4:
            st, dep, cp = "entered_target", 1.5, 0.0
        elif 6 <= i <= 8:
            st, dep, cp = "entered_competitor", 0.0, 2.0
        elif 12 <= i <= 14:
            st, dep, cp = "entered_target", 1.5, 0.0
        else:
            st, dep, cp = "transition", 0.0, 0.0
        rows.append(_row(i, st, dep, comp_depth=cp,
                         comp_inside=(st == "entered_competitor"),
                         s_w=recs[i]["arc_mm"]))
    ev = EE.evaluate_entry_log(rows, [("J2", 2.0)], records=recs)
    r = ev["junctions"]["J2"]
    cr = r.get("competitor_recovery") or {}
    check("T11", "重进入必须在最后一次竞争支之后",
          bool(cr.get("recovered_to_target") is True
               and r.get("events", {}).get("reenter_record_step") == 14),
          {"recovered": cr.get("recovered_to_target"),
           "reenter_record_step": r.get("events", {}).get(
               "reenter_record_step"),
           "last_competitor": cr.get("last_entered_competitor_record_step")})


def t12_stepwise_positive_feed():
    recs = _records(20)
    # 退出后每个 3 步窗口都含一步负进给；净和仍为正。
    # 旧实现只看净和会认证恢复，研究版必须拒绝。
    for i in range(10, 20):
        f = 0.20 if i % 2 == 0 else -0.10
        recs[i].update({"material_delta_mm": [f, 0.0],
                        "arc_delta_mm": [0.10, 0.0]})
    rows = []
    for i in range(20):
        if 2 <= i <= 4:
            st, dep, cp = "entered_target", 1.5, 0.0
        elif 5 <= i <= 7:
            st, dep, cp = "entered_competitor", 0.0, 2.0
        else:
            st, dep, cp = "transition", 0.0, 0.0
        rows.append(_row(i, st, dep, comp_depth=cp,
                         comp_inside=(st == "entered_competitor"),
                         s_w=recs[i]["arc_mm"]))
    ev = EE.evaluate_entry_log(rows, [("J2", 2.0)], records=recs)
    r = ev["junctions"]["J2"]
    check("T12", "恢复窗口逐步正向进给检查",
          r.get("events", {}).get("resume_confirmed_record_step") is None,
          {"resume": r.get("events", {}).get(
              "resume_confirmed_record_step")})


def t13_competitor_observation_complete():
    recs = _records(20)
    rows = []
    for i in range(20):
        # 竞争支退出之后的**所有**观测都不完整：不得用它们认证退出
        complete = not (i >= 8)
        if 2 <= i <= 4:
            st, dep, cp = "entered_target", 1.5, 0.0
        elif 5 <= i <= 7:
            st, dep, cp = "entered_competitor", 0.0, 2.0
        else:
            st, dep, cp = "transition", 0.0, 0.0
        rows.append(_row(i, st, dep, comp_depth=cp,
                         comp_inside=(st == "entered_competitor"),
                         s_w=recs[i]["arc_mm"], complete=complete))
    ev = EE.evaluate_entry_log(rows, [("J2", 2.0)], records=recs)
    ev_x = ev["junctions"]["J2"].get("events", {})
    check("T13", "竞争支观测不完整不得认证退出",
          ev_x.get("exit_confirmed_record_step") is None,
          {"exit_confirmed": ev_x.get("exit_confirmed_record_step")})


def t14_m2_candidates():
    ctrl = make_ctrl(ResearchControllerM2)
    make_j2(ctrl, "approach")
    force_entry(ctrl, "J2", 0.2, {"b153": {"d_mm": 1.0,
                                           "depth_mm": 0.1, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = ctrl._m2_new(st, js)
    signs = [c["sign"] for c in m["cands"]]
    ok = (len(m["cands"]) == 6
          and all(abs(c["rad"]) <= 1.31 for c in m["cands"])
          and all(signs[i] == -signs[i + 1] for i in range(5)))
    check("T14", "M2 有限交替滚转候选", ok,
          {"n": len(m["cands"]), "signs": signs,
           "radii": [c["rad"] for c in m["cands"]]})


def t15_m2_memory_skip():
    ctrl = make_ctrl(ResearchControllerM2)
    make_j2(ctrl, "approach")
    force_entry(ctrl, "J2", 0.2, {"b153": {"d_mm": 1.0,
                                           "depth_mm": 0.1, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    ctrl._m2 = ctrl._m2_new(st, js)
    c0 = ctrl._m2["cands"][0]
    key = ctrl._m2_key(js, c0["omega"])
    ctrl._m2_mem[key] = {"n": 1, "gain": 0.0}
    c = ctrl._m2_prepare_roll(st, js, advance=False)
    check("T15", "M2 跳过已判无效的近似候选",
          bool(c is not None and int(ctrl._m2["i"]) == 1),
          {"candidate_index": None if c is None
           else int(ctrl._m2["i"]), "skipped_key": key})


def t16_handover_competitor_engage():
    ctrl = make_ctrl(ResearchController)
    arc = next(a for n, a in ctrl.junctions if n == "J2")
    force_entry(ctrl, "J2", 0.39, {"b153": {"d_mm": 0.56,
                                            "depth_mm": 0.81, "inside": True}},
                d_target=1.08, state="entered_competitor")
    st = make_st(s_w=arc + 0.34)
    engaged = ctrl._handover_engage_competitor(st)
    ok_b = bool(engaged == "J2" and ctrl.j2 is not None
                and ctrl.j2.get("name") == "J2"
                and ctrl.j2.get("phase") == "hold")
    ctrl2 = make_ctrl(ResearchController)
    force_entry(ctrl2, "J2", 0.0, {"b153": {"d_mm": 2.0,
                                            "depth_mm": 0.0, "inside": False}},
                state="transition")
    engaged2 = ctrl2._handover_engage_competitor(make_st(s_w=arc - 0.7))
    check("T16", "B 状态接管必须继续被捕获分岔的恢复",
          bool(ok_b and engaged2 is None and ctrl2.j2 is None),
          {"engaged": engaged,
           "phase": None if ctrl.j2 is None else ctrl.j2.get("phase"),
           "A_engaged": engaged2})


def t17_m3_support_dispatch():
    ctrl = make_ctrl(ResearchControllerM3)
    make_j2(ctrl, "m2_eval")
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.1, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    ctrl._m2 = ctrl._m2_new(st, js)
    ctrl._m2["phase"] = "exhausted"
    out1 = ctrl._m2_step(st)
    mode1 = (out1.get("log") or {}).get("mode", "")
    has_m3 = ctrl._m3 is not None
    out2 = ctrl._j2_step(st)
    mode2 = (out2.get("log") or {}).get("mode", "")
    v_c = float(np.asarray(out2["action"]).reshape(2, 2)[1, 0]) \
        if out2.get("action") is not None else None
    check("T17", "M3 支撑相位可被 _j2_step 正确分派",
          bool("m3_support" in mode1 and has_m3
               and "m3_support" in mode2 and v_c is not None and v_c != 0.0),
          {"mode1": mode1, "mode2": mode2, "v_c": v_c})


def t18_m2_flip_variant():
    os.environ.pop("RESEARCH_M2_FLIP", None)
    a = make_ctrl(ResearchControllerM2)
    make_j2(a, "approach")
    force_entry(a, "J2", 0.2, {"b153": {"d_mm": 1.0,
                                        "depth_mm": 0.1, "inside": False}})
    st = make_st()
    js = a._j2_state(st, "J2")
    m0 = a._m2_new(st, js)
    os.environ["RESEARCH_M2_FLIP"] = "1"
    b = make_ctrl(ResearchControllerM2)
    make_j2(b, "approach")
    force_entry(b, "J2", 0.2, {"b153": {"d_mm": 1.0,
                                        "depth_mm": 0.1, "inside": False}})
    js2 = b._j2_state(st, "J2")
    m1 = b._m2_new(st, js2)
    os.environ.pop("RESEARCH_M2_FLIP", None)
    s0 = [c["sign"] for c in m0["cands"]]
    s1 = [c["sign"] for c in m1["cands"]]
    check("T18", "M2 flip 变体只改变起始候选方向",
          bool(s0 == [-x for x in s1] and
               [c["rad"] for c in m0["cands"]] ==
               [c["rad"] for c in m1["cands"]]),
          {"normal": s0, "flip": s1})


def main() -> int:
    os.environ.setdefault("RESEARCH_OUTDIR",
                          tempfile.mkdtemp(prefix="research_test_"))
    tests = [t01_threshold_hysteresis, t02_clear_streak,
             t03_observation_incomplete, t04_approach_gate,
             t05_single_frame_entry, t06_jam_mouth, t07_budget_account,
             t08_no_progress_phase, t09_fast_traversal,
             t10_confirmation_timestamp, t11_reentry_after_last_competitor,
             t12_stepwise_positive_feed, t13_competitor_observation_complete,
             t14_m2_candidates, t15_m2_memory_skip,
             t16_handover_competitor_engage, t17_m3_support_dispatch,
             t18_m2_flip_variant]
    for fn in tests:
        try:
            fn()
        except Exception as exc:  # noqa: BLE001
            check(fn.__name__, "异常", False,
                  f"{type(exc).__name__}: {exc}\n{traceback.format_exc()}")
    n_pass = sum(1 for c in RESULTS["checks"] if c["status"] == "PASS")
    RESULTS["summary"] = {"n": len(RESULTS["checks"]), "pass": n_pass,
                          "fail": len(RESULTS["checks"]) - n_pass}
    out = RESEARCH / "results" / "offline_research_tests.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(RESULTS, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(json.dumps(RESULTS["summary"], ensure_ascii=False))
    return 0 if n_pass == len(RESULTS["checks"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
