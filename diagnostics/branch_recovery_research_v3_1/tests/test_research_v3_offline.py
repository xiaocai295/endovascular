"""V3 离线正负向测试（D31–D38），不启动 SOFA。

运行：python tests/test_research_v3_offline.py
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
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
from controller_v4 import LRConfig  # noqa: E402
from reference_path import BranchSet, Polyline, _arc_lengths, _curvature, _tangents  # noqa: E402
from research_controller import make_controller_class  # noqa: E402

RESULTS = {"schema": "branch_recovery_research_v3_1_offline", "checks": []}


def check(cid, name, cond, detail=""):
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "detail": str(detail)})
    print(f"[{st}] {cid} {name} {detail}")


def _task(name="task_branch_116.json"):
    return json.loads((UNIFIED / "tasks" / name).read_text(encoding="utf-8"))


def make_ctrl(mode="M2R", task_name="task_branch_116.json", variant=None,
              env=None):
    task = _task(task_name)
    rp = task["reference_path"]
    arr = np.load(ROOT / rp["file"]).astype(float) * 1000.0
    s = _arc_lengths(arr)
    ref = Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))
    bs = BranchSet(list(task["branch_set"]))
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
    old = {k: os.environ.get(k) for k in (
        "RESEARCH_VARIANT", "RESEARCH_OUTDIR", "RESEARCH_V3_INTERVENTION",
        "RESEARCH_V3_COMPAT_V2")}
    if variant:
        os.environ["RESEARCH_VARIANT"] = variant
    for k, v in (env or {}).items():
        os.environ[k] = str(v)
    os.environ["RESEARCH_OUTDIR"] = tempfile.mkdtemp(prefix="research_v3_ctrl_")
    cls = make_controller_class(mode)
    ctrl = cls(ref, juncs, rp["goal_mm"], entry_monitors=mons,
               limits=EntryLimits(), roll_sign=1.0, cfg=LRConfig(),
               step_dt=0.132, junction_checks=task["junction_checks"])
    for k, v in old.items():
        if v is None:
            os.environ.pop(k, None)
        else:
            os.environ[k] = v
    return ctrl


def force_entry(ctrl, junction, target_depth, comps, d_target=1.7,
                state="transition", complete=True):
    ctrl._cur_entry = {
        "junction": junction, "state": state, "s_w": 78.6,
        "target": "b48", "d_target_mm": float(d_target),
        "depth_target_mm": target_depth,
        "target_inside": bool(target_depth and target_depth > 0),
        "competitors": comps, "observation_complete": bool(complete),
        "competitor_entered": [], "cnt_target": 0, "cnt_comp": 0,
        "enter_depth_mm": 0.5, "enter_steps": 3,
    }


def make_j2(ctrl, phase="m2r_roll", name="J2", **over):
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


def make_st(s_w=78.6, xtip_w=84.0, xtip_c=80.5, lateral=0.3, cs=100,
            attribution=None, tip_w=None, tip_c=None, spatial=3.0,
            safety=True, s_c=78.0):
    if attribution is None:
        attribution = {"b48": 0.3, "b153": 1.2, "b156": 2.0}
    return {"s_w": float(s_w), "lateral_w": float(lateral), "s_c": float(s_c),
            "tip_w": (np.zeros(3) if tip_w is None else np.asarray(tip_w, float)),
            "tip_c": (np.zeros(3) if tip_c is None else np.asarray(tip_c, float)),
            "xtip_w": float(xtip_w), "xtip_c": float(xtip_c),
            "safety_ok": bool(safety), "attribution": attribution,
            "spatial": float(spatial),
            "vessel_clearance_at": lambda s, l: 1.0,
            "tan_w": np.array([0.0, 1.0, 0.0]),
            "tan_c": np.array([0.0, 1.0, 0.0]),
            "axis": np.array([0.0, 1.0, 0.0]),
            "bend": np.array([1.0, 0.0, 0.0]),
            "pure_roll_budget": 0, "clearance": {}, "tip_angle_deg": 0.0,
            "probe_done": True, "control_step": int(cs)}


def _m2(ctrl, st, js):
    if ctrl._m2 is None:
        ctrl._m2 = ctrl._m2r_new(st, js)
    return ctrl._m2


# ----------------------------------------------------------------------
def t01_memory_disabled():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    c1 = ctrl._m2r_prepare_roll(st, js, advance=False)
    ctrl._m2_mem["dummy"] = {"n": 9, "gain": 0.0}
    c2 = ctrl._m2r_prepare_roll(st, js, advance=True)
    check("T01", "候选记忆关闭：候选真实开始而非跳过",
          bool(c1 is not None and c2 is not None
               and int(m["attempted"]) == 2
               and int(m["skipped_noop"]) == 0),
          {"attempted": int(m["attempted"]),
           "skipped_noop": int(m["skipped_noop"])})


def t02_absolute_phase_cost():
    n = make_ctrl()
    make_j2(n)
    force_entry(n, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                        "depth_mm": 0.0, "inside": False}})
    st = make_st()
    js = n._j2_state(st, "J2")
    c = n._m2r_new(st, js)
    phases = [x["theta_deg"] for x in c["cands"]]
    f = make_ctrl(variant="M2R_FLIP")
    make_j2(f)
    force_entry(f, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                        "depth_mm": 0.0, "inside": False}})
    js2 = f._j2_state(st, "J2")
    c2 = f._m2r_new(st, js2)
    phases2 = [x["theta_deg"] for x in c2["cands"]]

    def cost(seq):
        cur = 0.0
        total = 0.0
        for p in seq:
            d = math.radians(p) - cur
            d = (d + math.pi) % (2 * math.pi) - math.pi
            total += abs(d)
            cur = math.radians(p)
        return total

    check("T02", "D33 绝对相位低累计成本顺序与 flip 顺序",
          bool(phases == [0.0, 30.0, 60.0, 90.0, -30.0, -60.0, -90.0]
               and phases2 == [0.0, -30.0, -60.0, -90.0, 30.0, 60.0, 90.0]
               and cost(phases) <= 8.0 and cost(phases2) <= 8.0),
          {"normal": phases, "flip": phases2,
           "cost_normal_rad": cost(phases), "cost_flip_rad": cost(phases2)})


def t03_push_exact_steps():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    m.update({"phase": "push", "left": 3})
    ctrl.j2["phase"] = "m2r_push"
    ctrl._clear_streak["J2"] = 3
    ctrl._clear_streak_step["J2"] = ctrl._step_idx
    positive = 0
    modes = []
    for _ in range(4):
        out = ctrl._m2r_step(st)
        modes.append((out.get("log") or {}).get("mode"))
        if out.get("action") is not None:
            a = np.asarray(out["action"]).reshape(2, 2)
            if float(a[0, 0]) > 0.0:
                positive += 1
    check("T03", "试探推进真实执行 3 步",
          positive == 3 and modes[-1] == "j2[J2:phase]:m2r_push_done",
          {"positive_steps": positive, "modes": modes})


def t04_support_exact_steps():
    ctrl = make_ctrl("M2R_SUPPORT")
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    st = make_st(xtip_w=10.0, xtip_c=7.5)
    js = ctrl._j2_state(st, "J2")
    ctrl._m3 = {"plan": {"kind": "retract", "v_c": -2.0, "steps": 8},
                "i": 0, "left": 8, "expo0": 2.5, "target_expo": 4.5,
                "xtip_w0": js.get("xtip_w"), "xtip_c0": js.get("xtip_c"),
                "tip_w0": st["tip_w"], "tip_c0": st["tip_c"],
                "s_c0": st["s_c"], "chord0": st["spatial"]}
    ctrl._m2r_support_i = 1
    ctrl.j2["phase"] = "m2r_support"
    n_neg = 0
    for _ in range(9):
        out = ctrl._m2r_support_step(st, js)
        if out.get("action") is not None:
            a = np.asarray(out["action"]).reshape(2, 2)
            if float(a[1, 0]) < 0.0:
                n_neg += 1
    check("T04", "支撑回撤真实执行 8 步",
          n_neg == 8,
          {"negative_v_c_steps": n_neg, "m3_left": ctrl._m3.get("left")
           if ctrl._m3 else None})


def t05_gain_per_candidate():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.2, {"b153": {"d_mm": 1.0,
                                           "depth_mm": 0.1, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    # 候选 1：+30°，最后一步动作前观测 err0=1.0；动作后第一帧 err=1.30
    m.update({"phase": "roll", "i": 0, "left": 2, "roll_rad": 0.0,
              "omega": 2.5,
              "cands": [{"theta_deg": 30.0, "target_phase_rad": 0.5236}],
              "err0": 1.0,
              "cand": {"index": 0, "theta_deg": 30.0, "clipped": False,
                       "status": "started", "candidate_actual_roll_rad": 0.0,
                       "candidate_roll_signed_rad": 0.0,
                       "candidate_roll_cmd_rad": 0.0}})
    ctrl._clear_streak["J2"] = 3
    ctrl._clear_streak_step["J2"] = ctrl._step_idx
    ctrl._base_phase_rad = 0.0
    m["ref_phase"] = 0.0
    out1 = ctrl._m2r_step(st)
    a1 = np.asarray(out1["action"]).reshape(2, 2)
    # 第二步（最后一滚转步）
    ctrl._base_phase_rad = 0.5236
    ctrl._m2r_step(st)
    # 动作后第一帧：err 1.30 → wrap(0.30)/0.5236
    ctrl._base_phase_rad = 0.5236
    ctrl._target_dir_error = lambda _st, _n: 1.30
    out2 = ctrl._m2r_step(st)
    g1 = m.get("g_local")
    exp1 = 0.30 / float(m["cand"]["candidate_roll_signed_rad"]) \
        if m["cand"].get("candidate_roll_signed_rad") else None
    # 候选 2：-30°，独立分母；历史累计滚转不参与
    m["i"] = 1
    m["roll_rad"] = 0.5236
    m["cands"].append({"theta_deg": -30.0, "target_phase_rad": -0.5236})
    ctrl._base_phase_rad = 0.0
    m["err0"] = 2.0
    c = ctrl._m2r_prepare_roll(st, js, advance=False)
    m["cand"]["candidate_actual_roll_rad"] = 0.20
    m["cand"]["candidate_roll_signed_rad"] = -0.20
    m["err0"] = 2.0
    m["phase"] = "push"
    m["post_roll_pending"] = True
    ctrl._target_dir_error = lambda _st, _n: 1.85
    ctrl._m2r_step(st)
    g2 = m.get("g_local")
    exp2 = (1.85 - 2.0) / (-0.20)
    check("T05", "D31 g_local 每候选独立且有符号、最后一步动作后用第一帧观测",
          bool(c is not None and g1 is not None and g2 is not None
               and abs(float(g1) - float(exp1)) < 1e-6
               and abs(float(g2) - float(exp2)) < 1e-6),
          {"g1": g1, "exp1": exp1, "g2": g2, "exp2": exp2,
           "roll_cum": m.get("roll_rad")})


def t06_arc_only_not_accepted():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.5,
                                           "depth_mm": 0.0, "inside": False}})
    st = make_st(s_w=79.6)
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    m.update({"phase": "eval", "anchor": {
        "depth": js.get("depth"), "d_target": js.get("d_target"),
        "d_sib": js.get("d_sib"), "s_w": float(js.get("s_w")) - 1.0,
        "xtip_w": 84.0}, "roll_rad": 0.0,
        "cand": {"theta_deg": 0.0, "clipped": False, "status": "roll_done"}})
    ctrl.j2["phase"] = "m2r_eval"
    out = ctrl._m2r_step(st)
    check("T06", "仅弧长增加不认证目标支引导成功",
          bool(ctrl._m2 is not None
               and str(ctrl.j2.get("phase")) != "approach2"
               and (m.get("last") or {}).get("verdict") == "transport_only"),
          {"phase": None if ctrl.j2 is None else ctrl.j2.get("phase"),
           "last": m.get("last")})


def t07_roll_budget_hard():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    m["i"] = 1
    m["roll_rad"] = float(ctrl.rec["m2r_max_roll_rad"]) - 0.01
    c = ctrl._m2r_prepare_roll(st, js, advance=False)
    check("T07", "单分岔滚转预算动作前硬裁剪",
          bool(c is None and m.get("budget_exhausted") is True),
          {"candidate": c, "budget_exhausted": m.get("budget_exhausted"),
           "roll_rad": m.get("roll_rad")})


def t08_no_duplicate_confirm():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 2.0, {"b153": {"d_mm": 1.5,
                                           "depth_mm": 0.0, "inside": False}})
    ctrl._cur_entry["target_inside"] = True
    ctrl._step_idx = 7
    js = ctrl._j2_state(make_st(), "J2")
    n1 = ctrl._entry_confirm(make_st(), js)
    n2 = ctrl._entry_confirm(make_st(), js)
    check("T08", "同一观测不重复累计进入确认帧",
          bool(n1 == 1 and n2 == 1),
          {"first": n1, "second": n2})


def t09_fast_traversal_no_oscillation():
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

    from research_monitor import ResearchEntryMonitor
    fb = FakeBase()
    mon = ResearchEntryMonitor(fb, {
        "enter_depth_mm": 0.5, "traversal_min_mm": 1.0,
        "traversal_confirm_depth_mm": 1.0, "traversal_lead_mm": 0.05})
    out = None
    for i, (d, inside) in enumerate(((0.6, True), (1.4, True),
                                     (0.7, False), (1.4, True))):
        fb.depth = d
        fb.inside = inside
        out = mon.update(i, np.zeros(3), 60.0 + 0.1 * i)
    check("T09", "快速穿越累计深度不因往复振荡虚增",
          bool(out is not None
               and abs(float(out.get("traversal_mm", -1)) - 0.8) < 1e-9
               and out.get("state") != "entered_target"),
          {"traversal_mm": out.get("traversal_mm") if out else None,
           "state": out.get("state") if out else None})


def _records(n=20):
    return [{"step": s, "arc_mm": 0.5 * s, "executed_substeps": 44,
             "action": [0.7, 0.0, 0.0, 0.0],
             "material_delta_mm": [0.1, 0.0],
             "arc_delta_mm": [0.05, 0.0],
             "branch": {"nearest": "b48",
                        "distances_mm": {"b48": 0.5, "b153": 2.0}}}
            for s in range(n)]


def _row(step, state, depth, comp_depth=0.0, comp_inside=False,
         complete=True):
    comps = ({"b153": {"d_mm": 2.0, "depth_mm": comp_depth,
                       "inside": comp_inside}} if complete else {})
    return {"junction": "J2", "state": state, "step": step,
            "decision_step": step + 1, "control_step": step + 1,
            "s_w": 0.5 * step, "target": "b48", "d_target_mm": 0.8,
            "depth_target_mm": depth, "target_inside": depth >= 0.5,
            "competitors": comps, "observation_complete": complete,
            "competitor_entered": [], "cnt_target": 0, "cnt_comp": 0}


def t10_reentry_requires_exit():
    recs = _records(20)
    rows = []
    for i in range(20):
        if 2 <= i <= 4:
            stt, dep, cp = "entered_target", 1.5, 0.0
        elif 6 <= i <= 8:
            stt, dep, cp = "entered_competitor", 0.0, 2.0
        elif 12 <= i <= 14:
            stt, dep, cp = "entered_target", 1.5, 0.5
        else:
            stt, dep, cp = "transition", 0.0, (0.5 if i >= 9 else 0.0)
        rows.append(_row(i, stt, dep, comp_depth=cp,
                         comp_inside=(stt == "entered_competitor")))
    ev = EE.evaluate_entry_log(rows, [("J2", 2.0)], records=recs,
                               exit_depth_mm=0.40)
    r = ev["junctions"]["J2"]
    cr = r.get("competitor_recovery") or {}
    check("T10", "重进入必须具有完整退出证据",
          bool(cr.get("recovered_to_target") is not True
               and "reentry_without_confirmed_exit"
               in (r.get("events") or {}).get("reasons", [])),
          {"recovered": cr.get("recovered_to_target"),
           "reasons": (r.get("events") or {}).get("reasons")})


def t11_support_dispatch():
    ctrl = make_ctrl("M2R_SUPPORT")
    make_j2(ctrl, phase="m2r_support")
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    ctrl._m3 = {"plan": {"kind": "retract", "v_c": -2.0, "steps": 8},
                "i": 0, "left": 2, "expo0": 2.5, "target_expo": 4.5}
    out = ctrl._j2_step(make_st())
    mode = (out.get("log") or {}).get("mode")
    check("T11", "M2-R-support 相位被 _j2_step 正确分派",
          bool(mode is not None and "m2r_support" in mode),
          {"mode": mode})


def t12_variant_fingerprint():
    a = make_ctrl("M2R", variant="M2R")
    b = make_ctrl("M2R", variant="M2R_FLIP")
    ma = json.loads((a._outdir / "research_manifest.json").read_text())
    mb = json.loads((b._outdir / "research_manifest.json").read_text())
    check("T12", "M2-R-flip 与 intervention 进入策略指纹",
          bool(a._m2r_flip is False and b._m2r_flip is True
               and ma.get("variant") == "M2R"
               and mb.get("variant") == "M2R_FLIP"
               and ma.get("m2r_flip") is False
               and mb.get("m2r_flip") is True
               and "intervention" in ma and "v3_effective" in ma),
          {"a": [ma.get("variant"), ma.get("m2r_flip")],
           "b": [mb.get("variant"), mb.get("m2r_flip")]})


def t13_prefix_observation_isolation():
    ctrl = make_ctrl()
    ctrl._step_idx = 0
    ctrl._last_control_step = 5
    before_j2 = ctrl.j2
    before_stop = ctrl.stop_reason
    ctrl._observe_prefix(make_st(cs=5), 5)
    check("T13", "前缀观测不运行影子决策",
          bool(ctrl.j2 is before_j2 and ctrl.stop_reason == before_stop
               and len(ctrl.entry_log) > 0),
          {"j2": ctrl.j2, "stop": ctrl.stop_reason,
           "entry_log": len(ctrl.entry_log)})


# ----------------------------------------------------------------------
# D31–D38
# ----------------------------------------------------------------------
def t31_roll_evidence_per_candidate():
    """D31：连续两个不同方向候选，各自记录纯滚转前状态与有符号增量。"""
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.2, {"b153": {"d_mm": 1.0,
                                           "depth_mm": 0.1, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    m.update({"phase": "roll", "i": 0, "left": 1, "roll_rad": 0.0,
              "cands": [{"theta_deg": 30.0, "target_phase_rad": 0.5236}],
              "err0": 0.5, "omega": 2.5,
              "cand": {"index": 0, "theta_deg": 30.0, "clipped": False,
                       "status": "started", "candidate_actual_roll_rad": 0.0,
                       "candidate_roll_signed_rad": 0.0,
                       "candidate_roll_cmd_rad": 0.0}})
    ctrl._clear_streak["J2"] = 3
    ctrl._clear_streak_step["J2"] = ctrl._step_idx
    ctrl._base_phase_rad = 0.0
    m["ref_phase"] = 0.0
    ctrl._m2r_step(st)
    c1_roll = float(m["cand"]["candidate_actual_roll_rad"])
    ctrl._target_dir_error = lambda _st, _n: 0.8
    ctrl._m2r_step(st)
    g1 = m.get("g_local")
    # 第二个候选：反向 -30°，从 +30° 出发
    m["i"] = 1
    m["roll_rad"] = c1_roll
    m["cands"].append({"theta_deg": -30.0, "target_phase_rad": -0.5236})
    ctrl._base_phase_rad = 0.5236
    ctrl._err0 = 0.8
    ctrl._m2r_prepare_roll(st, js, advance=False)
    c2_begin = dict(m["cand"])
    m["cand"]["candidate_actual_roll_rad"] = 1.0
    m["cand"]["candidate_roll_signed_rad"] = -1.0
    m["phase"] = "push"
    m["post_roll_pending"] = True
    ctrl._target_dir_error = lambda _st, _n: 2.2
    ctrl._m2r_step(st)
    g2 = m.get("g_local")
    check("T31", "D31 每候选独立：不同方向候选使用本候选有符号滚转与 wrap 误差",
          bool(c2_begin.get("theta_deg") == -30.0
               and c2_begin.get("clipped") is False
               and abs(float(c2_begin.get("planned_delta", 0.0))
                       + 1.0472) < 1e-3
               and g1 is not None and g2 is not None
               and abs(float(g2) - ((2.2 - 0.8) / (-1.0))) < 1e-6),
          {"c1_roll": c1_roll, "g1": g1, "c2_begin": c2_begin,
           "g2": g2, "expected_g2": (2.2 - 0.8) / (-1.0)})


def t32_geometry_advantage_and_look0():
    ctrl = make_ctrl("M2R_GEOMETRY")
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.1, {"b153": {"d_mm": 1.6,
                                           "depth_mm": 0.0, "inside": False}},
                d_target=0.8)
    st = make_st(tip_w=[0.0, 0.0, 0.0])
    js = ctrl._j2_state(st, "J2")
    ctrl._target_lookahead = lambda *a, **k: np.array([0.0, 1.0, 0.0])
    a = ctrl._m2r_anchor(st, js)
    m = {"junction": "J2", "anchor": a}
    check("T32a", "D32 0° 纯推进候选具有 d_look0",
          a.get("d_look0") is not None,
          {"d_look0": a.get("d_look0"), "look0": a.get("look0")})
    # 目标距离改善、优势扩大 → 接受
    js1 = dict(js)
    js1.update({"d_target": 0.75, "d_sib": 1.75})
    st1 = make_st(tip_w=[0.0, 0.85, 0.0])
    ok1 = ctrl._m2r_accept_extra(st1, js1, m)
    # 优势变差 → 拒绝
    js2 = dict(js)
    js2.update({"d_target": 0.80, "d_sib": 1.50})
    st2 = make_st(tip_w=[0.0, 0.85, 0.0])
    ok2 = ctrl._m2r_accept_extra(st2, js2, m)
    check("T32b", "D32 距离优势按变化方向判定（改善接受/恶化拒绝）",
          bool(ok1 is True and ok2 is False),
          {"ok_improved": ok1, "ok_worse": ok2,
           "d_adv_before": 1.6 - 0.85, "d_adv_1": 1.75 - 0.75,
           "d_adv_2": 1.55 - 0.80})


def t33_clip_and_status():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    m["i"] = 1
    m["roll_rad"] = float(ctrl.rec["m2r_max_roll_rad"]) - 0.10
    c = ctrl._m2r_prepare_roll(st, js, advance=False)
    cand = m.get("cand") or {}
    check("T33a", "D33 裁剪候选记录 planned/achieved/clipped 状态",
          bool(c is not None and cand.get("clipped") is True
               and cand.get("status") == "clipped"
               and abs(float(cand.get("planned_delta", 0.0)) - 0.10) < 1e-6
               and abs(float(cand.get("planned_target_phase_rad", 0.0))
                       - 0.10) < 1e-6),
          {"cand": cand})
    # 预算不足时不启动候选
    m["roll_rad"] = float(ctrl.rec["m2r_max_roll_rad"]) - 0.001
    m["i"] = 2
    c2 = ctrl._m2r_prepare_roll(st, js, advance=False)
    check("T33b", "D33 预算不足不得把候选标记为已验证",
          bool(c2 is None and m.get("budget_exhausted") is True),
          {"candidate": c2, "budget": m.get("budget_exhausted")})


def t34_full_chain_entry_once():
    ctrl = make_ctrl()
    make_j2(ctrl, phase="approach2", left=24)
    force_entry(ctrl, "J2", 2.0, {"b153": {"d_mm": 1.5,
                                           "depth_mm": 0.0, "inside": False}})
    ctrl._cur_entry["target_inside"] = True
    ctrl._cur_entry["state"] = "entered_target"
    ctrl.prac_on = True
    ctrl._update_entry = lambda st: ctrl._cur_entry
    frames = []
    success = None
    for i in range(5):
        st = make_st(s_w=79.0 + 0.05 * i, cs=300 + i)
        out = ctrl.step(st)
        frames.append(int(ctrl._entry_frames.get("J2", 0)))
        if out.get("log", {}).get("mode") == "j2_restore":
            success = i + 1
            break
    events = [e for e in ctrl.j2_events
              if e.get("event") == "entry_confirm_frame"]
    idx = [int(e.get("frame_index")) for e in events]
    check("T34", "D34 完整继承链：三帧确认唯一、无父类重复计数",
          bool(success == 3 and frames[:3] == [1, 2, 3]
               and idx[:3] == [1, 2, 3] and len(idx) == 3),
          {"success_step": success, "frames": frames,
           "event_frames": idx})


def t35_budget_unified():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    ctrl._rec_cum["retract_mm"] = float(
        ctrl.rec["max_cum_retract_mm"]) - 0.05
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    out = ctrl._j2_action(st, -0.7, 0.0, -0.7, "release")
    stopped = bool(out.get("action") is None
                   and "retract_exhausted" in str(out.get("stop")))
    # 分岔累计预算不因新候选/支撑重置
    ctrl2 = make_ctrl("M2R_SUPPORT")
    make_j2(ctrl2)
    force_entry(ctrl2, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                            "depth_mm": 0.0, "inside": False}})
    ctrl2._rec_cum["junction_steps"] = {"J2": 7}
    ctrl2._rec_cum["retract_mm"] = 3.0
    st2 = make_st()
    js2 = ctrl2._j2_state(st2, "J2")
    ctrl2._m2 = ctrl2._m2r_new(st2, js2)
    ctrl2._m3 = {"plan": {"kind": "retract", "v_c": -2.0, "steps": 8},
                 "i": 0, "left": 0, "expo0": 2.5, "target_expo": 4.5,
                 "xtip_w0": 84.0, "xtip_c0": 80.5, "tip_w0": np.zeros(3),
                 "tip_c0": np.zeros(3), "s_c0": 78.0, "chord0": 3.0}
    ctrl2._m2r_exhausted = lambda *a, **k: None
    try:
        ctrl2._m2r_support_step(st2, js2)
    except Exception:
        pass
    check("T35", "D35 同一动作导丝+导管回撤统一预检；分岔预算不重置",
          bool(stopped and ctrl2._rec_cum["junction_steps"].get("J2") == 7
               and abs(float(ctrl2._rec_cum["retract_mm"]) - 3.0) < 1e-9),
          {"stopped": stopped, "stop": out.get("stop"),
           "junction_steps": ctrl2._rec_cum.get("junction_steps"),
           "retract_mm": ctrl2._rec_cum.get("retract_mm")})


def _support_cycle(ctrl, kind, v_c, n_steps, chord_sign):
    st0 = make_st(xtip_w=84.0, xtip_c=80.5, tip_w=[0, 2.5, 0],
                  tip_c=[0, 0, 0], spatial=3.0, s_c=78.0)
    js0 = ctrl._j2_state(st0, "J2")
    ctrl._m3 = {"plan": {"kind": kind, "v_c": v_c, "steps": n_steps},
                "i": 0, "left": n_steps, "expo0": js0["expo"],
                "target_expo": js0["expo"] + (
                    2.0 if kind == "retract" else -1.5),
                "xtip_w0": js0["xtip_w"], "xtip_c0": js0["xtip_c"],
                "tip_w0": st0["tip_w"], "tip_c0": st0["tip_c"],
                "s_c0": st0["s_c"], "chord0": st0["spatial"]}
    ctrl.j2["phase"] = "m2r_support"
    xtip_c = float(js0["xtip_c"])
    s_c = float(st0["s_c"])
    for i in range(n_steps):
        xtip_c += float(v_c) * ctrl.step_dt
        s_c += float(v_c) * ctrl.step_dt
        st = make_st(xtip_w=84.0, xtip_c=xtip_c,
                     tip_w=[0, 2.5, 0],
                     tip_c=[0, chord_sign * 0.132 * (i + 1), 0],
                     spatial=3.0 + chord_sign * 0.132 * (i + 1),
                     s_c=s_c)
        js = ctrl._j2_state(st, "J2")
        ctrl._m2r_support_step(st, js)
    st1 = make_st(xtip_w=84.0, xtip_c=xtip_c,
                  tip_w=[0, 2.5, 0],
                  tip_c=[0, chord_sign * 0.132 * n_steps, 0],
                  spatial=3.0 + chord_sign * 0.132 * n_steps, s_c=s_c)
    js1 = ctrl._j2_state(st1, "J2")
    ctrl._m2r_support_step(st1, js1)
    ev = [e for e in ctrl.j2_events if e.get("event") == "m2r_support_end"]
    return ev[-1] if ev else {}


def t36_support_direction():
    ctrl = make_ctrl("M2R_SUPPORT")
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                           "depth_mm": 0.0, "inside": False}})
    ctrl._m2r_exhausted = lambda *a, **k: None
    good = _support_cycle(ctrl, "retract", -2.0, 8, chord_sign=+1.0)
    ctrl2 = make_ctrl("M2R_SUPPORT")
    make_j2(ctrl2)
    force_entry(ctrl2, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                            "depth_mm": 0.0, "inside": False}})
    ctrl2._m2r_exhausted = lambda *a, **k: None
    bad = _support_cycle(ctrl2, "retract", -2.0, 8, chord_sign=-1.0)
    check("T36", "D36 支撑认证要求方向/误差/导管位移/自由段几何一致",
          bool(good.get("verified") is True
               and bad.get("verified") is False
               and good.get("direction_ok") is True
               and bad.get("chord_ok") is False),
          {"good": {k: good.get(k) for k in (
              "verified", "direction_ok", "error_ok", "cath_ok",
              "chord_ok", "achieved_mm", "target_mm")},
           "bad": {k: bad.get(k) for k in (
               "verified", "direction_ok", "error_ok", "cath_ok",
               "chord_ok", "achieved_mm", "target_mm")}})


def t37_fail_closed_priority():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 2.0, {"b153": {"d_mm": 1.5,
                                           "depth_mm": 0.0, "inside": False}})
    ctrl._cur_entry["target_inside"] = True
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    ok1, why1 = ctrl._entry_observation_ok(st, js)
    ctrl._cur_entry["observation_complete"] = False
    ok2, why2 = ctrl._entry_observation_ok(st, js)
    st_unsafe = make_st(safety=False)
    ok3, why3 = ctrl._entry_observation_ok(st_unsafe, js)
    # 拓扑：最近分支为竞争支 → 不得清空
    ctrl._cur_entry["observation_complete"] = True
    ctrl._last_st = make_st(attribution={"b48": 1.2, "b153": 0.3, "b156": 2})
    ctrl._clear_streak["J2"] = 2
    ctrl._clear_streak_step["J2"] = ctrl._step_idx - 1
    clear, info = ctrl._competitors_clear("J2")
    # 判定优先级：不完整 + 竞争支 → incomplete
    ctrl._m2 = ctrl._m2r_new(st, js)
    ctrl._m2.update({"phase": "eval", "anchor": ctrl._m2r_anchor(st, js),
                     "cand": {"theta_deg": 0.0, "status": "roll_done"}})
    ctrl.j2["phase"] = "m2r_eval"
    ctrl._cur_entry["observation_complete"] = False
    out_inc = ctrl._m2r_step(make_st(safety=True))
    ctrl2 = make_ctrl()
    make_j2(ctrl2)
    force_entry(ctrl2, "J2", 0.0, {"b153": {"d_mm": 1.2,
                                            "depth_mm": 0.0, "inside": True}})
    st2 = make_st(safety=True)
    js2 = ctrl2._j2_state(st2, "J2")
    ctrl2._m2 = ctrl2._m2r_new(st2, js2)
    ctrl2._m2.update({"phase": "eval", "anchor": ctrl2._m2r_anchor(st2, js2),
                      "cand": {"theta_deg": 0.0, "status": "roll_done"}})
    ctrl2.j2["phase"] = "m2r_eval"
    ctrl2._cur_entry["observation_complete"] = False
    out_pri = ctrl2._m2r_step(st2)
    reason = (out_pri.get("stop") or "")
    check("T37", "D37 缺失观测 fail closed；拓扑不一致不得清空；优先级正确",
          bool(ok1 is True and ok2 is False and why2 == "observation_incomplete"
               and ok3 is False and why3 == "safety_not_ok"
               and clear is False
               and "incomplete" in str(out_inc.get("stop"))
               and "incomplete" in reason),
          {"ok_complete": ok1, "ok_incomplete": [ok2, why2],
           "ok_unsafe": [ok3, why3], "clear_topology": [clear, info],
           "inc_stop": out_inc.get("stop"), "priority_stop": reason})


def t38_tools_accounting():
    tmp = Path(tempfile.mkdtemp(prefix="research_v3_fixture_"))
    run = tmp / "v3_fixture_E1"
    run.mkdir(parents=True, exist_ok=True)
    events = [
        {"event": "m2r_candidate_begin", "control_step": 10,
         "candidate": 0, "theta_deg": 0.0, "steps": 0, "clipped": False},
        {"event": "m2r_candidate_eval", "control_step": 14,
         "candidate": 0, "verdict": "approach", "planned_delta_rad": 0.0,
         "d_depth": 0.2, "d_s": 0.2},
        {"event": "m2r_candidate_begin", "control_step": 15,
         "candidate": 1, "theta_deg": 30.0, "steps": 2, "clipped": True},
        {"event": "m2r_candidate_interrupted", "control_step": 16,
         "candidate": 1},
        {"event": "m2r_candidate_eval", "control_step": 20,
         "candidate": 1, "verdict": "reject", "planned_delta_rad": 0.1,
         "d_depth": 0.0, "d_s": 0.0},
        {"event": "m2r_candidate_noop_phase", "control_step": 20,
         "candidate": 2},
        {"event": "m2r_support_begin", "control_step": 21, "support": 0},
        {"event": "m2r_support_end", "control_step": 29, "support": 0,
         "verified": True},
    ]
    (run / "research_events.jsonl").write_text(
        "\n".join(json.dumps(e) for e in events) + "\n", encoding="utf-8")
    recs = []
    for s in range(0, 31):
        recs.append({"step": s, "arc_mm": 78.0 + 0.01 * s,
                     "executed_substeps": 44, "action": [0.7, 0, 0, 0],
                     "material_delta_mm": [0.0924, 0.0],
                     "arc_delta_mm": [0.02, 0.0],
                     "rotation_delta_rad": [0.0, 0.0],
                     "xtips_mm": [84.0, 80.5],
                     "tip_pos_mm": [0, 0, 0],
                     "safety": {"ok": True, "min_surface_gap": 0.1},
                     "branch": {"nearest": "b48", "margin_mm": 0.1},
                     "controller": {"j2": {"phase": "approach2"}}})
    (run / "run_nav.json").write_text(json.dumps(
        {"summary": {"stop_reason": "max_nav_steps"}, "records": recs}),
        encoding="utf-8")
    import csv as _csv
    with open(run / "actions.csv", "w", newline="", encoding="utf-8") as fh:
        w = _csv.writer(fh)
        w.writerow(["step", "v_w_cmd", "w_w_cmd", "v_c_cmd", "w_c_cmd",
                    "d_xtip_w", "d_xtip_c"])
        for s in range(1, 31):
            w.writerow([s, 0.7, 0.0, 0.0, 0.0, 0.0924, 0.0])
    (run / "research_manifest.json").write_text(json.dumps({
        "variant": "M2R", "intervention": "E1", "m2r_flip": False,
        "sources": {"a": "1"},
        "m2_effective": {"m2r_phases_deg": [0, 30, 60, 90, -30, -60, -90]},
        "prefix": {"n_prefix": 5, "handover_step": 6,
                   "handover_expected": {"arc_mm": 78.05, "xtip_w": 84.0,
                                        "tip_pos_mm": [0, 0, 0]}},
    }), encoding="utf-8")
    (run / "research_versions.json").write_text(json.dumps({
        "variant": "M2R", "intervention": "E1", "m2r_flip": False,
        "research_policy_hash": "x", "research_sources": {"a": "1"},
    }), encoding="utf-8")
    cs = subprocess.run(
        [sys.executable, str(RESEARCH / "tools/candidate_summary.py"),
         "--root", str(tmp), "--out-csv", str(tmp / "cand.csv"),
         "--out-summary", str(tmp / "cand.json")],
        capture_output=True, text=True)
    ck = subprocess.run(
        [sys.executable, str(RESEARCH / "tools/check_consistency.py"),
         "--run-dir", str(run), "--out", str(tmp / "cons.json")],
        capture_output=True, text=True)
    summ = json.loads((tmp / "cand.json").read_text()) if \
        (tmp / "cand.json").exists() else {}
    cons = json.loads((tmp / "cons.json").read_text()) if \
        (tmp / "cons.json").exists() else {}
    s0 = (summ.get(run.name) or {})
    check("T38", "D38 completed/accepted 分离且 n_material_mismatch 实际计数",
          bool(cs.returncode == 0 and ck.returncode in (0, 1)
               and s0.get("started") == 2 and s0.get("evaluated") == 2
               and s0.get("accepted") == 1 and s0.get("rejected") == 1
               and s0.get("interrupted") == 1 and s0.get("clipped") == 1
               and s0.get("noop") == 1 and s0.get("support_verified") == 1
               and cons.get("counts", {}).get("n_material_mismatch") == 0
               and cons.get("counts", {}).get("handover_arc_err_mm")
               is not None),
          {"summary": s0, "counts": cons.get("counts"),
           "cs_err": cs.stderr[-400:], "ck_err": ck.stderr[-400:]})


def t39_b22_entry_gate():
    """D37 关键反例：b22 第 384 步口部重叠不得触发回撤。"""
    def _setup(compat):
        env = {"RESEARCH_V3_COMPAT_V2": "1"} if compat else {
            "RESEARCH_V3_COMPAT_V2": "0"}
        ctrl = make_ctrl(env=env)
        make_j2(ctrl, phase="approach2", left=24)
        force_entry(ctrl, "J2", 0.734, {"b153": {"d_mm": 1.232,
                                                 "depth_mm": 0.45,
                                                 "inside": False}},
                    d_target=0.828)
        ctrl._cur_entry["target_inside"] = True
        ctrl._cur_entry["state"] = "entered_target"
        ctrl._clear_streak["J2"] = 0
        ctrl._last_st = make_st(
            attribution={"b48": 0.828, "b153": 1.232, "b156": 2.0},
            s_w=84.33)
        st = make_st(s_w=84.33, attribution={
            "b48": 0.828, "b153": 1.232, "b156": 2.0})
        out = ctrl._j2_step(st)
        return ctrl, out

    ctrl_v3, out_v3 = _setup(False)
    ctrl_v2, out_v2 = _setup(True)
    mode_v3 = str((out_v3.get("log") or {}).get("mode") or "")
    mode_v2 = str((out_v2.get("log") or {}).get("mode") or "")
    a_v3 = (out_v3.get("action") is not None
            and float(np.asarray(out_v3["action"]).reshape(2, 2)[0, 0]) > 0.0)
    check("T39", "D37 b22 口部竞争支深度 0.45/距离优势为正：v3 继续推进，v2 回撤",
          bool(a_v3 and "approach2" in mode_v3
               and (out_v2.get("action") is None
                    or "release" in mode_v2)),
          {"v3_mode": mode_v3, "v3_forward": a_v3,
           "v2_mode": mode_v2, "v2_stop": out_v2.get("stop")})


def t40_push_forward_permission():
    """E1b：b137 第189步 push 相位竞争支仅投影越口（0.475 mm），
    但 dS=1.440 > dT=0.911（非真实捕获）→ E1b 继续推进，E1 回撤。"""
    def _setup(interv):
        ctrl = make_ctrl(task_name="task_branch_137.json",
                         env={"RESEARCH_V3_INTERVENTION": interv})
        make_j2(ctrl, phase="push", left=3)
        force_entry(ctrl, "J2", 0.984,
                    {"b48": {"d_mm": 1.440, "depth_mm": 0.475,
                             "inside": False}},
                    d_target=0.911)
        ctrl._clear_streak["J2"] = 0
        st = make_st(s_w=79.373, xtip_w=83.6,
                     attribution={"b153": 0.911, "b48": 1.440,
                                  "b156": 2.0}, safety=True)
        ctrl._last_st = st
        return ctrl, ctrl._j2_step(st)

    c1, o1 = _setup("E1")
    e1b, o1b = _setup("E1b")
    m1 = str((o1.get("log") or {}).get("mode") or "")
    m1b = str((o1b.get("log") or {}).get("mode") or "")
    a1b = (float(np.asarray(o1b["action"]).reshape(2, 2)[0, 0])
           if o1b.get("action") is not None else None)
    check("T40", "E1b push 相位按真实捕获门控：b137 第189步继续推进、E1 回撤",
          bool("release" in m1 and a1b is not None and a1b > 0.0
               and m1b.endswith("push") and int(e1b.j2.get("left", 0)) == 2),
          {"e1_mode": m1, "e1b_mode": m1b, "e1b_v": a1b,
           "e1b_left": int(e1b.j2.get("left", 0))})

    # 负向：同一 push 相位下若竞争支真实捕获（深度≥0.50 且 dS<dT−0.05），
    # E1b 必须仍然回撤，不得因放宽门控而放行推进。
    ctrl = make_ctrl(task_name="task_branch_137.json",
                     env={"RESEARCH_V3_INTERVENTION": "E1B"})
    make_j2(ctrl, phase="push", left=3)
    force_entry(ctrl, "J2", 0.984,
                {"b48": {"d_mm": 0.620, "depth_mm": 0.640, "inside": True}},
                d_target=0.911)
    ctrl._clear_streak["J2"] = 0
    st = make_st(s_w=79.373, xtip_w=83.6,
                 attribution={"b48": 0.620, "b153": 0.911, "b156": 2.0})
    ctrl._last_st = st
    out_neg = ctrl._j2_step(st)
    m_neg = str((out_neg.get("log") or {}).get("mode") or "")
    check("T40b", "E1b 不削弱真实捕获：竞争支深度 0.64/距离优势为负仍回撤",
          bool("release" in m_neg
               and str(ctrl.j2.get("release_reason", "")).startswith("push_")),
          {"mode": m_neg,
           "release_reason": ctrl.j2.get("release_reason")})


def main() -> int:
    os.environ.setdefault("RESEARCH_OUTDIR",
                          tempfile.mkdtemp(prefix="research_v3_test_"))
    os.environ.setdefault("RESEARCH_MODE", "M2R")
    tests = [t01_memory_disabled, t02_absolute_phase_cost,
             t03_push_exact_steps, t04_support_exact_steps,
             t05_gain_per_candidate, t06_arc_only_not_accepted,
             t07_roll_budget_hard, t08_no_duplicate_confirm,
             t09_fast_traversal_no_oscillation, t10_reentry_requires_exit,
             t11_support_dispatch, t12_variant_fingerprint,
             t13_prefix_observation_isolation,
             t31_roll_evidence_per_candidate,
             t32_geometry_advantage_and_look0, t33_clip_and_status,
             t34_full_chain_entry_once, t35_budget_unified,
             t36_support_direction, t37_fail_closed_priority,
             t38_tools_accounting, t39_b22_entry_gate,
             t40_push_forward_permission]
    for fn in tests:
        try:
            fn()
        except Exception as exc:  # noqa: BLE001
            import traceback
            check(fn.__name__, "异常", False,
                  f"{type(exc).__name__}: {exc}\n{traceback.format_exc()}")
    n_pass = sum(1 for c in RESULTS["checks"] if c["status"] == "PASS")
    RESULTS["summary"] = {"n": len(RESULTS["checks"]), "pass": n_pass,
                          "fail": len(RESULTS["checks"]) - n_pass}
    out = RESEARCH / "results" / "offline_v3_1_tests.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(RESULTS, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(json.dumps(RESULTS["summary"], ensure_ascii=False))
    return 0 if n_pass == len(RESULTS["checks"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
