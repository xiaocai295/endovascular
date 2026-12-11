"""M2-R 离线负向测试（F01–F08），不启动 SOFA。

运行：python tests/test_research_v2_offline.py
"""
from __future__ import annotations

import json
import os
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

RESULTS = {"schema": "branch_recovery_research_v2_offline", "checks": []}


def check(cid, name, cond, detail=""):
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "detail": str(detail)})
    print(f"[{st}] {cid} {name} {detail}")


def _task(name="task_branch_116.json"):
    return json.loads((UNIFIED / "tasks" / name).read_text(encoding="utf-8"))


def make_ctrl(mode="M2R", task_name="task_branch_116.json", variant=None):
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
    old_v = os.environ.get("RESEARCH_VARIANT")
    if variant:
        os.environ["RESEARCH_VARIANT"] = variant
    os.environ["RESEARCH_OUTDIR"] = tempfile.mkdtemp(prefix="research_v2_ctrl_")
    cls = make_controller_class(mode)
    ctrl = cls(ref, juncs, rp["goal_mm"], entry_monitors=mons,
               limits=EntryLimits(), roll_sign=1.0, cfg=LRConfig(),
               step_dt=0.132, junction_checks=task["junction_checks"])
    if old_v is None:
        os.environ.pop("RESEARCH_VARIANT", None)
    else:
        os.environ["RESEARCH_VARIANT"] = old_v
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


def make_st(s_w=78.6, xtip_w=84.0, xtip_c=80.5, lateral=0.3, cs=100):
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
    # 标记一个“无效记忆”也不应影响候选执行（F01 关闭记忆）
    ctrl._m2_mem["dummy"] = {"n": 9, "gain": 0.0}
    c2 = ctrl._m2r_prepare_roll(st, js, advance=True)
    check("T01", "候选记忆关闭：候选真实开始而非跳过",
          bool(c1 is not None and c2 is not None
               and int(m["attempted"]) == 2
               and int(m["skipped_noop"]) == 0),
          {"attempted": int(m["attempted"]),
           "skipped_noop": int(m["skipped_noop"])})


def t02_absolute_phase_coverage():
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
    check("T02", "绝对相位候选覆盖 0/±30/±60/±90，flip 只改顺序",
          bool(phases == [0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0]
               and phases2 == [0.0, -30.0, 30.0, -60.0, 60.0, -90.0, 90.0]
               and len(set(phases)) == 7),
          {"normal": phases, "flip": phases2})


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
                "i": 0, "left": 8, "expo0": 2.5, "target_expo": 4.5}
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
          {"negative_v_c_steps": n_neg, "m3": ctrl._m3})


def t05_gain_pure_roll_only():
    ctrl = make_ctrl()
    make_j2(ctrl)
    force_entry(ctrl, "J2", 0.2, {"b153": {"d_mm": 1.0,
                                           "depth_mm": 0.1, "inside": False}})
    st = make_st()
    js = ctrl._j2_state(st, "J2")
    m = _m2(ctrl, st, js)
    m.update({"phase": "roll", "left": 1, "planned_delta": 0.5,
              "omega": 2.5, "err0": 1.0, "roll_rad": 0.0,
              "anchor": {"depth": 0.2, "d_target": 1.0, "d_sib": 2.0,
                         "s_w": 78.6, "xtip_w": 84.0},
              "cands": [{"theta_deg": 30.0, "target_phase_rad": 0.5236}],
              "i": 0})
    ctrl._clear_streak["J2"] = 3
    ctrl._clear_streak_step["J2"] = ctrl._step_idx
    out = ctrl._m2r_step(st)
    g = m.get("g_local")
    expect = ((float(m["post_roll_err"]) - 1.0) / float(m["roll_rad"])
              if m.get("post_roll_err") is not None
              and float(m["roll_rad"]) > 1e-9 else None)
    check("T05", "滚转增益只用本次纯滚转前后误差",
          bool(out.get("action") is not None and g is not None
               and expect is not None and abs(float(g) - expect) < 1e-9),
          {"g_local": g, "expect": expect,
           "roll_rad": m.get("roll_rad"),
           "post_roll_err": m.get("post_roll_err")})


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
        "xtip_w": 84.0}, "roll_rad": 0.0})
    ctrl.j2["phase"] = "m2r_eval"
    out = ctrl._m2r_step(st)
    log = out.get("log") or {}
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
    m["i"] = 1  # 跳过 0° 纯推进候选，测试非零滚转候选的预算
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
            # 目标支已“进入”，但竞争支深度始终 0.5 ≥ exit 0.40：
            # 没有完整退出证据，重进入不得认证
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
    check("T12", "M2-R-flip 进入策略指纹",
          bool(a._m2r_flip is False and b._m2r_flip is True
               and ma.get("variant") == "M2R"
               and mb.get("variant") == "M2R_FLIP"
               and ma.get("m2r_flip") is False
               and mb.get("m2r_flip") is True),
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


def main() -> int:
    os.environ.setdefault("RESEARCH_OUTDIR",
                          tempfile.mkdtemp(prefix="research_v2_test_"))
    os.environ.setdefault("RESEARCH_MODE", "M2R")
    tests = [t01_memory_disabled, t02_absolute_phase_coverage,
             t03_push_exact_steps, t04_support_exact_steps,
             t05_gain_pure_roll_only, t06_arc_only_not_accepted,
             t07_roll_budget_hard, t08_no_duplicate_confirm,
             t09_fast_traversal_no_oscillation, t10_reentry_requires_exit,
             t11_support_dispatch, t12_variant_fingerprint,
             t13_prefix_observation_isolation]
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
    out = RESEARCH / "results" / "offline_v2_tests.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(RESULTS, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(json.dumps(RESULTS["summary"], ensure_ascii=False))
    return 0 if n_pass == len(RESULTS["checks"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
