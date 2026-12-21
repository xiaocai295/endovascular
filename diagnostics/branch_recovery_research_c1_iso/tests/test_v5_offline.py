"""V5 离线正负向测试（不启动 SOFA）。

运行：
  source activate.sh
  python tests/test_v5_offline.py

输出：summary/offline_tests.json
"""
from __future__ import annotations

import json
import math
import os
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
V5 = HERE.parent
ENDO = V5.parents[1]
UNIFIED = ENDO / "diagnostics/unified_long_range_navigation_v1"
for _p in (V5, V5 / "controller", UNIFIED,
           ENDO / "diagnostics/long_range_dual_nav_v3",
           ENDO / "diagnostics/multi_path_long_range_validation_v1",
           ENDO / "diagnostics/practical_long_range_navigation_v1",
           ENDO / "diagnostics/practical_long_range_navigation_v3",
           ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402

from branch_entry import (EntryLimits, JunctionEntryMonitor,  # noqa: E402
                          build_junction_geoms)
from controller_v4 import LRConfig  # noqa: E402
from reference_path import (BranchSet, Polyline, _arc_lengths,  # noqa: E402
                            _curvature, _tangents)
from v5_controller import Obs, V5Controller  # noqa: E402

RESULTS = {"schema": "branch_recovery_research_v5_offline", "checks": []}


def check(cid, name, cond, detail=""):
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "detail": detail})
    print(f"[{st}] {cid} {name} {detail}")


def _task(name="task_branch_137.json"):
    return json.loads((UNIFIED / "tasks" / name).read_text(encoding="utf-8"))


def make_ctrl(inter="C3", task_name="task_branch_137.json"):
    task = _task(task_name)
    rp = task["reference_path"]
    arr = np.load(ENDO / rp["file"]).astype(float) * 1000.0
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
    old = os.environ.get("RESEARCH_V5_INTERVENTION")
    old_out = os.environ.get("RESEARCH_OUTDIR")
    os.environ["RESEARCH_V5_INTERVENTION"] = inter
    os.environ["RESEARCH_OUTDIR"] = tempfile.mkdtemp(prefix="v4_ctrl_")
    ctrl = V5Controller(ref, juncs, rp["goal_mm"], entry_monitors=mons,
                        limits=EntryLimits(), roll_sign=1.0, cfg=LRConfig(),
                        step_dt=0.132, junction_checks=task["junction_checks"])
    for n in list(ctrl.j2_names):
        ctrl.prac_done[n] = 2  # 关闭预处理协议，直接测状态机
    if old is None:
        os.environ.pop("RESEARCH_V5_INTERVENTION", None)
    else:
        os.environ["RESEARCH_V5_INTERVENTION"] = old
    if old_out is None:
        os.environ.pop("RESEARCH_OUTDIR", None)
    else:
        os.environ["RESEARCH_OUTDIR"] = old_out
    return ctrl


def make_st(s_w=79.3, xtip_w=84.5, xtip_c=80.5, lateral=0.3, cs=100,
            safety=True, tip_w=None, attribution=None):
    if attribution is None:
        attribution = {"b48": 1.35, "b153": 0.92, "b156": 1.55}
    return {"s_w": float(s_w), "lateral_w": float(lateral), "s_c": float(s_w),
            "tip_w": (np.zeros(3) if tip_w is None
                      else np.asarray(tip_w, float)),
            "tip_c": np.zeros(3), "xtip_w": float(xtip_w),
            "xtip_c": float(xtip_c), "safety_ok": bool(safety),
            "attribution": dict(attribution), "spatial": 3.0,
            "vessel_clearance_at": lambda s, l: 1.0,
            "tan_w": np.array([0.0, 1.0, 0.0]),
            "tan_c": np.array([0.0, 1.0, 0.0]),
            "axis": np.array([0.0, 1.0, 0.0]),
            "bend": np.array([1.0, 0.0, 0.0]),
            "pure_roll_budget": 0, "clearance": {}, "tip_angle_deg": 0.0,
            "probe_done": True, "control_step": int(cs),
            "rot_w_actual": 1.0 + 0.01 * cs}


def mk_obs(ctrl, depth=0.80, dT=0.90, comps=None, inside=False, s_w=79.27,
           nearest="b153", complete=True, safety=True, tipj=1.50,
           obs_id=100, junction="J2"):
    if comps is None:
        comps = {"b48": {"depth_mm": 0.475, "d_mm": 1.34, "inside": False}}
    c = ctrl.cfg_v4
    return Obs(obs_id=obs_id, junction=junction, state="transition",
               complete=complete, safety_ok=safety, target="b153",
               target_depth=depth, target_d=dT, target_radius=0.70,
               target_inside=inside, competitors=comps, nearest=nearest,
               s_w=s_w, expo=3.0, xtip_w=84.5, xtip_c=81.5,
               tip=np.zeros(3), tip_junction_mm=tipj,
               junction_point=np.zeros(3),
               capture_depth_mm=float(c["capture_depth_mm"]),
               capture_lead_mm=float(c["capture_lead_mm"]),
               mouth_depth_mm=float(c["mouth_depth_mm"]),
               mouth_tol_mm=float(c["mouth_tol_mm"]),
               near_mouth_tol_mm=float(c["near_mouth_tol_mm"]),
               select_tip_mm=float(c["select_tip_mm"]),
               enter_depth_mm=float(c["enter_depth_mm"]),
               enter_lead_mm=float(c["enter_lead_mm"]))


def start(ctrl, st=None, phase="APPROACH"):
    st = st or make_st()
    ctrl._last_st = st
    ctrl._v4_start("J2", st, "takeover")
    ctrl._set_phase(phase)
    return st


# ----------------------------------------------------------------------
def t01_capture_requires_lead():
    ctrl = make_ctrl()
    # b137 第 192 步真实量：depth 0.808, dT=0.942, b48 depth 0.475, dS=1.34
    o = mk_obs(ctrl, depth=0.808, dT=0.942,
               comps={"b48": {"depth_mm": 0.475, "d_mm": 1.340,
                              "inside": False}})
    cap, name, ev = o.capture()
    fwd = ctrl.perm.forward(o)
    check("T01", "b137-192 竞争支仅投影深度不算捕获，且不阻断前推",
          cap == "FALSE" and fwd["allowed"], {"capture": cap, "why": fwd["why"]})


def t02_b22_384_like():
    ctrl = make_ctrl(task_name="task_branch_22.json")
    o = mk_obs(ctrl, depth=0.734, dT=0.828,
               comps={"b41": {"depth_mm": 0.45, "d_mm": 1.232,
                              "inside": False}}, nearest="b24")
    cap, _n, _e = o.capture()
    fwd = ctrl.perm.forward(o)
    check("T02", "b22-384 目标支有利且未真实捕获时不回撤",
          cap == "FALSE" and fwd["allowed"], {"capture": cap, "why": fwd["why"]})


def t03_true_capture_blocks():
    ctrl = make_ctrl()
    o = mk_obs(ctrl, depth=0.10, dT=1.40,
               comps={"b48": {"depth_mm": 0.62, "d_mm": 0.50},
                      }, nearest="b48")
    cap, name, ev = o.capture()
    fwd = ctrl.perm.forward(o)
    roll = ctrl.perm.roll(o, 0.5)
    check("T03", "真实捕获（深度+距离优势）阻断前推与滚转",
          cap == "TRUE" and name == "b48" and not fwd["allowed"]
          and not roll["allowed"],
          {"capture": cap, "why": fwd["why"], "roll_why": roll["why"]})


def t04_depth_alone_not_capture():
    ctrl = make_ctrl()
    o = mk_obs(ctrl, depth=0.05, dT=0.90,
               comps={"b48": {"depth_mm": 0.60, "d_mm": 1.30}},
               nearest="b153")
    cap, _n, _e = o.capture()
    check("T04", "仅深度≥0.50 而距离更远不算捕获", cap == "FALSE",
          {"capture": cap})


def t05_observation_unknown():
    ctrl = make_ctrl()
    o = mk_obs(ctrl, complete=False)
    fwd = ctrl.perm.forward(o)
    roll = ctrl.perm.roll(o, 0.3)
    cap = o.capture()[0]
    check("T05", "观测不完整 → UNKNOWN，前推/滚转均拒绝",
          cap == "UNKNOWN" and not fwd["allowed"] and not roll["allowed"]
          and fwd["why"] == "observation_incomplete"
          and roll["why"] == "observation_incomplete",
          {"capture": cap, "fwd": fwd["why"], "roll": roll["why"]})


def t06_nan_inf():
    ctrl = make_ctrl()
    o = mk_obs(ctrl, comps={"b48": {"depth_mm": float("nan"),
                                    "d_mm": float("inf")}})
    fwd = ctrl.perm.forward(o)
    check("T06", "NaN/Inf 视为不可用（UNKNOWN），不得放行",
          o.capture()[0] == "UNKNOWN" and not fwd["allowed"],
          {"capture": o.capture()[0], "fwd": fwd["why"]})


def t07_entry_unique_count():
    ctrl = make_ctrl()
    st = start(ctrl, phase="TARGET_VERIFY")
    o = mk_obs(ctrl, depth=2.2, dT=0.40, inside=True, obs_id=7)
    n1 = ctrl._entry_count(o, True)
    n2 = ctrl._entry_count(o, True)
    o2 = mk_obs(ctrl, depth=2.3, dT=0.40, inside=True, obs_id=8)
    n3 = ctrl._entry_count(o2, True)
    check("T07", "同一物理观测只计数一次（3→不重复累加）",
          n1 == 1 and n2 == 1 and n3 == 2, {"n": [n1, n2, n3]})


def t08_entry_nonconsecutive_reset():
    ctrl = make_ctrl()
    start(ctrl, phase="TARGET_VERIFY")
    a = mk_obs(ctrl, depth=2.2, dT=0.4, inside=True, obs_id=10)
    b = mk_obs(ctrl, depth=1.0, dT=0.4, inside=True, obs_id=11)
    c = mk_obs(ctrl, depth=2.2, dT=0.4, inside=True, obs_id=12)
    n = [ctrl._entry_count(a, True), ctrl._entry_count(b, False),
         ctrl._entry_count(c, True)]
    check("T08", "非连续观测使进入确认清零", n == [1, 0, 1], {"n": n})


def t09_entry_three_frames_recovers():
    ctrl = make_ctrl()
    st = start(ctrl, phase="TARGET_VERIFY")
    for i in range(3):
        o = mk_obs(ctrl, depth=2.2, dT=0.40, inside=True, obs_id=20 + i)
        ctrl._obs = o
        out = ctrl._phase_verify(st, o, ctrl.perm.forward(o))
    check("T09", "连续 3 个不同观测后才认证恢复，并交回正常导航",
          ctrl.j2 is None and ctrl.j2_done.get("J2") is True
          and isinstance(out.get("log"), dict)
          and out["log"].get("mode") == "v4_restore",
          {"j2_done": ctrl.j2_done, "mode": out.get("log", {}).get("mode")})


def t10_roll_denied_outside_region():
    ctrl = make_ctrl()
    o = mk_obs(ctrl, depth=0.81, dT=0.94, tipj=1.50)
    r = ctrl.perm.roll(o, 0.52)
    check("T10", "b137 支口外（dT>R+tol）禁止滚转",
          not r["allowed"] and r["why"] == "not_in_selection_region",
          {"why": r["why"], "selection": r.get("selection")})


def t11_roll_allowed_in_corridor():
    ctrl = make_ctrl()
    o = mk_obs(ctrl, depth=0.75, dT=0.55, inside=True, tipj=1.2)
    r = ctrl.perm.roll(o, 0.52)
    check("T11", "走廊内允许有限滚转", r["allowed"],
          {"why": r["why"], "selection": r.get("selection")})


def t12_roll_budget_hard_cap():
    ctrl = make_ctrl()
    start(ctrl)
    ctrl._jledger("J2")["wire_roll_rad"] = 7.9
    o = mk_obs(ctrl, depth=0.75, dT=0.55, inside=True, tipj=1.2)
    r = ctrl.perm.roll(o, 0.30)
    check("T12", "单分岔滚转预算硬约束（动作前拒绝）",
          not r["allowed"] and r["why"] == "roll_budget", {"why": r["why"]})


def t13_over_retract_guard():
    ctrl = make_ctrl()
    st = start(ctrl)
    o0 = mk_obs(ctrl, depth=0.9, dT=0.9, s_w=78.6, obs_id=30)
    ctrl._release_begin(o0, force_deep=False, reason="test")
    o1 = mk_obs(ctrl, depth=0.9, dT=0.9, s_w=77.70, obs_id=31)  # arc-0.83
    out = ctrl._phase_release(st, o1, ctrl.perm.forward(o1))
    check("T13", "无真实捕获时不得退到分岔点后方 >0.60 mm",
          ctrl.j2 is not None and ctrl.j2["v4_phase"] != "RELEASE",
          {"phase": None if ctrl.j2 is None else ctrl.j2["v4_phase"],
           "mode": out.get("log", {}).get("mode")})


def t14_release_unload_by_material():
    ctrl = make_ctrl()
    st = start(ctrl)
    o0 = mk_obs(ctrl, depth=1.36, dT=0.86, s_w=79.7, obs_id=40)
    ctrl._release_begin(o0, force_deep=False, reason="test")
    ctrl.j2["left"] = 1
    o1 = mk_obs(ctrl, depth=1.36, dT=0.86, s_w=79.7, obs_id=41)
    o1.xtip_w = 84.5 - 1.0  # 材料真实回撤 1.0 mm
    out = ctrl._phase_release(st, o1, ctrl.perm.forward(o1))
    check("T14", "材料真实回撤≥0.55 mm 即认证卸载；支口内深度>0.25 → 重新接近",
          ctrl.j2 is not None and ctrl.j2["v4_phase"] == "REAPPROACH",
          {"phase": None if ctrl.j2 is None else ctrl.j2["v4_phase"],
           "mode": out.get("log", {}).get("mode")})


def t15_capture_release_requires_exit():
    ctrl = make_ctrl()
    st = start(ctrl, phase="COMPETITOR_CAPTURED")
    o = mk_obs(ctrl, depth=0.05, dT=1.4,
               comps={"b48": {"depth_mm": 0.62, "d_mm": 0.50}},
               nearest="b48")
    ctrl._capture_detected(o, "test")
    ctrl._release_begin(o, force_deep=False, reason="capture")
    outs = []
    for i in range(4):
        oo = mk_obs(ctrl, depth=0.05, dT=1.4,
                    comps={"b48": {"depth_mm": 0.55, "d_mm": 0.50}},
                    nearest="b48", obs_id=50 + i)
        oo.xtip_w = 84.5 - (i + 1) * 0.4
        outs.append(ctrl._phase_release(st, oo, ctrl.perm.forward(oo)))
    still = ctrl.rec_state.get("capture_pending")
    # 现在给出三个连续清空观测
    for i in range(3):
        oo = mk_obs(ctrl, depth=0.02, dT=1.2,
                    comps={"b48": {"depth_mm": 0.30, "d_mm": 1.2}},
                    nearest="b153", obs_id=60 + i)
        oo.xtip_w = 84.5 - 2.0
        out = ctrl._phase_release(st, oo, ctrl.perm.forward(oo))
    check("T15", "真实捕获后必须完成 3 帧严格退出才结束回撤",
          still is True and ctrl.rec_state.get("capture_pending") is False,
          {"pending_after_4": still,
           "pending_after_exit": ctrl.rec_state.get("capture_pending")})


def t16_forward_denied_while_pending():
    ctrl = make_ctrl()
    o = mk_obs(ctrl, depth=0.05, dT=1.4,
               comps={"b48": {"depth_mm": 0.62, "d_mm": 0.50}},
               nearest="b48")
    ctrl._capture_detected(o, "test")
    fwd = ctrl.perm.forward(mk_obs(ctrl, depth=0.8, dT=0.9))
    check("T16", "退出未认证时恢复性前推不得放行（即使当前帧未捕获）",
          not fwd["allowed"] and fwd["why"] == "exit_not_certified",
          {"why": fwd["why"]})


def t17_probe_eval_reject_not_competitor():
    ctrl = make_ctrl()
    st = start(ctrl, phase="PROBE")
    p = {"windows": 0, "feed_mm": 0.277, "no_gain": 0,
         "anchor": {"depth": 1.028, "d_target": 0.904, "s_w": 79.352,
                    "d_look": 1.2},
         "cand": {"theta_deg": 0.0}}
    o = mk_obs(ctrl, depth=0.831, dT=0.935, s_w=79.272,
               comps={"b48": {"depth_mm": 0.475, "d_mm": 1.340}})
    v = ctrl._probe_eval(st, o, p)
    check("T17", "b137-192 相对距离变化不得判为 competitor",
          v["verdict"] in ("reject", "improving") and v["capture"] == "FALSE",
          {"verdict": v["verdict"], "capture": v["capture"]})


def t18_probe_eval_approach():
    ctrl = make_ctrl()
    st = start(ctrl, phase="PROBE")
    p = {"windows": 0, "feed_mm": 0.277, "no_gain": 0,
         "anchor": {"depth": 0.60, "d_target": 0.90, "s_w": 78.9,
                    "d_look": 1.0},
         "cand": {"theta_deg": 30.0}}
    o = mk_obs(ctrl, depth=0.82, dT=0.88, s_w=79.05,
               comps={"b48": {"depth_mm": 0.40, "d_mm": 1.3}})
    v = ctrl._probe_eval(st, o, p)
    check("T18", "Δdepth≥0.15 且目标距离不恶化 → approach",
          v["verdict"] == "approach" and v["action"] == "accept",
          {"verdict": v["verdict"], "action": v["action"]})


def t19_transport_only():
    ctrl = make_ctrl()
    st = start(ctrl, phase="PROBE")
    p = {"windows": 0, "feed_mm": 0.277, "no_gain": 0,
         "anchor": {"depth": 0.0, "d_target": 1.30, "s_w": 78.1,
                    "d_look": 1.6},
         "cand": {"theta_deg": 60.0}}
    o = mk_obs(ctrl, depth=0.02, dT=1.30, s_w=78.25,
               comps={"b48": {"depth_mm": 0.20, "d_mm": 1.3}})
    v = ctrl._probe_eval(st, o, p)
    check("T19", "仅弧长推进 → transport_only（不得当作目标支进入）",
          v["verdict"] == "transport_only" and v["action"] == "accept",
          {"verdict": v["verdict"]})


def t20_junction_mismatch_hold():
    ctrl = make_ctrl()
    st = start(ctrl)
    ctrl._obs = mk_obs(ctrl, junction="J1")
    out = ctrl._v4_step(st)
    check("T20", "当前分岔观测身份不匹配 → 零动作保持",
          out.get("action") is not None
          and float(out["action"][0][0]) == 0.0
          and str(out["log"].get("mode")).find("hold_observation") >= 0,
          {"mode": out.get("log", {}).get("mode")})


def t21_unknown_phase_stop():
    ctrl = make_ctrl()
    st = start(ctrl)
    ctrl.j2["v4_phase"] = "WHATEVER"
    ctrl._obs = mk_obs(ctrl)
    out = ctrl._v4_step(st)
    check("T21", "未知控制相位显式停止（不得静默继续）",
          out.get("action") is None and "unknown_phase" in str(
              out.get("stop")), {"stop": out.get("stop")})


def t22_safety_stop():
    ctrl = make_ctrl()
    st = start(ctrl, st=make_st(safety=False))
    o = mk_obs(ctrl, safety=False)
    ctrl._obs = o
    out = ctrl._phase_approach(st, o, ctrl.perm.forward(o))
    check("T22", "安全异常直接停止",
          out.get("action") is None and "safety" in str(out.get("stop")),
          {"stop": out.get("stop")})


def t23_coarse_search_order():
    ctrl = make_ctrl()
    st = start(ctrl, phase="REALIGN")
    ctrl._base_phase = 0.0
    o = mk_obs(ctrl, depth=0.75, dT=0.55, inside=True, tipj=1.2)
    ctrl._obs = o
    s = {"ref_phase": 0.0, "cands": ctrl._coarse_candidates(), "i": -1,
         "attempted": 0, "err0": 0.8, "g_local": None, "last_roll": None}
    ctrl.j2["search"] = s
    seq = []
    for _ in range(3):
        c = ctrl._next_candidate(st, o, s)
        seq.append(None if c is None else (c["theta_deg"], round(c["delta"], 3)))
        ctrl.j2["pending_roll"] = None
        ctrl._base_phase += c["delta"] if c else 0.0
    check("T23", "粗搜索顺序 0/30/60°，绝对相位目标",
          seq[0][0] == 0.0 and seq[0][1] == 0.0
          and seq[1][0] == 30.0 and abs(seq[1][1] - 0.524) < 1e-3
          and seq[2][0] == 60.0 and abs(seq[2][1] - 0.524) < 1e-3,
          {"seq": seq})


def t24_refinement_queued():
    ctrl = make_ctrl()
    start(ctrl, phase="REALIGN")
    ctrl.j2["search"] = {"ref_phase": 0.0, "cands": [], "i": 0, "err0": 1.0,
                         "last_roll": {"g_local": 0.50, "err_before": 1.0,
                                       "err_after": 0.80}}
    ctrl._queue_refinement({"theta_deg": 30.0, "src": "coarse"}, 0.50)
    added = [c["theta_deg"] for c in ctrl.j2["search"]["cands"]]
    check("T24", "粗搜索有可信方向改善时加入 15°/7.5° 细化",
          45.0 in added and 15.0 in added and 37.5 in added and 22.5 in added,
          {"added": added})


def t25_refinement_resolution_guard():
    ctrl = make_ctrl()
    start(ctrl, phase="REALIGN")
    ctrl.j2["search"] = {"ref_phase": 0.0, "cands": [], "i": 0, "err0": 1.0,
                         "last_roll": {}}
    ctrl._queue_refinement({"theta_deg": 30.0, "src": "coarse"}, 0.05)
    check("T25", "远端分辨率不足时禁止细化",
          len(ctrl.j2["search"]["cands"]) == 0,
          {"n": len(ctrl.j2["search"]["cands"])})


def t26_fingerprints_distinct():
    from tools.fingerprints_v5 import compute
    task = UNIFIED / "tasks/task_branch_137.json"
    hs = {}
    for c in ("C0", "C1", "C2", "C3"):
        hs[c] = compute(task, None, c)["policy_hash_v5"]
    check("T26", "四种干预策略指纹互不相同",
          len(set(hs.values())) == 4, hs)


def t27_algorithm_hash_stable():
    from tools.fingerprints_v5 import compute
    t137 = UNIFIED / "tasks/task_branch_137.json"
    t75 = UNIFIED / "tasks/task_branch_75.json"
    a = compute(t137, None, "C3")["algorithm_config_hash"]
    b = compute(t75, None, "C3")["algorithm_config_hash"]
    check("T27", "跨任务算法配置指纹一致（证明同一算法）", a == b, {"a": a, "b": b})


def t28_consistency_prefix_missing_fails():
    import subprocess
    tmp = Path(tempfile.mkdtemp(prefix="v4_cons_"))
    nav = {"summary": {"task_sha256": "x"}, "records": [
        {"step": 1, "arc_mm": 1.0, "xtips_mm": [1.0, 0.0], "action": [0.1, 0, 0, 0],
         "safety": {"ok": True}, "branch": {}, "controller": {"s_w": 0.9},
         "executed_substeps": 44},
        {"step": 2, "arc_mm": 1.1, "xtips_mm": [1.1, 0.0], "action": [0.1, 0, 0, 0],
         "safety": {"ok": True}, "branch": {}, "controller": {"s_w": 1.0},
         "executed_substeps": 44}]}
    (tmp / "run_nav.json").write_text(json.dumps(nav), encoding="utf-8")
    (tmp / "actions.csv").write_text(
        "step,v_w_cmd,w_w_cmd,v_c_cmd,w_c_cmd,d_xtip_w,d_xtip_c\n"
        "1,0.1,0,0,0,0.0132,0\n2,0.1,0,0,0,0.0132,0\n", encoding="utf-8")
    (tmp / "v4_manifest.json").write_text(json.dumps({
        "intervention": "C3",
        "prefix": {"n_prefix": 1, "handover_step": 2, "sha256": "abc"}}),
        encoding="utf-8")
    (tmp / "v4_versions.json").write_text(json.dumps({
        "intervention": "C3", "policy_hash_v5": "h",
        "research_sources": {"a": "b"}, "frozen_chain": {"c": "d"},
        "prefix_sha256": "abc"}), encoding="utf-8")
    out = subprocess.run(
        [sys.executable, str(V5 / "tools/check_consistency_v5.py"),
         "--run-dir", str(tmp)], capture_output=True, text=True)
    rep = json.loads((tmp / "consistency_v4.json").read_text(encoding="utf-8"))
    check("T28", "前缀存在但缺少 handover 期望状态 → FAIL（不再 null PASS）",
          out.returncode != 0 and not rep["pass"]
          and "handover_expected_missing" in rep["reasons"],
          {"rc": out.returncode, "reasons": rep["reasons"]})


def t29_consistency_no_prefix_not_applicable():
    import subprocess
    tmp = Path(tempfile.mkdtemp(prefix="v4_cons2_"))
    nav = {"summary": {"task_sha256": "x"}, "records": [
        {"step": 1, "arc_mm": 1.0, "xtips_mm": [1.0, 0.0], "action": [0.1, 0, 0, 0],
         "safety": {"ok": True}, "branch": {}, "controller": {"s_w": 0.9},
         "executed_substeps": 44}]}
    (tmp / "run_nav.json").write_text(json.dumps(nav), encoding="utf-8")
    (tmp / "actions.csv").write_text(
        "step,v_w_cmd,w_w_cmd,v_c_cmd,w_c_cmd,d_xtip_w,d_xtip_c\n"
        "1,0.1,0,0,0,0.0132,0\n", encoding="utf-8")
    (tmp / "v4_manifest.json").write_text(json.dumps({
        "intervention": "C3", "prefix": None}), encoding="utf-8")
    (tmp / "v4_versions.json").write_text(json.dumps({
        "intervention": "C3", "policy_hash_v5": "h",
        "research_sources": {"a": "b"}, "frozen_chain": {"c": "d"}}),
        encoding="utf-8")
    out = subprocess.run(
        [sys.executable, str(V5 / "tools/check_consistency_v5.py"),
         "--run-dir", str(tmp)], capture_output=True, text=True)
    rep = json.loads((tmp / "consistency_v4.json").read_text(encoding="utf-8"))
    check("T29", "无前缀运行显式 NOT_APPLICABLE 且不因前缀失败",
          rep["pass"] and rep["counts"]["prefix_status"] == "NOT_APPLICABLE",
          {"reasons": rep["reasons"],
           "status": rep["counts"]["prefix_status"]})


def t30_passthrough_c0():
    ctrl = make_ctrl(inter="C0")
    check("T30", "C0 为冻结 v9 直通（状态 NORMAL，无 V4 接管）",
          ctrl._passthrough is True and ctrl._v4_state_name() == "NORMAL",
          {"passthrough": ctrl._passthrough})


def t31_real_rotation_reference():
    ctrl = make_ctrl()
    st1 = make_st(cs=0)
    st1["rot_w_actual"] = 2.0
    out1 = ctrl.step(st1)
    ph1 = (out1.get("log") or {}).get("v4", {}).get("phase_rad")
    st2 = make_st(cs=1)
    st2["rot_w_actual"] = 2.3
    out2 = ctrl.step(st2)
    v4 = (out2.get("log") or {}).get("v4", {})
    check("T31", "无前缀运行也绑定真实基端旋转参考",
          v4.get("phase_source") == "actual"
          and abs(float(v4.get("phase_rad", 0.0)) - 0.3) < 1e-6,
          {"phase_source": v4.get("phase_source"),
           "phase": v4.get("phase_rad"), "first_phase": ph1})


def t32_prefix_mismatch_stop():
    old = os.environ.get("RESEARCH_PREFIX")
    tmp = Path(tempfile.mkdtemp(prefix="v4_pfx_"))
    p = tmp / "prefix.json"
    p.write_text(json.dumps({
        "schema": "branch_recovery_prefix_v2", "n_prefix": 1,
        "handover_step": 2,
        "actions": {"1": [0.1, 0.0, 0.0, 0.0]},
        "before": {"1": {"arc_mm": 99.0, "xtip_w": 99.0,
                         "tip_pos_mm": [9, 9, 9]}},
        "handover_expected": {"arc_mm": 0.0, "xtip_w": 0.0,
                              "tip_pos_mm": [0, 0, 0]},
    }), encoding="utf-8")
    os.environ["RESEARCH_PREFIX"] = str(p)
    try:
        ctrl = make_ctrl()
        out = ctrl.step(make_st(cs=1, s_w=0.5, xtip_w=0.1))
    finally:
        if old is None:
            os.environ.pop("RESEARCH_PREFIX", None)
        else:
            os.environ["RESEARCH_PREFIX"] = old
    check("T32", "前缀物理状态不匹配 → 显式停止",
          out.get("action") is None
          and str(out.get("stop")) == "prefix_mismatch",
          {"stop": out.get("stop")})


def t33_consistency_prefix_pre_post_pass():
    import subprocess
    tmp = Path(tempfile.mkdtemp(prefix="v4_cons3_"))
    nav = {"summary": {"task_sha256": "x"}, "records": [
        {"step": 1, "arc_mm": 1.0, "xtips_mm": [1.0, 0.0],
         "action": [0.1, 0, 0, 0], "safety": {"ok": True}, "branch": {},
         "controller": {"s_w": 1.0}, "tip_pos_mm": [1.0, 2.0, 3.0],
         "executed_substeps": 44},
        {"step": 2, "arc_mm": 1.2, "xtips_mm": [1.5, 0.0],
         "action": [0.1, 0, 0, 0], "safety": {"ok": True}, "branch": {},
         "controller": {"s_w": 1.5}, "tip_pos_mm": [1.1, 2.0, 3.0],
         "executed_substeps": 44}]}
    (tmp / "run_nav.json").write_text(json.dumps(nav), encoding="utf-8")
    (tmp / "actions.csv").write_text(
        "step,v_w_cmd,w_w_cmd,v_c_cmd,w_c_cmd,d_xtip_w,d_xtip_c\n"
        "1,0.1,0,0,0,0.0132,0\n2,0.1,0,0,0,0.0132,0\n", encoding="utf-8")
    (tmp / "v4_manifest.json").write_text(json.dumps({
        "intervention": "C3",
        "prefix": {"n_prefix": 1, "handover_step": 2, "sha256": "abc",
                   "handover": {
                       "step": 2,
                       "pre_action": {"arc_mm": 1.5, "xtip_w": 1.0,
                                      "tip_pos_mm": [1.0, 2.0, 3.0]},
                       "post_action": {"arc_mm": 1.2, "xtip_w": 1.5,
                                       "tip_pos_mm": [1.1, 2.0, 3.0]}}}}),
        encoding="utf-8")
    (tmp / "v4_versions.json").write_text(json.dumps({
        "intervention": "C3", "policy_hash_v5": "h",
        "research_sources": {"a": "b"}, "frozen_chain": {"c": "d"},
        "prefix_sha256": "abc"}), encoding="utf-8")
    out = subprocess.run(
        [sys.executable, str(V5 / "tools/check_consistency_v5.py"),
         "--run-dir", str(tmp)], capture_output=True, text=True)
    rep = json.loads((tmp / "consistency_v4.json").read_text(encoding="utf-8"))
    check("T33", "前缀 pre/post 状态分别校验且无一步错位",
          rep["pass"] and rep["counts"]["prefix_status"] == "CHECKED"
          and abs(rep["counts"]["pre_arc_err_mm"]) < 1e-9
          and abs(rep["counts"]["post_arc_err_mm"]) < 1e-9,
          {"reasons": rep["reasons"],
           "pre": rep["counts"].get("pre_arc_err_mm"),
           "post": rep["counts"].get("post_arc_err_mm")})


def t34_archived_prefix_jam_replay():
    """真实历史观测回放：只验证给定观测下的决策，不证明改变动作后的物理演化。"""
    import csv as _csv
    run = ENDO / "diagnostics/unified_long_range_navigation_v1/results/final_b137_b3_v9"
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = {int(r["step"]): r for r in nav["records"]
            if r.get("step") is not None}
    rows = {int(float(r["step"])): r for r in _csv.DictReader(
        open(run / "actions.csv", encoding="utf-8"))}
    ctrl = make_ctrl()
    ctrl._handover_done = True
    for cs in range(1, 189):
        row = rows[cs]
        prev = recs[cs - 1]
        st = make_st(s_w=float(row["arc_w_before"]),
                     xtip_w=float(row["xtip_w_before"]),
                     xtip_c=float(row["xtip_c_before"]), cs=cs,
                     tip_w=prev["tip_pos_mm"],
                     attribution=(prev.get("branch") or {}).get("distances_mm"))
        ctrl._observe_only(st, cs)
    st = make_st(s_w=float(rows[189]["arc_w_before"]),
                 xtip_w=float(rows[189]["xtip_w_before"]),
                 xtip_c=float(rows[189]["xtip_c_before"]), cs=189,
                 tip_w=recs[188]["tip_pos_mm"],
                 attribution=(recs[188].get("branch") or {}).get("distances_mm"))
    ctrl._last_st = st
    o = ctrl._build_obs(st)
    ctrl._obs = o
    jam = ctrl._jam_now("J2")
    cap = o.capture()[0]
    fwd = ctrl.perm.forward(o)
    check("T34", "历史前缀观测回放：189 步判受阻且不误判捕获",
          jam and cap == "FALSE" and fwd["allowed"]
          and o.target_depth is not None and abs(o.target_depth - 1.0279) < 1e-3,
          {"jam": jam, "capture": cap, "why": fwd["why"],
           "depth": o.target_depth})


def t35_ablation_roll_gate():
    """C1 保留 v9「非支口内可滚转」；C3 只在有效选支区允许滚转。"""
    o = None
    res = {}
    for inter in ("C1", "C3"):
        ctrl = make_ctrl(inter=inter)
        o = mk_obs(ctrl, depth=0.05, dT=1.30, inside=False, tipj=1.60)
        r = ctrl.perm.roll(o, 0.52)
        res[inter] = {"allowed": r["allowed"], "why": r["why"]}
    check("T35", "C1/C3 的滚转权限存在可验证的行为差异",
          res["C1"]["allowed"] and not res["C3"]["allowed"]
          and res["C3"]["why"] == "not_in_selection_region", res)


def t36_event_numpy_serializable():
    ctrl = make_ctrl()
    start(ctrl)
    ctrl._ev4({"event": "unit_numpy", "arr": np.arange(3.0),
               "scalar": np.float64(1.5)})
    p = Path(ctrl._outdir) / "v4_events.jsonl"
    ok = False
    detail = None
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            if "unit_numpy" in line:
                e = json.loads(line)
                ok = e.get("arr") == [0.0, 1.0, 2.0] and e.get("scalar") == 1.5
                detail = e
    check("T36", "numpy 观测写入事件归档不会丢事件", ok, detail)


def t37_consistency_source_snapshot_mismatch():
    import subprocess
    tmp = Path(tempfile.mkdtemp(prefix="v4_cons4_"))
    nav = {"summary": {"task_sha256": "x"}, "records": [
        {"step": 1, "arc_mm": 1.0, "xtips_mm": [1.0, 0.0],
         "action": [0.1, 0, 0, 0], "safety": {"ok": True}, "branch": {},
         "controller": {"s_w": 0.9}, "executed_substeps": 44}]}
    (tmp / "run_nav.json").write_text(json.dumps(nav), encoding="utf-8")
    (tmp / "actions.csv").write_text(
        "step,v_w_cmd,w_w_cmd,v_c_cmd,w_c_cmd,d_xtip_w,d_xtip_c\n"
        "1,0.1,0,0,0,0.0132,0\n", encoding="utf-8")
    (tmp / "v4_manifest.json").write_text(json.dumps({
        "intervention": "C3", "prefix": None}), encoding="utf-8")
    (tmp / "v4_versions.json").write_text(json.dumps({
        "intervention": "C3", "policy_hash_v5": "h",
        "research_sources": {"a": "b"}, "frozen_chain": {"c": "d"}}),
        encoding="utf-8")
    (tmp / "v4_source_snapshot.json").write_text(json.dumps({
        "sources": {"a": "DIFFERENT"}}), encoding="utf-8")
    subprocess.run(
        [sys.executable, str(V5 / "tools/check_consistency_v5.py"),
         "--run-dir", str(tmp)], capture_output=True, text=True)
    rep = json.loads((tmp / "consistency_v4.json").read_text(encoding="utf-8"))
    check("T37", "运行期间源码变化（快照不一致）→ FAIL",
          not rep["pass"] and "source_snapshot_mismatch" in rep["reasons"],
          {"reasons": rep["reasons"]})


def t38_post_release_capture_stops_no_recursion():
    """b22-B 崩溃回归：未认证退出不得进入 REALIGN/REAPPROACH 递归。"""
    ctrl = make_ctrl("C1")
    ctrl.rec_state["capture_pending"] = True
    ctrl.j2 = {"name": "J2", "left": 0, "trial": 0, "arc": 78.5,
               "v4_phase": "RELEASE"}
    obs = Obs(obs_id=1, complete=True, safety_ok=True, junction="J2",
              target_depth=0.1, target_d=1.0, s_w=78.9,
              competitors={}, nearest="b153", tip_junction_mm=0.6,
              capture_depth_mm=0.5, capture_lead_mm=0.05,
              mouth_depth_mm=0.25, mouth_tol_mm=0.15,
              near_mouth_tol_mm=0.4, select_tip_mm=2.5,
              enter_depth_mm=2.0, enter_lead_mm=0.3)
    out = ctrl._post_release({}, obs)
    check("T38", "未认证捕获退出：显式停止，不发生递归",
          bool(out.get("stop")) and "v4_exit_unverified" in str(out.get("stop")),
          {"stop": out.get("stop")})


def t39_at_mouth_predicate():
    """b116-B 证据：支口之前（depth=0/距分岔>0.5mm）不得判 jam/滚转。"""
    ctrl = make_ctrl("C1")
    def obs(dep, tj):
        return Obs(target_depth=dep, tip_junction_mm=tj)
    cases = [(0.0, 1.2, False), (0.0, 0.4, True), (0.05, 1.2, True),
             (0.0, None, False), (None, 0.3, True)]
    ok = all(bool(ctrl._at_mouth(obs(d, t))) == exp for d, t, exp in cases)
    check("T39", "支口判据：深度>0 或 尖端≤0.5mm 才允许试探/滚转", ok,
          {"cases": [(d, t, exp) for d, t, exp in cases]})


def t40_capture_budget_uses_wire_bound():
    """b22-B rev3 证据：捕获退出的 _act 预检必须用导丝界，不能用合计 24mm。"""
    ctrl = make_ctrl("C1")
    ctrl.j2 = {"name": "J2", "left": 5, "trial": 0, "arc": 78.5,
               "v4_phase": "RELEASE", "steps": 0}
    ctrl._ledger["wire_retract_mm"] = 25.0
    ctrl._ledger["cath_retract_mm"] = 25.0
    obs = Obs(obs_id=1, complete=True, safety_ok=True, junction="J2",
              target_depth=0.2, target_d=0.5, s_w=79.0, competitors={},
              nearest="b153", tip_junction_mm=0.5, expo=2.0,
              target_radius=0.6, target_inside=False)
    st = {"s_w": 79.0, "lateral_w": 0.0}
    ctrl.rec_state["capture_pending"] = True
    ok_cap = ctrl._act(st, obs, -3.0, 0.0, -3.0, "deep_release")
    ctrl2 = make_ctrl("C1")
    ctrl2.j2 = {"name": "J2", "left": 5, "trial": 0, "arc": 78.5,
                "v4_phase": "RELEASE", "steps": 0}
    ctrl2._ledger["wire_retract_mm"] = 25.0
    ctrl2._ledger["cath_retract_mm"] = 25.0
    deny_nocap = ctrl2._act(st, obs, -3.0, 0.0, -3.0, "deep_release")
    check("T40", "捕获退出 _act 用导丝界；非捕获仍受合计 24mm 约束",
          (not ok_cap.get("stop")) and bool(deny_nocap.get("stop")),
          {"capture_stop": ok_cap.get("stop"),
           "nocap_stop": deny_nocap.get("stop")})


def t41_capture_retract_not_in_cycle_budget():
    """b22-B rev4 证据：捕获退出的回撤不得计入短周期 24mm 账本。"""
    ctrl = make_ctrl("C1")
    ctrl.j2 = {"name": "J2", "left": 5, "trial": 0, "arc": 78.5,
               "v4_phase": "RELEASE", "steps": 0}
    obs = Obs(obs_id=1, complete=True, safety_ok=True, junction="J2",
              target_depth=0.2, target_d=0.5, s_w=79.0, competitors={},
              nearest="b153", tip_junction_mm=0.5, expo=2.0,
              target_radius=0.6, target_inside=False)
    st = {"s_w": 79.0, "lateral_w": 0.0}
    ctrl.rec_state["capture_pending"] = True
    out1 = ctrl._act(st, obs, -3.0, 0.0, -3.0, "deep_release")
    cap_w = float(ctrl._ledger["capture_wire_retract_mm"])
    norm_w = float(ctrl._ledger["wire_retract_mm"])
    norm_c = float(ctrl._ledger["cath_retract_mm"])
    ctrl.rec_state["capture_pending"] = False
    out2 = ctrl._act(st, obs, 0.7, 0.0, 0.0, "reapproach")
    check("T41", "捕获回撤独立记账：不占短周期预算，退出后可继续重新接近",
          (not out1.get("stop")) and cap_w > 0 and norm_w == 0
          and norm_c == 0 and (not out2.get("stop")),
          {"cap_wire": cap_w, "normal_wire": norm_w,
           "normal_cath": norm_c, "reapproach_stop": out2.get("stop")})


# ----------------------------------------------------------------------
# V5 新增回归（F1 预对齐 / F2 浅停滞 / F3 记账 / F4 接管观测 / F5 可达性）
# ----------------------------------------------------------------------
def _release_obs(ctrl, depth=0.44, sib=0.30, nearest="b153", s_w=79.0,
                 xtip=84.5, obs_id=1, dT=0.90, complete=True, safety=True):
    return Obs(obs_id=obs_id, junction="J2", state="transition",
               complete=complete, safety_ok=safety, target="b153",
               target_depth=depth, target_d=dT, target_radius=0.70,
               target_inside=False,
               competitors={"b48": {"depth_mm": sib, "d_mm": 1.0,
                                    "inside": False}},
               nearest=nearest, s_w=s_w, expo=3.0, xtip_w=xtip,
               xtip_c=81.5, tip=np.zeros(3), tip_junction_mm=1.2,
               junction_point=np.zeros(3),
               capture_depth_mm=float(ctrl.cfg_v4["capture_depth_mm"]),
               capture_lead_mm=float(ctrl.cfg_v4["capture_lead_mm"]),
               mouth_depth_mm=float(ctrl.cfg_v4["mouth_depth_mm"]),
               mouth_tol_mm=float(ctrl.cfg_v4["mouth_tol_mm"]),
               near_mouth_tol_mm=float(ctrl.cfg_v4["near_mouth_tol_mm"]),
               select_tip_mm=float(ctrl.cfg_v4["select_tip_mm"]),
               enter_depth_mm=float(ctrl.cfg_v4["enter_depth_mm"]),
               enter_lead_mm=float(ctrl.cfg_v4["enter_lead_mm"]))


def _capture_obs(ctrl, sib=0.62, dS=0.50, nearest="b48", obs_id=1, dT=1.40,
                 depth=0.10):
    return Obs(obs_id=obs_id, junction="J2", state="entered_competitor",
               complete=True, safety_ok=True, target="b153",
               target_depth=depth, target_d=dT, target_radius=0.70,
               target_inside=False,
               competitors={"b48": {"depth_mm": sib, "d_mm": dS,
                                    "inside": True}},
               nearest=nearest, s_w=79.0, expo=3.0, xtip_w=84.5,
               xtip_c=81.5, tip=np.zeros(3), tip_junction_mm=1.2,
               junction_point=np.zeros(3),
               capture_depth_mm=float(ctrl.cfg_v4["capture_depth_mm"]),
               capture_lead_mm=float(ctrl.cfg_v4["capture_lead_mm"]),
               mouth_depth_mm=float(ctrl.cfg_v4["mouth_depth_mm"]),
               mouth_tol_mm=float(ctrl.cfg_v4["mouth_tol_mm"]),
               near_mouth_tol_mm=float(ctrl.cfg_v4["near_mouth_tol_mm"]),
               select_tip_mm=float(ctrl.cfg_v4["select_tip_mm"]),
               enter_depth_mm=float(ctrl.cfg_v4["enter_depth_mm"]),
               enter_lead_mm=float(ctrl.cfg_v4["enter_lead_mm"]))


def _v4_step_with(ctrl, st, obs):
    ctrl._obs = obs
    return ctrl._v4_step(st)


def t42_probe_feed_counts_executed_only():
    """b131 证据：probe_steps=3 实际执行 2 次试探；feed_mm 必须 = 0.1848。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="PROBE")
    o0 = _release_obs(ctrl, depth=0.45, obs_id=1)
    ctrl._probe_begin(o0, "jam_probe")
    o = _release_obs(ctrl, depth=0.441, obs_id=2)
    for _ in range(3):
        out = _v4_step_with(ctrl, st, o)
    p = ctrl.j2["probe"]
    check("T42", "probe feed_mm 只统计实际执行的 2 次试探（0.1848 而非 0.2772）",
          abs(float(p.get("feed_mm", 0.0)) - 0.1848) < 1e-6
          and str(ctrl.j2["v4_phase"]) == "RELEASE",
          {"feed_mm": p.get("feed_mm"), "phase": ctrl.j2["v4_phase"],
           "action_mode": (out.get("log") or {}).get("mode")})


def t43_release_planned_executed_split():
    """b22-B rev5：认证帧完成的那一步不执行第 8 次回撤（7 executed / 8 planned）。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="RELEASE")
    ctrl.rec_state["capture_pending"] = True
    ctrl.j2["capture_pending"] = True
    ctrl.j2["left"] = 8
    ctrl.j2["release_layer"] = 1
    ctrl.j2["release_from_xtip"] = 84.5
    ctrl.j2["release_planned"] = 8
    outs = []
    for i in range(1, 9):
        # 帧 1-5 竞争支深度 0.5 → 退出帧清零；帧 6-8 深度 0.3 → 认证
        sib = 0.50 if i <= 5 else 0.30
        o = _release_obs(ctrl, depth=0.0, sib=sib, obs_id=i,
                         xtip=84.5 - 0.1 * i)
        outs.append(_v4_step_with(ctrl, st, o))
    check("T43", "捕获退出：planned 8 步、认证步不执行第 8 次回撤（executed 7）",
          int(ctrl.j2.get("release_executed", 0)) == 7
          and int(ctrl.j2.get("release_planned", 0)) == 8
          and ctrl.rec_state.get("exit_certified") is True,
          {"planned": ctrl.j2.get("release_planned"),
           "executed": ctrl.j2.get("release_executed"),
           "last_mode": (outs[-1].get("log") or {}).get("mode")})


def t44_handover_refreshes_entry():
    """b22-B 0.555/0.787 证据：接管首步必须用当前观测刷新入口监测。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="APPROACH")
    stale = {"junction": "J2", "state": "entered_competitor",
             "target": "b153", "depth_target_mm": 0.555, "d_target_mm": 1.0,
             "observation_complete": True,
             "competitors": {"b48": {"depth_mm": 0.4, "d_mm": 0.9,
                                     "inside": True}}}
    ctrl._cur_entry = dict(stale)
    st2 = make_st(s_w=79.3, cs=101)
    st2["control_step"] = 101
    ctrl._begin_handover(st2)
    es = ctrl._cur_entry or {}
    check("T44", "接管首步 _cur_entry 由当前物理观测重建（不再是前缀末步旧值）",
          es.get("junction") == "J2"
          and abs(float(es.get("depth_target_mm") or 0.0) - 0.555) > 1e-3,
          {"depth_after": es.get("depth_target_mm"),
           "depth_stale": 0.555})


def t45_prealign_triggered_on_reentry():
    """b22-B 主问题：重复再入同一竞争支 → 退出后预对齐（非零滚转请求）。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="REAPPROACH")
    ctrl.rec_state["capture_pending"] = False
    ctrl.rec_state["exit_certified"] = True
    ctrl.j2["capture_log"] = [
        {"competitor": "b41", "capture_step": 100, "exit_step": 110,
         "source": "handover"},
        {"competitor": "b41", "capture_step": 120, "exit_step": None,
         "source": "reapproach_capture"}]
    ctrl.j2["arc"] = 83.5
    o = _release_obs(ctrl, depth=0.0, sib=0.2, nearest="b96", obs_id=130,
                     s_w=82.1, xtip=84.0)
    out = ctrl._post_release(st, o)
    a = np.asarray(out.get("action"), float)
    check("T45", "重复再入证据成立 → 退出后进入预对齐并下发非零滚转",
          str(ctrl.j2["v4_phase"]) == "PREALIGN"
          and abs(float(a[0, 1])) > 1e-6
          and "prealign" in str((out.get("log") or {}).get("mode")),
          {"phase": ctrl.j2["v4_phase"], "omega_w": float(a[0, 1])})


def t46_no_prealign_without_reentry():
    """b116-B 保护：单次捕获无重复再入 → 退出后仍为纯重接近。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="REAPPROACH")
    ctrl.rec_state["capture_pending"] = False
    ctrl.j2["capture_log"] = [
        {"competitor": "b153", "capture_step": 100, "exit_step": 110,
         "source": "handover"}]
    ctrl.j2["arc"] = 83.5
    o = _release_obs(ctrl, depth=0.0, sib=0.2, nearest="b156", obs_id=130,
                     s_w=78.0, xtip=84.0)
    out = ctrl._post_release(st, o)
    a = np.asarray(out.get("action"), float)
    check("T46", "无重复再入证据 → 不触发预对齐，保持纯重接近",
          str(ctrl.j2["v4_phase"]) == "REAPPROACH"
          and abs(float(a[0, 1])) < 1e-9 and float(a[0, 0]) > 0,
          {"phase": ctrl.j2["v4_phase"], "v_w": float(a[0, 0])})


def t47_prealign_rounds_exhausted_stop():
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="REAPPROACH")
    ctrl.rec_state["capture_pending"] = False
    ctrl.j2["capture_log"] = [
        {"competitor": "b41", "capture_step": 100, "exit_step": 110,
         "source": "handover"},
        {"competitor": "b41", "capture_step": 120, "exit_step": None,
         "source": "reapproach_capture"}]
    ctrl.j2["prealign_count"] = 2
    o = _release_obs(ctrl, depth=0.0, sib=0.2, nearest="b96", obs_id=130,
                     s_w=82.1, xtip=84.0)
    out = ctrl._post_release(st, o)
    check("T47", "预对齐轮数用尽且仍重复再入 → 显式停止（不再原样重试）",
          bool(out.get("stop")) and "v4_repeat_loop" in str(out.get("stop")),
          {"stop": out.get("stop")})


def t48_prealign_cancel_on_capture():
    """安全最高优先级：预对齐期间真实捕获 → 取消滚转并进入退出。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="REAPPROACH")
    ctrl.j2["prealign"] = {"left": 3, "omega": 2.5, "target_rad": 1.32,
                           "roll_done": 0.0, "signed_roll": 0.0,
                           "round": 1, "competitor": "b41"}
    o = _capture_obs(ctrl, obs_id=131)
    out = _v4_step_with(ctrl, st, o)
    check("T48", "预对齐期间真实捕获 → 取消预对齐、进入 COMPETITOR_CAPTURED",
          ctrl.j2.get("prealign") is None
          and str(ctrl.j2["v4_phase"]) == "RELEASE"
          and ctrl.rec_state.get("capture_pending") is True,
          {"phase": ctrl.j2["v4_phase"],
           "mode": (out.get("log") or {}).get("mode")})


def t49_mouth_no_gain_escalation():
    """b131：mouth_no_gain 循环无深度进展 → 第 2 次深卸载、第 3 次停止。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="PROBE")
    ctrl.j2["max_depth"] = 0.49
    v = {"action": "continue", "verdict": "improving", "capture": "FALSE",
         "d_depth": None, "d_target": None, "d_arc": None}
    p = {"cand": None, "last_verdict": "improving"}
    o1 = _release_obs(ctrl, depth=0.44, obs_id=1)
    out1 = ctrl._decide_after_probe(st, o1, p, v)
    l1 = ctrl.j2.get("release_layer")
    seq_cycles1 = int(ctrl.j2["mouth_seq"]["cycles"])
    o2 = _release_obs(ctrl, depth=0.44, obs_id=2)
    out2 = ctrl._decide_after_probe(st, o2, p, v)
    l2 = ctrl.j2.get("release_layer")
    seq_cycles2 = int(ctrl.j2["mouth_seq"]["cycles"])
    o3 = _release_obs(ctrl, depth=0.44, obs_id=3)
    out3 = ctrl._decide_after_probe(st, o3, p, v)
    check("T49", "浅停滞：第 1 次短卸载不变，第 2 次升级深卸载，第 3 次显式停止",
          l1 == 1 and l2 == 2 and seq_cycles2 == 2
          and bool(out3.get("stop"))
          and "v4_shallow_stall" in str(out3.get("stop")),
          {"layer1": l1, "layer2": l2, "cycles": seq_cycles2,
           "stop": out3.get("stop")})


def t50_b137_progress_no_escalation():
    """b137 保护：mouth_no_gain 循环但有真实深度进展 → 永不升级/停止。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="PROBE")
    ctrl.j2["max_depth"] = 1.29
    ctrl.j2["mouth_seq"] = {"start_max": 1.028, "cycles": 1}
    v = {"action": "continue", "verdict": "improving", "capture": "FALSE",
         "d_depth": None, "d_target": None, "d_arc": None}
    p = {"cand": None, "last_verdict": "improving"}
    o = _release_obs(ctrl, depth=1.08, obs_id=2)
    out = ctrl._decide_after_probe(st, o, p, v)
    check("T50", "b137 式进展循环：第 2 次仍是短卸载（不误升级深卸载）",
          int(ctrl.j2.get("release_layer", 1)) == 1
          and not out.get("stop"),
          {"layer": ctrl.j2.get("release_layer"),
           "cycles": ctrl.j2["mouth_seq"]["cycles"]})


def t51_c2c3_search_reachable():
    """F5：C2/C3 在选支区窗口无改善时创建搜索进入 REALIGN（不再死代码）。"""
    ctrl = make_ctrl("C3")
    st = start(ctrl, phase="PROBE")
    v = {"action": "next", "verdict": "reject", "capture": "FALSE",
         "d_depth": None, "d_target": None, "d_arc": None}
    p = {"cand": None, "last_verdict": "reject"}
    o = _release_obs(ctrl, depth=0.0, sib=0.2, nearest="b96", obs_id=1,
                     dT=0.60)
    out = ctrl._decide_after_probe(st, o, p, v)
    # 0° 候选为纯推进基线：搜索已创建，相位先 REALIGN 后转入 PROBE
    check("T51", "C2/C3 选支区无改善 → 创建搜索进入 REALIGN（可达性修复）",
          ctrl.j2.get("search") is not None
          and str(ctrl.j2["v4_phase"]) in ("REALIGN", "PROBE"),
          {"phase": ctrl.j2["v4_phase"],
           "search_created": ctrl.j2.get("search") is not None,
           "mode": (out.get("log") or {}).get("mode")})


def t52_end_to_end_recovery_flow():
    """端到端：捕获→退出→重接近→再捕获→退出→预对齐→非零滚转→受限推进。

    从真实入口（capture 检测）驱动状态机，每个控制步只下发一个动作。
    观测按 b22-B rev5 的真实时序编排：两次同支捕获之间是纯重接近。
    """
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="APPROACH")
    ctrl._v4_start("J2", st, "captured")
    ctrl.j2["arc"] = 83.5
    o = _capture_obs(ctrl, obs_id=1)
    ctrl._capture_detected(o, "takeover_capture")
    ctrl._set_phase("COMPETITOR_CAPTURED")
    modes = []
    roll_actions = 0
    n_actions = 0
    # 时序编排（对齐 b22-B rev5 节奏）：
    # 1-7 首次退出认证（i=7 认证完成→REAPPROACH）；8-12 纯重接近；
    # 13 再次捕获 b48；14-16 二次退出认证（i=16 完成→触发预对齐）；
    # 17-20 预对齐滚转收尾与结束帧；21-25 重新接近
    for i in range(1, 26):
        if ctrl.j2 is None:
            break
        if i == 13:
            o = _capture_obs(ctrl, obs_id=100 + i)
        elif i <= 7 or (14 <= i <= 16):
            o = _release_obs(ctrl, depth=0.0, sib=0.3, nearest="b96",
                             obs_id=100 + i, xtip=84.5 - 0.1 * i)
        elif i in (17, 18, 19, 20):
            o = _release_obs(ctrl, depth=0.0, sib=0.2, nearest="b96",
                             obs_id=100 + i, s_w=82.1, xtip=84.5)
        else:
            o = _release_obs(ctrl, depth=0.0, sib=0.2, nearest="b96",
                             obs_id=100 + i, s_w=82.1 + 0.03 * i, xtip=84.5)
        out = _v4_step_with(ctrl, st, o)
        if out.get("action") is not None:
            n_actions += 1
            a = np.asarray(out["action"], float)
            if abs(float(a[0, 1])) > 1e-6:
                roll_actions += 1
        modes.append(str((out.get("log") or {}).get("mode")))
    check("T52", "端到端状态流：每步单动作，预对齐实际产生非零滚转",
          n_actions == len(modes) and roll_actions >= 1
          and any("prealign" in m for m in modes),
          {"n_actions": n_actions, "roll_actions": roll_actions,
           "phases_seen": sorted(set(m.split("[", 1)[1].split("]", 1)[0]
                                     for m in modes if "[" in m)),
           "last_modes": modes[-6:]})


def t53_b22_archived_handover_replay():
    """b22-B 真实前缀回放：控制步 t 使用物理记录 t−1；接管首步用记录 280。

    正确时序（冻结约定）：动作 t 执行前状态 = 记录 t−1，执行后产生记录 t。
    前缀末步（控制步 280）观测记录 279 → J3 深度 0.55545；
    接管首步（控制步 281）使用动作前记录 280 → 深度 0.78719，
    且同一步骤的父类链更新不得再计入一次有效帧。
    """
    import csv as _csv
    run = ENDO / "diagnostics/branch_recovery_research_v4/results/b3d_c1_b22_B"
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    recs = {int(r["step"]): r for r in nav["records"]
            if r.get("step") is not None}
    prefix = json.loads((V5 / "prefixes/b22_B_s280.json").read_text(
        encoding="utf-8"))
    acts = {int(k): v for k, v in prefix.get("actions", {}).items()}
    ctrl = make_ctrl("C1", task_name="task_branch_22.json")
    ctrl._prefix = prefix
    ctrl._prefix_actions = acts
    ctrl._prefix_before = {int(k): v for k, v in
                           (prefix.get("before") or {}).items()}
    ctrl._prefix_n = int(prefix.get("n_prefix") or 280)
    ctrl._handover_done = False
    ctrl._handover_step = ctrl._prefix_n + 1
    for cs in range(1, ctrl._prefix_n + 1):
        rec = recs.get(cs - 1)  # 控制步 cs 的动作前状态 = 记录 cs−1
        if rec is None:
            continue
        st = make_st(s_w=float(rec["arc_mm"]), xtip_w=float(rec["xtips_mm"][0]),
                     xtip_c=float(rec["xtips_mm"][1]), cs=cs,
                     tip_w=rec.get("tip_pos_mm"))
        ctrl._observe_only(st, cs)
    stale_depth = float((ctrl._cur_entry or {}).get("depth_target_mm") or -1.0)
    # 接管首步（控制步 281）使用动作前记录 280
    rec = recs.get(ctrl._prefix_n)
    st = make_st(s_w=float(rec["arc_mm"]), xtip_w=float(rec["xtips_mm"][0]),
                 xtip_c=float(rec["xtips_mm"][1]), cs=ctrl._prefix_n + 1,
                 tip_w=rec.get("tip_pos_mm"))
    ctrl._last_st = st
    ctrl._begin_handover(st)
    fresh_depth = float((ctrl._cur_entry or {}).get("depth_target_mm") or -1.0)
    cap = (ctrl._obs.capture()[0] if ctrl._obs is not None else "UNKNOWN")
    # 同一物理观测重复更新监视器不得再次计入有效帧：接管步后再次调用
    # 监视器 update（父类链语义）应返回缓存结果，计数不前进。
    mon = ctrl.mons.get("J3")
    cnt_before = None if mon is None else int(mon.cnt_target)
    es_again = None
    if mon is not None:
        es_again = mon.update(ctrl._prefix_n + 1,
                              np.asarray(rec["tip_pos_mm"], float),
                              float(rec["arc_mm"]))
    cnt_after = None if mon is None else int(mon.cnt_target)
    dedup_ok = es_again is not None and cnt_before == cnt_after
    check("T53", "b22-B 真实前缀回放：接管前后深度 0.55545→0.78719，"
          "同一物理观测不重复计数",
          cap == "TRUE" and dedup_ok
          and abs(stale_depth - 0.55545) < 1e-4
          and abs(fresh_depth - 0.78719) < 1e-4,
          {"stale_depth": stale_depth, "fresh_depth": fresh_depth,
           "capture": cap, "cnt_dedup": dedup_ok})


def t54_c1_cycles_3_4_5_with_progress():
    """C1 进度保护：第 3/4/5 次卸载每次都有 ≥0.15 mm 新前沿 → 保持短卸载。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="PROBE")
    ctrl.j2["max_depth"] = 1.20
    ctrl.j2["mouth_seq"] = {"start_max": 0.90, "cycles": 2,
                            "anchor": 1.05, "stale": 0}
    v = {"action": "continue", "verdict": "improving", "capture": "FALSE",
         "d_depth": None, "d_target": None, "d_arc": None}
    p = {"cand": None, "last_verdict": "improving"}
    layers, stopped = [], False
    for i, peak in enumerate((1.20, 1.35, 1.51), start=3):
        ctrl.j2["max_depth"] = peak
        o = _release_obs(ctrl, depth=0.62, nearest="b153", obs_id=i)
        out = ctrl._decide_after_probe(st, o, p, v)
        layers.append(ctrl.j2.get("release_layer"))
        stopped = stopped or bool(out.get("stop"))
    seq = ctrl.j2["mouth_seq"]
    check("T54", "C1 第 3/4/5 次卸载均有有效进展：保持短卸载、不升级不停止",
          layers == [1, 1, 1] and not stopped and seq["cycles"] == 5
          and seq["stale"] == 0,
          {"layers": layers, "cycles": seq["cycles"], "stale": seq["stale"],
           "anchor": seq.get("anchor")})


def t55_c1_progress_then_long_stagnation():
    """C1 进度保护有限：曾有进展但随后长期无改善 → 第 5 次深卸载、第 6 次停止。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="PROBE")
    ctrl.j2["max_depth"] = 1.20
    ctrl.j2["mouth_seq"] = {"start_max": 0.90, "cycles": 1,
                            "anchor": 1.20, "stale": 0}
    v = {"action": "continue", "verdict": "improving", "capture": "FALSE",
         "d_depth": None, "d_target": None, "d_arc": None}
    p = {"cand": None, "last_verdict": "improving"}
    layers, stopped_at = [], None
    for i in range(2, 8):
        o = _release_obs(ctrl, depth=0.62, nearest="b153", obs_id=i)
        out = ctrl._decide_after_probe(st, o, p, v)
        if out.get("stop") and stopped_at is None:
            stopped_at = i
        if out.get("stop"):
            break
        layers.append(ctrl.j2.get("release_layer"))
    seq = ctrl.j2["mouth_seq"] if ctrl.j2 is not None else {}
    check("T55", "C1 有历史进展但长期停滞：第 5 次深卸载，第 6 次显式停止",
          layers == [1, 1, 1, 2] and stopped_at == 6
          and "v4_shallow_stall" in str(ctrl.stop_reason or ""),
          {"layers": layers, "stopped_at": stopped_at,
           "stale": seq.get("stale")})


def t56_b137_five_unloads_protected():
    """b137 保护：第 2 次取得进展基准后 stale 0→3，五次短卸载全部保留。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="PROBE")
    ctrl.j2["max_depth"] = 0.96
    v = {"action": "continue", "verdict": "improving", "capture": "FALSE",
         "d_depth": None, "d_target": None, "d_arc": None}
    p = {"cand": None, "last_verdict": "improving"}
    peaks = (0.96, 1.3356, 1.4581, 1.4581, 1.4581)
    layers, stale_trace, stopped = [], [], False
    for i, peak in enumerate(peaks, start=1):
        ctrl.j2["max_depth"] = peak
        o = _release_obs(ctrl, depth=0.62, nearest="b153", obs_id=i)
        out = ctrl._decide_after_probe(st, o, p, v)
        layers.append(ctrl.j2.get("release_layer"))
        stale_trace.append(int(ctrl.j2["mouth_seq"]["stale"]))
        stopped = stopped or bool(out.get("stop"))
    check("T56", "b137 五次有效卸载历史：全程短卸载、无深卸载、无停止",
          layers == [1, 1, 1, 1, 1] and stale_trace == [1, 0, 1, 2, 3]
          and not stopped,
          {"layers": layers, "stale": stale_trace})


def t57_b116_single_exit_no_roll():
    """b116 类：单次捕获、方向有利（margin 为正）→ 退出后不滚转，纯重接近。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="RELEASE")
    k = 130
    ctrl.rec_state.update({"capture_pending": False, "exit_certified": True})
    ctrl.j2["capture_log"] = [
        {"competitor": "b153", "capture_step": 100, "exit_step": k,
         "source": "handover"}]
    ctrl.j2["exit_margins"] = [(k - 2, 0.40), (k - 1, 0.30), (k, 0.20)]
    ctrl.j2["arc"] = 83.5
    o = _release_obs(ctrl, depth=0.0, sib=0.2, nearest="b156", obs_id=k,
                     s_w=78.0, xtip=84.0)
    out = ctrl._post_release(st, o)
    a = np.asarray(out.get("action"), float)
    check("T57", "b116 类方向有利退出：不触发预对齐，保持纯重接近",
          str(ctrl.j2["v4_phase"]) == "REAPPROACH"
          and abs(float(a[0, 1])) < 1e-9 and float(a[0, 0]) > 0,
          {"phase": ctrl.j2["v4_phase"], "v_w": float(a[0, 0])})


def t58_monitor_dedup_same_observation():
    """同一控制步重复调用监视器 update：只计一次，返回缓存结果。"""
    from v5_monitor import V4EntryMonitor
    ctrl = make_ctrl("C1", task_name="task_branch_22.json")
    mon = ctrl.mons["J3"]
    p = np.array([1.0, 2.0, 3.0], float)
    o1 = mon.update(77, p, 78.0)
    n_hist = len(mon.history)
    o2 = mon.update(77, p, 78.0)
    o3 = mon.update(78, p, 78.0)
    check("T58", "同一物理观测重复更新监视器：返回缓存、计数与历史不重复推进",
          o2 is o1 and o3 is not o1 and len(mon.history) == n_hist + 1
          and int(mon.cnt_target) == int(o1["cnt_target"]),
          {"cnt": int(mon.cnt_target)})


def t59_junction_switch_clears_history():
    """分岔切换 / 新捕获：C1 历史缓冲（exit_margins/mouth_seq/approach_motion）清理。"""
    ctrl = make_ctrl("C1", task_name="task_branch_22.json")
    st = start(ctrl, phase="APPROACH")
    ctrl.j2["exit_margins"] = [(1, None), (2, None)]
    ctrl.j2["mouth_seq"] = {"cycles": 1}
    ctrl.j2["approach_motion"] = [(1, 80.0, 79.0, 0.5, np.zeros(3))]
    ctrl.j2_done["J2"] = True
    ctrl.j2 = None
    st2 = make_st(s_w=83.6, cs=150)
    ctrl._v4_start("J3", st2, "captured")
    fresh_ok = (ctrl.j2.get("mouth_seq") is None
                and "exit_margins" not in ctrl.j2
                and "approach_motion" not in ctrl.j2)
    ctrl.j2["exit_margins"] = [(1, None)]
    ctrl.j2["mouth_seq"] = {"cycles": 2}
    o = _capture_obs(ctrl, obs_id=151)
    ctrl._capture_detected(o, "reapproach_capture")
    reset_ok = (ctrl.j2.get("exit_margins") == []
                and ctrl.j2.get("mouth_seq") is None)
    check("T59", "分岔切换建立全新状态；新捕获清空方向竞争与支口停滞历史",
          fresh_ok and reset_ok,
          {"fresh_ok": fresh_ok, "reset_ok": reset_ok})


def t60_exit_margin_invalid_inputs():
    """方向竞争指标：几何缺失 / 非有限切向 / 零切向 / 观测不全 → None。"""
    ctrl = make_ctrl("C1", task_name="task_branch_22.json")
    st = make_st(s_w=84.0, cs=1, tip_w=[0.0, 0.0, 0.0])
    o = mk_obs(ctrl, junction="J3", obs_id=1)
    m_ok = ctrl._exit_margin(st, o, "b41")
    st_bad = dict(st)
    st_bad["tan_w"] = np.array([np.nan, 1.0, 0.0])
    m_nan = ctrl._exit_margin(st_bad, o, "b41")
    st_z = dict(st)
    st_z["tan_w"] = np.zeros(3)
    m_zero = ctrl._exit_margin(st_z, o, "b41")
    o_inc = mk_obs(ctrl, junction="J3", obs_id=1, complete=False)
    m_inc = ctrl._exit_margin(st, o_inc, "b41")
    m_unknown = ctrl._exit_margin(st, o, "b999")
    check("T60", "方向竞争指标：正常输入有限值；缺失/非有限/零切向/无几何 → None",
          m_ok is not None and math.isfinite(m_ok) and m_nan is None
          and m_zero is None and m_inc is None and m_unknown is None,
          {"m_ok": m_ok, "m_nan": m_nan, "m_zero": m_zero,
           "m_inc": m_inc, "m_unknown": m_unknown})


def t61_multiple_competitors():
    """多竞争支观测：捕获取最近满足者；方向指标只对实际捕获支（有几何）计算。"""
    ctrl = make_ctrl("C1", task_name="task_branch_22.json")
    st = make_st(s_w=84.0, cs=1, tip_w=[0.0, 0.0, 0.0])
    o = mk_obs(ctrl, junction="J3", obs_id=1, depth=0.10, dT=1.40,
               comps={"b41": {"depth_mm": 0.62, "d_mm": 0.50, "inside": True},
                      "b999": {"depth_mm": 0.70, "d_mm": 0.45, "inside": True}},
               nearest="b999")
    cap, name, ev = o.capture()
    m_unknown = ctrl._exit_margin(st, o, name) if name == "b999" else None
    m_b41 = ctrl._exit_margin(st, o, "b41")
    check("T61", "多竞争支：捕获取最近满足者；无几何支指标为 None，实际竞争支可计算",
          cap == "TRUE" and name == "b999" and m_unknown is None
          and m_b41 is not None and math.isfinite(m_b41),
          {"capture": cap, "name": name, "m_b41": m_b41})


def t62_low_transmission_retract_resets():
    """低效推进窗口混入回撤：窗口清零；回撤后需完整 21 帧才可触发。"""
    ctrl = make_ctrl("C1")
    start(ctrl, phase="APPROACH")
    def feed(k, xtip):
        o = mk_obs(ctrl, depth=0.6, dT=0.90, nearest="b153", s_w=79.0,
                   tipj=0.3, obs_id=k)
        o.xtip_w = xtip
        o.tip = np.zeros(3)
        return ctrl._low_transmission(o)
    for i in range(1, 11):
        feed(i, 84.5 + 0.1 * i)
    trig_retract = feed(11, 84.5 + 0.5)  # xtip 下降 → 窗口清零
    last = None
    for i in range(12, 32):
        last = feed(i, 84.5 + 0.1 * i)
    trig_full = feed(32, 84.5 + 0.1 * 32)
    check("T62", "低效推进窗口混入回撤即清零；回撤后第 21 帧才重新触发",
          trig_retract is False and last is False and trig_full is True,
          {"trig_retract": trig_retract, "last": last, "trig_full": trig_full})


def t63_stable_entry_no_restart():
    """稳定进入目标分支：恢复状态机关闭，后续步骤不再启动恢复。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="TARGET_VERIFY")
    ctrl.j2["left"] = 5
    ctrl.j2["trial"] = 0
    out = None
    for i in range(3):
        o = mk_obs(ctrl, depth=2.2, dT=0.40, inside=True, obs_id=20 + i,
                   nearest="b153")
        ctrl._obs = o
        out = ctrl._phase_verify(st, o, ctrl.perm.forward(o))
    closed = (ctrl.j2 is None and ctrl.j2_done.get("J2") is True
              and not ctrl.rec_state.get("capture_pending")
              and (out.get("log") or {}).get("mode") == "v4_restore")
    st2 = make_st(s_w=80.5, cs=150)
    o2 = mk_obs(ctrl, depth=2.3, dT=0.40, inside=True, obs_id=50,
                nearest="b153")
    ctrl._obs = o2
    try:
        ctrl._prac_step(st2)
        still_none = ctrl.j2 is None
    except Exception as exc:  # noqa: BLE001
        still_none = False
        check("T63", f"异常: {exc}", False)
        return
    check("T63", "稳定进入目标分支：状态机关闭且后续观测不重新启动恢复",
          closed and still_none,
          {"closed": closed, "j2_none_after": still_none})


def t64_no_prealign_before_exit_certified():
    """退出认证未完成：即使有重复再入证据也不得提前滚转。"""
    ctrl = make_ctrl("C1")
    ctrl.j2 = {"name": "J2", "arc": 83.5, "v4_phase": "RELEASE",
               "trial": 0, "left": 1,
               "capture_log": [
                   {"competitor": "b41", "capture_step": 100,
                    "exit_step": 110, "source": "handover"},
                   {"competitor": "b41", "capture_step": 120,
                    "exit_step": None, "source": "reapproach_capture"}],
               "prealign_count": 0, "exit_margins": []}
    ctrl.rec_state["exit_certified"] = False
    o = _release_obs(ctrl, obs_id=130)
    before = ctrl._prealign_due(o)
    ctrl.rec_state["exit_certified"] = True
    after = ctrl._prealign_due(o)
    check("T64", "退出认证未完成不提前滚转；认证完成后重复再入才触发预对齐",
          before is False and after is True, {"before": before, "after": after})


def t65_budget_exhausted_and_safety_latch():
    """恢复预算耗尽 → 显式停止；安全失效 → 安全锁存停止。"""
    ctrl = make_ctrl("C1")
    st = start(ctrl, phase="TARGET_VERIFY")
    ctrl.j2["trial"] = 7
    ctrl.j2["left"] = 1
    ctrl.j2["entry_frames"] = 0
    ctrl.j2["verify_active"] = True
    o = mk_obs(ctrl, depth=1.0, dT=0.9, inside=False, obs_id=9)
    out = ctrl._phase_verify(st, o, ctrl.perm.forward(o))
    budget_ok = bool(out.get("stop")) and "v4_entry_timeout" in str(
        out.get("stop"))
    ctrl2 = make_ctrl("C1")
    st2 = start(ctrl2, phase="APPROACH")
    o2 = mk_obs(ctrl2, safety=False, obs_id=2)
    out2 = ctrl2._phase_approach(st2, o2, ctrl2.perm.forward(o2))
    safety_ok = bool(out2.get("stop")) and "v4_safety_stop" in str(
        out2.get("stop"))
    check("T65", "恢复预算耗尽显式停止；安全失效触发安全锁存停止",
          budget_ok and safety_ok,
          {"budget_stop": out.get("stop"), "safety_stop": out2.get("stop")})


def t66_strict_sustained_windows():
    """持续恢复认证：完整 21 记录 CERTIFIED；缺记录/缺深度 INCOMPLETE；最近支不符 FAILED。"""
    from tools.analyze_v5 import strict_sustained
    def rec(s, nearest="b24", depth=1.2):
        return {"step": s, "arc_mm": 80.0 + 0.05 * s,
                "xtips_mm": [80.0 + 0.05 * s, 79.0],
                "safety": {"ok": True}, "branch": {"nearest": nearest},
                "controller": {"v4": {"depth": depth}}}
    ev = {"event": "v4_target_recovered", "junction": "J3", "control_step": 300}
    full = strict_sustained([rec(s) for s in range(300, 321)], ev, [],
                            junction_target="b24")
    missing = strict_sustained([rec(s) for s in range(300, 320)], ev, [],
                               junction_target="b24")
    recs2 = [rec(s) for s in range(300, 321)]
    recs2[5] = {"step": 305, "arc_mm": 1.0, "xtips_mm": [1.0, 1.0],
                "safety": {"ok": True}, "branch": {"nearest": "b24"},
                "controller": {}}
    nodep = strict_sustained(recs2, ev, [], junction_target="b24")
    recs3 = [rec(s, nearest="b41") for s in range(300, 321)]
    fail_near = strict_sustained(recs3, ev, [], junction_target="b24")
    check("T66", "持续恢复窗口：完整 CERTIFIED；缺记录/缺深度 INCOMPLETE；最近支不符 FAILED",
          full["status"] == "CERTIFIED" and missing["status"] == "INCOMPLETE"
          and nodep["status"] == "INCOMPLETE"
          and fail_near["status"] == "FAILED",
          {"full": full["status"], "missing": missing["status"],
           "nodep": nodep["status"], "fail_near": fail_near["status"]})


def main() -> int:
    for fn in (t01_capture_requires_lead, t02_b22_384_like,
               t03_true_capture_blocks, t04_depth_alone_not_capture,
               t05_observation_unknown, t06_nan_inf, t07_entry_unique_count,
               t08_entry_nonconsecutive_reset, t09_entry_three_frames_recovers,
               t10_roll_denied_outside_region, t11_roll_allowed_in_corridor,
               t12_roll_budget_hard_cap, t13_over_retract_guard,
               t14_release_unload_by_material, t15_capture_release_requires_exit,
               t16_forward_denied_while_pending,
               t17_probe_eval_reject_not_competitor, t18_probe_eval_approach,
               t19_transport_only, t20_junction_mismatch_hold,
               t21_unknown_phase_stop, t22_safety_stop, t23_coarse_search_order,
               t24_refinement_queued, t25_refinement_resolution_guard,
               t26_fingerprints_distinct, t27_algorithm_hash_stable,
               t28_consistency_prefix_missing_fails,
               t29_consistency_no_prefix_not_applicable, t30_passthrough_c0,
               t31_real_rotation_reference, t32_prefix_mismatch_stop,
               t33_consistency_prefix_pre_post_pass,
               t34_archived_prefix_jam_replay, t35_ablation_roll_gate,
               t36_event_numpy_serializable,
               t37_consistency_source_snapshot_mismatch,
               t38_post_release_capture_stops_no_recursion,
               t39_at_mouth_predicate,
               t40_capture_budget_uses_wire_bound,
               t41_capture_retract_not_in_cycle_budget,
               t42_probe_feed_counts_executed_only,
               t43_release_planned_executed_split,
               t44_handover_refreshes_entry,
               t45_prealign_triggered_on_reentry,
               t46_no_prealign_without_reentry,
               t47_prealign_rounds_exhausted_stop,
               t48_prealign_cancel_on_capture,
               t49_mouth_no_gain_escalation,
               t50_b137_progress_no_escalation,
               t51_c2c3_search_reachable,
               t52_end_to_end_recovery_flow,
               t53_b22_archived_handover_replay,
               t54_c1_cycles_3_4_5_with_progress,
               t55_c1_progress_then_long_stagnation,
               t56_b137_five_unloads_protected,
               t57_b116_single_exit_no_roll,
               t58_monitor_dedup_same_observation,
               t59_junction_switch_clears_history,
               t60_exit_margin_invalid_inputs,
               t61_multiple_competitors,
               t62_low_transmission_retract_resets,
               t63_stable_entry_no_restart,
               t64_no_prealign_before_exit_certified,
               t65_budget_exhausted_and_safety_latch,
               t66_strict_sustained_windows):
        try:
            fn()
        except Exception as exc:  # noqa: BLE001
            check(fn.__name__, fn.__name__, False,
                  f"{type(exc).__name__}: {exc}")
    n = len(RESULTS["checks"])
    n_pass = sum(1 for c in RESULTS["checks"] if c["status"] == "PASS")
    RESULTS["n_checks"] = n
    RESULTS["n_pass"] = n_pass
    RESULTS["all_pass"] = bool(n == n_pass)
    out = V5 / "summary" / "offline_tests.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(RESULTS, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(f"\n{n_pass}/{n} PASS -> {out}")
    return 0 if n == n_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
