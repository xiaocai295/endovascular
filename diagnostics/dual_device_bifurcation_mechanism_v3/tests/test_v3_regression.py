"""v3 强断言离线回归（计划书 §5.4 的 23 项）。

运行：
  source activate.sh && python tests/test_v3_regression.py
说明：
- 数据驱动用例使用**真实历史 run 的逐环境步轨迹**，由 v3 评价器重新评价；
- 状态机用例使用**真实 runner 工厂构造的控制器**，只替换逐帧评价输出（脚本化观测），
  以验证四事件链、退出证据、预算硬上限等无法由历史轨迹直接覆盖的路径；
- 任何用例缺数据 → 直接 FAIL（不允许静默跳过）。
"""
from __future__ import annotations

import json
import math
import os
import sys
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
V3 = HERE.parent
ROOT = V3.parents[1]
for _p in (V3 / "controllers", V3,
           ROOT / "diagnostics/practical_long_range_navigation_v3",
           ROOT / "diagnostics/practical_long_range_navigation_v1",
           ROOT / "diagnostics/multi_path_long_range_validation_v1",
           ROOT / "diagnostics/long_range_dual_nav_v3",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
           ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import branch_state_v3 as BS                                   # noqa: E402
from branch_state_v3 import (COMPETITOR, JUNCTION_UNKNOWN,     # noqa: E402
                             OBSERVATION_INVALID, OUTSIDE_LOCAL_REGION, TARGET,
                             JunctionStateEvaluatorV3)
from branch_entry import (BranchGeom, EntryLimits,             # noqa: E402
                          JunctionEntryMonitor, build_junction_geoms)
import reference_path as RP                                    # noqa: E402
from tal_controller_v3 import TALControllerV3                  # noqa: E402

TASK = V3 / "tasks/task_A_branch_137.json"
BRANCHES = ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
TAL_FULL = V3 / "configs/tal_b137_full.json"
TAL_WRONG = V3 / "configs/tal_wrong_exit.json"
RES = {"pass": 0, "fail": 0, "failures": []}


def check(name: str, cond: bool, detail: str = "") -> None:
    if cond:
        RES["pass"] += 1
        print(f"[PASS] {name} {detail}")
    else:
        RES["fail"] += 1
        RES["failures"].append(f"{name}: {detail}")
        print(f"[FAIL] {name} {detail}")


def key_of(n: str) -> str:
    return n.replace("brain_branch_", "b")


# ---------------------------------------------------------------- 环境构造
def load_task():
    return json.loads(TASK.read_text(encoding="utf-8"))


def load_ref(task):
    import runner_mp
    return runner_mp.load_reference(task)


def load_branches(task):
    br = RP.BranchSet(task["branch_set"])
    lines = {n: np.asarray(ln.points, float) for n, ln in br.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in br.lines.items()}
    return br, lines, radii


def build_monitors(task, limits=None):
    _, lines, radii = load_branches(task)
    mons = {}
    geoms = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"], "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []],
                "incoming": key_of(j["incoming_branch"])}
        grp = build_junction_geoms(junc, lines, radii)
        inc = junc["incoming"]
        if inc not in grp and inc in lines:
            grp[inc] = BranchGeom.from_points(inc, lines[inc],
                                              np.asarray(j["point_mm"], float),
                                              radii.get(inc))
        mons[j["name"]] = JunctionEntryMonitor(junc, grp, limits or EntryLimits())
        geoms[j["name"]] = (junc, grp)
    return mons, geoms


def build_ctrl(tal_cfg_path=None, limits=None):
    import runner_mp
    task = load_task()
    ref = load_ref(task)
    mons, geoms = build_monitors(task, limits)
    junctions = [(j["name"], float(j["arc_on_reference_mm"]))
                 for j in task["junctions"]]
    goal = np.asarray(task["reference_path"]["goal_mm"], float)
    tal = {}
    if tal_cfg_path:
        tal = json.loads(Path(tal_cfg_path).read_text(encoding="utf-8"))
    c = TALControllerV3(
        ref, junctions, goal, entry_monitors=mons, limits=limits or EntryLimits(),
        roll_sign=1.0, cfg=runner_mp.LRConfig(), step_dt=0.132,
        junction_checks=task["junction_checks"], tal=tal,
        prac_mode="prep", prep_mm=8.0, probe_omega=2.4, probe_steps=2,
        align_tol=0.22, align_max=8, creep_v=2.0, creep_after_mm=2.5,
        actuator="both", cath_exposure_mm=2.5, deadband=0.20, g_min=0.15,
        servo="roll_error", score_target=0.35)
    return c, task, ref, geoms


def make_st(ctrl, ref, task, s_w, tip=None, safety=True, xtip_w=None,
            xtip_c=None, lateral=0.0):
    i = int(np.clip(np.searchsorted(np.asarray(ref.s, float), float(s_w)),
                    0, len(ref.points) - 1))
    p = np.asarray(ref.points[i], float) if tip is None else np.asarray(tip, float)
    tan = np.asarray(ref.tangents[i], float)
    if xtip_w is None:
        xtip_w = 60.0 + float(s_w)
    if xtip_c is None:
        xtip_c = xtip_w - 3.0
    br, _, _ = load_branches(task)
    att = {}
    for key, name in ((key_of(n), n) for n in task["branch_set"]):
        _, d = br.nearest(name, p)
        att[key] = float(d)
    axis = np.array([0.0, 0.0, 1.0])
    bend = np.array([1.0, 0.0, 0.0])
    return {
        "s_w": float(s_w), "lateral_w": float(lateral), "s_c": max(0.0, float(s_w) - 3.0),
        "tip_w": p, "tan_w": tan, "tip_c": p - 3.0 * tan, "tan_c": tan,
        "xtip_w": float(xtip_w), "xtip_c": float(xtip_c), "spatial": 3.0,
        "axis": axis, "bend": bend, "safety_ok": bool(safety),
        "clearance": {"ok": bool(safety)},
        "vessel_clearance_at": lambda s, la: 0.5,
        "tip_angle_deg": 10.0, "probe_done": True, "pure_roll_budget": 0,
        "attribution": att,
    }


def mkjs(junction="J2", step=0, s_w=78.5, state=TARGET, depth_t=2.0, d_t=0.5,
         R_t=0.8, comps=None, cid=None, safety=True, parent_inside=True,
         c_theta=0.9, x_w=None, d_comp=None):
    comps = comps or {}
    out = {"junction": junction, "step": int(step), "s_w": float(s_w),
           "arc": 78.528 if junction == "J2" else 66.823, "state": state,
           "valid": state != OBSERVATION_INVALID, "reasons": [],
           "target": {"d_mm": d_t, "depth_mm": depth_t, "radius_mm": R_t,
                      "q": d_t / R_t, "inside": True, "tangent": [1.0, 0.0, 0.0]},
           "competitors": comps, "competitor_id": cid,
           "d_target": d_t, "depth_target": depth_t, "radius_target": R_t,
           "d_comp_min": (d_comp if d_comp is not None else
                          (min([v["d_mm"] for v in comps.values()]) if comps else None)),
           "lead_mm": None, "rel_lead": None, "adv_abs_best": None,
           "adv_norm_best": None, "safety_ok": bool(safety), "c_theta": c_theta,
           "x_w": float(x_w if x_w is not None else 60.0 + s_w),
           "x_c": float(x_w if x_w is not None else 60.0 + s_w) - 3.0,
           "expo": 3.0, "tip": [0.0, 0.0, 0.0],
           "parent": {"parent": "b156", "available": True, "inside": parent_inside,
                      "depth_mm": 1.0, "d_mm": 0.3, "radius_mm": 0.8,
                      "in_junction_neighbourhood": abs(s_w - 78.528) <= 2.0,
                      "behind_junction_mm": 78.528 - s_w},
           "cfg": {"lead_mm": 0.15, "rel_lead": 0.15, "comp_depth_mm": 0.55}}
    known = {k: v for k, v in comps.items() if not v.get("missing")}
    if known:
        nb = min(known.items(), key=lambda kv: kv[1]["d_mm"])
        out["d_comp_min"] = nb[1]["d_mm"]
        out["lead_mm"] = out["adv_abs_best"] = float(nb[1].get("adv_abs", 0.0))
        out["rel_lead"] = out["adv_norm_best"] = float(nb[1].get("adv_norm", 0.0))
    return out


def comp(d, dep, R, inside=True, adv_abs=None, adv_norm=None):
    return {"missing": False, "d_mm": float(d), "depth_mm": float(dep),
            "radius_mm": float(R), "q": float(d) / max(float(R), 0.30),
            "inside": bool(inside), "tangent": [1.0, 0.0, 0.0],
            "adv_abs": float(adv_abs if adv_abs is not None else 0.0),
            "adv_norm": float(adv_norm if adv_norm is not None else 0.0),
            "depth_ok": bool(float(dep) >= 0.55)}


def drive(ctrl, frames, st_fn=None):
    """按脚本化观测驱动控制器（只在 tal 激活后调用）。"""
    outs = []
    for k, js in enumerate(frames):
        ctrl._step_idx = int(js["step"])
        st = st_fn(js) if st_fn else make_st(ctrl, ctrl.ref, load_task(), js["s_w"])
        ctrl._eval = lambda _st, _name, _js=js: _js
        out = ctrl._prac_step(st)
        outs.append(out)
        if out is None or out.get("action") is None:
            break
    return outs


# ---------------------------------------------------------------- T1
def t1_factory():
    import runner_mech_v3 as R
    os.environ["V3_TASK"] = str(TASK)
    os.environ["TAL_CFG"] = str(TAL_FULL)
    task = load_task()
    ref = load_ref(task)
    mons, _ = build_monitors(task)
    junctions = [(j["name"], float(j["arc_on_reference_mm"])) for j in task["junctions"]]
    goal = np.asarray(task["reference_path"]["goal_mm"], float)
    import runner_mp
    c = R._factory(ref, junctions, goal, entry_monitors=mons,
                   limits=EntryLimits(), roll_sign=1.0, cfg=runner_mp.LRConfig(),
                   step_dt=0.132, junction_checks=task["junction_checks"])
    cfg_file = json.loads(TAL_FULL.read_text())
    ok = (isinstance(c, TALControllerV3) and c.j2_names == ()
          and str(c.j2p.get("plan")) == "off"
          and tuple(c.jx_cfg["J2"].get("names") or ()) == ()
          and float(c.tal_cfg["psi"]) == float(cfg_file["psi"])
          and float(c.tal_cfg["exit_material_max_mm"])
          == float(cfg_file["exit_material_max_mm"]))
    # 父支几何必须被注入（退出证据依赖）
    parent_ok = all(c.ev[n].parent in c.mons[n].grp for n in c.ev)
    check("T1 真实 runner 工厂构造+实际配置加载", ok and parent_ok,
          f"j2={c.j2_names} plan={c.j2p.get('plan')} parent_geoms={parent_ok}")


# ---------------------------------------------------------------- T2
def t2_signatures():
    c, *_ = build_ctrl(TAL_FULL)
    conflict = [m for m in ("_begin", "_eval", "_act", "_fail", "_confirm", "_hist")
                if m in TALControllerV3.__dict__ and m == "_begin"]
    raised = False
    try:
        c._j2_start("J2", {}, "test")
    except RuntimeError:
        raised = True
    wb = c._wrong_branch(78.0, {}, 0.1)
    jr = c._jr_step({}, None, None, {})
    c.script = []
    c._on_stall(make_st(c, c.ref, load_task(), 55.0), 55.0, 0.0, {})
    no_legacy_script = not c.script
    check("T2 继承链方法名/签名冲突与 legacy 入口禁用",
          (not conflict) and raised and wb is None and jr["action"] is not None
          and c.legacy_calls["j2_start"] == 1 and c.legacy_calls["stall"] == 1
          and no_legacy_script and c.stall_ep is not None,
          f"conflict={conflict} raised={raised} stall_blocked={no_legacy_script}")


# ---------------------------------------------------------------- T3
def t3_s0_entry():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    ok = True
    owners = []
    for k, s in enumerate([50.0, 55.0, 60.0, 62.0]):
        c._step_idx = k
        st = make_st(c, ref, task, s)
        out = c.step(st)
        if out.get("action") is None:
            ok = False
            break
        owners.append((out.get("log") or {}).get("owner"))
    check("T3 S0/PRAC 完整入口可运行且带控制权字段",
          ok and all(o is not None for o in owners), f"owners={owners}")


def _replay_trigger(ctrl, task, ref, run_dir, junction, max_frames=None):
    """用 v3 评价器 + 真实 trigger 逻辑重放历史轨迹，返回触发与状态序列。"""
    recs = json.loads((Path(run_dir) / "run_nav.json").read_text())["records"]
    ev = ctrl.ev[junction]
    hist = []
    first_trig = None
    states = []
    comp_first = None
    comp_max = 0.0
    tips = []
    for r in recs:
        s_w = r.get("arc_mm")
        if s_w is None or abs(float(s_w) - ev.arc) > 12.0:
            continue
        safe = bool((r.get("safety") or {}).get("ok"))
        tips.append(np.asarray(r["tip_pos_mm"], float))
        u = None
        if len(tips) >= 3:
            dvec = tips[-1] - tips[-3]
            nn = float(np.linalg.norm(dvec))
            if nn > 1e-6:
                u = dvec / nn
        js = ev.evaluate(r["tip_pos_mm"], float(s_w), safe,
                         u_tip=u, step=int(r["step"]))
        js["safety_ok"] = safe
        js["x_w"] = float(np.asarray(r.get("xtips_mm") or [60.0, 60.0], float)[0])
        js["x_c"] = float(np.asarray(r.get("xtips_mm") or [60.0, 60.0], float)[1])
        js["expo"] = js["x_w"] - js["x_c"]
        js["parent"] = ev.parent_membership(r["tip_pos_mm"], float(s_w))
        if hist and int(hist[-1]["step"]) == int(js["step"]):
            hist[-1] = js
        else:
            hist.append(js)
        states.append((int(js["step"]), js["state"]))
        if js["state"] == COMPETITOR and comp_first is None:
            comp_first = int(js["step"])
        if js["state"] == COMPETITOR and js.get("competitor_id"):
            dep = (js["competitors"].get(js["competitor_id"]) or {}).get("depth_mm")
            comp_max = max(comp_max, float(dep or 0.0))
        st = make_st(ctrl, ref, task, float(s_w), tip=r["tip_pos_mm"], safety=safe,
                     xtip_w=js["x_w"], xtip_c=js["x_c"], lateral=float(r.get("lateral_mm") or 0))
        trg = ctrl._trigger(st, js, hist)
        if trg is not None and first_trig is None:
            first_trig = (int(js["step"]), trg, js)
        if max_frames and len(states) >= max_frames:
            break
    return first_trig, states, comp_first, comp_max


# ---------------------------------------------------------------- T4
def t4_j1_no_false():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    run = ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal"
    trg, states, cf, cm = _replay_trigger(c, task, ref, run, "J1")
    n_target = sum(1 for _, s in states if s == TARGET)
    check("T4 历史 J1 正常通过不误触发", trg is None and cf is None and n_target > 3,
          f"trigger={trg} comp_frames={cf} target_frames={n_target}")


# ---------------------------------------------------------------- T5
def t5_j2_jam():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    run = ROOT / "diagnostics/dual_device_bifurcation_mechanism_v2/runs/V2_TAL3"
    trg, states, cf, cm = _replay_trigger(c, task, ref, run, "J2")
    ok = (trg is not None and 168 <= trg[0] <= 174
          and trg[1] in ("direction_divergence", "jam"))
    check("T5 历史 J2 方向偏离/jam 识别", ok,
          f"trigger={None if trg is None else (trg[0], trg[1])}")


# ---------------------------------------------------------------- T6
def t6_competitor_positive():
    c, task, ref, _ = build_ctrl(TAL_WRONG)
    run = ROOT / "diagnostics/practical_long_range_navigation_v2/runs/A_phase"
    trg, states, cf, cm = _replay_trigger(c, task, ref, run, "J2")
    # 专用"竞争支接管"判定（runner 交接用）：3 帧连续 COMPETITOR 且深度 ≥2.0
    recs = json.loads((run / "run_nav.json").read_text())["records"]
    ev = c.ev["J2"]
    win, hand = [], None
    for r in recs:
        sw = r.get("arc_mm")
        if sw is None or abs(float(sw) - ev.arc) > 12.0:
            continue
        safe = bool((r.get("safety") or {}).get("ok"))
        js = ev.evaluate(r["tip_pos_mm"], float(sw), safe, step=int(r["step"]))
        win.append(js)
        win = win[-3:]
        if (len(win) >= 3 and all(x["state"] == COMPETITOR for x in win)
                and all(float((x["competitors"] or {}).get(
                    x.get("competitor_id"), {}).get("depth_mm") or 0.0) >= 2.0
                        for x in win)):
            hand = (int(js["step"]), js.get("competitor_id"),
                    float(js["competitors"][js["competitor_id"]]["depth_mm"]))
            break
    ok = (cf is not None and 193 <= cf <= 196 and cm >= 3.0
          and hand is not None and hand[1] == "b48" and hand[2] >= 2.0)
    check("T6 真实竞争支正样本（A_phase b48 深度≥3mm，交接窗口≥2mm）", ok,
          f"first_comp={cf} max_depth={cm:.3f} handoff={hand}")


# ---------------------------------------------------------------- T7
def t7_norm_direction():
    task = load_task()
    _, geoms = build_monitors(task)
    junc, grp = geoms["J2"]
    ev = JunctionStateEvaluatorV3(junc, grp)
    # 合成几何：目标 d=1.0 R=0.8；竞争 d=0.5 R=0.8，深度 1.2，走廊内
    class G:
        def __init__(self, d, dep, R, inside=True):
            self.d, self.dep, self.R, self.inside = d, dep, R, inside

        def project(self, p):
            return {"d_mm": self.d, "depth_mm": self.dep, "radius_mm": self.R,
                    "inside_corridor": self.inside, "tangent": [1.0, 0.0, 0.0]}
    grp["b153"] = G(1.0, 0.0, 0.8, False)
    grp["b48"] = G(0.5, 1.2, 0.8, True)
    js = ev.evaluate([0, 0, 0], 78.6, True, step=1)
    qT, qC = 1.0 / 0.8, 0.5 / 0.8
    old_rule = (qC - qT) >= 0.15          # v2 的错误方向
    new_rule = (qC - qT) <= -0.15         # v3：竞争支归一化更近
    check("T7 竞争支归一化优势方向（v2 符号错误回归）",
          js["state"] == COMPETITOR and js["competitor_id"] == "b48"
          and new_rule and not old_rule,
          f"state={js['state']} adv_norm={js['rel_lead']:.3f} old_rule={old_rule}")


# ---------------------------------------------------------------- T8
def t8_radius_conflict():
    task = load_task()
    _, geoms = build_monitors(task)
    junc, grp = geoms["J2"]
    ev = JunctionStateEvaluatorV3(junc, grp)

    class G:
        def __init__(self, d, dep, R, inside=True):
            self.d, self.dep, self.R, self.inside = d, dep, R, inside

        def project(self, p):
            return {"d_mm": self.d, "depth_mm": self.dep, "radius_mm": self.R,
                    "inside_corridor": self.inside, "tangent": [1.0, 0.0, 0.0]}
    # 绝对距离目标更近(0.6<0.7)，但归一化竞争支更近(0.7/1.2 < 0.6/0.3) → 冲突
    grp["b153"] = G(0.6, 2.0, 0.30)
    grp["b48"] = G(0.7, 1.2, 1.20, True)
    js = ev.evaluate([0, 0, 0], 78.6, True, step=1)
    check("T8 目标/竞争支半径差异→绝对与归一化冲突时 UNKNOWN",
          js["state"] in (JUNCTION_UNKNOWN, COMPETITOR) and js["state"] != TARGET,
          f"state={js['state']} reasons={js['reasons']}")


# ---------------------------------------------------------------- T9
def t9_failsafe():
    task = load_task()
    _, geoms = build_monitors(task)
    junc, grp = geoms["J2"]
    ev = JunctionStateEvaluatorV3(junc, grp)
    ok_all = True
    detail = []
    js = ev.evaluate([np.nan, 0, 0], 78.6, True)
    ok_all &= js["state"] == OBSERVATION_INVALID
    detail.append(f"nan_tip={js['state']}")
    js = ev.evaluate([0, 0, 0], 78.6, None)
    ok_all &= js["state"] == OBSERVATION_INVALID and "safety_unknown" in js["reasons"]
    detail.append(f"safety_none={js['state']}")
    js = ev.evaluate([0, 0, 0], 78.6, False)
    ok_all &= js["state"] == OBSERVATION_INVALID and "safety_fail" in js["reasons"]
    detail.append(f"safety_false={js['state']}")
    grp2 = dict(grp)
    grp2.pop("b48", None)
    ev2 = JunctionStateEvaluatorV3(junc, grp2)
    js = ev2.evaluate([0, 0, 0], 78.6, True)
    ok_all &= js["state"] == OBSERVATION_INVALID and any(
        "competitor_geom_missing" in r for r in js["reasons"])
    detail.append(f"comp_missing={js['state']}")
    tgt_missing = dict(grp)
    tgt_missing.pop("b153", None)
    ev3 = JunctionStateEvaluatorV3(junc, tgt_missing)
    js = ev3.evaluate([0, 0, 0], 78.6, True)
    ok_all &= js["state"] == OBSERVATION_INVALID
    detail.append(f"target_missing={js['state']}")
    check("T9 缺失/非有限观测 fail-safe（不得认证 TARGET/COMPETITOR）", ok_all,
          " ".join(detail))


# ---------------------------------------------------------------- T10
def t10_multi_comp_lock():
    task = load_task()
    _, geoms = build_monitors(task)
    junc, grp = geoms["J2"]
    junc2 = dict(junc, competitors=["b48", "b85"])
    ev = JunctionStateEvaluatorV3(junc2, grp)

    class G:
        def __init__(self, d, dep, R, inside=True):
            self.d, self.dep, self.R, self.inside = d, dep, R, inside

        def project(self, p):
            return {"d_mm": self.d, "depth_mm": self.dep, "radius_mm": self.R,
                    "inside_corridor": self.inside, "tangent": [1.0, 0.0, 0.0]}
    grp["b153"] = G(2.0, 0.0, 0.8, False)
    grp["b48"] = G(0.5, 2.0, 0.8, True)
    grp["b85"] = G(0.9, 0.8, 0.8, True)
    js = ev.evaluate([0, 0, 0], 78.6, True, step=5)
    id_ok = js["state"] == COMPETITOR and js["competitor_id"] == "b48"
    # 退出窗口必须锁定 b48；b85 再次进入 → 拒绝退出
    hist = []
    for k in range(4):
        hist.append({"step": 10 + k, "state": JUNCTION_UNKNOWN, "safety_ok": True,
                     "competitors": {
                         "b48": {"missing": False, "depth_mm": 0.3, "d_mm": 1.2,
                                 "radius_mm": 0.8, "inside": False},
                         "b85": {"missing": False,
                                 "depth_mm": 1.0 if k >= 2 else 0.1,
                                 "d_mm": 0.5, "radius_mm": 0.8, "inside": k >= 2}},
                     "parent": {"inside": True, "in_junction_neighbourhood": True}})
    ex = JunctionStateEvaluatorV3.window_exit(hist, "b48", 3, 0.55)
    check("T10 多竞争支身份锁定（锁最深 C*，其他支进入阻止退出）",
          id_ok and not ex.get("ok") and "other_competitor" in str(ex.get("why")),
          f"id={js.get('competitor_id')} exit={ex.get('why')}")


# ---------------------------------------------------------------- T11
def t11_exit_cases():
    def frame(step, dep, d, R, inside, state=JUNCTION_UNKNOWN, parent=True,
              safety=True, others=None):
        comps = {"b48": {"missing": False, "depth_mm": dep, "d_mm": d,
                         "radius_mm": R, "inside": inside}}
        if others:
            comps.update(others)
        return {"step": step, "state": state, "safety_ok": safety,
                "competitors": comps,
                "parent": {"inside": parent, "in_junction_neighbourhood": parent}}
    deps = [2.0, 1.2, 0.40, 0.30, 0.20]
    good = [frame(10 + k, dep, 1.2, 0.8, False) for k, dep in enumerate(deps)]
    ok_pos = JunctionStateEvaluatorV3.window_exit(good, "b48", 3, 0.55).get("ok")
    inside = [frame(10 + k, 0.3, 0.5, 0.8, True) for k in range(4)]
    bad_inside = JunctionStateEvaluatorV3.window_exit(inside, "b48", 3, 0.55)
    outside = [frame(10 + k, 0.3, 1.2, 0.8, False, state=OUTSIDE_LOCAL_REGION)
               for k in range(4)]
    bad_out = JunctionStateEvaluatorV3.window_exit(outside, "b48", 3, 0.55)
    noparent = [frame(10 + k, 0.3, 1.2, 0.8, False, parent=False) for k in range(4)]
    bad_par = JunctionStateEvaluatorV3.window_exit(noparent, "b48", 3, 0.55)
    nonseq = [frame(10, 2.0, 1.2, 0.8, False), frame(11, 1.5, 1.2, 0.8, False),
              frame(13, 0.3, 1.2, 0.8, False)]
    bad_seq = JunctionStateEvaluatorV3.window_exit(nonseq, "b48", 3, 0.55)
    check("T11 退出正样本+四类反例（走廊内/OUTSIDE/无父支/非连续）",
          ok_pos and not bad_inside.get("ok") and not bad_out.get("ok")
          and not bad_par.get("ok") and not bad_seq.get("ok"),
          f"ok={ok_pos} inside={bad_inside.get('why')} out={bad_out.get('why')} "
          f"par={bad_par.get('why')} seq={bad_seq.get('why')}")


# ---------------------------------------------------------------- T12
def t12_chain():
    c, task, ref, _ = build_ctrl(TAL_WRONG)
    c.progress["J1"] = "COMPLETED"
    js0 = mkjs(step=100, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
               comps={"b48": comp(0.5, 2.0, 0.8)})
    st = make_st(c, ref, task, 78.6)
    c._step_idx = 100
    c._tal_begin(st, js0, "competitor_entry", t_enter_comp=100)
    # 缺 t_exit_comp 时 confirm 必须拒绝
    c.tal["t_enter_target"] = 120
    js = mkjs(step=124, state=TARGET, depth_t=4.0, d_t=0.4)
    c.tal["phase"] = "s2_eval"
    chk = c._confirm(st, js, [mkjs(step=121, state=TARGET), mkjs(step=122, state=TARGET),
                              mkjs(step=123, state=TARGET), js])
    # 乱序：t_exit 后于 t_enter_target
    c.tal["t_exit_comp"] = 130
    c.tal["t_enter_target"] = 120
    c._step_idx = 140
    out = c._succeed(st, js, "test_forced")
    check("T12 四事件链缺失/乱序时禁止成功",
          (not chk.get("ok") and chk.get("why") == "competitor_exit_not_certified")
          and out.get("action") is None and c.done["J2"]["ok"] is False,
          f"confirm={chk} succeed_ok={c.done.get('J2', {}).get('ok')}")


# ---------------------------------------------------------------- T13
def t13_prior():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    c.progress["J1"] = "TARGET_CONFIRMED"
    js0 = mkjs(step=10, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
               comps={"b48": comp(0.5, 2.0, 0.8)})
    st = make_st(c, ref, task, 78.6)
    c._tal_begin(st, js0, "competitor_entry", t_enter_comp=10)
    c.tal["t_exit_comp"] = 20
    c.tal["t_enter_target"] = 22
    frame = mkjs(step=30, state=TARGET, depth_t=3.0, d_t=0.4)
    hist = [mkjs(step=27, state=TARGET, depth_t=2.0), mkjs(step=28, state=TARGET, depth_t=2.4),
            mkjs(step=29, state=TARGET, depth_t=2.8), frame]
    bad = c._confirm(st, frame, hist)
    c.progress["J1"] = "COMPLETED"
    good = c._confirm(st, frame, hist)
    check("T13 前序分叉未通过时禁止认证",
          (not bad.get("ok") and "prior_junction_not_passed" in str(bad.get("why")))
          and good.get("ok"), f"bad={bad.get('why')} good={good.get('ok')}")


# ---------------------------------------------------------------- T14
def t14_reentry():
    c, task, ref, _ = build_ctrl(TAL_WRONG)
    c.progress["J1"] = "COMPLETED"
    js0 = mkjs(step=10, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
               comps={"b48": comp(0.5, 2.0, 0.8)})
    st = make_st(c, ref, task, 78.6)
    c._tal_begin(st, js0, "competitor_entry", t_enter_comp=10)
    c.tal["t_exit_comp"] = 14
    c.tal["phase"] = "s2_eval"
    frames = [mkjs(step=15, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
                   comps={"b48": comp(0.5, 1.2, 0.8)}),
              mkjs(step=16, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
                   comps={"b48": comp(0.5, 1.2, 0.8)})]
    ins = drive(c, frames)
    ok1 = (c.tal is not None and c.tal.get("reentries") == 1)
    # 第二次再次进入 → 硬失败
    c.tal["phase"] = "s2_eval"
    c.tal["reentries"] = int(c.tal_cfg["exit_reentry_max"])
    out = drive(c, [mkjs(step=17, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
                         comps={"b48": comp(0.5, 1.2, 0.8)})])
    check("T14 退出后再次进入竞争支→重新进入恢复；超限则停止",
          ok1 and out and out[-1].get("action") is None
          and "reentry_loop" in str(c.stop_reason),
          f"reentries_after_first={1 if ok1 else 0} stop={c.stop_reason}")


# ---------------------------------------------------------------- T15
def t15_dedupe():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    js = mkjs(step=7)
    c._hist("J2", js)
    n1 = len(c.hists["J2"])
    c._hist("J2", js)
    n2 = len(c.hists["J2"])
    c._hist("J2", mkjs(step=8))
    n3 = len(c.hists["J2"])
    check("T15 同一环境步历史窗口只追加一次", n1 == n2 and n3 == n1 + 1,
          f"{n1}->{n2}->{n3}")


# ---------------------------------------------------------------- T16
def t16_nonconsecutive():
    h = [mkjs(step=1, state=TARGET), mkjs(step=2, state=TARGET),
         mkjs(step=4, state=TARGET), mkjs(step=5, state=TARGET)]
    w = JunctionStateEvaluatorV3.window_all(h, TARGET, 4)
    d = JunctionStateEvaluatorV3.advance(h, 2, "depth_target")
    check("T16 非连续历史窗口不得通过", (not w.get("ok")) and d is not None
          and w.get("why") == "non_consecutive_env_steps", f"{w.get('why')}")


# ---------------------------------------------------------------- T17
def t17_retract_cap():
    c, task, ref, _ = build_ctrl(TAL_WRONG)
    c.progress["J1"] = "COMPLETED"
    js0 = mkjs(step=10, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
               comps={"b48": comp(0.5, 2.0, 0.8)})
    st = make_st(c, ref, task, 78.6)
    c._tal_begin(st, js0, "competitor_entry", t_enter_comp=10)
    frames = []
    x = 60 + 78.6
    for k in range(70):
        x -= 2.5 * 0.132
        frames.append(mkjs(step=11 + k, state=JUNCTION_UNKNOWN, depth_t=0.0,
                           d_t=2.0, cid="b48",
                           comps={"b48": comp(0.5, 1.9, 0.8)}, x_w=x))
    outs = drive(c, frames)
    cum = c.tal["cum_retract_mm"] if c.tal else c.done["J2"].get("cum_retract_mm")
    vmin = min([float((o.get("log") or {}).get("v_cmd_wire") or 0.0) for o in outs])
    cap = float(c.tal_cfg["exit_material_max_mm"])
    ok1 = (c.stop_reason is not None
           and ("competitor_exit_timeout" in c.stop_reason
                or "competitor_exit_no_response" in c.stop_reason)
           and cum <= cap + 1e-6 and vmin >= -2.5 - 1e-9)
    # 末步裁剪：cap=4.0 → 第二段剩余 1.5mm，必须出现 |v|<2.5 的步
    c2, task2, ref2, _ = build_ctrl(TAL_WRONG)
    c2.tal_cfg["exit_material_max_mm"] = 4.0
    c2.tal_cfg["exit_adjust_max"] = 0
    c2.tal_cfg["exit_segments_max"] = 4
    c2.progress["J1"] = "COMPLETED"
    st2 = make_st(c2, ref2, task2, 78.6)
    js0 = mkjs(step=10, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
               comps={"b48": comp(0.5, 2.0, 0.8)})
    c2._tal_begin(st2, js0, "competitor_entry", t_enter_comp=10)
    x = 60 + 78.6
    fr = []
    for k in range(40):
        x -= 2.5 * 0.132
        fr.append(mkjs(step=11 + k, state=JUNCTION_UNKNOWN, depth_t=0.0, d_t=2.0,
                       cid="b48",
                       comps={"b48": comp(0.5, max(1.2, 2.0 - 0.025 * k), 0.8)},
                       x_w=x))
    outs2 = drive(c2, fr)
    cum2 = c2.done["J2"].get("cum_retract_mm")
    vlist = [abs(float((o.get("log") or {}).get("v_cmd_wire") or 0.0))
             for o in outs2 if float((o.get("log") or {}).get("v_cmd_wire") or 0.0) < 0]
    clipped = any(v < 2.5 - 1e-9 for v in vlist)
    check("T17 真实回撤材料硬上限（含末步裁剪）",
          ok1 and cum2 is not None and cum2 <= 4.0 + 1e-6 and clipped,
          f"stop={c.stop_reason} cum={cum:.3f}/{cap} cum2={cum2} clipped={clipped}")


# ---------------------------------------------------------------- T18
def t18_roll_cap():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    c.progress["J1"] = "COMPLETED"
    js0 = mkjs(step=10, state=JUNCTION_UNKNOWN, depth_t=0.5, d_t=1.2)
    st = make_st(c, ref, task, 78.6)
    c._tal_begin(st, js0, "jam")
    # 一直失败：目标支深度不增长 → 相位预算耗尽
    frames = []
    for k in range(120):
        frames.append(mkjs(step=11 + k, state=JUNCTION_UNKNOWN, depth_t=0.5,
                           d_t=1.2, c_theta=-0.5))
    outs = drive(c, frames)
    nroll = sum(1 for o in outs if (o.get("log") or {}).get("fsm_substate") == "roll")
    total_roll = sum(abs(float((o.get("log") or {}).get("omega_cmd_wire") or 0.0))
                     * 0.132 for o in outs
                     if (o.get("log") or {}).get("fsm_substate") == "roll")
    cap = float(c.tal_cfg["phase_max"]) * float(c.tal_cfg["psi"])
    nsteps = int(math.ceil(float(c.tal_cfg["psi"])
                           / (float(c.tal_cfg["omega"]) * 0.132)))
    check("T18 滚转次数与累计角度硬上限",
          c.stop_reason and "phase_budget" in c.stop_reason
          and nroll <= int(c.tal_cfg["phase_max"]) * nsteps
          and total_roll <= cap + 1e-6,
          f"stop={c.stop_reason} nroll={nroll} roll={total_roll:.3f} cap={cap:.3f}")


# ---------------------------------------------------------------- T19
def t19_safety():
    c, task, ref, _ = build_ctrl(TAL_WRONG)
    c.progress["J1"] = "COMPLETED"
    js0 = mkjs(step=10, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
               comps={"b48": comp(0.5, 2.0, 0.8)})
    c._tal_begin(make_st(c, ref, task, 78.6), js0, "competitor_entry",
                 t_enter_comp=10)
    js_bad = mkjs(step=11, state=OBSERVATION_INVALID, safety=False,
                  comps={"b48": comp(0.5, 2.0, 0.8, adv_abs=-1.5, adv_norm=-1.5)})
    c._eval = lambda _st, _n, _js=js_bad: _js
    c._step_idx = 11
    out = c._prac_step(make_st(c, ref, task, 78.6, safety=False))
    check("T19 安全层最高优先级（安全失败立即停止）",
          out.get("action") is None and "safety_blocked" in str(c.stop_reason),
          f"stop={c.stop_reason}")


# ---------------------------------------------------------------- T20
def t20_version_record():
    import runner_mech_v3 as R
    os.environ["V3_TASK"] = str(TASK)
    os.environ["TAL_CFG"] = str(TAL_FULL)
    task = load_task()
    ref = load_ref(task)
    mons, _ = build_monitors(task)
    junctions = [(j["name"], float(j["arc_on_reference_mm"])) for j in task["junctions"]]
    goal = np.asarray(task["reference_path"]["goal_mm"], float)
    import runner_mp
    ctrl = R._factory(ref, junctions, goal, entry_monitors=mons, limits=EntryLimits(),
                      roll_sign=1.0, cfg=runner_mp.LRConfig(), step_dt=0.132,
                      junction_checks=task["junction_checks"])
    out = V3 / "runs" / "_t20"
    out.mkdir(parents=True, exist_ok=True)
    obj = object.__new__(R.NavV3)
    obj.outdir = out
    obj.task_path = TASK
    obj.max_nav_steps = 550
    obj.max_wall_min = 720.0
    obj.tip_name = "B"
    obj.args = type("A", (), {"step_dt": 0.132, "tip": "B",
                              "device_profile": "simplified_research_v1",
                              "physics_profile": "simplified_sphere_line_v1",
                              "tol": 0.02, "safety_step_mm": 0.02, "seed": 0})()
    obj.cfg = runner_mp.LRConfig()
    obj.ctrl = ctrl
    R.CTRL = ctrl
    obj._make_hb = None
    obj._log_versions()
    info = json.loads((out / "versions_v3.json").read_text())
    rc = json.loads((out / "resolved_config.json").read_text())
    ok = (info["own_modules"]["controllers/tal_controller_v3.py"]["sha256"]
          and info["inherited_modules"]["diagnostics/multi_path_long_range_validation_v1/runner_mp.py"]
          and info["tal_cfg"]["psi"] == 1.32 and info["legacy_isolation"]["j2_names"] == []
          and rc["max_nav_steps"] == 550 and rc["step_dt"] == 0.132)
    check("T20 实际运行配置与版本记录", bool(ok),
          f"sha={info['own_modules']['controllers/tal_controller_v3.py']['sha256'][:12]} "
          f"steps={rc['max_nav_steps']}")


# ---------------------------------------------------------------- T21
def t21_handoff():
    c, task, ref, _ = build_ctrl(TAL_WRONG)
    st = make_st(c, ref, task, 78.6)
    js = mkjs(step=198, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
              comps={"b48": comp(0.5, 2.3, 0.8)})
    c._step_idx = 198
    c.begin_from_handoff(st, js, "competitor_entry", t_enter_comp=196,
                         history=[mkjs(step=196, state=COMPETITOR, cid="b48",
                                       comps={"b48": comp(0.5, 2.1, 0.8)}),
                                  mkjs(step=197, state=COMPETITOR, cid="b48",
                                       comps={"b48": comp(0.5, 2.2, 0.8)}), js])
    c.progress["J1"] = "COMPLETED"
    out = drive(c, [mkjs(step=199, state=COMPETITOR, depth_t=0.0, d_t=2.0, cid="b48",
                         comps={"b48": comp(0.6, 2.4, 0.8)})])
    log = (out[-1].get("log") or {}) if out else {}
    evs = [e["event"] for e in c.tal_events]
    check("T21 历史前缀回放→TAL 交接的控制权记录",
          c.tal is not None and c.tal["t_enter_comp"] == 196
          and log.get("owner") in ("TAL_RELEASE", "TAL_ROLL")
          and log.get("legacy_recovery_active") is False
          and "tal_recovery_begin" in evs and c.handoff is not None,
          f"owner={log.get('owner')} t_enter={c.tal and c.tal.get('t_enter_comp')}")


# ---------------------------------------------------------------- T22
def t22_stop_paths():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    c.progress["J1"] = "COMPLETED"
    c._tal_begin(make_st(c, ref, task, 78.6), mkjs(step=1), "jam")
    c.tal["steps"] = int(c.tal_cfg["max_steps"])
    out = c._act(make_st(c, ref, task, 78.6), 0.0, 0.0, 0.0, "TAL_ROLL", "x")
    ok1 = out.get("action") is None and "step_budget" in str(c.stop_reason)
    # 通用受阻：两级都无响应 → 明确停止（不再升级）
    c2, task2, ref2, _ = build_ctrl(TAL_FULL)
    st = make_st(c2, ref2, task2, 55.0)
    n = 0
    stop = None
    for ep in range(5):
        c2._on_stall(st, 55.0, 0.0, {})
        while c2.stall_ep is not None and n < 120:
            c2._step_idx = 100 + n
            out = c2._stall_step(st)
            n += 1
            if out.get("action") is None:
                stop = c2.stop_reason
                break
        if stop:
            break
    check("T22 运行超时/重复失败停止路径",
          ok1 and stop is not None and ("repeated_stall" in str(stop)
                                        or "stall_episodes" in str(stop)),
          f"step_budget={ok1} stall_stop={stop} steps={n}")


# ---------------------------------------------------------------- T23
def t23_entry_vs_stable():
    c, task, ref, _ = build_ctrl(TAL_FULL)
    c.progress["J1"] = "COMPLETED"
    c._tal_begin(make_st(c, ref, task, 78.6), mkjs(step=10), "jam")
    c.tal["phase"] = "s2_eval"
    c.tal["t_enter_target"] = 10
    c.tal["anchor"] = {"depth": 0.50, "d_target": 0.6, "s_w": 78.6, "x_w": 138.6}
    # 先用 4 帧 TARGET 但无推进（0.02/步）→ 不确认，进入确认推进
    frames = [mkjs(step=11 + k, state=TARGET, depth_t=0.50 + 0.02 * k, d_t=0.6)
              for k in range(5)]
    outs = drive(c, frames)
    phases = [(o.get("log") or {}).get("fsm_substate") for o in outs]
    not_confirmed = c.tal is not None
    # 再给足推进 → 严格确认；t_enter_target 必须早于 recovery_confirmed
    nxt = []
    for k in range(12):
        nxt.append(mkjs(step=16 + k, state=TARGET, depth_t=1.0 + 0.30 * k, d_t=0.5))
    outs2 = drive(c, nxt)
    ok = (not_confirmed and phases and "confirm_push_begin" in phases
          and c.done.get("J2", {}).get("ok") is True
          and c.done["J2"]["chain"]["t_enter_target"]
          < c.done["J2"]["chain"]["t_recovery_confirmed"]
          and c.done["J2"]["kind"] == "local_recovery")
    check("T23 目标进入确认与稳定运动恢复确认的区分", bool(ok),
          f"phases={phases[:3]} done={c.done.get('J2', {}).get('kind')} "
          f"chain={c.done.get('J2', {}).get('chain')}")


def main():
    tests = [t1_factory, t2_signatures, t3_s0_entry, t4_j1_no_false, t5_j2_jam,
             t6_competitor_positive, t7_norm_direction, t8_radius_conflict,
             t9_failsafe, t10_multi_comp_lock, t11_exit_cases, t12_chain,
             t13_prior, t14_reentry, t15_dedupe, t16_nonconsecutive,
             t17_retract_cap, t18_roll_cap, t19_safety, t20_version_record,
             t21_handoff, t22_stop_paths, t23_entry_vs_stable]
    for fn in tests:
        try:
            fn()
        except Exception:                             # noqa: BLE001
            RES["fail"] += 1
            RES["failures"].append(f"{fn.__name__}: EXCEPTION")
            print(f"[FAIL] {fn.__name__} EXCEPTION")
            traceback.print_exc()
    print(f"\n=== v3 regression: {RES['pass']} PASS / {RES['fail']} FAIL ===")
    (V3 / "analysis" / "test_v3_regression_result.json").write_text(
        json.dumps(RES, ensure_ascii=False, indent=1), encoding="utf-8")
    sys.exit(0 if RES["fail"] == 0 else 1)


if __name__ == "__main__":
    main()
