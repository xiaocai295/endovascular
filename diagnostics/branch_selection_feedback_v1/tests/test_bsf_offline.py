"""BSF 离线正负向测试（不启动 SOFA）。

运行：
  source activate.sh
  python tests/test_bsf_offline.py

输出：summary/bsf_offline_tests.json

覆盖（计划书 §5）：平移旋转不变性、交换目标出口、竞争支顺序、多出口、
近共线退化、缺测、单位与索引、窗口清空、纯滚转与被动运动、延迟释放、
母支零深度低效、回撤保护、权限拒绝、重复动作记账、关闭新功能回归、
评测与控制解耦（评测器纯函数）。
"""
from __future__ import annotations

import json
import math
import os
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
BSF = HERE.parent
ENDO = BSF.parents[1]
UNIFIED = ENDO / "diagnostics/unified_long_range_navigation_v1"
C1 = ENDO / "diagnostics/branch_recovery_research_c1"
for _p in (BSF, BSF / "controller", BSF / "evaluator", UNIFIED,
           C1 / "controller",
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
from v5_controller import V5Controller  # noqa: E402
from bsf_controller import BSFController, _parse_modules  # noqa: E402
from bsf_signals import (f_classify, f_window_metrics, g_eval, g_features,  # noqa: E402
                         g_roll_direction, mother_tangent, exit_tangent)

RESULTS = {"schema": "bsf_offline_tests_v1", "checks": []}


def check(cid, name, cond, detail=""):
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "detail": detail})
    print(f"[{st}] {cid} {name} {detail}")


def _task(name="task_branch_116.json"):
    return json.loads((UNIFIED / "tasks" / name).read_text(encoding="utf-8"))


def make_ref(task):
    rp = task["reference_path"]
    arr = np.load(ENDO / rp["file"]).astype(float) * 1000.0
    s = _arc_lengths(arr)
    return Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))


def make_mons(task):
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
    return mons, bs


def make_ctrl(cls, task_name="task_branch_116.json", inter="C1",
              modules="none"):
    task = _task(task_name)
    ref = make_ref(task)
    mons, _ = make_mons(task)
    juncs = [(j["name"], j["arc_on_reference_mm"]) for j in task["junctions"]]
    old = {k: os.environ.get(k) for k in
           ("RESEARCH_V5_INTERVENTION", "RESEARCH_OUTDIR", "BSF_MODULES")}
    os.environ["RESEARCH_V5_INTERVENTION"] = inter
    os.environ["RESEARCH_OUTDIR"] = tempfile.mkdtemp(prefix="bsf_ctrl_")
    os.environ["BSF_MODULES"] = modules
    try:
        ctrl = cls(ref, juncs, task["reference_path"]["goal_mm"],
                   entry_monitors=mons, limits=EntryLimits(),
                   roll_sign=1.0, cfg=LRConfig(), step_dt=0.132,
                   junction_checks=task["junction_checks"])
    finally:
        for k, v in old.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    return ctrl


def make_st(s_w=77.0, xtip_w=82.0, xtip_c=79.0, tip_w=None, cs=100,
            safety=True, axis=None, bend=None, attribution=None):
    if attribution is None:
        attribution = {"b48": 2.0, "b153": 2.0, "b156": 1.0}
    return {"s_w": float(s_w), "lateral_w": 0.3, "s_c": float(s_w),
            "tip_w": (np.zeros(3) if tip_w is None
                      else np.asarray(tip_w, float)),
            "tip_c": np.zeros(3), "xtip_w": float(xtip_w),
            "xtip_c": float(xtip_c), "safety_ok": bool(safety),
            "attribution": dict(attribution), "spatial": 3.0,
            "vessel_clearance_at": lambda s, l: 1.0,
            "tan_w": np.array([0.4, -0.86, 0.3]),
            "tan_c": np.array([0.4, -0.86, 0.3]),
            "axis": (np.array([0.4, -0.86, 0.3]) if axis is None
                     else np.asarray(axis, float)),
            "bend": (np.array([0.9, 0.3, -0.3]) if bend is None
                     else np.asarray(bend, float)),
            "pure_roll_budget": 0, "clearance": {}, "tip_angle_deg": 0.0,
            "probe_done": True, "control_step": int(cs),
            "rot_w_actual": 1.0 + 0.01 * cs}


# ---------------------------------------------------------------------------
# 合成几何（平移/旋转不变性、交换、多出口、退化）
# ---------------------------------------------------------------------------
def _synth_geom(d_t=(1.0, 0.0, 0.0), d_c=(0.0, 1.0, 0.0),
                d_c2=None, R=0.7, t=(0.0, 0.0, 1.0), pJ=(0.0, 0.0, 0.0)):
    comps = {"c1": d_c}
    if d_c2 is not None:
        comps["c2"] = d_c2
    jj = {"name": "J", "arc": 10.0, "point_mm": pJ, "target": "t",
          "competitors": list(comps)}
    class G:
        def __init__(self, d, r):
            self.d = np.asarray(d, float)
            self.r = float(r)
            self.P = np.array([np.zeros(3), self.d * 3.0])
            self.s = np.array([0.0, 3.0])
            self.T = np.array([self.d / np.linalg.norm(self.d),
                               self.d / np.linalg.norm(self.d)])
            self.R = np.array([r, r])
            self.length = 3.0
    grp = {"t": G(d_t, R)}
    for k, d in comps.items():
        grp[k] = G(d, R)
    return jj, grp


def _mk_feat(jj, grp, p, tan, t_mother, bend=None, axis=None):
    return g_features(jj, grp, p, tan, bend=bend, axis=axis,
                      t_mother=t_mother)


def test_pure_functions():
    jj, grp = _synth_geom()
    t_m = np.array([0.0, 0.0, 1.0])
    p = np.array([0.0, -0.5, 5.0])
    tan = np.array([0.0, 0.0, 1.0])
    f0 = _mk_feat(jj, grp, p, tan, t_m)

    # T01 平移不变性
    sh = np.array([10.0, -3.0, 7.0])
    jj2 = dict(jj, point_mm=(np.asarray(jj["point_mm"]) + sh).tolist())
    f1 = _mk_feat(jj2, grp, p + sh, tan, t_m)
    x0 = f0["competitors"]["c1"]["x"]
    x1 = f1["competitors"]["c1"]["x"]
    check("T01", "translation_invariance", x0 is not None and abs(x0 - x1) < 1e-9,
          f"x0={x0} x1={x1}")

    # T02 旋转不变性
    th = 0.7
    Rm = np.array([[math.cos(th), -math.sin(th), 0],
                   [math.sin(th), math.cos(th), 0], [0, 0, 1.0]])
    grp2 = {}
    for k, g in grp.items():
        g2 = type("G", (), {})()
        g2.P = (np.asarray(g.P) @ Rm.T)
        g2.s = np.asarray(g.s)
        g2.T = (np.asarray(g.T) @ Rm.T)
        g2.R = np.asarray(g.R)
        grp2[k] = g2
    jj2r = dict(jj2, point_mm=(np.asarray(jj2["point_mm"]) @ Rm.T).tolist())
    f2 = _mk_feat(jj2r, grp2, (p + sh) @ Rm.T, tan @ Rm.T, t_m @ Rm.T)
    x2 = f2["competitors"]["c1"]["x"]
    check("T02", "rotation_invariance", x2 is not None and abs(x0 - x2) < 1e-9,
          f"x0={x0} x2={x2}")

    # T03 交换目标出口 → n 翻转 → x 变号
    jj3 = dict(jj, point_mm=[0, 0, 0])
    jj3["target"] = "c1"
    jj3["competitors"] = ["t"]
    f3 = _mk_feat(jj3, grp, p, tan, t_m)
    x3 = f3["competitors"]["t"]["x"]
    check("T03", "swap_target_competitor", x0 is not None and x3 is not None
          and abs(x0 + x3) < 1e-9, f"x0={x0} x3={x3}")

    # T04 竞争支顺序 / 多出口
    jj4, grp4 = _synth_geom(d_c=(0.0, 1.0, 0.0), d_c2=(1.0, 1.0, 0.0))
    f4 = _mk_feat(jj4, grp4, p, tan, t_m)
    check("T04", "multi_outlet_computed", len(f4["competitors"]) == 2
          and all(e.get("x") is not None for e in f4["competitors"].values()),
          str(f4["competitors"]))

    # T05 近共线退化 → n=None → x=None
    jj5, grp5 = _synth_geom(d_c=(0.999, 0.02, 0.0))
    f5 = _mk_feat(jj5, grp5, p, tan, t_m)
    e5 = f5["competitors"]["c1"]
    check("T05", "near_collinear_degenerate",
          e5.get("x") is None and e5.get("n") is None, str(e5))

    # T06 缺测：tip 缺失 → x=None；bend/axis 缺失 → 不武装
    f6 = g_features(jj, grp, None, tan, t_mother=t_m)
    check("T06", "missing_tip_observation",
          f6["competitors"]["c1"].get("x") is None, str(f6))
    jj6 = dict(jj, point_mm=[0, 0, 0])
    frames = []
    for k in range(3):
        fr = _mk_feat(jj6, grp, p, tan, t_m, bend=None, axis=None)
        fr["step"] = k
        frames.append(fr)
    ev = g_eval(frames, {"g_debounce_frames": 3, "g_trend_window": 5,
                         "g_x_min": -0.3, "g_trend_max_dx": 0.1,
                         "g_bend_side_min": -0.15, "g_axis_side_min": -0.15})
    check("T06b", "missing_bend_axis_no_arm", ev is None, str(ev))

    # T07 单位：x 以 R 归一（R 缩放 → x 反比缩放）
    jj7, grp7 = _synth_geom(R=1.4)
    f7 = _mk_feat(jj7, grp7, p, tan, t_m)
    x7 = f7["competitors"]["c1"]["x"]
    check("T07", "x_normalized_by_R", x0 is not None and x7 is not None
          and abs(x7 - x0 / 2.0) < 1e-9, f"x0={x0} x7={x7}")

    # T08 g_eval 去抖与趋势
    jj8 = dict(jj, point_mm=[0, 0, 0])
    n_synth = np.array([0.7071067811865475, -0.7071067811865475, 0.0])
    frames = []
    xs = [-0.6, -0.62, -0.64]
    for k, xv in enumerate(xs):
        pp = np.array([0.0, 0.0, 5.0]) + xv * 0.7 * n_synth
        fr = _mk_feat(jj8, grp, pp, tan, t_m,
                      bend=-n_synth,
                      axis=np.array([0.0, 0.0, 1.0]))
        fr["step"] = k
        frames.append(fr)
    cfg = {"g_debounce_frames": 3, "g_trend_window": 3,
           "g_x_min": -0.3, "g_trend_max_dx": 0.1,
           "g_bend_side_min": -0.15, "g_axis_side_min": -0.15}
    check("T08a", "debounce_insufficient_frames",
          g_eval(frames[:2], cfg) is None, "2 frames")
    ev8 = g_eval(frames, cfg)
    check("T08b", "bias_worsening_arms", ev8 is not None
          and ev8["competitor"] == "c1", str(ev8))
    # 趋势改善 → 不武装
    frames2 = []
    for k, xv in enumerate([-0.6, -0.45, -0.30]):
        pp = np.array([0.0, 0.0, 5.0]) + xv * 0.7 * n_synth
        fr = _mk_feat(jj8, grp, pp, tan, t_m,
                      bend=-n_synth,
                      axis=np.array([0.0, 0.0, 1.0]))
        fr["step"] = k
        frames2.append(fr)
    check("T08c", "improving_trend_no_arm", g_eval(frames2, cfg) is None, "trend")
    # 弯头朝目标侧：位置路径不武装（侧分量是判别量，v1c→v1d 回滚依据）
    frames3 = []
    for k, xv in enumerate([-0.6, -0.62, -0.64]):
        pp = np.array([0.0, 0.0, 5.0]) + xv * 0.7 * n_synth
        fr = _mk_feat(jj8, grp, pp, tan, t_m,
                      bend=+n_synth,
                      axis=np.array([0.0, 0.0, 1.0]))
        fr["step"] = k
        frames3.append(fr)
    check("T08d", "bend_toward_target_no_arm",
          g_eval(frames3, cfg) is None, "bend +n, axis·n=0")
    # 弯头与 n 正交（θ=90°），轴向朝竞争支侧：经 axis 门控武装且滚转方向有定义
    frames4 = []
    for k, xv in enumerate([-0.6, -0.62, -0.64]):
        pp = np.array([0.0, 0.0, 5.0]) + xv * 0.7 * n_synth
        fr = _mk_feat(jj8, grp, pp, tan, t_m,
                      bend=np.array([0.0, 0.0, 1.0]),
                      axis=np.array([0.0, 1.0, 0.0]))
        fr["step"] = k
        frames4.append(fr)
    ev4 = g_eval(frames4, cfg)
    d4 = g_roll_direction(ev4, np.array([0.0, 1.0, 0.0]),
                          np.array([0.0, 0.0, 1.0]), 1.0) if ev4 else None
    check("T08e", "axis_toward_competitor_arms_with_direction",
          ev4 is not None and d4 is not None and abs(d4["theta_rad"]) > 0.5,
          f"ev={ev4} d={d4}")


def _f_entry(step, group, s_w, xtip_w, xtip_c, tip_w, v=0.7, w=0.0,
             vc=0.0, depth=0.0):
    return {"step": int(step), "phase_group": group, "s_w": float(s_w),
            "s_c": float(s_w), "xtip_w": float(xtip_w),
            "xtip_c": float(xtip_c),
            "tip_w": np.asarray(tip_w, float),
            "tip_c": np.asarray([0, 0, 0], float),
            "v_cmd_w": float(v), "w_cmd_w": float(w), "v_cmd_c": float(vc),
            "depth_target": float(depth)}


def test_f_window():
    cfg = {"f_window": 8, "f_min_feed_mm": 0.30, "f_eta_max": 0.12,
           "f_bias_min_mm": 0.10, "f_depth_max_mm": 0.15,
           "f_depth_gain_mm": 0.10, "f_proj_jump_mm": 1.0,
           "f_cath_cmd_min": 0.05}
    base = []
    for k in range(8):
        base.append(_f_entry(k, "reapproach", 90.0 + 0.001 * k,
                             80.0 + 0.05 * k, 77.0 + 0.05 * k,
                             [0.0 + 0.001 * k, 0.0, 0.0]))
    m = f_window_metrics(base, cfg)
    check("T09", "f_window_valid_and_eta", m["valid"]
          and abs(m["wire"]["eta"] - (0.007 / 0.35)) < 1e-6,
          f"eta={m['wire']['eta']}")

    import copy

    # 回撤 → 无效
    bad = copy.deepcopy(base)
    bad[-1]["v_cmd_w"] = -1.0
    check("T10a", "retraction_invalidates", not f_window_metrics(bad, cfg)["valid"],
          f_window_metrics(bad, cfg)["why"])

    # 纯滚转 → 无效
    bad = copy.deepcopy(base)
    bad[-1]["v_cmd_w"] = 0.0
    bad[-1]["w_cmd_w"] = 1.0
    check("T10b", "pure_roll_invalidates", not f_window_metrics(bad, cfg)["valid"],
          f_window_metrics(bad, cfg)["why"])

    # 非连续步 → 无效
    bad = copy.deepcopy(base)
    bad[-1]["step"] = 99
    check("T10c", "non_consecutive_invalidates",
          not f_window_metrics(bad, cfg)["valid"],
          f_window_metrics(bad, cfg)["why"])

    # 投影跳变 → 无效
    bad = copy.deepcopy(base)
    bad[-1]["s_w"] = 95.0
    check("T10d", "projection_jump_invalidates",
          not f_window_metrics(bad, cfg)["valid"],
          f_window_metrics(bad, cfg)["why"])

    # 混相段 → 无效
    bad = copy.deepcopy(base)
    bad[-1]["phase_group"] = "release"
    check("T10e", "mixed_phase_invalidates", not f_window_metrics(bad, cfg)["valid"],
          f_window_metrics(bad, cfg)["why"])

    # 进给不足 → 无效
    low = [_f_entry(k, "reapproach", 90.0, 80.0 + 0.01 * k, 77.0,
                    [0.0, 0.0, 0.0]) for k in range(8)]
    check("T10f", "insufficient_feed_invalidates",
          not f_window_metrics(low, cfg)["valid"],
          f_window_metrics(low, cfg)["why"])

    # 分类：母支零深度低效
    cls = f_classify(m, {"depth_target": 0.0, "capture_flag": "FALSE",
                         "phase": "REAPPROACH", "d_depth_win": 0.0,
                         "wire_bias_mm": -0.02}, cfg)
    check("T11a", "zero_depth_inefficient_classified",
          cls["classification"] == "inefficient_mother", str(cls))

    # 分类：目标内正常推进（深度增）
    cls = f_classify(m, {"depth_target": 0.5, "capture_flag": "FALSE",
                         "phase": "APPROACH", "d_depth_win": 0.12,
                         "wire_bias_mm": 0.0}, cfg)
    check("T11b", "in_target_progress_not_flagged",
          cls["classification"] == "in_target_progress", str(cls))

    # 分类：运动偏向竞争支
    cls = f_classify(m, {"depth_target": 0.0, "capture_flag": "FALSE",
                         "phase": "REAPPROACH", "d_depth_win": 0.0,
                         "wire_bias_mm": -0.15}, cfg)
    check("T11c", "biased_competitor_classified",
          cls["classification"] == "biased_competitor", str(cls))

    # 分类：捕获中 → known_exit
    cls = f_classify(m, {"depth_target": 0.0, "capture_flag": "TRUE",
                         "phase": "REAPPROACH", "d_depth_win": 0.0,
                         "wire_bias_mm": 0.0}, cfg)
    check("T11d", "capture_known_exit", cls["classification"] == "known_exit",
          str(cls))

    # 导管无指令 → no_command，不算故障
    m2 = f_window_metrics(base, cfg)
    check("T11e", "cath_no_command_not_fault",
          (m2["cath"] or {}).get("no_command") is True, str(m2["cath"]))

    # η 计算口径：Σmax(Δxtip,0)（正向输入）
    check("T11f", "eta_uses_positive_feed_only",
          abs(m["wire"]["feed_pos_mm"] - 0.35) < 1e-9
          and abs(m["wire"]["arc_net_mm"] - 0.007) < 1e-9,
          str(m["wire"]))

    # 导管响应佐证（E 消融的关键特征）
    from bsf_signals import cath_support
    check("T11g", "cath_no_command_no_support", not cath_support(m, cfg),
          str(m["cath"]))
    cb = [copy.deepcopy(e) for e in base]
    for e in cb:
        e["v_cmd_c"] = 0.7
    mc = f_window_metrics(cb, cfg)
    check("T11h", "cath_ineffective_supports",
          cath_support(mc, cfg) and mc["cath"].get("no_command") is not True,
          str(mc["cath"]))


def test_g_roll_direction():
    n = np.array([0.0, 1.0, 0.0])
    axis = np.array([0.0, 0.0, 1.0])
    bend = np.array([1.0, 0.0, 0.0])  # 与 n 正交 → theta=+90°
    ev = {"n": n.tolist()}
    d = g_roll_direction(ev, axis, bend, 1.0)
    check("T12a", "roll_direction_sign", d is not None
          and abs(d["theta_rad"] - math.pi / 2) < 1e-6
          and d["w_phys_sign"] == -1.0, str(d))
    d = g_roll_direction(ev, axis, bend, -1.0)
    check("T12b", "roll_sign_inversion", d is not None
          and d["w_cmd_sign"] == 1.0, str(d))
    d = g_roll_direction(ev, axis, np.array([0.0, 1.0, 0.0]), 1.0)
    check("T12c", "aligned_bend_no_roll", d is None, "theta≈0")
    d = g_roll_direction(ev, None, bend, 1.0)
    check("T12d", "missing_axis_no_roll", d is None, "axis missing")


# ---------------------------------------------------------------------------
# 控制器级（真实继承链 + 权限/账本链）
# ---------------------------------------------------------------------------
def test_controller_regression():
    seq = []
    task = _task("task_branch_116.json")
    ref = make_ref(task)
    t_m = None
    mons, _ = make_mons(task)
    j2 = next(j for j in task["junctions"] if j["name"] == "J2")
    pJ = np.asarray(j2["point_mm"], float)
    arc = float(j2["arc_on_reference_mm"])
    for k in range(6):
        s_w = arc - 4.0 + 0.1 * k
        st = make_st(s_w=s_w, xtip_w=80.0 + 0.1 * k, cs=300 + k,
                     tip_w=pJ + np.array([0.0, 0.0, -4.0 + 0.1 * k]))
        seq.append(st)
    outs = {}
    for cls, tag in ((V5Controller, "c1"), (BSFController, "bsf_none")):
        ctrl = make_ctrl(cls, inter="C1", modules="none")
        acts = []
        for st in seq:
            out = ctrl.step(dict(st))
            acts.append(None if out.get("action") is None
                        else np.asarray(out["action"], float).copy())
        outs[tag] = acts
    same = all((outs["c1"][i] is None and outs["bsf_none"][i] is None)
               or (outs["c1"][i] is not None and outs["bsf_none"][i] is not None
                   and np.array_equal(outs["c1"][i], outs["bsf_none"][i]))
               for i in range(len(seq)))
    check("T13", "bsf_off_bitwise_equals_c1", same,
          f"c1={outs['c1']} bsf={outs['bsf_none']}")


def _drive(ctrl, seq):
    outs = []
    for st in seq:
        ctrl._update_entry(dict(st))
        out = ctrl.step(dict(st))
        outs.append(out)
    return outs


def test_g_trigger_to_actuator():
    task = _task("task_branch_116.json")
    ref = make_ref(task)
    mons, _ = make_mons(task)
    j2 = next(j for j in task["junctions"] if j["name"] == "J2")
    pJ = np.asarray(j2["point_mm"], float)
    arc = float(j2["arc_on_reference_mm"])
    ctrl = make_ctrl(BSFController, inter="C1", modules="G")
    # 真实几何 n / t
    geo = ctrl._g_geom("J2")
    jj, grp = geo
    t_m = mother_tangent(ref.tangents, ref.s, arc)
    f0 = g_features(jj, grp, pJ + np.array([0, 0, -3.0]),
                    np.array([0.0, 0.0, 1.0]), t_mother=t_m)
    n = np.asarray(f0["competitors"]["b153"]["n"], float)
    R = f0["competitors"]["b153"]["R_mm"]
    axis = np.array([0.0, 0.0, 1.0])
    bend = -n  # 弯头朝竞争支侧（bend·n < 0）
    # 先造 4 帧历史（连续步 199..202，x 单调偏竞争支）
    for k, cs in enumerate((199, 200, 201, 202)):
        p = pJ + np.array([0.0, 0.0, -3.0 + 0.05 * k]) \
            + (float(R) * (-0.55 - 0.01 * k)) * n
        st = make_st(s_w=arc - 2.5 + 0.05 * k, tip_w=p, cs=cs,
                     axis=axis, bend=bend)
        ctrl._step_idx = cs
        ctrl._cur_entry = ctrl._update_entry(dict(st))
        fr = ctrl._g_features_at(st, float(st["s_w"]))
        fr["step"] = cs
        fr["group"] = "prac"
        ctrl._g_hist.append(fr)
    # 当前帧：偏向竞争支（x≈-0.60R）
    p_cur = pJ + np.array([0.0, 0.0, -3.0]) + (float(R) * -0.60) * n
    st = make_st(s_w=arc - 2.6, tip_w=p_cur, cs=203, axis=axis, bend=bend)
    ctrl._step_idx = 203
    ctrl._cur_entry = ctrl._update_entry(dict(st))
    out = ctrl._prac_step(dict(st))
    a = None if out.get("action") is None else np.asarray(out["action"], float)
    evs = [e for e in ctrl.j2_events if e.get("event") == "bsf_g_trigger"]
    check("T14a", "g_trigger_event_logged", len(evs) == 1, str(evs))
    check("T14b", "g_roll_reaches_actuator",
          a is not None and abs(a[0, 1]) > 1e-9 and abs(a[0, 0]) <= 1e-9,
          f"action={a}")
    check("T14c", "g_round_hysteresis", ctrl.j2 is not None
          and int(ctrl.j2.get("g_round", 0)) == 1, str(ctrl.j2.get("g_round")))
    # 同一接近不再二次触发：继续同向状态 → phase 仍是 PREALIGN 系列
    if ctrl.j2 is not None and a is not None:
        out2 = ctrl._prac_step(dict(st))
        evs2 = [e for e in ctrl.j2_events if e.get("event") == "bsf_g_trigger"]
        check("T14d", "no_second_g_trigger", len(evs2) == 1, str(len(evs2)))
    # v1e 再介入：把 phase 切回 REAPPROACH、补 4 帧同相段历史（x 重新偏向），
    # 第二次矫正应触发（g_round=2），第三次不触发（g_max_rounds 上限）
    ctrl.j2["v4_phase"] = "REAPPROACH"
    ctrl.j2["trial"] = 0
    ctrl._g_hist = []
    for k, cs in enumerate((300, 301, 302, 303)):
        p = pJ + np.array([0.0, 0.0, -2.0 + 0.05 * k]) \
            + (float(R) * (-0.55 - 0.01 * k)) * n
        st2 = make_st(s_w=arc - 2.2 + 0.05 * k, tip_w=p, cs=cs,
                      axis=axis, bend=-n)
        ctrl._step_idx = cs
        ctrl._cur_entry = ctrl._update_entry(dict(st2))
        fr = ctrl._g_features_at(st2, float(st2["s_w"]))
        fr["step"] = cs
        fr["group"] = "reapproach"
        ctrl._g_hist.append(fr)
    p_cur2 = pJ + np.array([0.0, 0.0, -2.0]) + (float(R) * -0.60) * n
    st2 = make_st(s_w=arc - 2.1, tip_w=p_cur2, cs=304, axis=axis, bend=-n)
    ctrl._step_idx = 304
    ctrl._cur_entry = ctrl._update_entry(dict(st2))
    ctrl._obs = ctrl._build_obs(st2)
    ctrl._prac_step(dict(st2))
    evs3 = [e for e in ctrl.j2_events if e.get("event") == "bsf_g_trigger"]
    check("T14e", "v1e_second_g_correction_allowed", len(evs3) == 2
          and int(ctrl.j2.get("g_round", 0)) == 2,
          f"triggers={len(evs3)} g_round={ctrl.j2.get('g_round')}")
    # 第三次不触发（上限）
    ctrl.j2["v4_phase"] = "REAPPROACH"
    for k, cs in enumerate((305, 306, 307)):
        p = pJ + np.array([0.0, 0.0, -2.0 + 0.05 * k]) \
            + (float(R) * (-0.6 - 0.01 * k)) * n
        st3 = make_st(s_w=arc - 2.2 + 0.05 * k, tip_w=p, cs=cs,
                      axis=axis, bend=-n)
        ctrl._step_idx = cs
        ctrl._cur_entry = ctrl._update_entry(dict(st3))
        fr = ctrl._g_features_at(st3, float(st3["s_w"]))
        fr["step"] = cs
        fr["group"] = "reapproach"
        ctrl._g_hist.append(fr)
    p_cur3 = pJ + np.array([0.0, 0.0, -2.0]) + (float(R) * -0.7) * n
    st3 = make_st(s_w=arc - 2.1, tip_w=p_cur3, cs=308, axis=axis, bend=-n)
    ctrl._step_idx = 308
    ctrl._cur_entry = ctrl._update_entry(dict(st3))
    ctrl._obs = ctrl._build_obs(st3)
    ctrl._prac_step(dict(st3))
    evs4 = [e for e in ctrl.j2_events if e.get("event") == "bsf_g_trigger"]
    check("T14f", "g_max_rounds_cap", len(evs4) == 2, f"triggers={len(evs4)}")


def test_g_permission_denied():
    task = _task("task_branch_116.json")
    ref = make_ref(task)
    mons, _ = make_mons(task)
    j2 = next(j for j in task["junctions"] if j["name"] == "J2")
    pJ = np.asarray(j2["point_mm"], float)
    arc = float(j2["arc_on_reference_mm"])
    ctrl = make_ctrl(BSFController, inter="C1", modules="G")
    geo = ctrl._g_geom("J2")
    jj, grp = geo
    t_m = mother_tangent(ref.tangents, ref.s, arc)
    f0 = g_features(jj, grp, pJ + np.array([0, 0, -3.0]),
                    np.array([0.0, 0.0, 1.0]), t_mother=t_m)
    n = np.asarray(f0["competitors"]["b153"]["n"], float)
    R = f0["competitors"]["b153"]["R_mm"]
    # 捕获已成立 → 干预应被拒绝（安全优先）
    out = None
    for k, cs in enumerate((199, 200, 201)):
        p = pJ + np.array([0.0, 0.0, -3.0 + 0.05 * k]) + (R * -0.6) * n
        st = make_st(s_w=arc - 2.5 + 0.05 * k, tip_w=p, cs=cs,
                     axis=np.array([0, 0, 1.0]), bend=n)
        ctrl._step_idx = cs
        ctrl._cur_entry = ctrl._update_entry(dict(st))
        if k < 2:
            fr = ctrl._g_features_at(st, float(st["s_w"]))
            fr["step"] = cs
            fr["group"] = "prac"
            ctrl._g_hist.append(fr)
        else:
            # 直接标记捕获态：竞争支深度超阈
            ctrl._cur_entry = dict(ctrl._cur_entry or {})
            comps = dict(ctrl._cur_entry.get("competitors") or {})
            comps["b153"] = {"depth_mm": 1.2, "d_mm": 0.3, "inside": True}
            ctrl._cur_entry["competitors"] = comps
            ctrl._cur_entry["observation_complete"] = True
            out = ctrl._prac_step(dict(st))
    a = None if out is None or out.get("action") is None \
        else np.asarray(out["action"], float)
    evs = [e for e in ctrl.j2_events if e.get("event") == "bsf_g_trigger"]
    check("T15", "g_denied_under_capture", len(evs) == 0,
          f"triggers={len(evs)} action={a}")


def test_f_route_to_probe():
    task = _task("task_branch_116.json")
    ref = make_ref(task)
    mons, _ = make_mons(task)
    j4 = next(j for j in task["junctions"] if j["name"] == "J4")
    arc = float(j4["arc_on_reference_mm"])
    ctrl = make_ctrl(BSFController, inter="C1", modules="F")
    # 真实卡住位形（r1e step 490 归档）：深度≈0、b50 深度≈0.37、最近 b49
    tip_stuck = np.array([93.45, 98.32, 39.57])
    st0 = make_st(s_w=arc - 0.45, xtip_w=84.9, xtip_c=81.9,
                  tip_w=tip_stuck, cs=500,
                  attribution={"b49": 0.1, "b51": 1.11, "b50": 1.05})
    ctrl._step_idx = 500
    ctrl._cur_entry = ctrl._update_entry(dict(st0))
    ctrl._v4_start("J4", dict(st0), "prep_end")
    ctrl.j2["v4_phase"] = "REAPPROACH"
    ctrl.j2["left"] = 24
    seq = []
    for k in range(14):
        st = make_st(s_w=arc - 0.45 - 0.002 * k,
                     xtip_w=84.9 + 0.05 * k, xtip_c=81.9 + 0.05 * k,
                     tip_w=tip_stuck + np.array([-0.004 * k, 0.0, 0.0]),
                     cs=501 + k,
                     attribution={"b49": 0.1, "b51": 1.11, "b50": 1.05})
        seq.append(st)
    _drive(ctrl, seq)
    evs = [e for e in ctrl.j2_events if e.get("event") == "bsf_f_intervene"]
    phase = None if ctrl.j2 is None else ctrl.j2.get("v4_phase")
    probe_why = None if ctrl.j2 is None else (ctrl.j2.get("probe") or {}).get("why")
    # 干预后相位经 PROBE → C1 评估链（depth≈0 无 mouth 升级 → 回 REAPPROACH），
    # 断言：干预发生、probe 以 f_inefficiency 理由开启、probe 动作真实执行过。
    check("T16a", "f_intervene_event", len(evs) >= 1, str(evs))
    check("T16b", "f_routes_to_probe", probe_why == "f_inefficiency",
          f"phase={phase} why={probe_why}")
    # 重复动作记账：ledger steps 与驱动步数一致（每步一次）
    ledger = ctrl._ledger_summary()["cum"]
    check("T16c", "single_ledger_accounting", int(ledger["steps"]) == 14,
          f"ledger_steps={ledger['steps']} probe_steps={ledger['probe_steps']}")


def test_e_ablation_flags():
    ctrl = make_ctrl(BSFController, inter="C1", modules="E")
    check("T17", "e_ablation_module_flags", ctrl._g_on and ctrl._f_on
          and ctrl._e_ablate and ctrl._v4_intervention == "C1",
          f"modules={ctrl.bsf_modules}")


def test_evaluator_on_archives():
    from first_entry_eval import evaluate_run
    cases = [
        ("r1e_b116_nopfx_c1", "task_branch_116.json", "J2",
         "strict_competitor"),
        ("r1e_b116_nopfx_c1", "task_branch_116.json", "J4",
         "timeout_without_selection"),
        ("r1d_b137_nopfx_c1", "task_branch_137.json", "J2",
         "strict_target"),
        ("r1c_b22_nopfx_c1", "task_branch_22.json", "J3",
         "strict_competitor"),
    ]
    ok = True
    for run, task, jn, want in cases:
        run_dir = (ENDO / "diagnostics/branch_recovery_research_r1/results"
                   / run)
        if not run_dir.is_dir():
            ok = False
            check("T18", f"archive_missing:{run}", False, str(run_dir))
            continue
        out = evaluate_run(run_dir, UNIFIED / "tasks" / task)
        got = out["junctions"][jn]["outcome"]
        ok = ok and (got == want)
        check("T18", f"first_entry:{run}:{jn}", got == want,
              f"want={want} got={got}")
    check("T19", "evaluator_cross_check_actions", ok, "")


def main() -> int:
    test_pure_functions()
    test_f_window()
    test_g_roll_direction()
    test_controller_regression()
    test_g_trigger_to_actuator()
    test_g_permission_denied()
    test_f_route_to_probe()
    test_e_ablation_flags()
    test_evaluator_on_archives()
    out = HERE.parent / "summary/bsf_offline_tests.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    n_fail = sum(1 for c in RESULTS["checks"] if c["status"] == "FAIL")
    RESULTS["n_fail"] = n_fail
    out.write_text(json.dumps(RESULTS, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(f"total={len(RESULTS['checks'])} fail={n_fail}")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
