"""统一控制器恢复逻辑离线负向测试（不启动 SOFA）。

测试输入全部来自 `results/dev_branch_137_full2` 的**真实失败状态序列**
（第 180–330 步：尖端进入竞争支 b48、回撤未退出、deep_retract 弧长饱和、
approach2 空推）。目的是证明：

1. 受阻判据覆盖“目标支深度恒为 0、尖端在竞争支”的真实构型；
2. 回撤预算耗尽不被当作退出成功；
3. 竞争支未真实退出时不再进入普通推进；
4. 退出判定使用竞争支真实深度，不使用饱和的目标路径弧长；
5. 缺失/冲突观测不被认证为退出；
6. 受阻历史按分岔独立维护；
7. 累计回撤/旋转/步数预算生效；
8. NORMAL/APPROACH/CROSSING/RELEASE/REALIGN 映射正确；
9. 在真实失败状态序列上，新控制器不再连续空推，而是给出明确停止原因。

运行：python3 tests/test_unified_recovery.py
"""
from __future__ import annotations

import json
import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
ROOT = UNIFIED.parents[1]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench", CAND,
           UNIFIED, ROOT / "diagnostics/long_range_dual_nav_v3",
           ROOT / "diagnostics/practical_long_range_navigation_v1",
           ROOT / "diagnostics/practical_long_range_navigation_v3",
           ROOT / "diagnostics/multi_path_long_range_validation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402

from branch_entry import EntryLimits, JunctionEntryMonitor, build_junction_geoms  # noqa: E402
from controller_unified import UnifiedController  # noqa: E402
from controller_v4 import LRConfig  # noqa: E402
from reference_path import BranchSet, Polyline, _arc_lengths, _curvature, _tangents  # noqa: E402

RESULTS = {"checks": [], "schema": "unified_recovery_offline_v2"}
# 测试类型：regression=正常回归；known_defect=已知缺陷复现（PASS 表示缺陷仍存在）
DEFAULT_KIND = "regression"
KIND_SEMANTICS = {
    "regression": "正常回归测试：PASS 表示当前实现满足该契约",
    "known_defect": ("已知缺陷复现测试：PASS 表示缺陷**仍然存在且被稳定复现**，"
                     "不代表缺陷已修复；缺陷修复后本测试应转为 FAIL，"
                     "并改写为正常回归测试（见 DEFECT_FIX_MAP E2）"),
}


def check(cid, name, cond, detail="", kind=None):
    kind = kind or DEFAULT_KIND
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "kind": kind, "detail": str(detail)})
    print(f"[{st}][{kind}] {cid} {name} {detail}")


# ----------------------------------------------------------------------
def load_task(name="task_branch_137.json"):
    return json.loads((UNIFIED / "tasks" / name).read_text(encoding="utf-8"))


def make_ctrl(task, **kw):
    rp = task["reference_path"]
    arr = np.load(ROOT / rp["file"]).astype(float) * 1000.0
    s = _arc_lengths(arr)
    ref = Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))
    names = list(task["branch_set"])
    bs = BranchSet(names)
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    mon = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"],
                "target": j["outgoing_branch"].replace("brain_branch_", "b"),
                "competitors": [c.replace("brain_branch_", "b")
                                for c in j.get("competitors") or []]}
        mon[j["name"]] = JunctionEntryMonitor(junc, build_junction_geoms(junc, lines, radii),
                                              EntryLimits())
    juncs = [(j["name"], j["arc_on_reference_mm"]) for j in task["junctions"]]
    cfg = LRConfig()
    kw.setdefault("step_dt", 0.132)
    ctrl = UnifiedController(ref, juncs, task["reference_path"]["goal_mm"],
                             entry_monitors=mon, limits=EntryLimits(),
                             roll_sign=1.0, cfg=cfg,
                             junction_checks=task["junction_checks"], **kw)
    return ctrl


def load_records():
    p = UNIFIED / "results/dev_branch_137_full2/run_nav.json"
    d = json.loads(p.read_text(encoding="utf-8"))
    return [r for r in d["records"] if r["step"] >= 0]


def st_from(rec):
    return {
        "s_w": float(rec["arc_mm"]),
        "lateral_w": float(rec["lateral_mm"]),
        "s_c": float(rec["cath_arc_mm"]),
        "tip_w": np.asarray(rec["tip_pos_mm"], float),
        "tan_w": np.asarray(rec["tip_tangent"], float),
        "tip_c": np.asarray(rec["cath_tip_pos_mm"], float),
        "tan_c": np.asarray(rec["cath_tip_tangent"], float),
        "xtip_w": float(rec["xtips_mm"][0]), "xtip_c": float(rec["xtips_mm"][1]),
        "spatial": rec.get("tip_spatial_distance_mm"),
        "axis": None, "bend": None,
        "safety_ok": bool((rec.get("safety") or {}).get("ok")),
        "clearance": {},
        "vessel_clearance_at": lambda s, l: 1.0,
        "pure_roll_budget": 0,
        "attribution": (rec.get("branch") or {}).get("distances_mm") or {},
    }


def force_entry(ctrl, junction, target_depth, sib_depths, inside_t=False,
                sib_inside=None, state="entered_competitor", d_target=1.7,
                comp_d=0.4):
    comps = {n: {"d_mm": float(comp_d), "depth_mm": d,
                 "inside": True if sib_inside is None else bool(sib_inside)}
             for n, d in sib_depths.items()}
    ctrl._cur_entry = {
        "junction": junction, "state": state, "s_w": 78.6,
        "target": "b153", "d_target_mm": float(d_target),
        "depth_target_mm": target_depth,
        "target_inside": bool(inside_t), "competitors": comps,
        "competitor_entered": [], "cnt_target": 0, "cnt_comp": 3,
        "enter_depth_mm": 0.5, "enter_steps": 3,
    }


def make_j2(ctrl, phase, **over):
    j = {"name": "J2", "arc": 78.528, "phase": phase, "plan": "phase",
         "left": 5, "trial": 1, "steps": 0, "release_from": 78.6,
         "max_depth": 2.0, "jam_depth": 0.0, "entry_ok": 0,
         "deep_retract": False, "why": "test", "anchor": None,
         "probe": False, "cum_retract_mm": 0.0, "cum_roll_rad": 0.0,
         "deep_cycles": 0, "reapproach": 0, "retract_layer": 1,
         "exit_verified": False, "last_exit": None, "adv_hist": [],
         "roll_cmd": 0.0, "half_roll": False, "pushed_more": False,
         "release_reason": "test"}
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
            "probe_done": True}


# ----------------------------------------------------------------------
# 控制逻辑审查（2026-12-09）：缺陷复现与门控一致性
# ----------------------------------------------------------------------
def t_threshold_overlap():
    """R19：竞争支“进入 0.50 / 退出 0.55”阈值重叠（已确认缺陷，暂不修改）。

    深度 0.52 mm 同时满足“已进入竞争支”（captured）与“竞争支已清空”
    （clear），说明两个判据不是一对带滞回的状态门限；任何依赖 clear 放行
    推进的相位，在 0.50–0.55 mm 区间都会被放行。
    """
    ctrl = make_ctrl(load_task())
    force_entry(ctrl, "J2", 0.0, {"b48": 0.52}, d_target=1.7, comp_d=0.4)
    cap, _n, why = ctrl._competitor_captured()
    clear, info = ctrl._competitors_clear("J2")
    overlap = bool(cap and clear)
    check("R19", "竞争支进入/退出阈值重叠（0.50 进入 vs 0.55 清空）",
          overlap,
          f"captured={cap}({why}) clear={clear}({info.get('why')}) "
          f"退出阈值={ctrl.rec['sib_exit_depth_mm']} "
          f"进入阈值={ctrl.rec['sib_enter_depth_mm']} → 重叠区间 "
          f"[{ctrl.rec['sib_enter_depth_mm']}, {ctrl.rec['sib_exit_depth_mm']})",
          kind="known_defect")


def t_nonfinite_observation():
    """R20：非有限竞争支/目标支观测不得被认证为“已清空”（NaN 比较恒 False）。"""
    ctrl = make_ctrl(load_task())
    force_entry(ctrl, "J2", 0.0, {"b48": float("nan")})
    ok_nan, info_nan = ctrl._competitors_clear("J2")
    ok_out_nan, info_out_nan = ctrl._outlets_clear("J2")
    cap_nan, _n1, _w1 = ctrl._competitor_captured()
    force_entry(ctrl, "J2", 0.0, {"b48": float("inf")})
    ok_inf, _info_inf = ctrl._competitors_clear("J2")
    force_entry(ctrl, "J2", float("nan"), {"b48": 0.1})
    ok_tnan, info_tnan = ctrl._outlets_clear("J2")
    ok = (ok_nan is False and info_nan.get("why") == "competitor_depth_missing"
          and ok_out_nan is False and cap_nan is False
          and ok_inf is False and ok_tnan is False
          and info_tnan.get("why") == "target_depth_missing")
    check("R20", "非有限观测不得认证竞争支清空/捕获", ok,
          f"nan_clear={ok_nan}/{info_nan.get('why')} nan_outlets={ok_out_nan} "
          f"nan_captured={cap_nan} inf_clear={ok_inf} "
          f"nan_target_outlets={ok_tnan}/{info_tnan.get('why')}")


def t_release_single_frame_success():
    """R21：release 相位单帧即可认证 j2_success，与 enter 的 3 帧确认不一致。

    同一观测（目标深度 2.5 mm、竞争支清空、走廊内）：
    - release：第 1 帧就 `_j2_success`；
    - enter：需要 `enter_steps=3` 连续帧。
    """
    ctrl = make_ctrl(load_task())
    force_entry(ctrl, "J2", 2.5, {"b48": 0.1}, inside_t=True,
                state="entered_target", d_target=1.7, comp_d=2.2)
    make_j2(ctrl, "release")
    ctrl._update_entry = lambda st: ctrl._cur_entry
    ev = []
    orig = ctrl._ev
    ctrl._ev = lambda e: (ev.append(e.get("event")), orig(e))[1]
    out = ctrl.step(make_st())
    rel_one = (any(k == "j2_success" for k in ev) and out.get("action") is not None)

    ctrl2 = make_ctrl(load_task())
    force_entry(ctrl2, "J2", 2.5, {"b48": 0.1}, inside_t=True,
                state="entered_target", d_target=1.7, comp_d=2.2)
    make_j2(ctrl2, "enter", left=10)
    ctrl2._update_entry = lambda st: ctrl2._cur_entry
    ev2 = []
    ctrl2._ev = lambda e: (ev2.append(e.get("event")), orig(e))[1]
    ctrl2.step(make_st())
    one_frame_no = not any(k == "j2_success" for k in ev2)
    ctrl2.step(make_st())
    ctrl2.step(make_st())
    three_frames_yes = any(k == "j2_success" for k in ev2)
    ok = rel_one and one_frame_no and three_frames_yes
    check("R21", "release 单帧认证 vs enter 三帧认证（口径不一致）", ok,
          f"release_1frame_success={rel_one} enter_1frame_no_success={one_frame_no} "
          f"enter_3frames_success={three_frames_yes} "
          f"enter_steps={ctrl2.rec['enter_steps']}", kind="known_defect")


def t_error_branch_gating():
    """R22：approach / enter 相位不使用竞争支清空门控（与 push/roll/approach2 不一致）。

    构造：竞争支投影深度 2.0 mm（`_competitors_clear` = False），且不是
    “被捕获”（dS > dT）。push/roll/approach2 会拒绝推进，但 approach 与
    enter 仍下发正向命令。
    """
    def run_phase(phase, **over):
        ctrl = make_ctrl(load_task())
        force_entry(ctrl, "J2", 0.0, {"b48": 2.0}, d_target=1.7, comp_d=1.9,
                    state="transition")
        make_j2(ctrl, phase, **over)
        ctrl._update_entry = lambda st: ctrl._cur_entry
        clear, info = ctrl._competitors_clear("J2")
        out = ctrl.step(make_st())
        a = out.get("action")
        return clear, info, (None if a is None else float(a[0, 0])), out

    clear, info, v_app, out_app = run_phase("approach")
    _c2, _i2, v_enter, _o2 = run_phase("enter")
    _c3, _i3, v_push, _o3 = run_phase("push")
    _c4, _i4, v_app2, _o4 = run_phase("approach2")
    ok = (clear is False
          and v_app is not None and v_app > 0.01
          and v_enter is not None and v_enter > 0.01
          and (v_push is None or v_push <= 0.01)
          and (v_app2 is None or v_app2 <= 0.01))
    check("R22", "approach/enter 未使用竞争支清空门控（门控不一致）", ok,
          f"competitors_clear={clear}/{info.get('why')} "
          f"v_approach={v_app} v_enter={v_enter} v_push={v_push} "
          f"v_approach2={v_app2} modes={[out_app.get('log', {}).get('mode')]}",
          kind="known_defect")


def t_budget_scope():
    """R23：父类恢复脚本（micro_retract/realign/retry_push）动作未计入统一预算。"""
    ctrl = make_ctrl(load_task())
    ctrl.script = [{"kind": "hold", "n": 3, "v_w": -2.5, "w_w": 0.0,
                    "v_c": -2.5, "name": "micro_retract"}]
    out = ctrl.step(make_st())
    a = out.get("action")
    v_w = None if a is None else float(a[0, 0])
    counted = float(ctrl._rec_cum["retract_mm"])
    ok = (v_w is not None and v_w < 0 and counted == 0.0)
    check("R23", "恢复脚本动作未计入统一累计预算（预算范围不一致）", ok,
          f"mode={out.get('log', {}).get('mode')} v_w={v_w} "
          f"cum_retract_mm={counted}（应计入 {abs(v_w) * ctrl.step_dt:.3f}）",
          kind="known_defect")


def t_no_progress_distinction():
    """R24：无进展统计只按窗口净弧长，无法区分“竞争支退出”与“空推”。

    两种窗口净增益同为 0：A 为退出竞争支（先退后回），B 为纯空推（弧长恒定）。
    当前实现给出同一个 stop_reason，说明缺少“退出/重建”语义区分。
    """
    def run(pattern):
        ctrl = make_ctrl(load_task())
        b = ctrl.budget
        reason = None
        for i, s in enumerate(pattern):
            reason = b.update_progress(i, s, in_recovery=True)
            if i in (10, 11):
                b.on_recovery_event(i)
        return reason

    n = 82
    # A：先退回 0.4 mm 再回到原点（竞争支退出），此后弧长不变
    exit_pattern = [78.6 - 0.02 * min(i, 20) + 0.02 * min(max(0, i - 20), 20)
                    for i in range(n)]
    void_pattern = [78.6 for _ in range(n)]
    r_exit = run(exit_pattern)
    r_void = run(void_pattern)
    ok = (r_exit == "no_net_progress" and r_void == "no_net_progress")
    check("R24", "无进展统计不区分竞争支退出与空推（语义粒度缺陷）", ok,
          f"exit_reason={r_exit} void_reason={r_void} "
          f"（窗口 {ctrl_no_progress_window()} 步 / 净增益阈值 "
          f"{ctrl_no_progress_gain()} mm）", kind="known_defect")


def ctrl_no_progress_window():
    return EntryLimits().no_progress_window


def ctrl_no_progress_gain():
    return EntryLimits().no_progress_gain_mm


# ----------------------------------------------------------------------
def t_jam_offtarget():
    """真实构型：目标支深度 0、竞争支深度 2.0、材料进给 0.24 mm、弧长不推进。"""
    ctrl = make_ctrl(load_task())
    ctrl._hist_by["J2"] = [
        {"step": i, "s_w": 78.62, "xtip_w": 83.0 + 0.08 * i, "xtip_c": 80.0,
         "depth": 0.0, "d_target": 1.7, "d_sib": 0.4, "sib_depth": 2.0}
        for i in range(5)]
    got = ctrl._jam_now("J2")
    check("R01", "偏离目标支受阻判据（目标深度0+竞争支深度+材料进给）",
          got is True, f"jam={got}")

    # 正常推进（弧长每步 0.2 mm）不得判受阻
    ctrl._hist_by["J2"] = [
        {"step": i, "s_w": 76.0 + 0.2 * i, "xtip_w": 81.0 + 0.2 * i, "xtip_c": 79.0,
         "depth": 0.0, "d_target": 1.7, "d_sib": 0.9, "sib_depth": 0.0}
        for i in range(5)]
    got2 = ctrl._jam_now("J2")
    check("R02", "正常推进不误判受阻", got2 is False, f"jam={got2}")


def t_jam_target_legacy():
    ctrl = make_ctrl(load_task())
    ctrl._hist_by["J2"] = [
        {"step": i, "s_w": 78.5, "xtip_w": 83.0 + 0.08 * i, "xtip_c": 80.0,
         "depth": 0.8, "d_target": 0.30, "d_sib": 0.9, "sib_depth": 0.0}
        for i in range(5)]
    check("R03", "目标支口部受阻判据（历史语义）保持", ctrl._jam_now("J2") is True)


def t_outlets():
    ctrl = make_ctrl(load_task())
    force_entry(ctrl, "J2", 0.0, {"b48": 2.5})
    ok, info = ctrl._outlets_clear("J2")
    check("R04", "竞争支仍在 → 不得认证退出", ok is False and
          info["why"] == "competitor_still_inside", f"{ok}/{info.get('why')}")
    force_entry(ctrl, "J2", 0.0, {"b48": None})
    ok2, info2 = ctrl._outlets_clear("J2")
    check("R05", "竞争支深度缺失 → 不得认证退出",
          ok2 is False and info2["why"] == "competitor_depth_missing",
          f"{ok2}/{info2.get('why')}")
    ctrl._cur_entry = {"junction": "J1", "competitors": {}, "depth_target_mm": 0.0}
    ok3, info3 = ctrl._outlets_clear("J2")
    check("R06", "分岔观测冲突（观测属于其他分岔）→ 不得认证退出",
          ok3 is False, f"{ok3}/{info3.get('why')}")
    force_entry(ctrl, "J2", 0.1, {"b48": 0.2}, state="transition")
    ok4, info4 = ctrl._outlets_clear("J2")
    check("R07", "全部出口深度 < 阈值 → 认证退出", ok4 is True,
          f"{ok4}/{info4.get('why')}")


def t_hist_isolated():
    ctrl = make_ctrl(load_task())
    ctrl._hist_by["J1"] = [
        {"step": i, "s_w": 66.8, "xtip_w": 71.0 + 0.08 * i, "xtip_c": 68.0,
         "depth": 0.0, "d_target": 1.7, "d_sib": 0.4, "sib_depth": 2.0}
        for i in range(6)]
    check("R08", "受阻历史按分岔独立（J1 历史不影响 J2）",
          ctrl._jam_now("J1") is True and ctrl._jam_now("J2") is False)


def t_competitors_clear():
    """D2 式成功路径：尖端已在目标支内（深度 0.9），竞争支已清空 → 允许重推进。"""
    ctrl = make_ctrl(load_task())
    force_entry(ctrl, "J2", 0.9, {"b48": 0.1}, inside_t=True, state="entered_target")
    ok, info = ctrl._competitors_clear("J2")
    ok_out, _ = ctrl._outlets_clear("J2")
    check("R15", "竞争支清空即允许重推进（目标支内不算错误支）",
          ok is True and ok_out is False,
          f"competitors_clear={ok}/{info.get('why')} outlets_clear={ok_out}")
    force_entry(ctrl, "J2", 0.0, {"b48": 0.9})
    ok2, _ = ctrl._competitors_clear("J2")
    force_entry(ctrl, "J2", 0.0, {"b48": None})
    ok3, _ = ctrl._competitors_clear("J2")
    ctrl._cur_entry = {"junction": "J1", "competitors": {}, "depth_target_mm": 0.0}
    ok4, _ = ctrl._competitors_clear("J2")
    check("R16", "竞争支占用/缺失/观测冲突均不得放行",
          ok2 is False and ok3 is False and ok4 is False,
          f"{ok2}/{ok3}/{ok4}")


def t_captured_rule():
    """竞争支“真实捕获”判据：J1 虚报 vs J2 真实进入。"""
    ctrl = make_ctrl(load_task())
    # 本轮真实 J1 记录（第 136 步）：尖端在目标支内，b155 投影深度 1.5 但距离更远
    ctrl._cur_entry = {
        "junction": "J1", "state": "entered_target", "s_w": 68.358,
        "target": "b156", "d_target_mm": 0.9553, "depth_target_mm": 2.5,
        "target_inside": True,
        "competitors": {"b155": {"d_mm": 1.5707, "depth_mm": 1.5,
                                 "inside": False}},
        "competitor_entered": [], "cnt_target": 3, "cnt_comp": 0,
        "enter_depth_mm": 0.5, "enter_steps": 3,
    }
    cap1, _n1, why1 = ctrl._competitor_captured()
    # 分岔口两管腔走廊重叠的真实记录（第 135 步）：b156 d=0.650、b155 d=0.788，
    # 监测器对两者都报 inside=True，但尖端明显更近目标支 → 不得判为误入
    ctrl._cur_entry = {
        "junction": "J1", "state": "entered_target", "s_w": 67.576,
        "target": "b156", "d_target_mm": 0.6497, "depth_target_mm": 0.709,
        "target_inside": True,
        "competitors": {"b155": {"d_mm": 0.7883, "depth_mm": 0.612,
                                 "inside": True}},
        "competitor_entered": [], "cnt_target": 3, "cnt_comp": 0,
        "enter_depth_mm": 0.5, "enter_steps": 3,
    }
    cap0, _n0, why0 = ctrl._competitor_captured()
    # 本轮真实 J2 记录（第 191 步）：b48 深度 0.716、d_b48=0.804 < d_b153=1.017
    ctrl._cur_entry = {
        "junction": "J2", "state": "transition", "s_w": 78.621,
        "target": "b153", "d_target_mm": 1.0167, "depth_target_mm": 0.0,
        "target_inside": False,
        "competitors": {"b48": {"d_mm": 0.804, "depth_mm": 0.716,
                                "inside": True}},
        "competitor_entered": [], "cnt_target": 0, "cnt_comp": 1,
        "enter_depth_mm": 0.5, "enter_steps": 3,
    }
    cap2, _n2, why2 = ctrl._competitor_captured()
    ok = (cap1 is False and why1 == "not_captured"
          and cap0 is False and why0 == "not_captured"
          and cap2 is True and why2 == "closer")
    check("R17", "竞争支捕获判据：J1 两种虚报形态均不触发，J2 真实进入可识别", ok,
          f"J1a={cap1}/{why1} J1b={cap0}/{why0} J2={cap2}/{why2}")


def t_eval_phase_runs():
    """eval 阶段必须可执行（曾因 `_unit` 未导入抛 NameError 中止 b131 运行）。"""
    ctrl = make_ctrl(load_task())
    ctrl.j2 = {"name": "J2", "arc": 78.528, "phase": "eval", "plan": "phase",
               "left": 1, "trial": 0, "steps": 0, "release_from": 78.5,
               "max_depth": 1.0, "jam_depth": 0.0, "entry_ok": 0,
               "deep_retract": False, "why": "test", "anchor": {
                   "depth": 0.2, "d_target": 0.9, "d_sib": 1.2,
                   "s_w": 78.4, "xtip_w": 83.0, "sib_depth": 0.1},
               "probe": False, "cum_retract_mm": 0.0, "cum_roll_rad": 0.0,
               "deep_cycles": 0, "reapproach": 0, "retract_layer": 1,
               "exit_verified": False, "last_exit": None, "adv_hist": [],
               "roll_cmd": 0.0}
    force_entry(ctrl, "J2", 0.9, {"b48": 0.1}, inside_t=True, state="entered_target")
    ctrl._update_entry = lambda st: ctrl._cur_entry
    st = {"s_w": 78.7, "lateral_w": 0.4, "s_c": 76.0,
          "tip_w": np.zeros(3), "tip_c": np.zeros(3), "xtip_w": 83.2,
          "xtip_c": 79.0, "safety_ok": True, "attribution": {}, "spatial": 3.0,
          "vessel_clearance_at": lambda s, l: 1.0, "axis": np.array([0., 1., 0.]),
          "bend": np.array([1., 0., 0.]),
          "tan_w": np.array([0., 1., 0.]), "tan_c": np.array([0., 1., 0.]),
          "pure_roll_budget": 0, "clearance": {}}
    try:
        out = ctrl.step(st)
        ok = out.get("action") is not None or out.get("stop") is not None
        detail = f"action={None if out.get('action') is None else 'set'} stop={out.get('stop')}"
    except Exception as exc:  # noqa: BLE001
        ok = False
        detail = f"{type(exc).__name__}: {exc}"
    check("R18", "eval 阶段可执行（_unit 导入修复）", ok, detail)


def t_state_map():
    m = UnifiedController._unified_state
    got = {
        "roll": m({"mode": "j2[J2:phase]:roll"}),
        "release": m({"mode": "j2[J2:phase]:release"}),
        "deep": m({"mode": "j2[J2:phase]:deep_retract"}),
        "prac_creep": m({"mode": "prac[J1]:creep"}),
        "push": m({"mode": "push"}),
        "probe": m({"mode": "j2[J2:phase]:probe_push"}),
        "jr": m({"mode": "jr_backout[J2]"}),
        "recover": m({"mode": "recover_L1:realign"}),
        "align": m({"mode": "pre_align_roll"}),
    }
    ok = (got["roll"] == "REALIGN" and got["release"] == "RELEASE"
          and got["deep"] == "RELEASE" and got["prac_creep"] == "CROSSING"
          and got["push"] == "NORMAL" and got["probe"] == "CROSSING"
          and got["jr"] == "RELEASE" and got["recover"] == "RELEASE"
          and got["align"] == "REALIGN")
    check("R09", "日志状态映射 RELEASE/REALIGN/CROSSING 修正", ok, json.dumps(got))


def t_defaults():
    ctrl = make_ctrl(load_task())
    ok = (str(ctrl.actuator) == "both"
          and abs(float(ctrl.cath_exposure_mm) - 2.5) < 1e-12
          and ctrl.j2p["handover"] == "jam"
          and ctrl.j2p["plan"] == "phase"
          and abs(float(ctrl.rec["sib_exit_depth_mm"]) - 0.55) < 1e-12)
    check("R10", "统一默认执行器 both / 露出 2.5 / 分岔策略统一", ok,
          f"actuator={ctrl.actuator} expo={ctrl.cath_exposure_mm}")


def t_budget():
    ctrl = make_ctrl(load_task())
    ctrl._rec_cum["retract_mm"] = 999.0
    why = ctrl._budget_stop("J2", "")
    ctrl2 = make_ctrl(load_task())
    ctrl2._rec_cum["roll_rad"] = 999.0
    why2 = ctrl2._budget_stop("J2", "")
    ctrl3 = make_ctrl(load_task())
    ctrl3._rec_cum["steps"] = 999
    why3 = ctrl3._budget_stop("J2", "")
    ok = all(isinstance(w, str) and "exhausted" in w for w in (why, why2, why3))
    check("R11", "累计回撤/旋转/步数预算生效", ok, f"{why}/{why2}/{why3}")


def t_release_no_exit():
    """竞争支深度恒 >= 0.55：回撤不得认证退出，且不得转入推进。"""
    ctrl = make_ctrl(load_task())
    ctrl.j2 = {"name": "J2", "arc": 78.528, "phase": "release", "plan": "phase",
               "left": 4, "trial": 1, "steps": 0, "release_from": 78.6,
               "max_depth": 2.0, "jam_depth": 0.0, "entry_ok": 0,
               "deep_retract": False, "why": "test", "release_from_s": 78.6,
               "anchor": None, "probe": False, "cum_retract_mm": 0.0,
               "cum_roll_rad": 0.0, "deep_cycles": 0, "reapproach": 0,
               "retract_layer": 1, "exit_verified": False, "last_exit": None,
               "adv_hist": [], "roll_cmd": 0.0, "entry_state": None}
    force_entry(ctrl, "J2", 0.0, {"b48": 2.2})
    # 固定观测：直接驱动状态机，不让监测器用零位尖端覆盖
    ctrl._update_entry = lambda st: ctrl._cur_entry
    ctrl.step_dt = 0.132
    st = {"s_w": 78.6, "lateral_w": 3.0, "s_c": 78.0,
          "tip_w": np.zeros(3), "tip_c": np.zeros(3), "xtip_w": 84.0,
          "xtip_c": 80.5, "safety_ok": True, "attribution": {}, "spatial": 3.0,
          "vessel_clearance_at": lambda s, l: 1.0, "axis": None, "bend": None,
          "tan_w": np.array([0.0, 1.0, 0.0]), "tan_c": np.array([0.0, 1.0, 0.0]),
          "pure_roll_budget": 0, "clearance": {}}
    pushes = 0
    events = []
    orig_ev = ctrl._ev
    ctrl._ev = lambda ev: (events.append(ev), orig_ev(ev))[1]
    stop = None
    for _ in range(120):
        # 观测保持：竞争支深度 2.2，目标深度 0，两台器械协同回撤（露出量保持）
        st["xtip_w"] -= 0.3
        st["xtip_c"] -= 0.3
        out = ctrl.step(st)
        log = out.get("log") or {}
        a = out.get("action")
        if a is not None and float(a[0, 0]) > 0.01:
            pushes += 1
        if out.get("stop"):
            stop = out["stop"]
            break
    kinds = [e.get("event") for e in events]
    ok = (pushes == 0 and stop is not None
          and ("exit_unverified" in str(stop) or "budget" in str(stop))
          and "release_escalate" in kinds)
    check("R12", "回撤未真实退出 → 不推进且明确停止",
          ok, f"pushes={pushes} stop={stop} events={kinds[:8]}")


def t_deep_not_by_arc():
    """弧长饱和（恒 78.528）时，deep_retract 不得靠弧长判完成。"""
    ctrl = make_ctrl(load_task())
    ctrl.j2_release_test = True
    ctrl.j2 = {"name": "J2", "arc": 78.528, "phase": "release", "plan": "phase",
               "left": 3, "trial": 1, "steps": 0, "release_from": 78.528,
               "max_depth": 2.0, "jam_depth": 0.0, "entry_ok": 0,
               "deep_retract": False, "why": "test", "anchor": None,
               "probe": False, "cum_retract_mm": 0.0, "cum_roll_rad": 0.0,
               "deep_cycles": 1, "reapproach": 0, "retract_layer": 2,
               "exit_verified": False, "last_exit": None, "adv_hist": [],
               "roll_cmd": 0.0}
    force_entry(ctrl, "J2", 0.0, {"b48": 1.2})
    ctrl._update_entry = lambda st: ctrl._cur_entry
    st = {"s_w": 78.528, "lateral_w": 4.0, "s_c": 76.0,
          "tip_w": np.zeros(3), "tip_c": np.zeros(3), "xtip_w": 80.0,
          "xtip_c": 76.0, "safety_ok": True, "attribution": {}, "spatial": 3.0,
          "vessel_clearance_at": lambda s, l: 1.0, "axis": None, "bend": None,
          "tan_w": np.array([0.0, 1.0, 0.0]), "tan_c": np.array([0.0, 1.0, 0.0]),
          "pure_roll_budget": 0, "clearance": {}}
    events = []
    orig_ev = ctrl._ev
    ctrl._ev = lambda ev: (events.append(ev), orig_ev(ev))[1]
    stop = None
    for _ in range(60):
        st["xtip_w"] -= 0.3
        out = ctrl.step(st)
        if out.get("stop"):
            stop = out["stop"]
            break
    ok = (stop is not None and "exit_unverified" in str(stop)
          and not any(e.get("event") == "release_done"
                      and e.get("release_state") == "exit_verified"
                      for e in events))
    check("R13", "弧长饱和时 deep_retract 不把预算耗尽当退出", ok,
          f"stop={stop}")


def t_real_trace():
    """真实失败状态序列（第 180–330 步）驱动新控制器。"""
    recs = load_records()
    trace = [r for r in recs if 180 <= r["step"] <= 330]
    ctrl = make_ctrl(load_task())
    events = []
    orig_ev = ctrl._ev
    ctrl._ev = lambda ev: (events.append(ev), orig_ev(ev))[1]
    worst = {"forward_push_with_competitor": 0, "release_without_verify": 0}
    stop = None
    n_push_competitor = 0
    for rec in trace:
        st = st_from(rec)
        out = ctrl.step(st)
        es = ctrl._cur_entry or {}
        comps = (es.get("competitors") or {})
        sib = max([float(v["depth_mm"]) for v in comps.values()
                   if v.get("depth_mm") is not None], default=None)
        a = out.get("action")
        if a is not None and float(a[0, 0]) > 0.01 and sib is not None and sib >= 0.55:
            n_push_competitor += 1
        if out.get("stop"):
            stop = out["stop"]
            break
    worst["forward_push_with_competitor"] = n_push_competitor
    modes = [e.get("event") for e in events]
    ok = (stop is not None and ("j2_" in str(stop))
          and n_push_competitor == 0
          and ("release_begin" in modes or "wrong_entry" in modes))
    check("R14", "真实失败序列上不再空推，且给出明确 J2 停止原因", ok,
          f"stop={stop} forward_push_with_competitor={n_push_competitor} "
          f"n_events={len(events)} head={modes[:6]}")


def main():
    for fn in (t_threshold_overlap, t_nonfinite_observation,
               t_release_single_frame_success, t_error_branch_gating,
               t_budget_scope, t_no_progress_distinction,
               t_jam_offtarget, t_jam_target_legacy, t_outlets, t_hist_isolated,
               t_competitors_clear, t_captured_rule, t_eval_phase_runs,
               t_state_map, t_defaults,
               t_budget, t_release_no_exit, t_deep_not_by_arc, t_real_trace):
        try:
            fn()
        except Exception:  # noqa: BLE001
            check(fn.__name__, "EXC", False, traceback.format_exc()[-1200:])
    n_pass = sum(1 for c in RESULTS["checks"] if c["status"] == "PASS")
    n_fail = sum(1 for c in RESULTS["checks"] if c["status"] == "FAIL")
    by_kind = {}
    for c in RESULTS["checks"]:
        d = by_kind.setdefault(c["kind"], {"pass": 0, "fail": 0})
        d["pass" if c["status"] == "PASS" else "fail"] += 1
    RESULTS.update({"n_pass": n_pass, "n_fail": n_fail,
                    "by_kind": by_kind, "kind_semantics": KIND_SEMANTICS})
    out = UNIFIED / "results/offline_recovery_tests.json"
    out.write_text(json.dumps(RESULTS, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    kd = by_kind.get("known_defect", {})
    print(f"{n_pass} PASS / {n_fail} FAIL；其中 known_defect 复现 "
          f"{kd.get('pass', 0)} 项仍存在（不代表已修复）")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
