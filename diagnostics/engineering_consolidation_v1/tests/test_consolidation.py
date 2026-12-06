"""engineering_consolidation_v1 离线回归（T01–T25 的可离线部分）。

不启动 SOFA、不写历史实验目录、不修改任何配置；只读源码与历史产物。
每个 check 记录 PASS/FAIL/NOT_RUN 及证据，输出 OFFLINE_TEST_RESULTS.json。
"""
from __future__ import annotations

import hashlib
import inspect
import json
import os
import queue as queue_mod
import subprocess
import sys
import tempfile
import traceback
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
V3D = ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3"
MPD = ROOT / "diagnostics/multi_path_long_range_validation_v1"
PLV3 = ROOT / "diagnostics/practical_long_range_navigation_v3"
PLV1 = ROOT / "diagnostics/practical_long_range_navigation_v1"
LRV3 = ROOT / "diagnostics/long_range_dual_nav_v3"
V3TESTS = V3D / "tests"

for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT / "repositories/stEVE_rl", ROOT, CAND, V3D, V3TESTS,
           V3D / "controllers", PLV3, PLV1, MPD, LRV3):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

RESULTS = {"pass": 0, "fail": 0, "not_run": 0, "checks": []}


def check(tid: str, name: str, cond: bool, detail: str = "") -> None:
    status = "PASS" if cond else "FAIL"
    RESULTS["pass" if cond else "fail"] += 1
    RESULTS["checks"].append({"id": tid, "name": name, "status": status,
                              "detail": detail})
    print(f"[{status}] {tid} {name} {detail}")


def not_run(tid: str, name: str, why: str) -> None:
    RESULTS["not_run"] += 1
    RESULTS["checks"].append({"id": tid, "name": name, "status": "NOT_RUN",
                              "detail": why})
    print(f"[NOT_RUN] {tid} {name} {why}")


# --------------------------------------------------------------------------
# T01 旧物理配置不能用于新研究
def t01_legacy_physics_blocked():
    from eve_bench.device_profile import DeviceProfileError, load_physics_profile
    old = os.environ.pop("EVE_ALLOW_LEGACY_POINT_LINE", None)
    try:
        blocked = False
        try:
            load_physics_profile("production_point_line_v1")
        except DeviceProfileError:
            blocked = True
        check("T01", "旧 Point/Line 生产 profile 默认不可加载", blocked)
        from eve_bench.cerebrovascular import require_legacy_point_line_backend
        guard = False
        try:
            require_legacy_point_line_backend(
                {"collision_model": "sphere_line"}, "simplified_sphere_line_v1")
        except DeviceProfileError:
            guard = True
        require_legacy_point_line_backend(
            {"collision_model": "point_line"}, "production_point_line_v1")
        check("T01b", "旧训练 env 拒绝 sphere_line 标签（防假迁移）", guard)
    finally:
        if old is not None:
            os.environ["EVE_ALLOW_LEGACY_POINT_LINE"] = old
        else:
            os.environ.pop("EVE_ALLOW_LEGACY_POINT_LINE", None)


# T02 器械与物理 profile 非法配对被拒绝
def t02_illegal_pairing():
    from eve_bench.device_profile import DeviceProfileError, validate_pairing
    bad = False
    try:
        validate_pairing("mirage_marathon_v1", "simplified_sphere_line_v1")
    except DeviceProfileError:
        bad = True
    check("T02", "mirage_marathon_v1 + sphere_line 被拒绝（球间空洞）", bad)
    phy, dev = validate_pairing("simplified_research_v1",
                                "simplified_sphere_line_v1", "wire_tip_b_v1")
    ok = (phy["collision_model"] == "sphere_line"
          and abs(phy["contact_distance_mm"] - 0.02) < 1e-12
          and dev["micro_guidewire"]["tip_radius"] == 1.0)
    check("T02b", "研究 profile + B 型变体为合法配对", ok)


# T03 B 型导丝配置显式解析
def t03_explicit_b_variant():
    from research_config import resolve_research_config
    cfg = resolve_research_config()
    gw = cfg["devices"]["micro_guidewire"]
    ct = cfg["devices"]["micro_catheter"]
    ok = (cfg["device"]["variant"] == "wire_tip_b_v1"
          and abs(gw["tip_radius_mm"] - 1.0) < 1e-12
          and abs(gw["tip_angle_deg"] - 72.0) < 1e-9
          and abs(gw["tip_length_mm"] - 1.0 * np.deg2rad(72.0)) < 1e-9
          and abs(ct["tip_radius_mm"] - 2.0) < 1e-12)
    check("T03", "B 型导丝（R1.0/72°）由静态变体显式解析，导管不被误改", ok,
          f"wire_tip={gw['tip_radius_mm']} cath_tip={ct['tip_radius_mm']}")
    # T03b：实际构造出的 JShaped 器械对象也使用变体几何（不启动物理）
    import scene
    devs, dev = scene.build_devices("simplified_research_v1", False, "wire_tip_b_v1")
    devs0, _ = scene.build_devices("simplified_research_v1", False)
    check("T03b", "JShaped 构造器消费变体：导丝 R1.0、导管 R2.0、基础 profile 不变",
          abs(float(devs[0].tip_radius) - 1.0) < 1e-12
          and abs(float(np.degrees(devs[0].tip_angle)) - 72.0) < 1e-9
          and abs(float(devs[1].tip_radius) - 2.0) < 1e-12
          and abs(float(devs0[0].tip_radius) - 2.0) < 1e-12,
          f"wire={devs[0].tip_radius} cath={devs[1].tip_radius} "
          f"base_wire={devs0[0].tip_radius}")


# T04 最终 resolved config 不依赖隐式覆盖
def t04_config_equivalence():
    from eve_bench.device_profile import resolve_devices
    from research_config import resolve_research_config
    base = resolve_devices("simplified_research_v1")
    base2 = resolve_devices("simplified_research_v1")
    var = resolve_devices("simplified_research_v1", "wire_tip_b_v1")
    cfg1 = resolve_research_config()
    cfg2 = resolve_research_config()
    ok = (base["micro_guidewire"]["tip_radius"] == 2.0
          and base == base2
          and var["micro_guidewire"]["tip_radius"] == 1.0
          and base["micro_guidewire"]["tip_radius"] == 2.0   # 变体不污染基础 profile
          and cfg1["config_hash"] == cfg2["config_hash"]
          and cfg1["action"]["n_substeps"] == 44
          and abs(cfg1["action"]["duration_effective_s"] - 0.132) < 1e-12
          and abs(cfg1["action"]["controller_step_dt_s"] - 0.132) < 1e-12
          and abs(cfg1["safety"]["step_mm"] - 0.02) < 1e-12)
    check("T04", "resolved config 可复现且不修改历史 profile 语义", ok,
          f"hash={cfg1['config_hash'][:12]} n_sub={cfg1['action']['n_substeps']}")
    # T04b：与历史 apply_tip("B") 的运行时覆盖逐字段等价（仅配置层）
    import math
    g = dict(base["micro_guidewire"])
    g["tip_radius"] = 1.0
    g["tip_angle_rad"] = math.radians(72.0)
    g["tip_length"] = 1.0 * math.radians(72.0)
    g["straight_tip_length"] = g["tip_length"]
    var_gw = resolve_devices("simplified_research_v1", "wire_tip_b_v1")["micro_guidewire"]
    check("T04b", "B 型变体与历史 apply_tip('B') 覆盖逐字段等价",
          var_gw == g,
          f"diff={[k for k in g if var_gw.get(k) != g[k]]}")
    pl = cfg1.get("plugins") or {}
    check("T04c", "resolved config 记录 SOFA/BeamAdapter/诊断插件路径与版本",
          pl.get("sofa_version") == "23.06.00"
          and pl.get("beamadapter_lib_exists") is True
          and pl.get("diagnostic_plugin_exists") is True
          and bool(pl.get("beamadapter_lib_sha256"))
          and bool(pl.get("diagnostic_plugin_sha256")),
          f"sofa={pl.get('sofa_version')} beam={pl.get('beamadapter_lib_sha256', '')[:8]}")


# T05 新旧 Adapter / 安全层入口隔离
def t05_backend_isolation():
    import ast
    import scene
    import research_config
    import research_entry
    sig = str(inspect.signature(scene.build_scene))
    src = inspect.getsource(scene.build_scene)
    new_path = Path(research_entry.__file__)

    def _patch_calls(path):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        hits = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Assign):
                for t in node.targets:
                    if (isinstance(t, ast.Attribute)
                            and t.attr == "VesselSafetyV2"):
                        hits.append("assign_safety_v2")
                    if (isinstance(t, ast.Attribute)
                            and t.attr == "resolve_devices"):
                        hits.append("assign_resolve_devices")
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) \
                    and node.func.id == "apply_tip":
                hits.append("call_apply_tip")
        return hits

    hits = _patch_calls(new_path)
    old_src = (MPD / "runner_mp.py").read_text(encoding="utf-8")
    ok = ("safety_cls" in sig and "device_variant" in sig
          and "safety_cls or VesselSafetyV2" in src
          and sorted(research_config.SAFETY_BACKENDS) == ["VesselSafetyV4"]
          and not hits
          and "VesselSafetyV2 = VesselSafetyV4" in old_src)  # 历史入口保持原样
    check("T05", "新研究入口无 monkey patch；历史 runner 保持只读隔离", ok,
          f"new_patches={hits}")


# T06 尖端位置不变而切向变化时缓存正确更新
class _FakeTracking:
    def __init__(self, trackings):
        self.device_trackings3d = trackings


class _FakeIntervention:
    def __init__(self, target, trackings):
        self.target = target
        self.fluoroscopy = _FakeTracking(trackings)


def _make_finder(tmpdir):
    from eve_bench.pathfinder import ReferencePathFinder
    p = Path(tmpdir) / "path_mm.npy"
    pts = np.stack([np.linspace(0, 20, 201),
                    np.zeros(201), np.zeros(201)], axis=1).astype(np.float32)
    np.save(p, pts)
    f = ReferencePathFinder(vessel_tree=object(), fluoroscopy=object(),
                            threshold=5, path_file=str(p), path_unit="mm")
    f.fluoroscopy = SimpleNamespace(image_rot_zx=(20.0, 5.0),
                                    image_center=(0.0, 0.0, 0.0))
    f.path_radii = np.zeros(len(pts), dtype=np.float32)
    f.reset(0)
    return f


def t06_cache_direction():
    from eve_bench import pathfollowing as pf
    with tempfile.TemporaryDirectory() as td:
        finder = _make_finder(td)
        # 路径在 reset 中经过 image_rot_zx 旋转，方向必须取 finder 自身的
        # 切向/法向，不能用世界系 +x 假设。
        idx = 50
        tip = np.asarray(finder.path3d[idx], np.float32)
        tangent = np.asarray(finder.path_tangents[idx], np.float32)
        normal = np.asarray(finder.path_normals[idx], np.float32)
        tr_plus = [tip, tip - tangent * 1.0]
        tr_up = [tip, tip - normal * 1.0]
        iv1 = _FakeIntervention(finder, [tr_plus, tr_plus])
        iv2 = _FakeIntervention(finder, [tr_up, tr_plus])
        f1 = pf._device_path_features(iv1)[4][0]
        f2 = pf._device_path_features(iv2)[4][0]
        check("T06", "同位置不同切向时 alignment 缓存必须更新",
              abs(f1[1] - 1.0) < 1e-3 and abs(f2[1] - f1[1]) > 0.5,
              f"align_tangent={f1[1]:.3f} align_normal={f2[1]:.3f}")


# T07 reset 后观测与投影缓存清除
def t07_cache_reset():
    with tempfile.TemporaryDirectory() as td:
        finder = _make_finder(td)
        finder._pathfollow_projection = {"sentinel": True}
        finder.reset(1)
        check("T07", "ReferencePathFinder.reset 清除投影缓存",
              finder._pathfollow_projection is None)


# T08/T20/T21 分支评价 fail-safe 与共享端点
class _Geom:
    def __init__(self, d, depth, radius, inside=True):
        self.d, self.depth, self.r, self.inside = d, depth, radius, inside

    def project(self, p):
        return {"d_mm": self.d, "depth_mm": self.depth, "radius_mm": self.r,
                "inside_corridor": self.inside, "tangent": [1.0, 0.0, 0.0]}


def _evaluator(grp, competitors=("b48",)):
    from branch_state_v3 import JunctionStateEvaluatorV3
    junc = {"name": "J2", "arc": 78.5, "target": "b153",
            "competitors": list(competitors), "incoming": "b156"}
    return JunctionStateEvaluatorV3(junc, grp, None)


def t08_failsafe():
    from branch_state_v3 import OBSERVATION_INVALID
    grp = {"b153": _Geom(0.30, 1.2, 0.45), "b48": _Geom(1.2, 0.0, 0.40)}
    ev = _evaluator(grp)
    tip = np.array([0.0, 0.0, 0.0])
    s1 = ev.evaluate(None, 78.5, True)["state"]
    s2 = ev.evaluate(tip, 78.5, None)["state"]
    s3 = ev.evaluate(tip, 78.5, False)["state"]
    grp_missing = {"b153": _Geom(0.30, 1.2, 0.45)}
    s4 = _evaluator(grp_missing).evaluate(tip, 78.5, True)["state"]
    ok = all(s == OBSERVATION_INVALID for s in (s1, s2, s3, s4))
    check("T08", "缺失/未知/安全失败/竞争支几何缺失均不伪造归属", ok,
          f"{s1},{s2},{s3},{s4}")


def t20_shared_endpoint():
    grp = {"b153": _Geom(0.30, 1.0, 0.45, inside=True),
           "b48": _Geom(0.30, 1.0, 0.45, inside=True)}
    res = _evaluator(grp).evaluate(np.zeros(3), 78.5, True)
    check("T20", "共享交汇点等距不得确认进入目标支",
          res["state"] == "JUNCTION_UNKNOWN"
          and "shared_carina_ambiguous" in res["reasons"],
          f"state={res['state']} reasons={res['reasons']}")


# T09 MP 超时/worker 失效后不继续访问失效队列
class _Q:
    def __init__(self, empty=True):
        self.empty, self.puts, self.closed, self.gets = empty, [], False, 0

    def put(self, x):
        self.puts.append(x)

    def get(self, timeout=None):
        self.gets += 1
        raise queue_mod.Empty

    def close(self):
        self.closed = True


class _Ev:
    def __init__(self):
        self.set_ = False

    def set(self):
        self.set_ = True


class _Proc:
    def __init__(self):
        self.killed = self.joined = self.closed = False

    def kill(self):
        self.killed = True

    def join(self, timeout=None):
        self.joined = True

    def close(self):
        self.closed = True


def t09_mp_timeout():
    from eve.intervention.simulation.simulationmp import SimulationMP
    sim = SimulationMP(simulation=object(), step_timeout=0.01)
    sim._task_queue = _Q(empty=False)
    tq = sim._task_queue
    sim._result_queue = _Q(empty=True)
    sim._shutdown_event = _Ev()
    sim._sofa_process = _Proc()
    sim.step(np.zeros((2, 2)), 0.132)
    first_puts = len(tq.puts)
    # 第二次 step 必须直接返回，不得再向已关闭的队列 put
    sim.step(np.zeros((2, 2)), 0.132)
    ok = (sim.simulation_error is True
          and sim._dof_positions is None
          and sim._inserted_lengths is None
          and sim._rotations is None
          and sim._task_queue is None
          and str(sim._error_reason).startswith("mp_worker_failure")
          and first_puts == 1)
    check("T09", "MP 超时后置错、失效队列不再访问、属性置 None", ok,
          f"reason={sim._error_reason}")


# T10/T11/T20b 到达评价：无效状态/安全失败不得成功
def _arrival_nav():
    import runner_mp
    nav = object.__new__(runner_mp.MPNav)
    nav.task = {"arrival": {"radius_mm": 2.0, "arc_back_mm": 2.0,
                            "lateral_max_mm": 1.0, "target_branch": "brain_branch_137",
                            "topology_required": True}}
    nav.ref = SimpleNamespace(length=119.0842232882729)
    nav.arrival_cfg = {"target_key": "b137"}
    nav.goal_adjacent = []
    return nav


def _rec(target_d=0.50, other_d=2.10, safety_ok=True, stopped=False,
         goal=1.90, arc=117.3, lateral=0.4, finite=True):
    return {
        "goal_distance_mm": goal,
        "arc_mm": arc,
        "lateral_mm": lateral,
        "tip_pos_mm": ([np.nan, 0.0, 0.0] if not finite else [0.0, 0.0, 0.0]),
        "safety": {"ok": safety_ok},
        "safety_stopped": stopped,
        "branch": {"nearest": "b137",
                   "distances_mm": {"b137": target_d, "b8": other_d}},
    }


def t10_arrival_invalid():
    nav = _arrival_nav()
    ok0 = nav._arrival_ok(_rec())
    bad = [nav._arrival_ok(_rec(safety_ok=False)),
           nav._arrival_ok(_rec(stopped=True)),
           nav._arrival_ok(_rec(finite=False)),
           nav._arrival_ok(_rec(goal=2.5)),
           nav._arrival_ok(_rec(arc=100.0)),
           nav._arrival_ok(_rec(lateral=1.5)),
           nav._arrival_ok(_rec(other_d=0.55))]   # 与竞争支差距 < 0.20
    check("T10", "无效物理状态/安全失败/拓扑不满足均不得判到达",
          ok0 is True and not any(bad),
          f"valid={ok0} invalid={bad}")


def t11_safety_priority():
    nav = _arrival_nav()
    rec = _rec(safety_ok=False, stopped=True)
    check("T11", "安全失败优先于目标成功（即使其它几何量满足）",
          nav._arrival_ok(rec) is False)


# T12/T13/T14 单段/累计回撤预算
def _tal_case(**over):
    import test_v32_accounting as T32
    from tal_controller_v32 import TALControllerV32
    c, task, ref = T32.build(TALControllerV32, "roll", **over)
    T32.enter(c, task, ref, depth=0.90)
    return c, T32


def t12_segment_budget():
    c, T32 = _tal_case(exit_adjust_max=2)
    T32.drive_x(c, T32.seq(depth0=0.90, dep_step=0.0, n=40),
                action_consistent=True)
    vals = [float(e["cum_material_mm"]) for e in
            [x for x in c.tal_events if x.get("event") == "exit_seg_eval"]]
    deltas = [vals[0]] + [b - a for a, b in zip(vals[:-1], vals[1:])] if vals else []
    check("T12", "单段实际回撤严格 ≤ exit_seg_material_mm（0.66）",
          bool(deltas) and all(d <= 0.66 + 1e-6 for d in deltas),
          f"deltas={[round(d, 4) for d in deltas]}")


def t13_cumulative_budget():
    c, T32 = _tal_case(exit_material_max_mm=0.50, exit_seg_material_mm=2.5,
                       exit_adjust_max=2)
    outs = T32.drive_x(c, T32.seq(depth0=0.90, dep_step=0.0, n=40),
                       action_consistent=True)
    # action-consistent 模型下，实际材料位移 = Σ max(0, -v_w)·dt
    total = 0.0
    for o in outs:
        if isinstance(o, dict) and o.get("action") is not None:
            v = float(np.asarray(o["action"])[0, 0])
            if v < 0:
                total += -v * float(c.step_dt)
    why = (c.done.get("J2") or {}).get("why")
    last_action = outs[-1].get("action") if outs else "missing"
    check("T13", "累计实际回撤严格 ≤ exit_material_max_mm，且达限后不再下发动作",
          total <= 0.50 + 1e-6 and total > 0.49
          and why == "competitor_exit_timeout" and last_action is None,
          f"total={total:.4f} why={why} last_action={last_action}")


def t14_no_extra_action():
    c, T32 = _tal_case(exit_material_max_mm=0.33, exit_seg_material_mm=2.5,
                       exit_adjust_max=2)
    outs = T32.drive_x(c, T32.seq(depth0=0.90, dep_step=0.0, n=20),
                       action_consistent=True)
    acts = [o for o in outs if isinstance(o, dict) and o.get("action") is not None]
    retracts = [a for a in acts if float(np.asarray(a["action"])[0, 0]) < 0]
    check("T14", "达到回撤预算后不再多发一次回撤动作",
          len(retracts) == 1 and len(acts) == 1,
          f"n_actions={len(acts)} n_retracts={len(retracts)}")


def t16_action_stats_separated():
    c, T32 = _tal_case()
    T32.drive_x(c, T32.seq(depth0=0.60, dep_step=-0.01, n=8))
    tal = c.tal or {}
    cum = float(tal.get("cum_material_mm", -1))
    cmd = float(tal.get("cum_retract_mm", -1))
    check("T16", "请求动作统计（cum_cmd）与实际材料位移（cum_material）分离",
          abs(cum - 0.33 * 7) < 1e-6 and cmd > 0 and abs(cum - cmd) > 0.5,
          f"material={cum:.3f} cmd={cmd:.3f}")


def t17_owner_no_double_count():
    c, T32 = _tal_case(exit_adjust_max=2)
    outs = T32.drive_x(c, T32.seq(depth0=0.90, dep_step=0.0, n=15),
                       action_consistent=True)
    n_actions = sum(1 for o in outs if isinstance(o, dict) and o.get("action") is not None)
    n_owner = sum(int(v) for v in c.owner_counts.values())
    check("T17", "每个环境动作只记一个控制权来源（不重复累计）",
          n_owner == n_actions,
          f"owners={n_owner} actions={n_actions} {c.owner_counts}")


def t17b_owner_through_step():
    """真实入口 ctrl.step() 包装层不得把 _prac_step/_act 的统计再加一次。"""
    import test_v32_accounting as T32
    import test_v3_regression as T
    from tal_controller_v32 import TALControllerV32
    c, task, ref = T32.build(TALControllerV32, "roll", exit_adjust_max=2)
    T32.enter(c, task, ref, depth=0.90)
    n_actions = 0
    for js in T32.seq(depth0=0.90, dep_step=0.0, n=12):
        c._step_idx = int(js["step"]) - 1
        st = T.make_st(None, c.ref, T.load_task(), js["s_w"], xtip_w=138.6)
        c._eval = lambda _st, _name, _js=js: _js
        out = c.step(st)
        if isinstance(out, dict) and out.get("action") is not None:
            n_actions += 1
    n_owner = sum(int(v) for v in c.owner_counts.values())
    check("T17b", "经 ctrl.step() 真实入口控制权不重复累计",
          n_owner == n_actions and n_actions > 0,
          f"owners={n_owner} actions={n_actions} {c.owner_counts}")


# T22 路径单位转换与来源标识
def t22_path_units():
    from eve_bench.pathfinder import ReferencePathFinder
    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "path_m.npy"
        mm = np.stack([np.linspace(0, 10, 101), np.zeros(101), np.zeros(101)], 1)
        np.save(p, (mm * 0.001).astype(np.float32))
        f = ReferencePathFinder(object(), object(), 5, str(p), path_unit="m")
        ok_m = abs(float(f._path_vessel_cs[-1, 0]) - 10.0) < 1e-4
        bad_unit = False
        try:
            ReferencePathFinder(object(), object(), 5, str(p), path_unit="cm")
        except ValueError:
            bad_unit = True
        check("T22", "路径单位 m→mm 转换正确，非法单位被拒绝", ok_m and bad_unit,
              f"end_x={float(f._path_vessel_cs[-1, 0]):.4f}")


# T23 历史成功评价离线复算一致
def t23_historical_recompute():
    run = ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal"
    d = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    task = json.loads((run / "task_used.json").read_text(encoding="utf-8"))
    summary, records = d["summary"], d["records"]
    crit = task["arrival"]
    tgt = "b" + crit["target_branch"].replace("brain_branch_", "")
    rec = records[-1]
    dists = (rec.get("branch") or {}).get("distances_mm") or {}
    others = [v for k, v in dists.items() if k != tgt and v is not None]
    ok = (float(rec["goal_distance_mm"]) <= float(crit["radius_mm"])
          and float(rec["arc_mm"]) >= float(task["reference_path"]["length_mm"])
          - float(crit["arc_back_mm"])
          and float(rec["lateral_mm"]) <= float(crit["lateral_max_mm"])
          and bool((rec.get("safety") or {}).get("ok"))
          and not bool(rec.get("safety_stopped"))
          and (rec.get("branch") or {}).get("nearest") == tgt
          and others and (min(others) - float(dists[tgt])) >= 0.20)
    check("T23", "D2_goal 历史成功到达可由原始记录离线复算",
          bool(summary.get("arrived")) is True and ok is True
          and int(summary["arrival"]["step"]) == int(rec["step"]) == 404,
          f"arrived={summary.get('arrived')} step={rec['step']} "
          f"gd={rec['goal_distance_mm']:.3f} arc={rec['arc_mm']:.3f}")


# T24 run manifest 记录真实源码版本与脏状态
def t24_run_manifest():
    from eve_bench.run_manifest import (build_run_manifest, finalize_run_manifest,
                                        sha256_file, write_run_manifest)
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        (td / "a.py").write_text("x = 1\n", encoding="utf-8")
        env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t")
        subprocess.run(["git", "init", "-q"], cwd=td, check=True, env=env)
        subprocess.run(["git", "add", "a.py"], cwd=td, check=True, env=env)
        subprocess.run(["git", "commit", "-qm", "init"], cwd=td, check=True, env=env)
        head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=td, check=True,
                              stdout=subprocess.PIPE).stdout.decode().strip()
        m = build_run_manifest(project_root=td, run_id="t24",
                               source_files=["a.py"],
                               resolved_config={"x": 1}, seed=0,
                               physics_backend="p", safety_backend="s")
        ok1 = (m["git_head"] == head and m["dirty_worktree_status"] is False
               and m["source_hashes"]["a.py"] == sha256_file(td / "a.py")
               and m["resolved_config_hash"] is not None)
        (td / "a.py").write_text("x = 2\n", encoding="utf-8")
        m2 = build_run_manifest(project_root=td, run_id="t24b")
        ok2 = (m2["dirty_worktree_status"] is True
               and "a.py" in m2["dirty_files"])
        out = write_run_manifest(td / "run_manifest.json", m)
        finalize_run_manifest(out, "goal_reached")
        m3 = json.loads(out.read_text(encoding="utf-8"))
        check("T24", "run manifest 记录真实 HEAD/脏状态/源码哈希/结束原因",
              ok1 and ok2 and m3["stop_reason"] == "goal_reached",
              f"head={head[:8]} dirty={m2['dirty_files']}")


# T25 无效 transition 语义：不在失效物理状态上计算观测
def t25_invalid_transition():
    from eve.env import Env, SimulationInvalidError

    class Stub:
        def __init__(self):
            self.simulation = SimpleNamespace(simulation_error=False,
                                              _error_reason=None)
            self.called = 0

        def step(self, action):
            self.called += 1
            self.simulation.simulation_error = True

        def reset(self, *a, **k):
            pass

    class Rec:
        def __init__(self):
            self.called = 0

        def step(self):
            self.called += 1

        def __call__(self):
            return np.zeros(3)

    inter, obs, rew, term = Stub(), Rec(), Rec(), Rec()

    class Tr:
        def step(self):
            pass

    class Start:
        def reset(self, n=0):
            pass

    env = Env(intervention=inter, observation=obs, reward=rew, terminal=term,
              truncation=Tr(), start=Start())
    raised = False
    try:
        env.step(np.zeros(2))
    except SimulationInvalidError:
        raised = True
    check("T25", "MP 失效后 Env 抛无效 transition，且不计算观测/奖励",
          raised and obs.called == 0 and rew.called == 0 and term.called == 0,
          f"raised={raised} obs_calls={obs.called}")
    raised2 = False
    obs.called = 0
    try:
        env.step(np.array([np.nan, 0.0]))
    except SimulationInvalidError:
        raised2 = True
    check("T25b", "非有限动作不进入物理步，直接判为无效 transition",
          raised2 and inter.called == 1 and obs.called == 0,
          f"raised={raised2} intervention_calls={inter.called}")


def main():
    tests = [
        t01_legacy_physics_blocked, t02_illegal_pairing, t03_explicit_b_variant,
        t04_config_equivalence, t05_backend_isolation, t06_cache_direction,
        t07_cache_reset, t08_failsafe, t20_shared_endpoint, t09_mp_timeout,
        t10_arrival_invalid, t11_safety_priority, t12_segment_budget,
        t13_cumulative_budget, t14_no_extra_action, t16_action_stats_separated,
        t17_owner_no_double_count, t17b_owner_through_step, t22_path_units, t23_historical_recompute,
        t24_run_manifest, t25_invalid_transition,
    ]
    for fn in tests:
        try:
            fn()
        except Exception as exc:  # noqa: BLE001
            traceback.print_exc()
            check(fn.__name__, f"EXC {type(exc).__name__}", False, str(exc))

    for tid, name, why in [
        ("T15", "分段计数正确重置", "已由 test_v32_accounting T32-F1/F1c 覆盖"),
        ("T18", "历史恢复控制权正确隔离", "已由 test_v3_regression T1/T2/T13 覆盖"),
        ("T19", "分叉切换后临时守卫参数恢复", "已由 test_v33_guide T33-F/F2 覆盖"),
    ]:
        not_run(tid, name, why)

    out = {
        "summary": {"pass": RESULTS["pass"], "fail": RESULTS["fail"],
                    "not_run": RESULTS["not_run"]},
        "checks": RESULTS["checks"],
    }
    out_dir = Path(os.environ.get("EV_AUDIT_OUTDIR") or HERE.parent)
    out_dir.mkdir(parents=True, exist_ok=True)
    dest = out_dir / "OFFLINE_TEST_RESULTS_consolidation.json"
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"\n== consolidation offline: {RESULTS['pass']} PASS / "
          f"{RESULTS['fail']} FAIL / {RESULTS['not_run']} NOT_RUN ==")
    print(f"[out] {dest}")
    raise SystemExit(0 if RESULTS["fail"] == 0 else 1)


if __name__ == "__main__":
    main()
