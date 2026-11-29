"""Round 3 修正的单元测试（不启动 SOFA）。

覆盖：
1. 连续线段投影能测出 <0.05 mm 的真实空间增量（离散投影会量化为 0）；
2. 控制器 `ds_mm` = 上一条动作造成的真实弧长增量（不再因 runner 更新顺序变成 0）；
3. 受阻窗口只统计真正完成的推进动作，锚点=第一条推进动作执行前；
4. 恢复严格分阶段：回撤 → 观察 → 试探 → 评估；期间零滚转；失败时返回 action=None；
5. 距 J > `bif_roll_zone_mm` 时禁止原地滚转；
6. 滚转候选/响应评价使用同一位置相关 `desired`（不是固定 155 入口切向）；
7. 全部指令滚转计入 `roll_cmd_total`。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ENDO = _HERE.parents[2]
_CAND = _ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench", _CAND):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import (PathTracker, Polyline, _arc_lengths,  # noqa: E402
                            _curvature, _tangents)
from controller import ControllerConfig, RuleController  # noqa: E402


def _polyline(pts, radii=None, name="t"):
    p = np.asarray(pts, float)
    s = _arc_lengths(p)
    return Polyline(name, p, s, _tangents(p), _curvature(p, s),
                    None if radii is None else np.asarray(radii, float))


# ------------------------------------------------------------ 1. 连续投影
def test_continuous_projection_sub_0p05mm():
    # 0.1 mm 离散点；真实移动 0.03 mm
    pts = [[i * 0.1, 0.0, 0.0] for i in range(11)]
    line = _polyline(pts)
    tr_d = PathTracker(line, window_mm=6.0)
    tr_c = PathTracker(line, window_mm=6.0)
    tr_d.reset(0)
    tr_c.reset(0)
    a_d = tr_d.project(np.array([0.50, 0.02, 0.0]))["arc_mm"]
    b_d = tr_d.project(np.array([0.53, 0.02, 0.0]))["arc_mm"]
    a_c = tr_c.project_continuous(np.array([0.50, 0.02, 0.0]))["arc_mm"]
    b_c = tr_c.project_continuous(np.array([0.53, 0.02, 0.0]))["arc_mm"]
    assert abs((b_d - a_d)) < 1e-12            # 离散：0.0（无法分辨）
    assert abs((b_c - a_c) - 0.03) < 1e-9      # 连续：真实 0.03 mm


# ------------------------------------------------- 2-4. ds / 受阻窗口 / 恢复
class _Plant:
    """沿 +x 参考路径运动；推进效率由 eff 控制（真实空间增量 = v*dt*eff）。"""

    def __init__(self, s0: float, eff: float, s_material0: float = 0.0):
        self.s = float(s0)
        self.eff = float(eff)
        self.mat = float(s_material0)
        self.omega_log = []

    def tip_pos(self):
        return np.array([self.s, 0.0, 0.0])

    def tip_tan(self):
        return np.array([1.0, 0.0, 0.0])

    def apply(self, act):
        v = float(act[0, 0])
        self.omega_log.append(float(act[0, 1]))
        step = v * (1.0 / 7.5)
        self.s += step * self.eff
        self.mat += step


def _make(eff, s0=30.0, dt=1.0 / 7.5):
    ref = _polyline([[0, 0, 0], [120.0, 0, 0]])
    target = _polyline([[66.7, 0.0, 0.0], [66.7, 5.0, 0.0]])
    other = _polyline([[66.7, 0.0, 0.0], [66.7, -5.0, 0.0]])
    tracker = PathTracker(ref, window_mm=6.0)
    tracker.reset(0)
    cfg = ControllerConfig()
    cfg.v_advance = 4.0
    cfg.v_advance_max = 4.0
    cfg.v_slow = 4.0
    cfg.v_creep = 4.0
    c = RuleController(tracker, target, other, 66.7, 300.0, cfg)
    c.adopt_replay_state([s0 - 0.3, s0 - 0.2, s0 - 0.1, s0], probe_done=True,
                         roll_sign=1.0)
    plant = _Plant(s0, eff)

    def sample_prox(x_rest):
        return (np.array([plant.s - 8.0 + (float(x_rest) - 292.0), 0.0, 0.0]),
                np.array([1.0, 0.0, 0.0]), 0, 0.0, 1.0)

    return c, plant, sample_prox


def test_ds_is_real_increment_of_last_action():
    c, plant, sp = _make(eff=0.7)
    ds = []
    for _ in range(4):
        out = c.step(plant.tip_pos(), plant.tip_tan(), sp, material_mm=plant.mat)
        ds.append(out["log"]["ds_mm"])
        plant.apply(np.asarray(out["action"], float).reshape(1, 2))
    assert abs(ds[0]) < 1e-12
    expect = 4.0 * (1.0 / 7.5) * 0.7
    for v in ds[1:]:
        assert abs(v - expect) < 1e-6, (ds, expect)


def test_stall_window_only_completed_advances_and_anchor_before_first_action():
    c, plant, sp = _make(eff=0.03)     # 0.016 mm/step -> 窗口 0.032 < 0.05
    seq = []
    for _ in range(6):
        out = c.step(plant.tip_pos(), plant.tip_tan(), sp, material_mm=plant.mat)
        seq.append((out["log"]["mode"], out["log"].get("ds_mm")))
        if out.get("action") is None:
            break
        plant.apply(np.asarray(out["action"], float).reshape(1, 2))
    assert c.stall_events, "低效率推进必须产生受阻事件"
    assert c.recovery_stage == "retract" or c.recovery_count >= 1
    ev = c.stall_events[0]
    assert ev["adv_steps"] == 2
    assert abs(ev["window_ds_mm"] - 2 * 0.016) < 0.01, ev
    assert abs(ev["window_material_mm"] - 2 * 0.5333) < 0.01, ev


def test_recovery_phases_and_stop_has_no_action():
    c, plant, sp = _make(eff=0.03)
    modes = []
    stop_out = None
    for _ in range(20):
        out = c.step(plant.tip_pos(), plant.tip_tan(), sp, material_mm=plant.mat)
        modes.append(out["log"]["mode"])
        if out.get("action") is None:
            stop_out = out
            break
        plant.apply(np.asarray(out["action"], float).reshape(1, 2))
    assert modes.count("recovery_retract") == 2
    assert modes.count("recovery_observe") == 2
    assert modes.count("recovery_trial") == 3
    assert stop_out is not None, modes
    assert stop_out["stop"] == "stalled_after_recovery"
    assert stop_out["action"] is None
    # 恢复期间零滚转
    assert all(abs(w) < 1e-12 for w in plant.omega_log[3:3 + 7]), plant.omega_log
    # 恢复阶段事件齐全
    ev = c.recovery_events
    assert ev and ev[-1]["stage"] == "evaluate" and ev[-1]["ok"] is False


def test_recovery_success_resumes_advance():
    # 回撤后效率恢复 -> 试探推进应有增益并继续
    c, plant, sp = _make(eff=0.03)
    for _ in range(3):
        out = c.step(plant.tip_pos(), plant.tip_tan(), sp, material_mm=plant.mat)
        if out.get("action") is None:
            break
        plant.apply(np.asarray(out["action"], float).reshape(1, 2))
    assert c.recovery_stage in ("retract", "observe", "trial", "evaluate")
    plant.eff = 0.9      # 恢复后可以推进
    out = None
    for _ in range(12):
        out = c.step(plant.tip_pos(), plant.tip_tan(), sp, material_mm=plant.mat)
        if out.get("action") is None:
            break
        plant.apply(np.asarray(out["action"], float).reshape(1, 2))
    assert out is not None and out.get("action") is not None
    assert c.recovery_stage is None
    assert c.recovery_events and c.recovery_events[-1]["ok"] is True


# ------------------------------------------- 5-7. 滚转门控 / 统一目标 / 预算
def _bif_at(dist_mm, ang_deg=60.0):
    """在距 J 指定距离处构造控制器与尖端方向（角相对 +x）。"""
    ref = _polyline([[0, 0, 0], [120.0, 0, 0]])
    target = _polyline([[66.7, 0.0, 0.0], [66.7, 5.0, 0.0]])
    other = _polyline([[66.7, 0.0, 0.0], [66.7, -5.0, 0.0]])
    tracker = PathTracker(ref, window_mm=6.0)
    tracker.reset(0)
    c = RuleController(tracker, target, other, 66.7, 300.0, ControllerConfig())
    s0 = 66.7 - dist_mm
    c.adopt_replay_state([s0], probe_done=True, roll_sign=1.0)
    a = math.radians(ang_deg)
    tan = np.array([math.cos(a), math.sin(a), 0.0])
    pos = np.array([s0, 0.0, 0.0]) + 0.15 * np.array([0.0, -1.0, 1.0])

    def sample_prox(x_rest):
        return (np.array([s0 - 8.0 + (float(x_rest) - 292.0), 0.0, 0.0]),
                np.array([1.0, 0.0, 0.0]), 0, 0.0, 1.0)

    return c, pos, tan, sample_prox


def test_no_in_place_roll_far_from_junction():
    c, pos, tan, sp = _bif_at(dist_mm=3.0)     # > 2 mm 滚转区
    out = c.step(pos, tan, sp)
    assert out["log"]["bif_decision"] == "advance_path_first"
    assert abs(out["log"]["omega_cmd"]) < 1e-12
    assert out["log"]["bif_roll_zone"] is False


def test_unified_desired_metric_not_fixed_155_tangent():
    c, pos, tan, sp = _bif_at(dist_mm=3.0, ang_deg=0.0)   # 尖端切向 = +x = 父路径切向
    out = c.step(pos, tan, sp)
    # w=0（距 J 3 mm 但 blend 5 mm 内会 >0；这里 dist=3 -> w>0，故只要求两者一致公式）
    lg = out["log"]
    assert abs(lg["target_angle_deg"] - math.degrees(math.acos(
        float(np.clip(np.dot(tan, np.asarray(lg["desired_tangent"], float)), -1, 1))))) < 1e-9
    assert lg["blend_weight"] > 0.0
    # 与固定 155 入口切向的夹角是另一个（只作诊断）量
    assert lg["target155_angle_deg"] != lg["target_angle_deg"]


def test_roll_budget_counts_all_commanded_rolls():
    c, pos, tan, sp = _bif_at(dist_mm=1.5, ang_deg=120.0)
    total = 0.0
    for _ in range(3):
        out = c.step(pos, tan, sp)
        w = float(out["log"]["omega_cmd"])
        if abs(w) > 0:
            total += abs(w) * c.cfg.dt
    assert total > 0.0, "测试必须真正产生被指令的滚转"
    assert abs(c.roll_cmd_total - total) < 1e-9
    assert abs(c.bif_roll_abs - total) < 1e-9


# ------------------------------------ 双器械准备：跨器械边界与连续上界（离线）
def test_cross_instrument_radius_jump_and_split():
    from collision_radius import DeviceProfile
    from vessel_safety_v2 import (envelope_radius_global_many, split_by_instrument)
    wire = DeviceProfile("wire", 300.0, 297.48672587712815, 0.1015, 0.1015,
                         (0.0, 297.48672587712815, 300.0), (2975, 26))
    cath = DeviceProfile("cath", 300.0, 285.0, 0.25, 0.25,
                         (0.0, 285.0, 300.0), (2850, 150))
    # 插入长度：导丝 10 mm（基端 -290），导管 20 mm（基端 -280）
    xtips = [10.0, 20.0]
    prof = [wire, cath]
    pieces = split_by_instrument(prof, xtips, -289.0, -279.0)
    # C++ 规则取 min(cover)：重叠区曲线仍归导丝（导管只提供外包络半径）
    assert [p[0] for p in pieces] == [0, 0], pieces
    assert abs(pieces[0][2] + 280.0) < 1e-12 and abs(pieces[1][1] + 280.0) < 1e-12
    env = envelope_radius_global_many(prof, xtips,
                                      np.array([-289.0, -280.5, -279.5]))
    assert abs(float(env[0]) - 0.1015) < 1e-12       # 仅导丝覆盖
    assert abs(float(env[1]) - 0.1015) < 1e-12       # 导管基端之前仍只有导丝
    assert abs(float(env[2]) - 0.25) < 1e-12         # 越过导管基端后取外包络


def test_subcurve_polygon_bound_is_rigorous_and_tight():
    # 随机三次 Bezier：控制多边形长度 >= 折线弧长 >= 弦长；
    # 且逐区间子曲线多边形上界不小于该区间实际折线弧长。
    from instrument_kinematics import _split_bezier
    rng = np.random.default_rng(3)
    for _ in range(20):
        cp = rng.normal(size=(4, 3))
        ts = np.linspace(0.0, 1.0, 33)
        b = ts[:, None]
        pts = (((1 - b) ** 3) * cp[0] + (3 * b * (1 - b) ** 2) * cp[1]
               + (3 * b * b * (1 - b)) * cp[2] + (b ** 3) * cp[3])
        arc = float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
        poly = float(np.sum(np.linalg.norm(np.diff(cp, axis=0), axis=1)))
        assert arc <= poly + 1e-9
        # 每个子区间：子曲线多边形 >= 该区间折线弧长
        for lo, hi in ((0.0, 0.25), (0.25, 0.6), (0.6, 1.0)):
            sub = None
            _, right = _split_bezier(cp, lo)
            u = (hi - lo) / max(1.0 - lo, 1e-12)
            sub, _ = _split_bezier(right, u)
            m = (ts >= lo - 1e-12) & (ts <= hi + 1e-12)
            seg_arc = float(np.sum(np.linalg.norm(np.diff(pts[m], axis=0), axis=1)))
            sub_poly = float(np.sum(np.linalg.norm(np.diff(sub, axis=0), axis=1)))
            assert seg_arc <= sub_poly + 1e-9


if __name__ == "__main__":
    import inspect
    import traceback

    fns = [(n, f) for n, f in sorted(globals().items())
           if n.startswith("test_") and callable(f)]
    passed = failed = 0
    for name, fn in fns:
        try:
            fn()
            print(f"PASS {name}")
            passed += 1
        except Exception:
            print(f"FAIL {name}")
            traceback.print_exc()
            failed += 1
    print(f"\n{passed} passed, {failed} failed, {len(fns)} total")
    raise SystemExit(0 if failed == 0 else 1)
