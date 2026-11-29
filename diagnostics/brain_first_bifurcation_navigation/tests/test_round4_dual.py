"""Round 4 双器械规则与预检辅助的离线单元测试（不启动 SOFA）。

覆盖：
1. 导管按材料伸出量有限跟进（目标 8 mm，不低于 2 mm 最小裸露段）；
2. 导管安全门：管腔前视净空不足 / 两尖端空间距离过小 → 停止跟进；
3. 导丝标定滚转期间导管不跟着动；
4. 受阻干预严格分阶段：观察 → 导管跟进 → 保持 → 试探 → 评估，且同一动作
   不同时改变导管平移与导丝平移；未成功且无方向依据 → 停止；
5. 有明确方向依据时只允许一次有限局部滚转（≤2 步 ×0.25 rad，总预算 ≤0.5 rad），
   之后单独评价第二次试探；
6. 试探成功 → 恢复常规跟进并清除导丝受阻状态；
7. 累计旋转按阶段区分（follow / observe / roll ...）；
8. 导管远端半径突变边界审计（真实局部 rest 坐标 + 采样步长 + 边界落在两点间）。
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
from dual_controller import DualConfig, DualRuleController  # noqa: E402
from collision_radius import (DeviceProfile, compute_collision_distribution,  # noqa: E402
                              radius_jump_boundary_report)


def _polyline(pts, name="t"):
    p = np.asarray(pts, float)
    s = _arc_lengths(p)
    return Polyline(name, p, s, _tangents(p), _curvature(p, s))


def _ref_path():
    # 0–25 mm 直线 +x，之后 40 mm 半径的缓弯（切向逐渐偏向 +y）。
    # 用于让局部路径切向与 J 头横向方向不同，同时保证带横向偏移的投影仍然前进。
    pts = [[i * 0.1, 0.0, 0.0] for i in range(251)]
    for k in range(1, 601):
        th = k * 0.1 / 40.0
        pts.append([25.0 + 40.0 * np.sin(th), 40.0 - 40.0 * np.cos(th), 0.0])
    return _polyline(pts)


class _Plant:
    """双器械简化被控对象：各自沿参考路径前进，材料坐标独立累加。"""

    def __init__(self, s_w=27.0, m_w=27.0, s_c=19.0, m_c=19.0):
        self.s_w, self.m_w, self.s_c, self.m_c = s_w, m_w, s_c, m_c
        self.path = _ref_path()
        self.actions = []

    def pos(self, s):
        i = int(np.clip(np.searchsorted(self.path.s, s, side="left"), 0,
                        len(self.path.points) - 1))
        return np.asarray(self.path.points[i], float).copy()

    def tip_w(self):
        p = self.pos(self.s_w)
        p[1] -= 0.8          # 横向偏移 → J 头弯曲方向 = -y
        return p

    def tip_c(self):
        return self.pos(self.s_c)

    def apply(self, act, eff_w, eff_c):
        act = np.asarray(act, float)
        self.actions.append(act.copy())
        self.s_w += float(act[0, 0]) * 0.132 * eff_w
        self.m_w += float(act[0, 0]) * 0.132
        self.s_c += float(act[1, 0]) * 0.132 * eff_c
        self.m_c += float(act[1, 0]) * 0.132


def _make_dual(s_j=66.7, eff_w=0.01, eff_c=0.9, clearance_look=1.0):
    ref = _ref_path()
    tw = PathTracker(ref, window_mm=6.0)
    tc = PathTracker(ref, window_mm=6.0)
    plant = _Plant()
    tw.reset(int(np.argmin(np.abs(ref.s - plant.s_w))))
    tc.reset(int(np.argmin(np.abs(ref.s - plant.s_c))))
    cfg = ControllerConfig()
    cfg.max_recoveries = 0
    wire = RuleController(tw, _polyline([[66.7, 0.0, 0.0], [66.7, 5.0, 0.0]]),
                          _polyline([[66.7, 0.0, 0.0], [66.7, -5.0, 0.0]]),
                          s_j, 300.0, cfg)
    wire.adopt_replay_state([plant.s_w - 0.3, plant.s_w - 0.2,
                             plant.s_w - 0.1, plant.s_w],
                            probe_done=True, roll_sign=1.0)
    dcfg = DualConfig()
    dual = DualRuleController(wire, tw, tc, dcfg, ref_length=ref.length, step_dt=0.132)

    def sample_prox(x_rest):
        # x_rest 是导丝自身 rest 坐标；292/295 对应尖端后方 8/5 mm
        s = plant.s_w - (300.0 - float(x_rest))
        return (plant.pos(s), np.array([1.0, 0.0, 0.0]), 0, 0.0, 1.0)

    def vessel_clearance_at(s, look):
        return float(clearance_look)

    return dual, plant, sample_prox, vessel_clearance_at, eff_w, eff_c


def _step(dual, plant, sp, vca, eff_w, eff_c, tip_angle=80.0, clearance=None,
          spatial=None):
    out = dual.step(step=len(plant.actions),
                    tip_w=plant.tip_w(), tan_w=np.array([1.0, 0.0, 0.0]),
                    tip_c=plant.tip_c(), tan_c=np.array([1.0, 0.0, 0.0]),
                    sample_prox=sp,
                    clearance=clearance or {"ok": True, "min_surface_gap": 0.02},
                    xtip_w=plant.m_w, xtip_c=plant.m_c,
                    spatial_dist=abs(plant.s_w - plant.s_c) if spatial is None else spatial,
                    vessel_clearance_at=vca, tip_angle_deg=tip_angle)
    if out["action"] is not None:
        plant.apply(out["action"], eff_w, eff_c)
    return out


# ---------------------------------------------------------------- 1. 跟进
def test_catheter_follows_to_exposure_target():
    dual, plant, sp, vca, _, ec = _make_dual(eff_w=0.95)
    plant.m_c = 7.0     # 20 mm 裸露
    plant.s_c = 7.0
    vs = []
    for _ in range(60):
        out = _step(dual, plant, sp, vca, 0.95, ec)
        if out["action"] is None:
            break
        vs.append(float(out["action"][1, 0]))
    e = plant.m_w - plant.m_c
    assert max(vs) > 0.0
    assert abs(e - dual.cfg.exposure_target_mm) <= dual.cfg.exposure_deadband_mm + 1.5
    assert e >= dual.cfg.min_exposed_mm


def test_catheter_gate_blocks_on_vessel_clearance():
    dual, plant, sp, vca, ew, ec = _make_dual(clearance_look=0.2)
    plant.m_c = 10.0
    plant.s_c = 10.0
    out = _step(dual, plant, sp, vca, 0.95, ec)
    assert float(out["action"][1, 0]) == 0.0
    assert out["log"]["cath_gate"]["reason"] == "vessel_clearance_below_required"


def test_catheter_gate_blocks_on_spatial_distance():
    dual, plant, sp, vca, ew, ec = _make_dual()
    plant.m_c = 10.0
    plant.s_c = 10.0
    out = _step(dual, plant, sp, vca, ew, ec, spatial=0.5)
    assert float(out["action"][1, 0]) == 0.0
    assert out["log"]["cath_gate"]["reason"] == "spatial_distance_below_min"


def test_catheter_holds_during_wire_roll_probe():
    dual, plant, sp, vca, ew, ec = _make_dual(eff_w=0.95)
    dual.wire.probe_done = False          # 强制触发一次标定滚转
    plant.m_c = 10.0
    plant.s_c = 10.0
    out = _step(dual, plant, sp, vca, 0.95, ec)
    assert out["log"]["wire_log"]["mode"] == "roll_probe"
    assert float(out["action"][1, 0]) == 0.0


# ---------------------------------------------------------------- 2. 干预流程
def _run_until_stop(dual, plant, sp, vca, ew, ec, n=120, tip_angle=80.0):
    modes = []
    for _ in range(n):
        out = _step(dual, plant, sp, vca, ew, ec, tip_angle=tip_angle)
        modes.append(out["log"]["mode"])
        if out["action"] is None:
            return out, modes
    return None, modes


def test_intervention_stages_and_no_mixed_actions():
    dual, plant, sp, vca, ew, ec = _make_dual()
    n_follow = 0
    out = None
    modes = []
    for _ in range(40):
        out = _step(dual, plant, sp, vca, ew, ec, tip_angle=10.0)
        modes.append(out["log"]["mode"])
        if out["log"]["mode"] == "dual_observe" and n_follow == 0:
            n_follow = len(plant.actions) - 1     # 干预从这条动作开始
        if out["action"] is None:
            break
    assert out is not None and out.get("stop") == "stalled_after_dual_intervention"
    seq = [m for m in modes if m.startswith("dual_")]
    i0 = seq.index("dual_observe")
    assert seq[i0:i0 + 2] == ["dual_observe", "dual_observe"]
    i1 = seq.index("dual_cath_follow")
    assert i1 > i0
    i2 = seq.index("dual_hold", i1)
    assert seq[i2:i2 + 2] == ["dual_hold", "dual_hold"]
    i3 = seq.index("dual_trial", i2)
    assert len([m for m in seq[i3:] if m == "dual_trial"]) == 3
    for a in plant.actions[n_follow:]:
        assert not (abs(a[0, 0]) > 1e-9 and abs(a[1, 0]) > 1e-9), \
            "干预阶段不允许同一动作里同时平移导丝和导管"
    assert all(abs(a[0, 1]) < 1e-12 for a in plant.actions[n_follow:]), \
        "评估前不应出现滚转"


def test_local_roll_only_with_basis_and_budget():
    dual, plant, sp, vca, ew, ec = _make_dual()
    out, modes = _run_until_stop(dual, plant, sp, vca, ew, ec, n=60, tip_angle=80.0)
    seq = [m for m in modes if m.startswith("dual_")]
    assert "dual_roll" in seq, seq
    rolls = [a for a in plant.actions if abs(a[0, 1]) > 1e-12]
    assert len(rolls) == dual.cfg.local_roll_steps
    assert all(abs(a[0, 1]) * 0.132 <= dual.cfg.local_roll_step_rad + 1e-6 for a in rolls)
    assert dual.local_roll_used <= dual.cfg.local_roll_budget_rad + 1e-9
    assert seq.count("dual_trial2") == 3
    assert out.get("stop") == "stalled_after_dual_intervention"


def test_intervention_success_resumes_follow():
    # 高速推进不传递（v>=5 效率低），低速试探可推进 → 试探成功
    dual, plant, sp, vca, ew, ec = _make_dual(eff_w=0.01)
    orig_apply = plant.apply

    def apply_speed_dependent(act, _ew, _ec):
        v = float(np.asarray(act, float)[0, 0])
        eff = 0.01 if abs(v) >= 5.0 else 0.9
        orig_apply(act, eff, _ec)

    plant.apply = apply_speed_dependent
    out = None
    for _ in range(60):
        o = _step(dual, plant, sp, vca, 0.01, ec, tip_angle=80.0)
        plant.apply = apply_speed_dependent
        if o["log"]["mode"] == "dual_settle_after_recovery":
            out = o
            break
    assert out is not None, "试探推进应当成功恢复"
    assert dual.interventions[0]["ok"] is True
    assert dual.stage is None
    # 恢复后下一步回到常规跟进
    o2 = _step(dual, plant, sp, vca, 0.01, ec)
    assert o2["log"]["mode"] in ("dual_follow", "roll_probe")


def test_rotation_accounting_by_stage():
    dual, plant, sp, vca, ew, ec = _make_dual()
    _run_until_stop(dual, plant, sp, vca, ew, ec, n=60, tip_angle=80.0)
    total = sum(dual.cmd_roll_by_stage.values())
    assert abs(total - (dual.cmd_roll_wire + dual.cmd_roll_cath)) < 1e-9
    assert "roll" in dual.cmd_roll_by_stage and dual.cmd_roll_by_stage["roll"] > 0.0
    assert dual.cmd_roll_cath == 0.0


# ---------------------------------------------------------------- 2b. 普通区域滚转预算
def test_normal_roll_budget_limits_over_rotation():
    """普通区域（距分叉很远）也不允许无上限滚转：预算/连续步数/冷却同时生效。"""
    ref = _ref_path()
    tw = PathTracker(ref, window_mm=6.0)
    tw.reset(int(np.argmin(np.abs(ref.s - 27.0))))
    cfg = ControllerConfig()
    cfg.max_recoveries = 0
    wire = RuleController(tw, _polyline([[66.7, 0.0, 0.0], [66.7, 5.0, 0.0]]),
                          _polyline([[66.7, 0.0, 0.0], [66.7, -5.0, 0.0]]),
                          66.7, 300.0, cfg)
    wire.adopt_replay_state([26.7, 26.8, 26.9, 27.0], probe_done=True, roll_sign=1.0)
    s = 27.0
    mat = 27.0
    rolled = []
    seq = []
    for _ in range(20):
        p = np.asarray(ref.points[int(np.argmin(np.abs(ref.s - s)))], float).copy()
        p[1] -= 1.8          # 横向漂移 1.8 mm > 1.6 触发条件
        tan = np.array([1.0, 0.0, 0.0])

        def sp(x, _s=s):
            sb = _s - (300.0 - float(x))
            q = np.asarray(ref.points[int(np.clip(np.searchsorted(
                ref.s, sb), 0, len(ref.points) - 1))], float).copy()
            return (q, np.array([1.0, 0.0, 0.0]), 0, 0.0, 1.0)

        out = wire.step(p, tan, sp, None, {"ok": True}, mat)
        a = np.asarray(out["action"], float).reshape(-1) if out.get("action") is not None else None
        assert a is not None and a.size == 2, out.get("stop")
        seq.append(abs(a[1]) > 1e-9)
        if abs(a[1]) > 1e-9:
            rolled.append(a[1] * wire.cfg.dt)
        s += 0.5
        mat += 0.5
    assert len(rolled) >= 1
    assert len(rolled) <= 3, rolled
    assert abs(sum(abs(r) for r in rolled) - wire.normal_roll_used) < 1e-9
    assert wire.normal_roll_used <= cfg.normal_roll_budget_rad + 1e-9
    run = mx = 0
    for v in seq:
        run = run + 1 if v else 0
        mx = max(mx, run)
    assert mx <= cfg.normal_roll_max_streak, seq
    assert max(abs(r) for r in rolled) <= 0.4 + 1e-9


# ---------------------------------------------------------------- 3. 半径突变边界
def test_radius_jump_boundary_report_consistency():
    # 导丝 300 mm（straight 297.5），导管 280 mm（straight 277.5）→ 导管基端在活动梁内
    wire = DeviceProfile("wire", 300.0, 297.48672587712815, 0.1015, 0.1015,
                         (0.0, 297.48672587712815, 300.0), (2975, 26))
    cath = DeviceProfile("cath", 280.0, 277.5, 0.25, 0.25,
                         (0.0, 277.5, 280.0), (2775, 26))
    xtips = np.array([40.0, 30.0])
    dist = compute_collision_distribution([wire, cath], xtips)
    rep = radius_jump_boundary_report([wire, cath], xtips, dist["x_local"],
                                      dist["instrument"], dist["radius_local"])
    # Python 重建的 radius_local 是“归属器械半径”，不是外包络，这里改用外包络复算
    from vessel_safety_v2 import envelope_radius_global_many
    radii = envelope_radius_global_many(
        [wire, cath], xtips,
        dist["x_global"])
    rep = radius_jump_boundary_report([wire, cath], xtips, dist["x_local"],
                                      dist["instrument"], radii)
    assert len(rep) >= 1
    for r in rep:
        assert r["radius_consistent"], r
        assert r["boundary_inside_pair"], r
    # 最远端（> xtip_c）只有导丝覆盖；导管覆盖区内半径 0.25
    assert abs(float(radii[-1]) - 0.1015) < 1e-12
    assert any(abs(float(x) - 0.25) < 1e-12 for x in radii)


if __name__ == "__main__":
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
