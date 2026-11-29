"""Round 2 最小修复的单元测试（不启动 SOFA 仿真）。

覆盖：
1. 分支连续投影（线段 clamp + 弧长从 J 起算 + 切向/半径同步）；
2. `oriented_from_junction` 反转坐标时半径序列同步反转；
3. 跨器械材料区间分段 + 包络半径逐点计算；
4. Bezier 批量 de Casteljau 与标量实现一致；
5. 连续检查严格预筛（不能只用 h + 常数）与离散球独立失败；
6. 适配器在 reset / animate / 安全函数异常时保持失败锁存；
7. 分叉控制器：代理只定初始方向、实际恶化 → 反向、再次无改善 → 停止滚转、
   累计滚转预算/纯滚转步数不被推进清零、局部最优后改推进。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

_HERE = Path(__file__).resolve().parent
_ENDO = _HERE.parents[2]
_CAND = _ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench", _CAND):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import (ContinuousBranch, Polyline, _arc_lengths,  # noqa: E402
                            _curvature, _tangents, oriented_from_junction)
from vessel_safety_v2 import (VesselSafetyV2, envelope_radius_global,  # noqa: E402
                              envelope_radius_global_many, split_by_instrument)
from collision_radius import DeviceProfile  # noqa: E402
from instrument_kinematics import _split_bezier, _split_bezier_batch  # noqa: E402
from controller import ControllerConfig, RuleController  # noqa: E402


# --------------------------------------------------------------------- 工具
def _polyline(pts, radii=None, name="t"):
    p = np.asarray(pts, float)
    s = _arc_lengths(p)
    return Polyline(name, p, s, _tangents(p), _curvature(p, s),
                    None if radii is None else np.asarray(radii, float))


def _profiles():
    wire = DeviceProfile("micro_guidewire", 300.0, 297.48672587712815,
                         0.1015, 0.1015, (0.0, 297.48672587712815, 300.0), (2975, 26))
    cath = DeviceProfile("micro_catheter", 300.0, 285.0, 0.25, 0.25,
                         (0.0, 285.0, 300.0), (2850, 150))
    return wire, cath


# --------------------------------------------------------------- 1. 连续投影
def test_continuous_projection_segment_not_vertex():
    line = _polyline([[0, 0, 0], [1, 0, 0], [1, 1, 0]], radii=[1.0, 0.5, 0.9])
    cb = ContinuousBranch(line)
    pr = cb.project([0.4, 0.3, 0.0])
    assert abs(pr.arc_mm - 0.4) < 1e-12, pr.arc_mm
    assert abs(pr.lateral_mm - 0.3) < 1e-12
    assert abs(pr.radius_mm - 0.8) < 1e-12  # 1.0 + 0.4*(0.5-1.0)
    pr2 = cb.project([1.2, 0.7, 0.0])
    assert abs(pr2.arc_mm - 1.7) < 1e-12
    assert abs(pr2.lateral_mm - 0.2) < 1e-12
    assert abs(pr2.radius_mm - 0.78) < 1e-12  # 0.5 + 0.7*(0.9-0.5)
    assert np.allclose(pr2.tangent, [0.0, 1.0, 0.0], atol=1e-12)
    # 平均方向（区段弦方向）
    assert np.allclose(cb.mean_tangent(0.0, 2.0),
                       np.array([1.0, 1.0, 0.0]) / math.sqrt(2.0), atol=1e-12)


def test_oriented_from_junction_reverses_radii():
    line = _polyline([[0, 0, 0], [1, 0, 0], [1, 1, 0]], radii=[1.0, 0.5, 0.9])
    rev, attach = oriented_from_junction(line, np.array([1.0, 1.0, 0.0]))
    assert attach == 0.0
    assert np.allclose(rev.points[0], [1.0, 1.0, 0.0])
    # J 端半径必须是原来的 0.9，而不是 1.0
    assert abs(float(rev.radii[0]) - 0.9) < 1e-12
    assert abs(float(rev.radii[-1]) - 1.0) < 1e-12
    assert rev.s[0] == 0.0 and rev.s[-1] > 1.99


# --------------------------------------------------- 2. 跨器械分段 + 包络半径
def test_split_by_instrument_and_envelope():
    wire, cath = _profiles()
    xtips = [10.0, 6.0]               # 全局材料坐标：wire [-290,10], cath [-294,6]
    pieces = split_by_instrument([wire, cath], xtips, -292.0, -288.0)
    assert [p[0] for p in pieces] == [1, 0], pieces
    assert abs(pieces[0][1] + 292.0) < 1e-12 and abs(pieces[0][2] + 290.0) < 1e-12
    assert abs(pieces[1][1] + 290.0) < 1e-12 and abs(pieces[1][2] + 288.0) < 1e-12
    X = np.linspace(-294.0, 8.0, 41)
    many = envelope_radius_global_many([wire, cath], xtips, X)
    one = np.array([envelope_radius_global([wire, cath], xtips, float(x)) for x in X])
    assert np.allclose(many, one, atol=0.0)
    # 只有导丝覆盖的区段包络=0.1015；两器械都覆盖=0.25
    assert abs(float(envelope_radius_global_many([wire, cath], xtips,
                                                 np.array([-289.5]))[0]) - 0.25) < 1e-12
    assert abs(float(envelope_radius_global_many([wire, cath], xtips,
                                                 np.array([-280.0]))[0]) - 0.25) < 1e-12


def test_batch_bezier_matches_scalar():
    rng = np.random.default_rng(0)
    cp = rng.normal(size=(4, 3))
    for lo, hi in ((0.2, 0.6), (0.55, 0.9), (0.0, 0.3)):
        _, right = _split_bezier(cp, lo)
        u = (hi - lo) / max(1.0 - lo, 1e-12)
        want, _ = _split_bezier(right, u)
        left_b, right_b = _split_bezier_batch(cp[None], np.array([lo]))
        got, _ = _split_bezier_batch(right_b, np.array([u]))
        assert np.abs(got[0] - want).max() < 1e-12


# ------------------------------------------------------- 3. 严格预筛 / 球判定
def test_near_wall_mask_is_stricter_than_h_plus_constant():
    sf = VesselSafetyV2.__new__(VesselSafetyV2)
    sf.tol = 0.02
    # 端点间隙 0.10、弦长 0.42（T1 外部复算见过的相邻空间间距）、h=0.02：
    # 旧判据 h+0.02+tol≈0.06 会跳过；严格判据 L+2h+tol≈0.48 必须检查。
    near = sf._near_wall_mask(np.array([0.10]), np.array([0.10]),
                              np.array([0.42]), np.array([0.02]),
                              np.array([0.1015]), np.array([0.1015]),
                              np.array([0.1015]))
    assert bool(near[0]) is True
    # 间隙足够大且弦短：可以安全跳过
    far = sf._near_wall_mask(np.array([0.60]), np.array([0.60]),
                             np.array([0.10]), np.array([0.01]),
                             np.array([0.1015]), np.array([0.1015]),
                             np.array([0.1015]))
    assert bool(far[0]) is False


def _mesh_path():
    from eve_bench.brain_assets import scene_paths
    return scene_paths(verify=True)["collision_mesh"]


def test_sphere_gap_failure_is_independent():
    sf = VesselSafetyV2(_mesh_path(), tol=0.02, edge_band_mm=0.0)
    # 找一个腔内点，再沿内法向反方向移到壁外 0.30 mm
    p_in = np.array([64.0, 95.0, 15.0])
    q, d, cid = sf.query.closest(p_in[None, :])
    n = sf.query.face_normals[int(cid[0])]
    p_out = q[0] - 0.30 * n            # 法向朝腔内，取负号即壁外
    pts = np.stack([p_out, p_out + 0.05 * np.array([0.0, 0.0, 1.0])])
    rad = np.array([0.1015, 0.1015])
    xtips = [50.0]
    m = {"activated": np.array([True, True]),
         "idInstrument": np.array([0, 0]),
         "xPointList": np.array([249.9, 250.0])}
    prof = [_profiles()[0]]
    sf2 = VesselSafetyV2(_mesh_path(), tol=0.02, edge_band_mm=0.0,
                         require_curve_bound=False)
    info = sf2(pts, rad, xtips, m, {"profiles": prof})
    assert info["min_surface_gap"] < -0.02
    assert info["ok"] is False
    assert info.get("sphere_violation") is True
    assert info["reason"] == "sphere_solid_gap_below_tol"


def test_single_active_point_fails_when_inserted():
    sf = VesselSafetyV2(_mesh_path(), tol=0.02, edge_band_mm=0.0,
                        require_curve_bound=False)
    pts = np.array([[57.28, 86.30, 5.91]])
    info = sf(pts, np.array([0.1015]), [0.1],
              {"activated": np.array([True]), "idInstrument": np.array([0]),
               "xPointList": np.array([0.0])}, {"profiles": [_profiles()[0]]})
    assert info["ok"] is False
    assert info["capsule_check"]["reason"] == "capsule_undecidable_single_active_point"


# --------------------------------------------------- 4. 适配器异常必须锁存
def _adapter_stub():
    from sofabeamadapter_v33 import SofaBeamAdapter
    return SofaBeamAdapter(allow_no_safety=True)


def test_adapter_reset_exception_latches():
    sim = _adapter_stub()
    boom = RuntimeError("reset boom")

    def _raise(*a, **k):
        raise boom

    sim._reset_impl = _raise
    try:
        sim.reset(np.zeros(3), np.array([1.0, 0.0, 0.0]), "m", [],
                  coords_high=(1, 1, 1), coords_low=(0, 0, 0))
    except RuntimeError:
        pass
    else:
        raise AssertionError("reset 异常必须抛出")
    assert sim._safety_stopped is True
    assert "reset_exception" in sim._safety_info["reason"]


def test_adapter_animate_exception_latches():
    sim = _adapter_stub()
    wire, _ = _profiles()
    sim._radius_profiles = [wire]
    sim.dt_simulation = 0.003
    sim._safety_stopped = False

    class _Data:
        def __init__(self, v):
            self.value = list(v)
            self._v = np.asarray(v, float)

        def __getitem__(self, i):
            return self._v[i]

        def __setitem__(self, i, v):
            self._v[i] = v

    ctrl = SimpleNamespace(xtip=_Data([0.1]), rotationInstrument=_Data([0.0]))
    sim._instruments_combined = SimpleNamespace(m_ircontroller=ctrl)

    def _raise(*a, **k):
        raise RuntimeError("animate boom")

    sim._sofa = SimpleNamespace(Simulation=SimpleNamespace(animate=_raise))
    try:
        sim.step(np.array([[5.0, 0.0]]), 0.006)
    except RuntimeError:
        pass
    else:
        raise AssertionError("animate 异常必须抛出")
    assert sim._safety_stopped is True
    assert "substep_exception" in sim._safety_info["reason"]


# ------------------------------------------------------- 5. 分叉控制器状态机
class _FakePlant:
    """只用于控制逻辑测试：真实夹角随滚转符号线性响应。"""

    def __init__(self, phi_deg: float, response_deg: float):
        self.phi = float(phi_deg)     # 与目标方向的夹角（度）
        self.response = float(response_deg)

    def tan(self):
        a = math.radians(self.phi)
        return np.array([0.0, math.cos(a), math.sin(a)])

    def apply(self, omega: float):
        if omega != 0.0:
            self.phi += self.response * (1.0 if omega > 0 else -1.0)


def _make_controller(phi_deg, response_deg):
    ref = _polyline([[0, 0, 0], [120.0, 0, 0]])
    target = _polyline([[66.7, 0.0, 0.0], [66.7, 5.0, 0.0]])
    other = _polyline([[66.7, 0.0, 0.0], [66.7, -5.0, 0.0]])

    class _Tracker:
        def __init__(self, line):
            self.line = line
            self.index = 0

        def project(self, p):
            x = float(np.clip(p[0], 0.0, self.line.length))
            lat = float(np.linalg.norm(np.asarray(p, float) - np.array([x, 0.0, 0.0])))
            return {"index": 0, "arc_mm": x, "lateral_mm": lat,
                    "tangent": [1.0, 0.0, 0.0], "curvature_1_per_mm": 0.0}

        def at(self, s):
            return {"index": 0, "arc_mm": s, "tangent": [1.0, 0.0, 0.0],
                    "point": [s, 0.0, 0.0]}

        def project_continuous(self, p):
            out = self.project(p)
            out["continuous"] = True
            return out

    cfg = ControllerConfig()
    c = RuleController(_Tracker(ref), target, other, 66.7, 300.0, cfg)
    # Round 3：滚转只在距 J <= bif_roll_zone_mm 内允许，故把测试点放到 65 mm（dist≈1.7）
    c.adopt_replay_state([64.5, 64.6, 64.7, 64.8, 64.9, 65.0],
                         probe_done=True, roll_sign=1.0)
    plant = _FakePlant(phi_deg, response_deg)

    def sample_prox(x_rest):
        # 近端轴 = +x（两点沿参考路径分开 3 mm）
        return (np.array([62.0 + (float(x_rest) - 292.0), 0.0, 0.0]),
                np.array([1.0, 0.0, 0.0]), 0, 0.0, 1.0)

    return c, plant, sample_prox


def _drive(c, plant, sample_prox, n_steps=40):
    logs = []
    arc = 65.0
    for _ in range(n_steps):
        if c.bif_roll_disabled and c.bif_burst is None and not c.bif_active:
            pass
        # 尖端横向偏移给出代理初始方向（-y）
        tip_pos = np.array([arc, -0.15, -0.15])
        out = c.step(tip_pos, plant.tan(), sample_prox, None, clearance={"min_surface_gap": 0.1})
        logs.append(out["log"])
        plant.apply(float(out["action"][0, 1]))
        arc += 0.0 if abs(float(out["action"][0, 0])) < 1e-9 else 0.25
    return logs


def test_controller_rolls_then_advances_at_local_optimum():
    c, plant, sp = _make_controller(phi_deg=120.0, response_deg=-9.0)
    logs = _drive(c, plant, sp, n_steps=40)
    modes = [lg["mode"] for lg in logs]
    assert "bif_roll" in modes
    assert c.bif_roll_abs <= c.cfg.bif_roll_budget_rad + 1e-9
    assert c.bif_roll_abs > 0.0
    # 每 burst 之后必须有推进步（用推进验证响应）
    assert "bif_advance" in modes or "entry_advance" in modes
    assert c.bif_burst is None or c.bif_burst["n"] <= c.cfg.bif_burst_max
    # 达到局部最优后不再滚转
    assert plant.phi < c.cfg.bif_stop_roll_deg
    last = logs[-1]
    assert last["bif_decision"] in ("advance_local_optimum", "advance_after_burst",
                                    "advance_no_budget", "advance_unsteered")
    assert c.bif_events, "必须记录 burst 评估"
    for ev in c.bif_events:
        assert ev["burst_rolls"] <= c.cfg.bif_burst_max
        assert abs(ev["burst_rolled_rad"]) <= c.cfg.bif_roll_budget_rad + 1e-9


def test_controller_reverses_when_real_angle_worsens():
    c, plant, sp = _make_controller(phi_deg=60.0, response_deg=+9.0)
    logs = _drive(c, plant, sp, n_steps=25)
    acts = [ev["action"] for ev in c.bif_events]
    assert "reverse_after_worsen" in acts, acts
    assert c.bif_flipped is True
    # 反向之后实际夹角必须开始下降
    assert plant.phi < 60.0 + 9.0 * 0.5


def test_controller_disables_roll_after_repeated_no_improvement():
    c, plant, sp = _make_controller(phi_deg=90.0, response_deg=0.0)
    logs = _drive(c, plant, sp, n_steps=60)
    acts = [ev["action"] for ev in c.bif_events]
    assert "stop_roll" in acts, acts
    assert c.bif_roll_disabled is True
    assert c.bif_roll_abs <= c.cfg.bif_roll_budget_rad + 1e-9
    assert c.bif_pure_roll_total <= c.cfg.bif_pure_roll_max
    # 推进不得清零累计量
    assert c.bif_advance_steps > 0
    assert c.bif_pure_roll_total > 0
    assert logs[-1]["mode"] in ("bif_follow", "bif_advance")


def test_controller_roll_budget_is_hard_cap():
    c, plant, sp = _make_controller(phi_deg=179.0, response_deg=-1.0)
    logs = _drive(c, plant, sp, n_steps=80)
    assert c.bif_roll_abs <= c.cfg.bif_roll_budget_rad + 1e-9
    for ev in c.bif_events:
        assert abs(ev["roll_abs_total_rad"]) <= c.cfg.bif_roll_budget_rad + 1e-9
    assert c.bif_roll_disabled or (
        c.cfg.bif_roll_budget_rad - c.bif_roll_abs) < c.cfg.bif_roll_step_rad


if __name__ == "__main__":
    import inspect
    import tempfile
    import traceback

    fns = [(n, f) for n, f in sorted(globals().items())
           if n.startswith("test_") and callable(f)]
    passed = failed = 0
    for name, fn in fns:
        try:
            if "tmp_path" in inspect.signature(fn).parameters:
                with tempfile.TemporaryDirectory() as d:
                    fn(Path(d))
            else:
                fn()
            print(f"PASS {name}")
            passed += 1
        except Exception:
            print(f"FAIL {name}")
            traceback.print_exc()
            failed += 1
    print(f"\n{passed} passed, {failed} failed, {len(fns)} total")
    raise SystemExit(0 if failed == 0 else 1)
