"""本轮最小修复的离线单元测试（不依赖 SOFA 运行时）。

覆盖：
1. 尖端重建（真实材料坐标 + Bezier）在导丝领先后仍给出有限、物理一致的尖端；
2. 尖端 rest 坐标越界 / 数据缺失显式失败；
3. 连续实体（弦细分）检查能发现“球都合格、球间梁穿壁”的情况；
4. 空活动点：零插入合法、带插入却无活动点失败；
5. 非活动球全量审计，不可检查即失败；
6. 内外状态不可判定显式失败；
7. 失败锁存后的 reset 只有新检查通过才解锁；
8. 不存在虚拟尖端引导接口。

运行：python -m pytest tests/test_minimal_fixes.py -q
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

_HERE = Path(__file__).resolve().parent
_CAND = _HERE.parent / "candidate_env"
sys.path.insert(0, str(_CAND))

from instrument_kinematics import InstrumentKinematics, InterpTable  # noqa: E402
from vessel_safety_v2 import VesselSafetyV2, read_obj, polydata  # noqa: E402


# ------------------------------------------------------------------ 工具
def _cube_mesh(path: Path, size: float = 1.0, inward: bool = True):
    L = size
    V = np.array([[0, 0, 0], [L, 0, 0], [L, L, 0], [0, L, 0],
                  [0, 0, L], [L, 0, L], [L, L, L], [0, L, L]], float)
    F_out = np.array([
        [0, 2, 1], [0, 3, 2],
        [4, 5, 6], [4, 6, 7],
        [0, 1, 5], [0, 5, 4],
        [3, 6, 2], [3, 7, 6],
        [0, 4, 7], [0, 7, 3],
        [1, 2, 6], [1, 6, 5],
    ], int)
    F = F_out[:, ::-1] if inward else F_out
    with open(path, "w", encoding="utf-8") as fh:
        for v in V:
            fh.write(f"v {v[0]:.12f} {v[1]:.12f} {v[2]:.12f}\n")
        for f in F:
            fh.write(f"f {f[0]+1} {f[1]+1} {f[2]+1}\n")
    return V, F


class _Profile:
    def __init__(self, name="wire", length=300.0, straight=300.0, radius=0.1015,
                 radius_extremity=0.1015):
        self.name = name
        self.length = length
        self.straight_length = straight
        self.radius = radius
        self.radius_extremity = radius_extremity


def _single_beam_table(name="wire", rest_length=300.0, x0=299.9, x1=300.0, edge=0,
                       d0=None, d1=None):
    d0 = np.array([[0, 0, 0, 0, 0, 0, 1.0]]) if d0 is None else d0
    d1 = np.array([[0, 0, 0, 0, 0, 0, 1.0]]) if d1 is None else d1
    return InterpTable(name, rest_length, np.array([[x0, x1]]),
                       np.array([edge], dtype=np.int64),
                       np.array([x1 - x0]), d0, d1)


class _Node:
    def __init__(self, tables):
        self._tables = tables

    def __getattr__(self, name):
        key = name.replace("Interpol_", "")
        if key in self._tables:
            return self._tables[key]
        raise AttributeError(name)


class _FakeData:
    def __init__(self, value=None, string=""):
        self.value = value
        self._string = string

    def getValueString(self):
        return self._string


class _FakeInterp:
    def __init__(self, table: InterpTable):
        self._t = table
        self.curvAbsList = _FakeData(table.curv_abs)
        self.edgeList = _FakeData(table.edge_list)
        self.lengthList = _FakeData(table.length_list)
        self.DOF0TransformNode0 = _FakeData(
            string=" ".join(f"{x:.17g}" for x in table.d0.reshape(-1)))
        self.DOF1TransformNode1 = _FakeData(
            string=" ".join(f"{x:.17g}" for x in table.d1.reshape(-1)))


# ------------------------------------------------------------------ 1/2 尖端
def test_tip_reconstruction_is_finite_when_wire_leads():
    """导管尖端落在两个碰撞点之间时，仍由 BeamInterpolation 给出有限尖端。"""
    t_wire = _single_beam_table("wire", 300.0, 299.9, 300.0, edge=1)
    t_cath = _single_beam_table("cath", 300.0, 299.8, 300.0, edge=0)
    node = _Node({"wire": _FakeInterp(t_wire), "cath": _FakeInterp(t_cath)})
    kin = InstrumentKinematics(node, [_Profile("wire"), _Profile("cath", radius=0.25)])
    kin.refresh(force_strings=True)
    # DOF 链：远端 tip 在 x=100，近端在 0；导管尖端应位于链中间
    dofs = np.zeros((3, 7))
    dofs[:, :3] = [[0, 0, 0], [0, 0, 50.0], [0, 0, 100.0]]
    dofs[:, 6] = 1.0
    tips = kin.tip_states([100.0, 50.0], dofs)
    assert len(tips) == 2
    for t in tips:
        assert np.all(np.isfinite(t["tip_pos_mm"])), t
        assert np.all(np.isfinite(t["tip_tangent"])), t
    assert abs(tips[0]["tip_pos_mm"][2] - 100.0) < 1e-6
    assert abs(tips[1]["tip_pos_mm"][2] - 50.0) < 1e-6
    assert abs(tips[0]["material_protrusion_vs_1_mm"] - 50.0) < 1e-9
    assert abs(tips[0]["tip_spatial_distance_mm"] - 50.0) < 1e-9


def test_zero_insertion_device_tip_is_defined_at_entry():
    """零插入器械（无共享梁）必须给出明确定义的尖端，而不是 NaN/失败。"""
    empty = InterpTable("cath", 300.0, np.zeros((0, 2)), np.zeros(0, dtype=np.int64),
                        np.zeros(0), np.zeros((0, 7)), np.zeros((0, 7)))
    kin = InstrumentKinematics(_Node({"cath": _FakeInterp(empty)}),
                               [_Profile("cath", radius=0.25)])
    kin.refresh(force_strings=True)
    kin.set_insertion([57.28, 86.3, 5.91], [-0.33, 0.41, 0.85])
    dofs = np.zeros((2, 7))
    dofs[:, 6] = 1.0
    tips = kin.tip_states([0.0], dofs)
    assert tips[0]["zero_insertion"] is True
    assert tips[0]["tip_definition"] == "insertion_point"
    assert np.allclose(tips[0]["tip_pos_mm"], [57.28, 86.3, 5.91])
    try:
        kin.tip(0, 5.0, dofs)
    except RuntimeError as exc:
        assert "插值梁列表为空" in str(exc)
    else:
        raise AssertionError("有插入但无梁必须失败")


def test_tip_out_of_range_and_missing_data_fail():
    table = _single_beam_table()
    kin = InstrumentKinematics(_Node({"wire": _FakeInterp(table)}), [_Profile("wire")])
    kin.refresh(force_strings=True)
    dofs = np.zeros((2, 7))
    dofs[:, 6] = 1.0
    try:
        kin.tip(0, 300.5, dofs)
    except RuntimeError as exc:
        assert "超出" in str(exc)
    else:
        raise AssertionError("越界 xtip 必须失败")
    bad = _Node({})
    try:
        InstrumentKinematics(bad, [_Profile("wire")])
    except RuntimeError:
        pass
    else:
        raise AssertionError("缺少插值对象必须失败")


def test_quat_identity_transform_matches_expected_bezier():
    table = _single_beam_table(x0=299.0, x1=300.0, edge=0)
    kin = InstrumentKinematics(_Node({"wire": _FakeInterp(table)}), [_Profile("wire")])
    kin.refresh(force_strings=True)
    dofs = np.array([[0, 0, 0, 0, 0, 0, 1.0], [1, 0, 0, 0, 0, 0, 1.0]])
    pos, tan, beam, bary, L = kin.sample(0, 300.0, dofs)
    assert abs(L - 1.0) < 1e-12
    assert abs(bary - 1.0) < 1e-12
    assert np.allclose(pos, [1, 0, 0], atol=1e-12)
    assert np.allclose(tan, [1, 0, 0], atol=1e-12)


# ------------------------------------------------------------------ 3 连续实体
class _FakeQuery:
    """用 z 作为有符号距离，几何上等价于 z=0 平面（z>0 为腔内）。"""

    def __init__(self, dip=None):
        self.dip = dip

    def signed_clearance(self, P, band=0.05):
        P = np.atleast_2d(np.asarray(P, float))
        sd = P[:, 2].copy()
        if self.dip is not None:
            lo, hi, amp = self.dip
            m = (P[:, 0] > lo) & (P[:, 0] < hi)
            sd[m] -= amp
        return sd, np.zeros(len(P), dtype=bool), {"n_ambiguous": 0}

    def signed_clearance_simple(self, P):
        return self.signed_clearance(P)[0]


class _FakeKin:
    """弦偏差 0、曲线按给定端点直线采样（仅用于机制测试）。"""

    def __init__(self, p0, p1):
        self.p0 = np.asarray(p0, float)
        self.p1 = np.asarray(p1, float)

    def chord_deviation_bound(self, *a, **k):
        return 0.0

    def curve_samples(self, dev, xa, xb, dofs, n):
        fracs = np.arange(1, n) / float(n)
        ms = xa + fracs * (xb - xa)
        pos = self.p0[None, :] + fracs[:, None] * (self.p1 - self.p0)[None, :]
        return pos, ms


def _safety_with_fake(tmp_path, fake):
    mesh = tmp_path / "cube.obj"
    _cube_mesh(mesh)
    s = VesselSafetyV2(mesh, tol=0.02, require_curve_bound=False)
    s.query = fake
    return s


def test_capsule_detects_penetration_between_spheres(tmp_path):
    fake = _FakeQuery(dip=(0.02, 0.08, 0.12))  # 中间下陷（端点球仍合格）-> 球间梁穿壁
    s = _safety_with_fake(tmp_path, fake)
    prof = [_Profile()]
    p0 = [0.0, 0.0, 0.12]
    p1 = [0.10, 0.0, 0.12]
    kin = _FakeKin(p0, p1)
    coll = np.array([p0, p1])
    radii = np.array([0.1015, 0.1015])
    mapping = {
        "activated": np.array([True, True]),
        "xPointList": np.array([300.0, 299.9]),
        "idInstrument": np.array([0, 0]),
    }
    info = s(coll, radii, np.array([0.2]), mapping,
             {"profiles": prof, "kinematics": kin, "dofs": np.zeros((2, 7))})
    assert not info["ok"], info
    # Round 5：连续保守界不足时先做局部认证；真实穿透必须仍然失败（原因可能带 after_refinement）
    assert info["reason"] in ("continuous_solid_gap_below_tol",
                              "continuous_solid_gap_below_tol_after_refinement")
    assert info["capsule_check"]["min_gap"] < -0.02
    if info.get("continuous_refinement") is not None:
        assert info["continuous_refinement"]["all_passed"] is False


def test_capsule_accepts_clear_geometry(tmp_path):
    fake = _FakeQuery()
    s = _safety_with_fake(tmp_path, fake)
    prof = [_Profile()]
    p0 = [0.0, 0.0, 0.20]
    p1 = [0.10, 0.0, 0.20]
    kin = _FakeKin(p0, p1)
    coll = np.array([p0, p1])
    radii = np.array([0.1015, 0.1015])
    mapping = {
        "activated": np.array([True, True]),
        "xPointList": np.array([300.0, 299.9]),
        "idInstrument": np.array([0, 0]),
    }
    info = s(coll, radii, np.array([0.2]), mapping,
             {"profiles": prof, "kinematics": kin, "dofs": np.zeros((2, 7))})
    assert info["ok"], info
    assert info["capsule_check"]["status"] == "ok"


# ------------------------------------------------------------------ 4 空活动点
def test_zero_insertion_is_explicit_legitimate_state(tmp_path):
    mesh = tmp_path / "cube.obj"
    _cube_mesh(mesh)
    s = VesselSafetyV2(mesh, tol=0.02, require_curve_bound=False)
    prof = [_Profile()]
    coll = np.array([[0.5, 0.5, 0.5], [0.5, 0.5, 0.5]])
    radii = np.array([0.1015, 0.1015])
    mapping = {
        "activated": np.array([False, False]),
        "xPointList": np.array([0.0, 0.0]),
        "idInstrument": np.array([0, 0]),
    }
    info = s(coll, radii, np.array([0.0]), mapping, {"profiles": prof})
    assert info["ok"], info
    assert info["reason"] == "legitimate_zero_insertion"

    # 基端在壁外 -> 必须失败
    coll_out = np.array([[0.5, 0.5, 1.5], [0.5, 0.5, 1.5]])
    info2 = s(coll_out, radii, np.array([0.0]), mapping, {"profiles": prof})
    assert not info2["ok"]
    assert info2["reason"] == "zero_insertion_base_outside_wall"


def test_no_active_points_with_insertion_fails(tmp_path):
    mesh = tmp_path / "cube.obj"
    _cube_mesh(mesh)
    s = VesselSafetyV2(mesh, tol=0.02, require_curve_bound=False)
    prof = [_Profile()]
    coll = np.array([[0.5, 0.5, 0.5]])
    radii = np.array([0.1015])
    mapping = {
        "activated": np.array([False]),
        "xPointList": np.array([0.0]),
        "idInstrument": np.array([0]),
    }
    info = s(coll, radii, np.array([5.0]), mapping, {"profiles": prof})
    assert not info["ok"]
    assert info["reason"] == "no_active_points_with_insertion"


# ------------------------------------------------------------------ 5 非活动球
def test_inactive_audit_does_not_default_pass(tmp_path):
    mesh = tmp_path / "cube.obj"
    _cube_mesh(mesh)
    s = VesselSafetyV2(mesh, tol=0.02, require_curve_bound=False, max_inactive_unique=4)
    prof = [_Profile()]
    mapping = {
        "activated": np.array([True, False, False]),
        "xPointList": np.array([300.0, 0.0, 0.0]),
        "idInstrument": np.array([0, 0, 0]),
    }
    # 非活动球贴在壁面外 -> 违反
    coll = np.array([[0.5, 0.5, 0.5], [0.5, 0.5, 1.2], [0.5, 0.5, 1.2]])
    radii = np.array([0.1015, 0.25, 0.25])
    info = s(coll, radii, np.array([0.2]), mapping, {"profiles": prof})
    assert not info["ok"], info
    assert info["reason"] == "inactive_spheres_contact_wall"

    # 唯一位置超过上限 -> 无法检查 -> 失败，不允许默认通过
    coll_many = np.array([[0.5, 0.5, 0.5],
                          [0.2, 0.2, 0.8], [0.3, 0.2, 0.8], [0.4, 0.2, 0.8],
                          [0.5, 0.2, 0.8], [0.6, 0.2, 0.8]])
    mapping5 = {
        "activated": np.array([True, False, False, False, False, False]),
        "xPointList": np.array([300.0, 0, 0, 0, 0, 0]),
        "idInstrument": np.zeros(6, dtype=int),
    }
    radii5 = np.full(6, 0.05)
    info2 = s(coll_many, radii5, np.array([0.2]), mapping5, {"profiles": prof})
    assert not info2["ok"]
    assert "inactive_audit_undecidable" in info2.get("inactive_reason", ""), info2


# ------------------------------------------------------------------ 6 不可判定
def test_concave_crease_sign_conflict_is_undecidable(tmp_path):
    mesh = tmp_path / "crease.obj"
    V = np.array([[0, 0, 0], [0, 1, 0], [1, 0, -1], [-1, 0, -1]], float)
    F = np.array([[0, 1, 2], [0, 1, 3]], int)
    with open(mesh, "w", encoding="utf-8") as fh:
        for v in V:
            fh.write(f"v {v[0]} {v[1]} {v[2]}\n")
        for f in F:
            fh.write(f"f {f[0]+1} {f[1]+1} {f[2]+1}\n")
    s = VesselSafetyV2(mesh, tol=0.02, require_curve_bound=False)
    # p 在凹槽内：对一面为正、对另一面为负
    p = np.array([0.1, 0.5, -0.5])
    amb, ok = s.query._face_sign_conflict(p, 0, 0.5, 0.05)
    assert ok
    assert amb, "凹棱两侧法向符号冲突必须判为不可判定"


# ------------------------------------------------------------------ 7 reset 解锁
def _bare_adapter():
    from sofabeamadapter_v33 import SofaBeamAdapter
    a = object.__new__(SofaBeamAdapter)
    a.loose = SimpleNamespace()
    a._instruments_combined = object()
    a._safety_stopped = True
    a._safety_info = {"ok": False}
    a._safety_failure = {"old": True}
    a._safety_trace = [{"ok": False}]
    a._substep_index = 7
    a._prev_substep_snapshot = {"x": 1}
    a._initial_safety_info = None
    a._record_substeps = True
    a._kinematics = None
    a._last_tip_states = []
    a._last_tip_error = None
    a.timing = {}
    a.dt_simulation = 0.003
    a.logger = __import__("logging").getLogger("test")
    a.root = SimpleNamespace(dt=0.003)
    a._sofa = SimpleNamespace(Simulation=SimpleNamespace(animate=lambda root, dt: None))
    return a


def test_reset_unlocks_only_after_passing_initial_check():
    a = _bare_adapter()
    calls = {"dist": 0}

    def fake_dist():
        calls["dist"] += 1

    def after_ok():
        a._safety_trace.append({"ok": True, "substep": 0})

    a._compute_python_distribution = fake_dist
    a._after_substep = after_ok
    a._update_properties = lambda: None
    a._prime_mapping_and_initial_check()
    assert calls["dist"] == 1
    assert a._safety_stopped is False
    assert a._initial_safety_info == {"ok": True, "substep": 0}


def test_reset_failure_keeps_latched_in_real_logic():
    """用真实 _after_substep 的锁存路径验证：检查失败 -> 抛异常 + 锁存。"""
    a = _bare_adapter()
    a._compute_python_distribution = lambda: None
    a._update_properties = lambda: None

    def after_fail():
        a._latch({"ok": False, "reason": "forced"})

    a._after_substep = after_fail
    try:
        type(a)._prime_mapping_and_initial_check(a)
    except RuntimeError as exc:
        assert "保持安全锁存" in str(exc)
    else:
        raise AssertionError("初始检查失败必须抛异常")
    assert a._safety_stopped is True


# ------------------------------------------------------------------ 8 虚拟引导
def test_no_virtual_tip_guidance_interface():
    import inspect
    import sofabeamadapter_v33 as mod
    src = inspect.getsource(mod)
    assert "def set_tip_guide" not in src
    assert "def _apply_tip_guide" not in src
    from sofabeamadapter_v33 import SofaBeamAdapter
    assert not hasattr(SofaBeamAdapter, "set_tip_guide")


def test_chord_deviation_bound_uses_subcurve_not_full_beam():
    """弦偏差上界必须用子曲线控制点；整根梁控制点会严重高估（曾导致误报）。"""
    from instrument_kinematics import _sub_bezier, _bezier_point
    cp = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0],
                   [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]])
    t0, t1 = 0.9, 1.0
    sub = _sub_bezier(cp, t0, t1)
    a = _bezier_point(cp, t0)
    b = _bezier_point(cp, t1)
    ab = b - a
    L = np.linalg.norm(ab)

    def dist_to_chord(p):
        t = np.clip(np.dot(p - a, ab) / (L * L), 0, 1)
        return np.linalg.norm(p - (a + t * ab))

    h_sub = max(dist_to_chord(sub[1]), dist_to_chord(sub[2]))
    h_full = max(dist_to_chord(cp[1]), dist_to_chord(cp[2]))
    # 子曲线的真实最大偏差（密采样）
    ts = np.linspace(t0, t1, 101)
    h_true = max(dist_to_chord(_bezier_point(cp, t)) for t in ts)
    assert h_sub >= h_true - 1e-9, (h_sub, h_true)
    assert h_sub < 0.02, h_sub
    assert h_full > 0.3, h_full
    assert h_sub < 0.02 * h_full, (h_sub, h_full)

    # 直线梁：子曲线偏差应为 0
    cp_line = np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0], [3, 0, 0]], float)
    sub_line = _sub_bezier(cp_line, 0.2, 0.4)
    p0 = _bezier_point(cp_line, 0.2)
    p1 = _bezier_point(cp_line, 0.4)
    for p in (sub_line[1], sub_line[2]):
        assert np.linalg.norm(np.cross(p - p0, p1 - p0)) < 1e-9


# ------------------------------------------------------------------ 9 控制器
def _straight_line(name, n=1001, step=0.1, direction=(0, 0, 1), origin=(0, 0, 0)):
    from reference_path import Polyline, _arc_lengths, _tangents, _curvature
    p = np.asarray(origin, float)[None, :] + np.arange(n)[:, None] * step * np.asarray(direction, float)[None, :]
    s = _arc_lengths(p)
    return Polyline(name, p, s, _tangents(p), _curvature(p, s))


def test_controller_roll_probe_and_sign():
    from reference_path import PathTracker
    from controller import ControllerConfig, RuleController
    line = _straight_line("ref")
    tracker = PathTracker(line, window_mm=6.0)
    tracker.reset(0)
    target = _straight_line("target", n=101, origin=(0, 0, 66.0), direction=(1, 0, 0))
    other = _straight_line("other", n=101, origin=(0, 0, 66.0), direction=(0, 1, 0))
    ctrl = RuleController(tracker, target, other, s_junction=66.0,
                          wire_rest_length=300.0, cfg=ControllerConfig())
    axis = np.array([0.0, 0.0, 1.0])
    bend0 = np.array([1.0, 0.0, 0.0])

    def sample_prox(x):
        return np.array([1.0, 0.0, x]), axis, 0, 0.0, 0.2

    # 先沿路径推进（满足局部窗口连续性），到 8.5 mm 触发滚转标定
    prev = 0.0
    for z in (1.0, 2.5, 4.0, 5.5, 7.0):
        ctrl.step(np.array([0.0, 0.0, z]), axis, sample_prox, prev)
        prev = z
    out = ctrl.step(np.array([0.0, 0.0, 8.5]), axis, sample_prox, 7.0)
    assert out["log"]["mode"] == "roll_probe"
    assert abs(out["action"][0, 1] - 2.0) < 1e-12
    assert abs(out["action"][0, 0]) < 1e-12
    # 标定后：bend 旋转 +0.4 rad -> roll_sign=+1
    ang = 0.4
    bend1 = np.array([math.cos(ang), math.sin(ang), 0.0])
    def sample_prox1(x):
        return np.array([bend1[0], bend1[1], x]), axis, 0, 0.0, 0.2
    out2 = ctrl.step(np.array([0.0, 0.0, 9.0]), axis, sample_prox1, 8.5)
    assert ctrl.probe_done
    assert ctrl.roll_sign == 1.0
    assert out2["action"][0, 0] > 0  # 之后正常推进


def test_controller_stall_then_retry_then_stop():
    from reference_path import PathTracker
    from controller import ControllerConfig, RuleController
    line = _straight_line("ref")
    tracker = PathTracker(line, window_mm=6.0)
    tracker.reset(0)
    target = _straight_line("target", n=101, origin=(0, 0, 66.0), direction=(1, 0, 0))
    other = _straight_line("other", n=101, origin=(0, 0, 66.0), direction=(0, 1, 0))
    cfg = ControllerConfig()
    cfg.stall_window = 2
    ctrl = RuleController(tracker, target, other, 66.0, 300.0, cfg)
    ctrl.probe_done = True
    axis = np.array([0.0, 0.0, 1.0])
    bend = np.array([1.0, 0.0, 0.0])

    def sample_prox(x):
        return np.array([1.0, 0.0, x]), axis, 0, 0.0, 0.2

    p = np.array([0.0, 0.0, 5.0])
    out = ctrl.step(p, axis, sample_prox, 5.0)      # 第 1 个推进步
    assert "stop" not in out
    out = ctrl.step(p, axis, sample_prox, 5.0)      # 第 2 个推进步
    assert "stop" not in out
    out = ctrl.step(p, axis, sample_prox, 5.0)      # 第 3 个推进步：2 步窗口无进展 -> 受阻
    assert out["log"]["recovery_stage"] == "retract"
    assert out["action"][0, 0] < 0                   # 立即有限回撤（零滚转）
    assert abs(out["action"][0, 1]) < 1e-12
    out = ctrl.step(p, axis, sample_prox, 5.0)      # 回撤第 2 步
    assert out["log"]["mode"] == "recovery_retract"
    out = ctrl.step(p, axis, sample_prox, 5.0)      # 纯观察（零输入）
    assert out["log"]["mode"] == "recovery_observe"
    assert abs(out["action"][0, 0]) < 1e-12 and abs(out["action"][0, 1]) < 1e-12
    out = ctrl.step(p, axis, sample_prox, 5.0)      # 观察第 2 步
    assert out["log"]["mode"] == "recovery_observe"
    for _ in range(3):                               # 试探推进 3 步（无滚转）
        out = ctrl.step(p, axis, sample_prox, 5.0)
        assert out["log"]["mode"] == "recovery_trial"
        assert abs(out["action"][0, 1]) < 1e-12
    out = ctrl.step(p, axis, sample_prox, 5.0)      # 评估：无增益 -> 停止（不产生物理步）
    assert out.get("stop") == "stalled_after_recovery"
    assert out["action"] is None
    stopped = True
    assert stopped

# ------------------------------------------------------------------ runner
if __name__ == "__main__":
    import inspect
    import tempfile
    import traceback

    fns = [(n, f) for n, f in sorted(globals().items())
           if n.startswith("test_") and callable(f)]
    passed = failed = 0
    for name, fn in fns:
        tmp = None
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

