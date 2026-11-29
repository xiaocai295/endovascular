"""Round 5 局部连续安全界认证 + 阶段结束状态口径的离线单元测试（不启动 SOFA）。

覆盖：
1. 认证下界必须≤真实最小间隙（保守），且随容差变严而收紧；
2. 真实穿透（真实间隙 −0.067 mm）必须判失败，不能靠密集采样放行；
3. 按器械覆盖边界/半径边界分段，owner=min(cover)，半径取外包络；
4. 无器械覆盖区间必须判失败（不可判定 → 锁存）；
5. 干预阶段结束状态只能取该阶段最后一条动作真实执行后的状态。
"""
from __future__ import annotations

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

from vessel_safety_v2 import SurfaceQuery, VesselSafetyV2, _bezier_eval  # noqa: E402
from collision_radius import DeviceProfile  # noqa: E402


def _cylinder_mesh(R=0.5, L=10.0, N=256):
    V = []
    for i in range(N):
        th = 2 * np.pi * i / N
        V.append([0.0, R * np.cos(th), R * np.sin(th)])
    for i in range(N):
        th = 2 * np.pi * i / N
        V.append([L, R * np.cos(th), R * np.sin(th)])
    F = []
    for i in range(N):
        j = (i + 1) % N
        F.append([i, j, N + j])
        F.append([i, N + j, N + i])
    V = np.asarray(V, float)
    F = np.asarray(F, int)
    a, b, c = V[F[0]]
    n = np.cross(b - a, c - a)
    rad = np.array([0.0, V[F[0][0]][1], V[F[0][0]][2]])
    if float(np.dot(n, rad)) > 0:
        F = F[:, ::-1]
    return V, F


def _safety():
    V, F = _cylinder_mesh()
    q = SurfaceQuery(V, F, "cyl")

    class _S(VesselSafetyV2):
        def __init__(self, query):
            self.query = query
            self.tol = 0.02
            self.step_mm = 0.04
            self.edge_band_mm = 0.0
            self.max_capsule_samples = 4000
            self.require_curve_bound = True
            self.chunk = 4096

    return _S(q), q


class _FakeKin:
    """单梁直线（y=0.3），用于验证分段/归属/半径，不验证曲率。"""

    def __init__(self, cp):
        self.cp = np.asarray(cp, float)
        tbl = SimpleNamespace(n_beams=1, curv_abs=np.array([[0.0, 10.0]]))
        self.tables = [tbl, tbl]

    def _beam_for(self, dev, x):
        return 0, float(np.clip(float(x) / 10.0, 0.0, 1.0)), self.tables[dev]

    def control_points(self, dev, x, dofs):
        return self.cp.copy(), 10.0, 0


def test_certified_bound_is_conservative_and_tightens():
    s, q = _safety()
    cp = np.array([[4, 0.30, 0], [4.5, 0.45, 0], [5.5, -0.45, 0],
                   [6, 0.30, 0]], float)
    ts = np.linspace(0, 1, 8001)
    P = _bezier_eval(cp, ts)
    sd, amb, _ = q.signed_clearance(P, 0.0)
    assert not amb.any()
    true_gap = float((sd - 0.20).min())          # ≈ -0.01724（在容差内但为负）
    assert -0.02 < true_gap < -0.01
    loose = s._certify_bezier(cp, 0.20, 0, 12, 12,
                              {"n_points": 0, "max_points": 400000}, 0.02)
    tight = s._certify_bezier(cp, 0.20, 0, 12, 12,
                              {"n_points": 0, "max_points": 400000}, 0.001)
    # -0.02 容差：真实采样 -0.0172 在容差内，递归认证到 bound>=-0.02 后通过
    assert loose["status"] == "pass"
    assert loose["outcome"] == "certified_safe"
    assert loose["bound_mm"] <= true_gap + 1e-9
    assert loose["bound_mm"] >= -0.02
    # 更严的 0.001：真实采样 -0.0172 < -0.001 → 立即确认违规（不是精度不足）
    assert tight["status"] == "fail"
    assert tight["outcome"] == "confirmed_violation"
    assert abs(tight["gap_min_sampled_mm"] - true_gap) < 5e-4
    assert tight["bound_mm"] < -0.02
    assert loose["bound_mm"] > tight["bound_mm"] + 1e-3


def test_refinement_rejects_real_penetration():
    s, q = _safety()
    cp = np.array([[4, 0.30, 0], [4.5, 0.45, 0], [5.5, -0.45, 0],
                   [6, 0.30, 0]], float)
    ts = np.linspace(0, 1, 8001)
    P = _bezier_eval(cp, ts)
    sd, _, _ = q.signed_clearance(P, 0.0)
    assert float((sd - 0.25).min()) < -0.02        # 真实穿透
    rec = s._certify_bezier(cp, 0.25, 0, 8, 12,
                            {"n_points": 0, "max_points": 200000}, 0.02)
    assert rec["status"] == "fail"
    assert rec["bound_mm"] < -0.02


def _profiles():
    wire = DeviceProfile("wire", 10.0, 9.0, 0.10, 0.10,
                         (0.0, 9.0, 10.0), (90, 10))
    cath = DeviceProfile("cath", 6.0, 5.5, 0.25, 0.25,
                         (0.0, 5.5, 6.0), (55, 5))
    return [wire, cath]


def test_refinement_partitions_coverage_boundary():
    s, q = _safety()
    kin = _FakeKin([[0, 0.20, 0], [3.33, 0.20, 0], [6.67, 0.20, 0],
                    [10.0, 0.20, 0]])
    dofs = np.zeros((2, 7))
    # xtips=[8,5]：导丝覆盖 [-2,8]，导管覆盖 [-1,5]；区间 [4.5,5.5] 跨越导管远端
    res = s.local_continuous_refine(_profiles(), [8.0, 5.0], dofs, kin,
                                    4.5, 5.5, 0.02)
    assert res["passed"], res
    assert res["n_pieces"] == 2
    p0, p1 = res["pieces"]
    assert p0["cover_instruments"] == [0, 1] and p0["owner_instrument"] == 0
    assert abs(p0["radius_env_mm"] - 0.25) < 1e-12
    assert p1["cover_instruments"] == [0] and p1["owner_instrument"] == 0
    assert abs(p1["radius_env_mm"] - 0.10) < 1e-12
    assert abs(p0["global_rest_mm"][1] - 5.0) < 1e-12
    assert p0["bound_mm"] <= p0["gap_min_sampled_mm"] + 1e-9


def test_refinement_uses_envelope_radius_to_reject():
    # 导管覆盖段半径 0.25：同一条 y=0.30 曲线到 R=0.5 壁的间隙 0.20-0.25 < 0
    s, q = _safety()
    kin = _FakeKin([[0, 0.30, 0], [3.33, 0.30, 0], [6.67, 0.30, 0],
                    [10.0, 0.30, 0]])
    dofs = np.zeros((2, 7))
    res = s.local_continuous_refine(_profiles(), [8.0, 5.0], dofs, kin,
                                    4.5, 5.5, 0.02)
    # 真实间隙 = 0.2 - 0.25 = -0.05，必须失败（不能因为导线段合格而放行）
    assert not res["passed"]
    assert res["bound_mm"] < -0.02


def test_refinement_fails_without_instrument_cover():
    s, q = _safety()
    kin = _FakeKin([[0, 0.30, 0], [3.33, 0.30, 0], [6.67, 0.30, 0],
                    [10.0, 0.30, 0]])
    res = s.local_continuous_refine(_profiles(), [8.0, 5.0], np.zeros((2, 7)),
                                    kin, 8.2, 8.4, 0.02)
    assert not res["passed"]
    assert res["pieces"][0]["status"] == "fail"


def test_refinement_handles_endpoint_on_beam_boundary():
    """区间端点恰好落在梁边界时，不能误判为“跨梁”而失败。"""
    s, q = _safety()
    cp0 = np.array([[0, 0.20, 0], [1.33, 0.20, 0], [2.67, 0.20, 0],
                    [4.0, 0.20, 0]], float)
    cp1 = np.array([[4, 0.20, 0], [6, 0.20, 0], [8, 0.20, 0],
                    [10.0, 0.20, 0]], float)

    class _K:
        def __init__(self):
            tbl = SimpleNamespace(n_beams=2,
                                  curv_abs=np.array([[0.0, 4.0], [4.0, 10.0]]))
            self.tables = [tbl, tbl]

        def _beam_for(self, dev, x):
            i = int(np.searchsorted(self.tables[dev].curv_abs[:, 1], float(x),
                                    side="left"))
            i = min(i, 1)
            return i, 0.0, self.tables[dev]

        def control_points(self, dev, x, dofs):
            i, _, _ = self._beam_for(dev, x)
            return (cp0 if i == 0 else cp1).copy(), 4.0, i

    # 导管尖端 xtip=4 恰好是导丝梁边界；区间 [3.5,4.5] 跨该边界
    res = s.local_continuous_refine(_profiles(), [8.0, 4.0], np.zeros((2, 7)),
                                    _K(), 3.5, 4.5, 0.02)
    assert res["passed"], res
    assert res["n_pieces"] == 2
    assert abs(res["pieces"][0]["radius_env_mm"] - 0.25) < 1e-12
    assert abs(res["pieces"][1]["radius_env_mm"] - 0.10) < 1e-12
    assert res["pieces"][1]["beam_id"] == 1
    assert res["pieces"][1]["status"] == "pass"


# ------------------------------------------------ 阶段结束状态口径（动作执行后）
def test_stage_end_states_are_post_action():
    import test_round4_dual as T
    dual, plant, sp, vca, ew, ec = T._make_dual()
    logs = []
    modes = []
    for _ in range(40):
        out = T._step(dual, plant, sp, vca, ew, ec, tip_angle=10.0)
        logs.append(out["log"])
        modes.append(out["log"]["mode"])
        if out["action"] is None:
            break
    iv = dual.interventions[0]
    # 第一个 cath_follow 调用时测到的 s_w = 观察阶段最后一条动作执行后的状态
    i_cath = modes.index("dual_cath_follow")
    assert abs(iv["after_observe"]["s_w"] - logs[i_cath]["s_wire_mm"]) < 1e-12
    i_trial = modes.index("dual_trial")
    assert abs(iv["after_hold"]["s_w"] - logs[i_trial]["s_wire_mm"]) < 1e-12
    # after_cath_follow 只能是 cath_follow 最后一条动作之后的状态
    obs = [i for i, m in enumerate(modes) if m == "dual_cath_follow"]
    if "dual_hold" in modes:
        i_hold = modes.index("dual_hold")
        assert abs(iv["after_cath_follow"]["s_w"] - logs[i_hold]["s_wire_mm"]) < 1e-12
        assert i_hold == obs[-1] + 1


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
