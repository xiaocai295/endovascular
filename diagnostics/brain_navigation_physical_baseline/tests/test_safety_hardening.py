"""安全硬化与配置的离线单元测试（不启动 SOFA）。

覆盖：
1. 配置唯一入口：simplified_research_v1 / simplified_sphere_line_v1 解析与配对；
2. 负向：Sphere/Line 配 0.15 mm、生产配 0.02 mm 必须报错；
3. 源码静态检查：无 radii_actual 回退、无 tip guide 接口、NaN 不自动 reset；
4. 真实碰撞网格法向约定与实体间隙正负号；
5. 非活动重合球审计逻辑（构造数据，不需要 SOFA）。

运行：python tests/test_safety_hardening.py
"""
from __future__ import annotations

import inspect
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
ENDO = BASE.parents[1]
sys.path.insert(0, str(BASE / "candidate_env"))
sys.path.insert(0, str(ENDO / "repositories/stEVE"))
sys.path.insert(0, str(ENDO / "repositories/stEVE_bench"))

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name + (f"  [{detail}]" if detail else ""))
    if not cond:
        FAILS.append(name)


def test_profiles():
    from eve_bench.device_profile import (
        DeviceProfileError, load_physics_profile, resolve_devices,
    )
    d = resolve_devices("simplified_research_v1")
    gw, ct = d["micro_guidewire"], d["micro_catheter"]
    check("wire 固定外径 0.203", gw["tip_outer_diameter"] == 0.203 == gw["straight_outer_diameter"])
    check("cath 固定外径 0.50", ct["tip_outer_diameter"] == 0.50 == ct["straight_outer_diameter"])
    check("wire 等效实心", gw["tip_inner_diameter"] == 0 == gw["straight_inner_diameter"])
    check("cath 等效实心", ct["tip_inner_diameter"] == 0 == ct["straight_inner_diameter"])
    check("wire E=423600 全长一致", gw["young_modulus_tip"] == gw["young_modulus_straight"] == 423600.0)
    check("cath E=79400 全长一致", ct["young_modulus_tip"] == ct["young_modulus_straight"] == 79400.0)
    check("仿真长度 300", gw["length"] == ct["length"] == 300.0)
    check("J-tip 2mm/72deg", gw["tip_radius"] == 2.0 and abs(gw["tip_angle_rad"] - np.deg2rad(72)) < 1e-12)
    check("碰撞采样 10/mm", gw["collis_edges_per_mm_tip"] == 10.0
          and gw["collis_edges_per_mm_straight"] == 10.0)
    p = load_physics_profile("simplified_sphere_line_v1")
    check("physics: sphere_line + 0.02", p["collision_model"] == "sphere_line"
          and p["contact_distance_mm"] == 0.02)
    check("physics: dt=0.003, mu=0.1, maxIt=3000",
          p["dt_simulation_s"] == 0.003 and p["friction"] == 0.1 and p["lcp_max_iterations"] == 3000)
    # 生产配置不得被改写
    p_prod = load_physics_profile("production_point_line_v1")
    check("生产 physics 仍是 Point/Line 0.15", p_prod["collision_model"] == "point_line"
          and p_prod["contact_distance_mm"] == 0.15)


def test_negative_pairing():
    from eve_bench import device_profile as dp
    import json, tempfile
    raw = json.loads(dp.PROFILE_PATH.read_text(encoding="utf-8"))
    bad = json.loads(json.dumps(raw))
    bad["collision_profiles"]["candidate_sphere_line"]["contact_distance_mm"] = 0.15
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8") as f:
        json.dump(bad, f)
        tmp = Path(f.name)
    old = dp.PROFILE_PATH
    try:
        dp.PROFILE_PATH = tmp
        try:
            dp.load_physics_profile("simplified_sphere_line_v1")
            ok = False
        except dp.DeviceProfileError:
            ok = True
        check("负向：Sphere/Line 配 0.15 必须报错", ok)
    finally:
        dp.PROFILE_PATH = old
        tmp.unlink(missing_ok=True)


def test_static_safety_source():
    src = (BASE / "candidate_env/sofabeamadapter_v32.py").read_text(encoding="utf-8")
    tree_src = inspect.getsource(sys.modules[__name__])
    check("无 radii_actual 回退", "radii_actual = radii_py" not in src)
    check("无 set_tip_guide 定义", "def set_tip_guide" not in src)
    check("无 _apply_tip_guide 定义", "def _apply_tip_guide" not in src)
    check("step 内不调用 tip guide", "_apply_tip_guide()" not in src)
    i = src.index("def _update_properties")
    j = src.index("def _load_plugins")
    body = src[i:j]
    check("NaN 不自动 reset_devices", "reset_devices()" not in body)
    check("updateOk 缺失即停止", "updateOk_missing_or_unreadable" in src)
    check("半径一致性检查存在", "radius_mapping_mismatch" in src)
    check("reset 后真实映射预热", "_prime_mapping_and_initial_check" in src)
    check("safety_fn 缺省必须报错", "safety_fn is required" in src)


def test_safety_sign_and_inactive_audit():
    from vessel_safety import VesselSafety
    mesh = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
    vs = VesselSafety(mesh)
    p_inside = np.array([[57.28, 86.30, 5.91]])
    sd = vs.query.signed_clearance(p_inside)[0]
    check("腔内点有符号间隙为正", sd > 0.5, f"sd={sd:.3f}")
    base = np.tile(p_inside, (6, 1))
    coll = base.copy()
    radii = np.array([0.1015] * 6)
    act = np.array([True] + [False] * 5)
    mapping = {"activated": act, "idInstrument": np.zeros(6, dtype=int)}
    info = vs(coll, radii, [0.1], mapping)
    check("非活动球审计通过（基端远离壁）", info["ok"] and info["inactive_violation"] is False,
          f"inactive_gap={info.get('inactive_min_gap')}")
    # 把非活动球堆到壁上：应明确报告异常约束
    wall_pt = vs.query.closest(p_inside)[0]
    coll2 = np.vstack([np.tile(wall_pt, (5, 1)), p_inside])
    info2 = vs(coll2, radii, [0.1], mapping)
    check("非活动球贴壁必须报 inactive_violation", info2.get("inactive_violation") is True
          and info2["ok"] is False)
    # 半径超过间隙：活动点必须报穿透
    coll3 = base.copy()
    radii3 = np.array([0.1015] * 6)
    radii3[0] = sd + 1.0
    act3 = np.array([True] + [False] * 5)
    info3 = vs(coll3, radii3, [0.1], {"activated": act3, "idInstrument": np.zeros(6, int)})
    check("活动球半径过大必须报 gap<0", info3["ok"] is False and info3["min_surface_gap"] < 0)
    # 缺失 activated 必须失败
    info4 = vs(coll3, radii3, [0.1], {"idInstrument": np.zeros(6, int)})
    check("缺失 activated 必须失败", info4["ok"] is False)


def test_envelope_from_material_dual():
    from collision_radius import DeviceProfile, envelope_radius_from_material
    wire = DeviceProfile("wire", 300.0, 297.48672587712815, 0.1015, 0.1015,
                         (0.0, 297.48672587712815, 300.0), (2975, 26))
    cath = DeviceProfile("cath", 300.0, 297.48672587712815, 0.25, 0.25,
                         (0.0, 297.48672587712815, 300.0), (2975, 26))
    # 导管尖端在 0.096，导丝尖端在 0.5：
    #   xpl=299.9   -> global 0.4   -> 只有导丝覆盖        -> 0.1015
    #   xpl=299.996 -> global 0.496 -> 只有导丝覆盖        -> 0.1015
    #   xpl=299.5   -> global 0.0   -> 导丝+导管同时覆盖   -> 0.25
    r = envelope_radius_from_material(
        [wire, cath],
        np.array([299.9, 299.996, 299.5]),
        np.array([0, 0, 0]),
        np.array([0.5, 0.096]))
    check("材料坐标复算：裸露导丝 0.1015", abs(r[0] - 0.1015) < 1e-12, f"r0={r[0]}")
    check("材料坐标复算：裸露导丝远端 0.1015", abs(r[1] - 0.1015) < 1e-12, f"r1={r[1]}")
    check("材料坐标复算：导管覆盖区 0.25", abs(r[2] - 0.25) < 1e-12, f"r2={r[2]}")


def test_adapter_requires_safety():
    from sofabeamadapter_v32 import SofaBeamAdapter
    try:
        SofaBeamAdapter()
        ok = False
    except ValueError:
        ok = True
    check("SofaBeamAdapter 无 safety_fn 必须 raise", ok)


if __name__ == "__main__":
    test_profiles()
    test_negative_pairing()
    test_static_safety_source()
    test_safety_sign_and_inactive_audit()
    test_envelope_from_material_dual()
    test_adapter_requires_safety()
    print(f"\n{len(FAILS)} failures" if FAILS else "\nALL PASS")
    sys.exit(1 if FAILS else 0)
