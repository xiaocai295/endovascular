"""器械与物理参数的唯一配置入口。

规则：
- 所有器械几何、等效力学、自然形状、数值离散参数只允许从
  `config/device_profile.json` 读取；
- 生产 profile 与候选碰撞 profile 严格配对，禁止把 0.15 mm 的接触距离
  用到 Sphere/Line 候选上（或反之）；
- 任何缺字段、单位错误或配对冲突都直接 raise，不静默回退。
"""
from __future__ import annotations

import copy
import json
import math
import os
from pathlib import Path
from typing import Any, Dict, Optional

ENDO_ROOT = Path(__file__).resolve().parents[3]
PROFILE_PATH = ENDO_ROOT / "config/device_profile.json"

DEVICE_PROFILE_DEFAULT = "mirage_marathon_v1"
PHYSICS_PROFILE_DEFAULT = "production_point_line_v1"

_REQUIRED_DEVICE_SECTIONS = ("manufacturer_nominal", "simulation_geometry",
                             "equivalent_mechanics", "numerical")

# 碰撞模型与接触距离的唯一合法配对（mm）
_ALLOWED_CONTACT_DISTANCE = {
    "point_line": 0.15,
    "sphere_line": 0.02,
}

# 生产只允许历史 Point/Line；候选必须显式指定，且状态不得是 production
_PRODUCTION_PHYSICS = "production_point_line_v1"
# 允许使用 Sphere/Line 候选碰撞的非生产 physics profile（必须配对 candidate 状态）
_CANDIDATE_PHYSICS = ("candidate_sphere_line_v1", "simplified_sphere_line_v1")


class DeviceProfileError(ValueError):
    pass


def _load_raw() -> Dict[str, Any]:
    if not PROFILE_PATH.exists():
        raise DeviceProfileError(f"器械配置不存在: {PROFILE_PATH}")
    with open(PROFILE_PATH, encoding="utf-8") as f:
        d = json.load(f)
    if d.get("schema_version") != "device_profile_v1":
        raise DeviceProfileError(f"device_profile schema 不匹配: {d.get('schema_version')!r}")
    return d


def _require(d: Dict[str, Any], key: str, where: str) -> Any:
    if key not in d:
        raise DeviceProfileError(f"{where} 缺少字段 {key!r}")
    return d[key]


# 允许出现的字段（描述性字段显式列出；未知字段直接拒绝）
_ALLOWED_DEVICE_SECTIONS = {
    "manufacturer_nominal": {
        "tip_outer_diameter_mm", "straight_outer_diameter_mm",
        "usable_length_mm", "coil_length_mm", "coating_length_mm",
        "tip_inner_diameter_mm", "straight_inner_diameter_mm", "source",
    },
    "simulation_geometry": {
        "length_mm", "tip_radius_mm", "tip_angle_deg", "tip_length_mm",
        "straight_tip_length_mm", "shape", "status", "note",
    },
    "equivalent_mechanics": {
        "young_modulus_tip_kpa", "young_modulus_straight_kpa",
        "poisson_ratio", "mass_density_tip_kg_mm3",
        "mass_density_straight_kg_mm3", "status", "basis",
    },
    "numerical": {
        "collis_edges_per_mm_tip", "collis_edges_per_mm_straight",
        "beams_per_mm_tip", "beams_per_mm_straight",
        "velocity_limit_translation_mm_s",
        "velocity_limit_rotation_rad_s",
    },
}
_ALLOWED_DEVICE_KEYS = {"model"} | set(_REQUIRED_DEVICE_SECTIONS)
_ALLOWED_PROFILE_KEYS = {"status", "note", "devices", "variants"}
_ALLOWED_PHYSICS_KEYS = {
    "collision_profile", "dt_simulation_s", "friction",
    "image_frequency_hz", "image_rot_zx_deg", "lcp_build",
    "lcp_max_iterations", "note", "status", "vessel_both_side",
}
_ALLOWED_COLLISION_KEYS = {
    "model", "contact_distance_mm", "alarm_distance_mm", "status", "note",
    "sphere_radius_source",
}


def _check_keys(d: Dict[str, Any], allowed, where: str) -> None:
    unknown = sorted(set(d) - set(allowed))
    if unknown:
        raise DeviceProfileError(f"{where} 含未知字段: {unknown}")


def _number(value, where: str, *, positive: bool = False,
            nonnegative: bool = False, max_value: Optional[float] = None,
            lt: Optional[float] = None) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise DeviceProfileError(f"{where} 必须是数值，实际 {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise DeviceProfileError(f"{where} 必须是有限数值，实际 {value!r}")
    if positive and out <= 0:
        raise DeviceProfileError(f"{where} 必须为正，实际 {out}")
    if nonnegative and out < 0:
        raise DeviceProfileError(f"{where} 不得为负，实际 {out}")
    if max_value is not None and out > max_value:
        raise DeviceProfileError(f"{where} 必须 <= {max_value}，实际 {out}")
    if lt is not None and out >= lt:
        raise DeviceProfileError(f"{where} 必须 < {lt}，实际 {out}")
    return out


def _boolean(value, where: str) -> bool:
    if not isinstance(value, bool):
        raise DeviceProfileError(f"{where} 必须是布尔值，实际 {value!r}")
    return value


def _integer(value, where: str, *, positive: bool = False) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise DeviceProfileError(f"{where} 必须是整数，实际 {value!r}")
    if positive and value <= 0:
        raise DeviceProfileError(f"{where} 必须为正整数，实际 {value}")
    return int(value)


def _deep_merge(dst: Dict[str, Any], src: Dict[str, Any]) -> None:
    for k, v in src.items():
        if isinstance(v, dict) and isinstance(dst.get(k), dict):
            _deep_merge(dst[k], v)
        else:
            dst[k] = copy.deepcopy(v)


def _validate_override_keys(dst: Dict[str, Any], ov: Dict[str, Any],
                            where: str) -> None:
    """变体 override 的每个 key 都必须已存在于基础 profile（递归检查）。

    防止拼写错误的新字段被静默写入，从而让"配置看起来生效、实际无人消费"。
    """
    for k, v in ov.items():
        if k not in dst:
            raise DeviceProfileError(f"变体覆盖了不存在的字段 {where}.{k}")
        base = dst[k]
        if isinstance(v, dict) != isinstance(base, dict):
            raise DeviceProfileError(
                f"变体字段类型不匹配（dict 与 scalar 不得互换） {where}.{k}: "
                f"{type(base).__name__} -> {type(v).__name__}")
        if isinstance(v, dict):
            _validate_override_keys(base, v, f"{where}.{k}")
            continue
        if isinstance(base, bool) or isinstance(v, bool):
            if not (isinstance(base, bool) and isinstance(v, bool)):
                raise DeviceProfileError(f"变体字段类型不匹配 {where}.{k}")
            continue
        if isinstance(base, (int, float)):
            if not isinstance(v, (int, float)):
                raise DeviceProfileError(
                    f"变体字段必须是数值 {where}.{k}，实际 {v!r}")
            if not math.isfinite(float(v)):
                raise DeviceProfileError(
                    f"变体字段必须是有限数值 {where}.{k}，实际 {v!r}")
            continue
        if isinstance(base, str) and not isinstance(v, str):
            raise DeviceProfileError(f"变体字段必须是字符串 {where}.{k}")
        if isinstance(base, list) and not isinstance(v, list):
            raise DeviceProfileError(f"变体字段必须是列表 {where}.{k}")


def _apply_variant(prof: Dict[str, Any], name: str, variant: str) -> Dict[str, Any]:
    """把 profile.variants[variant] 的 overrides 合并进深拷贝后的 profile。

    变体只允许覆盖已存在的 profile 字段（新增字段直接报错），避免变体
    悄悄引入历史 profile 中不存在的语义。
    """
    variants = prof.get("variants") or {}
    if variant not in variants:
        raise DeviceProfileError(
            f"device profile {name!r} 没有变体 {variant!r}; 可用: {sorted(variants)}")
    overrides = (variants[variant].get("overrides") or {})
    for dev_name, dev_ov in overrides.items():
        if dev_name not in (prof.get("devices") or {}):
            raise DeviceProfileError(
                f"变体 {name}.{variant} 覆盖了不存在的器械 {dev_name!r}")
        dev = prof["devices"][dev_name]
        for sec, sec_ov in dev_ov.items():
            if sec not in dev:
                raise DeviceProfileError(
                    f"变体 {name}.{variant} 覆盖了不存在的字段 {dev_name}.{sec}")
            if not isinstance(sec_ov, dict):
                raise DeviceProfileError(
                    f"变体 {name}.{variant}.{dev_name}.{sec} 必须是对象")
            _validate_override_keys(dev[sec], sec_ov,
                                    f"{name}.{variant}.{dev_name}.{sec}")
            _deep_merge(dev[sec], sec_ov)
        sim = dev["simulation_geometry"]
        # 半径/角度被覆盖而 tip_length 未显式给出时，按弧长公式重算，
        # 禁止沿用旧半径对应的 stale tip_length。
        if (("tip_radius_mm" in (dev_ov.get("simulation_geometry") or {})
             or "tip_angle_deg" in (dev_ov.get("simulation_geometry") or {}))
                and "tip_length_mm" not in (dev_ov.get("simulation_geometry") or {})):
            sim["tip_length_mm"] = (
                float(sim["tip_radius_mm"]) * float(sim["tip_angle_deg"])
                * 3.141592653589793 / 180.0)
    prof["_variant"] = variant
    prof["_variant_note"] = str(variants[variant].get("note", ""))
    return prof


def load_device_profile(name: str = DEVICE_PROFILE_DEFAULT,
                        variant: Optional[str] = None) -> Dict[str, Any]:
    raw = _load_raw()
    profiles = _require(raw, "profiles", "device_profile")
    if name not in profiles:
        raise DeviceProfileError(f"未知 device profile {name!r}; 可用: {sorted(profiles)}")
    prof = copy.deepcopy(profiles[name])
    if variant is not None:
        prof = _apply_variant(prof, name, variant)
    _check_keys(prof, _ALLOWED_PROFILE_KEYS | {"_variant", "_variant_note"},
                f"profile {name}")
    devices = _require(prof, "devices", f"profile {name}")
    if not isinstance(devices, dict) or not devices:
        raise DeviceProfileError(f"profile {name}.devices 必须是非空对象")
    for dev_name, dev in devices.items():
        where = f"{name}.{dev_name}"
        if not isinstance(dev, dict):
            raise DeviceProfileError(f"{where} 必须是对象")
        _check_keys(dev, _ALLOWED_DEVICE_KEYS, where)
        for sec in _REQUIRED_DEVICE_SECTIONS:
            _require(dev, sec, where)
            if not isinstance(dev[sec], dict):
                raise DeviceProfileError(f"{where}.{sec} 必须是对象")
            _check_keys(dev[sec], _ALLOWED_DEVICE_SECTIONS[sec],
                        f"{where}.{sec}")
        nom = dev["manufacturer_nominal"]
        num = dev["numerical"]
        sim = dev["simulation_geometry"]
        mech = dev["equivalent_mechanics"]
        tip_d = _number(_require(nom, "tip_outer_diameter_mm",
                                 f"{dev_name}.manufacturer_nominal"),
                        f"{where}.tip_outer_diameter_mm", positive=True)
        str_d = _number(_require(nom, "straight_outer_diameter_mm",
                                 f"{dev_name}.manufacturer_nominal"),
                        f"{where}.straight_outer_diameter_mm", positive=True)
        if tip_d > str_d:
            raise DeviceProfileError(
                f"{dev_name}: 外径不合法 tip={tip_d} straight={str_d}")
        for inner_key, outer in (("tip_inner_diameter_mm", tip_d),
                                 ("straight_inner_diameter_mm", str_d)):
            if inner_key in nom:
                inner = _number(nom[inner_key], f"{where}.{inner_key}",
                                nonnegative=True)
                if inner >= outer:
                    raise DeviceProfileError(
                        f"{where}.{inner_key}={inner} 必须小于外径 {outer}")
        if "usable_length_mm" in nom:
            _number(nom["usable_length_mm"], f"{where}.usable_length_mm",
                    positive=True)
        length = _number(sim["length_mm"], f"{where}.length_mm", positive=True)
        tip_r = _number(sim["tip_radius_mm"], f"{where}.tip_radius_mm",
                        positive=True)
        tip_a = _number(sim["tip_angle_deg"], f"{where}.tip_angle_deg",
                        positive=True, max_value=180.0)
        shape = sim.get("shape")
        if shape not in ("jshaped", "straight"):
            raise DeviceProfileError(f"{where}.shape 非法: {shape!r}")
        tip_len = _number(
            sim.get("tip_length_mm",
                    tip_r * tip_a * 3.141592653589793 / 180.0),
            f"{where}.tip_length_mm", positive=True)
        if not tip_len < length:
            raise DeviceProfileError(
                f"{dev_name}: tip_length 不合法 ({tip_len} >= {length})")
        if "straight_tip_length_mm" in sim:
            stl = _number(sim["straight_tip_length_mm"],
                          f"{where}.straight_tip_length_mm", positive=True)
            if stl > length:
                raise DeviceProfileError(
                    f"{where}.straight_tip_length_mm={stl} 超过长度 {length}")
        _number(mech["young_modulus_tip_kpa"],
                f"{where}.young_modulus_tip_kpa", positive=True)
        _number(mech["young_modulus_straight_kpa"],
                f"{where}.young_modulus_straight_kpa", positive=True)
        _number(mech["poisson_ratio"], f"{where}.poisson_ratio",
                nonnegative=True, lt=0.5)
        for dk in ("mass_density_tip_kg_mm3", "mass_density_straight_kg_mm3"):
            _number(mech[dk], f"{where}.{dk}", positive=True)
        for nk in ("collis_edges_per_mm_tip", "collis_edges_per_mm_straight",
                   "beams_per_mm_tip", "beams_per_mm_straight",
                   "velocity_limit_translation_mm_s",
                   "velocity_limit_rotation_rad_s"):
            _number(num[nk], f"{where}.{nk}", positive=True)
    return prof


def load_physics_profile(name: str = PHYSICS_PROFILE_DEFAULT) -> Dict[str, Any]:
    # 研究纪律（Round 2）：旧 Point/Line 生产模型只保留给历史回归，
    # 新研究任务禁止默认加载。确需回归必须显式设置环境变量 opt-in。
    if name == _PRODUCTION_PHYSICS and os.environ.get(
            "EVE_ALLOW_LEGACY_POINT_LINE", "0") != "1":
        raise DeviceProfileError(
            "旧 Point/Line 生产模型 production_point_line_v1 已被禁止用于新研究任务。\n"
            "  研究基线请使用 physics_profile='simplified_sphere_line_v1'\n"
            "  （candidate_env 入口：diagnostics/brain_first_bifurcation_navigation/candidate_env）。\n"
            "  仅历史回归可显式设置 EVE_ALLOW_LEGACY_POINT_LINE=1。"
        )
    raw = _load_raw()
    profiles = _require(raw, "physics_profiles", "device_profile")
    if name not in profiles:
        raise DeviceProfileError(f"未知 physics profile {name!r}; 可用: {sorted(profiles)}")
    prof = profiles[name]
    if not isinstance(prof, dict):
        raise DeviceProfileError(f"physics profile {name} 必须是对象")
    _check_keys(prof, _ALLOWED_PHYSICS_KEYS, f"physics {name}")
    coll_name = _require(prof, "collision_profile", f"physics {name}")
    collisions = _require(raw, "collision_profiles", "device_profile")
    if coll_name not in collisions:
        raise DeviceProfileError(f"physics {name} 引用了未知 collision profile {coll_name!r}")
    coll = collisions[coll_name]
    if not isinstance(coll, dict):
        raise DeviceProfileError(f"collision {coll_name} 必须是对象")
    _check_keys(coll, _ALLOWED_COLLISION_KEYS, f"collision {coll_name}")
    model = coll.get("model")
    if model not in _ALLOWED_CONTACT_DISTANCE:
        raise DeviceProfileError(f"collision {coll_name} 的 model={model!r} 不在允许集合")
    cd = _number(coll["contact_distance_mm"],
                 f"collision {coll_name}.contact_distance_mm", nonnegative=True)
    if abs(cd - _ALLOWED_CONTACT_DISTANCE[model]) > 1e-12:
        raise DeviceProfileError(
            f"collision {coll_name}: model={model} 必须配 contactDistance="
            f"{_ALLOWED_CONTACT_DISTANCE[model]} mm，实际 {cd} mm"
        )
    alarm = _number(coll["alarm_distance_mm"],
                    f"collision {coll_name}.alarm_distance_mm", nonnegative=True)
    if alarm < cd:
        raise DeviceProfileError(
            f"collision {coll_name}: alarmDistance {alarm} < contactDistance {cd}")
    if name == _PRODUCTION_PHYSICS and coll["status"] != "regression_only":
        raise DeviceProfileError("生产 physics profile 必须使用 historical_point_line(regression_only)")
    if name in _CANDIDATE_PHYSICS and coll["status"] != "candidate_not_in_production":
        raise DeviceProfileError("候选 physics profile 必须使用 candidate_sphere_line(candidate_not_in_production)")
    for key in ("dt_simulation_s", "lcp_max_iterations", "friction", "image_frequency_hz"):
        _require(prof, key, f"physics {name}")
    dt = _number(prof["dt_simulation_s"], f"physics {name}.dt_simulation_s",
                 positive=True)
    _number(prof["friction"], f"physics {name}.friction", nonnegative=True)
    _integer(prof["lcp_max_iterations"],
             f"physics {name}.lcp_max_iterations", positive=True)
    _number(prof["image_frequency_hz"], f"physics {name}.image_frequency_hz",
            positive=True)
    if "lcp_build" in prof:
        _boolean(prof["lcp_build"], f"physics {name}.lcp_build")
    if "vessel_both_side" in prof:
        _boolean(prof["vessel_both_side"],
                 f"physics {name}.vessel_both_side")
    if "image_rot_zx_deg" in prof:
        rot = prof["image_rot_zx_deg"]
        if not isinstance(rot, list) or len(rot) != 2:
            raise DeviceProfileError(
                f"physics {name}.image_rot_zx_deg 必须是长度 2 的列表")
        for i, v in enumerate(rot):
            _number(v, f"physics {name}.image_rot_zx_deg[{i}]")
    return {
        **prof,
        "name": name,
        "dt_simulation_s": dt,
        "contact_distance_mm": cd,
        "alarm_distance_mm": alarm,
        "collision_model": model,
        "collision_status": coll["status"],
    }


def resolve_devices(device_profile: str = DEVICE_PROFILE_DEFAULT,
                    variant: Optional[str] = None) -> Dict[str, Dict[str, Any]]:
    """返回扁平化的两台器械参数（env 直接消费）。"""
    prof = load_device_profile(device_profile, variant)
    out = {}
    for name, dev in prof["devices"].items():
        nom, sim, mech, num = (dev["manufacturer_nominal"], dev["simulation_geometry"],
                               dev["equivalent_mechanics"], dev["numerical"])
        tip_angle_rad = float(sim["tip_angle_deg"]) * 3.141592653589793 / 180.0
        tip_length = float(sim.get("tip_length_mm", float(sim["tip_radius_mm"]) * tip_angle_rad))
        out[name] = {
            "model": dev["model"],
            "shape": sim["shape"],
            "length": float(sim["length_mm"]),
            "tip_length": tip_length,
            "tip_radius": float(sim["tip_radius_mm"]),
            "tip_angle_rad": tip_angle_rad,
            "straight_tip_length": float(sim.get("straight_tip_length_mm", tip_length)),
            "tip_outer_diameter": float(nom["tip_outer_diameter_mm"]),
            "straight_outer_diameter": float(nom["straight_outer_diameter_mm"]),
            "tip_inner_diameter": float(nom.get("tip_inner_diameter_mm", 0.0)),
            "straight_inner_diameter": float(nom.get("straight_inner_diameter_mm", 0.0)),
            "young_modulus_tip": float(mech["young_modulus_tip_kpa"]),
            "young_modulus_straight": float(mech["young_modulus_straight_kpa"]),
            "poisson_ratio": float(mech["poisson_ratio"]),
            "mass_density_tip": float(mech["mass_density_tip_kg_mm3"]),
            "mass_density_straight": float(mech["mass_density_straight_kg_mm3"]),
            "collis_edges_per_mm_tip": float(num["collis_edges_per_mm_tip"]),
            "collis_edges_per_mm_straight": float(num["collis_edges_per_mm_straight"]),
            "beams_per_mm_tip": float(num["beams_per_mm_tip"]),
            "beams_per_mm_straight": float(num["beams_per_mm_straight"]),
            "velocity_limit": (float(num["velocity_limit_translation_mm_s"]),
                               float(num["velocity_limit_rotation_rad_s"])),
            "status": {
                "nominal": "manufacturer",
                "simulation_geometry": sim.get("status", "unknown"),
                "equivalent_mechanics": mech.get("status", "unknown"),
            },
        }
    return out


def profile_summary() -> Dict[str, Any]:
    """供日志/manifest 记录当前解析到的唯一配置。"""
    raw = _load_raw()
    return {
        "path": str(PROFILE_PATH),
        "sha256": __import__("hashlib").sha256(PROFILE_PATH.read_bytes()).hexdigest(),
        "device_profiles": sorted(raw["profiles"]),
        "device_variants": {k: sorted((v.get("variants") or {}))
                            for k, v in raw["profiles"].items()
                            if v.get("variants")},
        "collision_profiles": sorted(raw["collision_profiles"]),
        "physics_profiles": sorted(raw["physics_profiles"]),
    }


def device_profile_meta(device_profile: str = DEVICE_PROFILE_DEFAULT,
                        variant: Optional[str] = None) -> Dict[str, Any]:
    """记录实际解析到的 device profile / 变体及其状态（不参与物理构造）。"""
    raw = _load_raw()
    if device_profile not in raw["profiles"]:
        raise DeviceProfileError(f"未知 device profile {device_profile!r}")
    base = raw["profiles"][device_profile]
    variants = base.get("variants") or {}
    if variant is not None and variant not in variants:
        raise DeviceProfileError(
            f"device profile {device_profile!r} 没有变体 {variant!r}")
    return {
        "name": device_profile,
        "variant": variant,
        "status": (variants[variant].get("status") if variant else base.get("status")),
        "base_status": base.get("status"),
        "variant_note": (variants[variant].get("note") if variant else None),
        "profile_path": str(PROFILE_PATH),
        "profile_sha256": __import__("hashlib").sha256(
            PROFILE_PATH.read_bytes()).hexdigest(),
    }


def validate_pairing(device_profile: str = DEVICE_PROFILE_DEFAULT,
                     physics_profile: str = PHYSICS_PROFILE_DEFAULT,
                     variant: Optional[str] = None):
    """强制 device profile 与 collision model 的相容性，返回 (phy, devices)。

    规则（球包络连续性）：sphere_line 模型下，同一器械相邻碰撞球必须重叠，
    否则器械包络出现周期性空洞、可整体穿过血管壁。
    重叠条件为  spacing = 1 / collis_edges_per_mm  <  2 * 该段外半径，
    即  collis_edges_per_mm * outer_diameter > 1。

    该检查专门拦截 mirage_marathon_v1（2 edges/mm，0.203 mm 外径，
    乘积 0.406 < 1：相邻球心间距 0.5 mm、球径 0.203 mm，中间有 ~0.3 mm 空洞）
    与 sphere_line 的错误配对。
    """
    phy = load_physics_profile(physics_profile)
    devices = resolve_devices(device_profile, variant)
    if phy["collision_model"] != "sphere_line":
        return phy, devices
    bad = []
    for name, d in devices.items():
        for section, r_key, e_key in (
            ("tip", "tip_outer_diameter", "collis_edges_per_mm_tip"),
            ("straight", "straight_outer_diameter", "collis_edges_per_mm_straight"),
        ):
            r = 0.5 * float(d[r_key])
            density = float(d[e_key])
            if r <= 0:
                raise DeviceProfileError(f"{name}.{section} 外半径必须为正")
            if density * 2.0 * r <= 1.0:
                bad.append((name, section, density, 2.0 * r, 1.0 / density))
    if bad:
        detail = "; ".join(
            f"{n}.{s}: density={den}/mm, 2r={diam:.4f}mm, spacing={sp:.4f}mm"
            for n, s, den, diam, sp in bad
        )
        raise DeviceProfileError(
            "device profile 与 sphere_line 碰撞模型不相容：相邻碰撞球不重叠，"
            "器械包络存在空洞。要求 collis_edges_per_mm * outer_diameter_mm > 1。\n  "
            + detail
        )
    return phy, devices
