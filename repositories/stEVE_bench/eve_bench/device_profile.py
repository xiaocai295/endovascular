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
        if isinstance(v, dict):
            if not isinstance(dst[k], dict):
                raise DeviceProfileError(f"变体字段类型不匹配 {where}.{k}")
            _validate_override_keys(dst[k], v, f"{where}.{k}")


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
    devices = _require(prof, "devices", f"profile {name}")
    for dev_name, dev in devices.items():
        for sec in _REQUIRED_DEVICE_SECTIONS:
            _require(dev, sec, f"{name}.{dev_name}")
        nom = dev["manufacturer_nominal"]
        num = dev["numerical"]
        sim = dev["simulation_geometry"]
        mech = dev["equivalent_mechanics"]
        tip_d = float(_require(nom, "tip_outer_diameter_mm", f"{dev_name}.manufacturer_nominal"))
        str_d = float(_require(nom, "straight_outer_diameter_mm", f"{dev_name}.manufacturer_nominal"))
        if not (0 < tip_d <= str_d):
            raise DeviceProfileError(f"{dev_name}: 外径不合法 tip={tip_d} straight={str_d}")
        if not (0 < float(sim["length_mm"]) and 0 < float(sim["tip_radius_mm"]) and 0 < float(sim["tip_angle_deg"]) <= 180):
            raise DeviceProfileError(f"{dev_name}: length/J-tip 几何不合法")
        tip_len = float(sim.get(
            "tip_length_mm",
            float(sim["tip_radius_mm"]) * float(sim["tip_angle_deg"]) * 3.141592653589793 / 180.0,
        ))
        if not (0 < tip_len < float(sim["length_mm"])):
            raise DeviceProfileError(f"{dev_name}: tip_length 不合法 ({tip_len})")
        if float(mech["young_modulus_tip_kpa"]) <= 0 or float(mech["young_modulus_straight_kpa"]) <= 0:
            raise DeviceProfileError(f"{dev_name}: 等效模量必须为正")
        if float(num["velocity_limit_translation_mm_s"]) <= 0 or float(num["velocity_limit_rotation_rad_s"]) <= 0:
            raise DeviceProfileError(f"{dev_name}: 速度上限必须为正")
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
    coll_name = _require(prof, "collision_profile", f"physics {name}")
    collisions = _require(raw, "collision_profiles", "device_profile")
    if coll_name not in collisions:
        raise DeviceProfileError(f"physics {name} 引用了未知 collision profile {coll_name!r}")
    coll = collisions[coll_name]
    model = coll.get("model")
    if model not in _ALLOWED_CONTACT_DISTANCE:
        raise DeviceProfileError(f"collision {coll_name} 的 model={model!r} 不在允许集合")
    cd = float(coll["contact_distance_mm"])
    if abs(cd - _ALLOWED_CONTACT_DISTANCE[model]) > 1e-12:
        raise DeviceProfileError(
            f"collision {coll_name}: model={model} 必须配 contactDistance="
            f"{_ALLOWED_CONTACT_DISTANCE[model]} mm，实际 {cd} mm"
        )
    if name == _PRODUCTION_PHYSICS and coll["status"] != "regression_only":
        raise DeviceProfileError("生产 physics profile 必须使用 historical_point_line(regression_only)")
    if name in _CANDIDATE_PHYSICS and coll["status"] != "candidate_not_in_production":
        raise DeviceProfileError("候选 physics profile 必须使用 candidate_sphere_line(candidate_not_in_production)")
    for key in ("dt_simulation_s", "lcp_max_iterations", "friction", "image_frequency_hz"):
        _require(prof, key, f"physics {name}")
    if float(prof["dt_simulation_s"]) <= 0:
        raise DeviceProfileError("dt_simulation_s 必须为正")
    return {
        **prof,
        "name": name,
        "contact_distance_mm": cd,
        "alarm_distance_mm": float(coll["alarm_distance_mm"]),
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
