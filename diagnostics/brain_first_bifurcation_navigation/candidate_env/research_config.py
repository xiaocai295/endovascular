"""研究物理后端的唯一显式配置入口（不依赖运行时 monkey patch）。

背景
----
历史长程实验（branch_131 / branch_75 / branch_137）的真实生效配置由两处
运行时覆盖拼出，仅看 profile 名称无法还原：

1. `runner_mp.py` / `runner_v5.py` 用 `apply_tip("B")` 替换
   `scene.resolve_devices`，把 `simplified_research_v1` 中记录的导丝尖端
   R2.0 mm 覆盖为 R1.0 mm；
2. 同一 runner 用 `scene.VesselSafetyV2 = VesselSafetyV4` 把安全层替换成 V4。

本模块把这两项覆盖改成**静态、可解析、可在建场景之前完整记录**的配置：

- device profile  `simplified_research_v1` + variant `wire_tip_b_v1`
- physics profile `simplified_sphere_line_v1`
- safety backend  `VesselSafetyV4`（显式传类，不 patch 模块全局）

约束
----
- 不修改任何历史 profile 的语义，也不改变任何实际物理参数；
- 不导入 Sofa / 不启动物理场景即可完成解析（`build_research_scene` 才导入）；
- 动作时长语义保持历史实现：`n_substeps = int(duration / dt)`（向下取整），
  请求 1/7.5 s、dt=0.003 s → 44 子步、实际 0.132 s，本轮不做任何取整改动。
"""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any, Dict, Optional

_HERE = Path(__file__).resolve().parent
_ENDO = _HERE.parents[2]

RESEARCH_SCHEMA = "research_backend_v1"

DEVICE_PROFILE = "simplified_research_v1"
DEVICE_VARIANT = "wire_tip_b_v1"
PHYSICS_PROFILE = "simplified_sphere_line_v1"
SAFETY_BACKEND = "VesselSafetyV4"

ACTION_DURATION_REQUESTED_S = 1.0 / 7.5

# 新研究入口只允许 VesselSafetyV4。VesselSafetyV2 是历史 runner 的内部实现，
# 不作为新研究后端的可选项（避免再次出现"配置写 V2、实际跑 V4"的歧义）。
SAFETY_BACKENDS = {
    "VesselSafetyV4": ("vessel_safety_v4", "VesselSafetyV4"),
}

# 参与 hash 的源码（相对工程根）
_SOURCE_FILES = (
    "config/device_profile.json",
    "repositories/stEVE_bench/eve_bench/device_profile.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/sofabeamadapter_v33.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/instrument_kinematics.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/vessel_safety_v2.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/vessel_safety_v3.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/vessel_safety_v4.py",
)

# 只进入 implementation_hash、不进入兼容 config_hash 的执行期源码。
_IMPLEMENTATION_FILES = _SOURCE_FILES + (
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/reference_path.py",
)


class ResearchConfigError(RuntimeError):
    pass


def _sha256_file(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _canonical_hash(d: Dict[str, Any]) -> str:
    raw = json.dumps(d, ensure_ascii=False, sort_keys=True,
                     separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


# 物理指纹只包含"器械 + 物理 + 安全 + 离散"这些固定资产；
# 不含随机种子、控制器、服务器绝对路径与源码/插件哈希。
_PHYSICAL_KEYS = ("schema", "device", "devices", "physics", "wire_only")


def physical_config_payload(cfg: Dict[str, Any]) -> Dict[str, Any]:
    safety = cfg.get("safety") or {}
    action = cfg.get("action") or {}
    return {
        "schema": cfg.get("schema"),
        "device": cfg.get("device"),
        "devices": cfg.get("devices"),
        "physics": cfg.get("physics"),
        "safety": {
            "backend": safety.get("backend"),
            "module": safety.get("module"),
            "class": safety.get("class"),
            "tol_mm": safety.get("tol_mm"),
            "step_mm": safety.get("step_mm"),
        },
        "discretization": {
            "duration_requested_s": action.get("duration_requested_s"),
            "n_substeps": action.get("n_substeps"),
            "duration_effective_s": action.get("duration_effective_s"),
            "rounding": action.get("rounding"),
        },
        "wire_only": bool(cfg.get("wire_only", False)),
    }


def implementation_payload(cfg: Dict[str, Any]) -> Dict[str, Any]:
    """实际参与执行的源码/插件内容指纹（只用相对路径与内容哈希）。"""
    plugins = cfg.get("plugins") or {}
    return {
        "schema": cfg.get("schema"),
        "sources": dict(sorted((cfg.get("implementation_sources")
                                or cfg.get("sources") or {}).items())),
        "plugins": {
            "sofa_version": plugins.get("sofa_version"),
            "beamadapter_lib_sha256": plugins.get("beamadapter_lib_sha256"),
            "diagnostic_plugin_sha256": plugins.get("diagnostic_plugin_sha256"),
        },
    }


def run_config_payload(cfg: Dict[str, Any], **extra: Any) -> Dict[str, Any]:
    """运行参数指纹：种子与调用方显式传入的控制器/执行参数。"""
    payload = {"seed": cfg.get("seed")}
    payload.update({k: v for k, v in extra.items() if v is not None})
    return payload


def _import_device_profile():
    try:
        from eve_bench.device_profile import (  # noqa: WPS433
            device_profile_meta, load_physics_profile, resolve_devices,
            validate_pairing,
        )
    except Exception as exc:  # pragma: no cover - 环境缺失时给出明确错误
        raise ResearchConfigError(
            "无法导入 eve_bench.device_profile；请先 source activate.sh "
            f"（{type(exc).__name__}: {exc}）") from exc
    return (device_profile_meta, load_physics_profile, resolve_devices,
            validate_pairing)


def _plugin_info() -> Dict[str, Any]:
    """记录实际插件路径与版本（只读文件系统，不加载插件）。"""
    import os
    import re

    sofa_root = Path(os.environ.get(
        "SOFA_ROOT", str(_ENDO / "sofa/SOFA_v23.06.00_Linux")))
    beam_lib = sofa_root / "plugins/BeamAdapter/lib/libBeamAdapter.so"
    diag_lib = _HERE / "libDiagBeamMapping.so"
    m = re.search(r"SOFA_v([0-9.]+)", sofa_root.name)
    out: Dict[str, Any] = {
        "sofa_root": str(sofa_root),
        "sofa_version": (m.group(1) if m else None),
        "sofa_root_exists": sofa_root.exists(),
        "beamadapter_lib": str(beam_lib),
        "beamadapter_lib_exists": beam_lib.is_file(),
        "diagnostic_plugin": str(diag_lib),
        "diagnostic_plugin_exists": diag_lib.is_file(),
    }
    for key, p in (("beamadapter_lib_sha256", beam_lib),
                   ("diagnostic_plugin_sha256", diag_lib)):
        out[key] = _sha256_file(p) if p.is_file() else None
    return out


def resolve_research_config(
    device_profile: str = DEVICE_PROFILE,
    device_variant: Optional[str] = DEVICE_VARIANT,
    physics_profile: str = PHYSICS_PROFILE,
    safety_backend: str = SAFETY_BACKEND,
    tol_mm: float = 0.02,
    safety_step_mm: float = 0.02,
    wire_only: bool = False,
    action_duration_s: float = ACTION_DURATION_REQUESTED_S,
    seed: Optional[int] = None,
    verify_assets: bool = False,
    allow_diagnostic_devices: bool = False,
) -> Dict[str, Any]:
    """解析并返回完整、可记录的研究运行配置（纯 CPU，不启动 SOFA）。"""
    if safety_backend not in SAFETY_BACKENDS:
        raise ResearchConfigError(
            f"未知安全后端 {safety_backend!r}; 新研究入口只允许 "
            f"{sorted(SAFETY_BACKENDS)}（VesselSafetyV2 仅存在于历史 runner）")
    # A/C 型历史诊断配置仍可通过显式 allow_diagnostic_devices=True 解析，
    # 但正式研究入口默认只允许 B 型研究基线，避免"看起来是研究运行、
    # 实际用了历史诊断几何"。
    if not allow_diagnostic_devices:
        if device_profile != DEVICE_PROFILE:
            raise ResearchConfigError(
                f"正式研究只允许 device profile {DEVICE_PROFILE!r}，"
                f"实际 {device_profile!r}；历史诊断需显式 "
                f"allow_diagnostic_devices=True")
        if device_variant != DEVICE_VARIANT:
            raise ResearchConfigError(
                f"正式研究只允许 device variant {DEVICE_VARIANT!r}，"
                f"实际 {device_variant!r}；历史诊断需显式 "
                f"allow_diagnostic_devices=True")
    (device_profile_meta, load_physics_profile, resolve_devices,
     validate_pairing) = _import_device_profile()

    phy, devices = validate_pairing(device_profile, physics_profile,
                                    device_variant)
    if phy["collision_model"] != "sphere_line":
        raise ResearchConfigError(
            f"研究后端只允许 sphere_line，实际 {phy['collision_model']}")
    if abs(float(phy["contact_distance_mm"]) - 0.02) > 1e-12:
        raise ResearchConfigError(
            f"研究后端 contactDistance 必须为 0.02 mm，实际 {phy['contact_distance_mm']}")

    dt = float(phy["dt_simulation_s"])
    if dt <= 0:
        raise ResearchConfigError("dt_simulation_s 必须为正")
    # 与 SofaBeamAdapter.step() 完全一致的取整语义（本轮不改动）
    n_substeps = int(float(action_duration_s) / dt)
    if n_substeps <= 0:
        raise ResearchConfigError(
            f"动作时长 {action_duration_s}s / dt {dt}s 得到 0 子步")

    dev_meta = device_profile_meta(device_profile, device_variant)
    cfg: Dict[str, Any] = {
        "schema": RESEARCH_SCHEMA,
        "device": {
            "profile": device_profile,
            "variant": device_variant,
            "status": dev_meta["status"],
            "base_status": dev_meta["base_status"],
            "variant_note": dev_meta["variant_note"],
        },
        "physics": {
            "profile": physics_profile,
            "collision_model": phy["collision_model"],
            "contact_distance_mm": float(phy["contact_distance_mm"]),
            "alarm_distance_mm": float(phy["alarm_distance_mm"]),
            "dt_simulation_s": dt,
            "friction": float(phy["friction"]),
            "lcp_build": bool(phy["lcp_build"]),
            "lcp_max_iterations": int(phy["lcp_max_iterations"]),
            "vessel_both_side": bool(phy["vessel_both_side"]),
            "status": phy.get("status"),
        },
        "safety": {
            "backend": safety_backend,
            "module": SAFETY_BACKENDS[safety_backend][0],
            "class": SAFETY_BACKENDS[safety_backend][1],
            "tol_mm": float(tol_mm),
            "step_mm": float(safety_step_mm),
        },
        "action": {
            "duration_requested_s": float(action_duration_s),
            "n_substeps": int(n_substeps),
            "duration_effective_s": float(n_substeps) * dt,
            # 历史 runner 的控制器记账步长（runner_mp --step-dt 默认 44*0.003），
            # 与请求时长 1/7.5 s 不同；仅记录，不改变任何取整/积分语义。
            "controller_step_dt_s": float(n_substeps) * dt,
            "rounding": "int(duration/dt) truncation (historical semantics, unchanged)",
        },
        "devices": {
            k: {
                "model": v["model"],
                "length_mm": v["length"],
                "tip_length_mm": v["tip_length"],
                "tip_radius_mm": v["tip_radius"],
                "tip_angle_deg": math.degrees(v["tip_angle_rad"]),
                "straight_tip_length_mm": v["straight_tip_length"],
                "tip_outer_diameter_mm": v["tip_outer_diameter"],
                "straight_outer_diameter_mm": v["straight_outer_diameter"],
                "young_modulus_tip_kpa": v["young_modulus_tip"],
                "young_modulus_straight_kpa": v["young_modulus_straight"],
                "collis_edges_per_mm_tip": v["collis_edges_per_mm_tip"],
                "collis_edges_per_mm_straight": v["collis_edges_per_mm_straight"],
                "beams_per_mm_tip": v["beams_per_mm_tip"],
                "beams_per_mm_straight": v["beams_per_mm_straight"],
            }
            for k, v in devices.items()
        },
        "wire_only": bool(wire_only),
        "seed": None if seed is None else int(seed),
        "sources": {
            rel: _sha256_file(_ENDO / rel) for rel in _SOURCE_FILES
            if (_ENDO / rel).exists()
        },
        "plugins": _plugin_info(),
        "warnings": [
            "physical_equivalence_not_yet_validated: 该研究后端尚未与历史 "
            "monkey-patch 执行链做真实物理等价性验证（本轮仅离线配置等价）",
        ],
    }

    if verify_assets:
        try:
            from eve_bench.brain_assets import scene_paths  # noqa: WPS433
            sp = scene_paths(verify=True)
            from eve_bench.brain_assets import load_manifest  # noqa: WPS433
            man = load_manifest(verify=False)
            amap = man["assets"]
            cfg["assets"] = {
                "collision_mesh": str(sp["collision_mesh"]),
                "visual_mesh": str(sp["visual_mesh"]),
                "branches": str(sp["branches"]),
                "asset_manifest": str(sp["manifest_path"]),
                "asset_manifest_sha256": str(sp["manifest_sha256"]),
                "insertion_mm": list(map(float, sp["insertion_mm"])),
                "insertion_direction": list(map(float, sp["insertion_direction"])),
                "sha256": {
                    "collision_mesh": amap["sofa_collision_obj"]["sha256"],
                    "visual_mesh": amap["sofa_visual_obj"]["sha256"],
                    "branches": amap["sofa_branches_json"]["sha256"],
                },
                "size_bytes": {
                    "collision_mesh": int(amap["sofa_collision_obj"]["size_bytes"]),
                    "visual_mesh": int(amap["sofa_visual_obj"]["size_bytes"]),
                    "branches": int(amap["sofa_branches_json"]["size_bytes"]),
                },
            }
        except Exception as exc:
            raise ResearchConfigError(
                f"brain 资产校验失败（{type(exc).__name__}: {exc}）") from exc

    # config_hash 只覆盖"配置"本身；资产是否被校验（assets 是否存在）
    # 不能改变同一物理配置的哈希，否则 --verify-assets 会制造假的版本差异。
    # 关键：先按历史语义计算 config_hash（此时尚未加入新指纹字段），
    # 保证历史结果的 config_hash 可继续逐位复核，不因本轮新增字段而变。
    cfg["config_hash"] = _canonical_hash(
        {k: v for k, v in cfg.items() if k != "assets"})
    impl_sources = dict(cfg["sources"])
    for rel in _IMPLEMENTATION_FILES:
        if rel not in impl_sources:
            p = _ENDO / rel
            impl_sources[rel] = _sha256_file(p) if p.is_file() else None
    cfg["implementation_sources"] = impl_sources
    cfg["physical_config_hash"] = _canonical_hash(physical_config_payload(cfg))
    cfg["implementation_hash"] = _canonical_hash(implementation_payload(cfg))
    cfg["run_config_hash"] = _canonical_hash(run_config_payload(cfg))
    cfg["fingerprint_schema"] = "research_fingerprints_v1"
    return cfg


def task_config_hash(task: Dict[str, Any]) -> str:
    """任务/路径/分支配置指纹（不依赖任务文件所在绝对路径）。"""
    rp = dict(task.get("reference_path") or {})
    rp.pop("path", None)
    payload = {
        "schema": task.get("schema"),
        "task_id": task.get("task_id"),
        "role": task.get("role"),
        "reference_path": rp,
        "arrival": task.get("arrival"),
        "budget": task.get("budget"),
        "route": task.get("route"),
        "junction_checks": task.get("junction_checks"),
        "goal_adjacent_branches": task.get("goal_adjacent_branches"),
    }
    return _canonical_hash(payload)


def build_research_scene(cfg: Dict[str, Any], seed: int):
    """按已解析配置构建研究场景（此处才导入 SOFA 依赖）。"""
    if cfg.get("schema") != RESEARCH_SCHEMA:
        raise ResearchConfigError(
            f"配置 schema 非法: {cfg.get('schema')!r} != {RESEARCH_SCHEMA}")
    import sys

    if str(_HERE) not in sys.path:
        sys.path.insert(0, str(_HERE))
    import importlib

    mod_name, cls_name = SAFETY_BACKENDS[cfg["safety"]["backend"]]
    safety_cls = getattr(importlib.import_module(mod_name), cls_name)
    from scene import build_scene  # noqa: WPS433

    return build_scene(
        cfg["device"]["profile"],
        cfg["physics"]["profile"],
        bool(cfg["wire_only"]),
        seed=int(seed),
        tol_mm=float(cfg["safety"]["tol_mm"]),
        safety_step_mm=float(cfg["safety"]["step_mm"]),
        device_variant=cfg["device"]["variant"],
        safety_cls=safety_cls,
    )


def describe_research_devices(cfg: Dict[str, Any]) -> list:
    """构造（不启动 SOFA）并返回真实 WireRestShape 参数，用于 manifest 核验。"""
    import sys

    if str(_HERE) not in sys.path:
        sys.path.insert(0, str(_HERE))
    from scene import build_devices  # noqa: WPS433

    devices, _ = build_devices(cfg["device"]["profile"], bool(cfg["wire_only"]),
                               cfg["device"]["variant"])
    out = []
    for d in devices:
        sd = d.sofa_device
        out.append({
            "name": str(d.name),
            "procedural": bool(sd.is_a_procedural_shape),
            "length_mm": float(sd.length),
            "straight_length_mm": float(sd.straight_length),
            "tip_length_from_rest_shape_mm": float(sd.length - sd.straight_length),
            "tip_length_config_mm": float(cfg["devices"][d.name]["straight_tip_length_mm"]),
            "spire_diameter_mm": float(sd.spire_diameter),
            "radius_mm": float(sd.radius),
            "radius_extremity_mm": float(sd.radius_extremity),
            "tip_outer_diameter_mm": float(d.tip_outer_diameter),
            "straight_outer_diameter_mm": float(d.straight_outer_diameter),
            "tip_inner_diameter_mm": float(d.tip_inner_diameter),
            "straight_inner_diameter_mm": float(d.straight_inner_diameter),
            "young_modulus_kpa": float(sd.young_modulus),
            "young_modulus_extremity_kpa": float(sd.young_modulus_extremity),
            "mass_density": float(sd.mass_density),
            "mass_density_extremity": float(sd.mass_density_extremity),
            "poisson_ratio": float(sd.poisson_ratio),
            "key_points_mm": [float(x) for x in sd.key_points],
            "num_edges_collis": [int(x) for x in (
                sd.num_edges_collis if isinstance(sd.num_edges_collis, (tuple, list))
                else (sd.num_edges_collis,))],
            "density_of_beams": [int(x) for x in (
                sd.density_of_beams if isinstance(sd.density_of_beams, (tuple, list))
                else (sd.density_of_beams,))],
            "velocity_limit": [float(x) for x in d.velocity_limit],
        })
    return out


def research_config_summary(cfg: Dict[str, Any]) -> Dict[str, Any]:
    """精简摘要（写入 run manifest / 日志）。"""
    return {
        "schema": cfg.get("schema"),
        "device_profile": cfg["device"]["profile"],
        "device_variant": cfg["device"]["variant"],
        "physics_profile": cfg["physics"]["profile"],
        "collision_model": cfg["physics"]["collision_model"],
        "contact_distance_mm": cfg["physics"]["contact_distance_mm"],
        "dt_simulation_s": cfg["physics"]["dt_simulation_s"],
        "safety_backend": cfg["safety"]["backend"],
        "safety_tol_mm": cfg["safety"]["tol_mm"],
        "n_substeps": cfg["action"]["n_substeps"],
        "duration_effective_s": cfg["action"]["duration_effective_s"],
        "controller_step_dt_s": cfg["action"]["controller_step_dt_s"],
        "safety_step_mm": cfg["safety"]["step_mm"],
        "config_hash": cfg.get("config_hash"),
        "physical_config_hash": cfg.get("physical_config_hash"),
        "implementation_hash": cfg.get("implementation_hash"),
        "run_config_hash": cfg.get("run_config_hash"),
    }
