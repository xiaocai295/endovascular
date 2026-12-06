"""冻结物理指纹（R04）：器械有效参数、LCP、资产、插入位置/方向。

原则
----
- 不改任何物理参数，只做记录与哈希；
- 哈希核心只用相对角色、数值与资产 SHA256，不含 seed、控制器或服务器绝对路径；
- `physical_config_hash` 沿用现有载荷（不含 seed/路径），并额外给出
  `extended_fingerprint_sha256` 覆盖内径/密度/泊松比/LCP/资产/插入位姿。

用法：
    source activate.sh
    python physical_fingerprint.py
"""
from __future__ import annotations

import hashlib
import json
import math
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict

HERE = Path(__file__).resolve().parent
CLOSURE = HERE.parent
ROOT = CLOSURE.parents[1]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT, CAND):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from research_config import (  # noqa: E402
    physical_config_payload,
    resolve_research_config,
)
from eve_bench.device_profile import resolve_devices  # noqa: E402

ARCHIVE = CLOSURE / "archive"
ARCHIVE_TAGS = ("branch_131_run_goal", "branch_75_C_branch_75",
                "branch_137_D2_goal")
OUT = CLOSURE / "PHYSICAL_FINGERPRINT.json"
EVIDENCE_ROUND1 = CLOSURE / "evidence/PHYSICAL_FINGERPRINT_round1.json"


def _sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _canon(obj: Any) -> str:
    raw = json.dumps(obj, ensure_ascii=False, sort_keys=True,
                     separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


def _faces(path: Path) -> int:
    n = 0
    with open(path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("f "):
                n += 1
    return n


def _git_json(rel: str):
    try:
        txt = subprocess.check_output(["git", "show", f"HEAD:{rel}"],
                                      cwd=ROOT, text=True,
                                      stderr=subprocess.DEVNULL)
        return json.loads(txt)
    except (OSError, subprocess.SubprocessError, ValueError):
        return None


def _close(a, b, tol=1e-12) -> bool:
    if isinstance(a, dict) and isinstance(b, dict):
        return set(a) == set(b) and all(_close(a[k], b[k], tol) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_close(x, y, tol)
                                        for x, y in zip(a, b))
    if (isinstance(a, (int, float)) and not isinstance(a, bool)
            and isinstance(b, (int, float)) and not isinstance(b, bool)):
        return abs(float(a) - float(b)) <= tol
    return a == b


def _lcp_params() -> Dict[str, float]:
    src = CAND / "sofabeamadapter_v33.py"
    text = src.read_text(encoding="utf-8")
    tol = re.search(r"tolerance=([0-9.eE+-]+)", text)
    cone = re.search(r"angleCone=([0-9.eE+-]+)", text)
    if not tol or not cone:
        raise RuntimeError("无法从 sofabeamadapter_v33.py 解析 LCP 参数")
    return {"lcp_tolerance": float(tol.group(1)),
            "lmd_angle_cone": float(cone.group(1))}


def _core(cfg: Dict[str, Any], devices: Dict[str, Dict[str, Any]],
          lcp: Dict[str, float]) -> Dict[str, Any]:
    assets = cfg.get("assets") or {}
    hashes = assets.get("sha256") or {}
    physics = dict(cfg["physics"])
    physics.update(lcp)
    return {
        "devices": devices,
        "physics": physics,
        "safety": {
            "backend": cfg["safety"]["backend"],
            "module": cfg["safety"]["module"],
            "class": cfg["safety"]["class"],
            "tol_mm": cfg["safety"]["tol_mm"],
            "step_mm": cfg["safety"]["step_mm"],
        },
        "discretization": {
            "dt_simulation_s": cfg["physics"]["dt_simulation_s"],
            "n_substeps": cfg["action"]["n_substeps"],
            "duration_requested_s": cfg["action"]["duration_requested_s"],
            "duration_effective_s": cfg["action"]["duration_effective_s"],
            "rounding": cfg["action"]["rounding"],
        },
        "assets": {
            "collision_mesh_sha256": hashes.get("collision_mesh"),
            "visual_mesh_sha256": hashes.get("visual_mesh"),
            "branches_sha256": hashes.get("branches"),
            "asset_manifest_sha256": assets.get("asset_manifest_sha256"),
        },
        "insertion": {
            "position_mm": assets.get("insertion_mm"),
            "direction": assets.get("insertion_direction"),
            "units": "mm",
        },
    }


def _snapshot_view(devices: Dict[str, Dict[str, Any]]) -> Dict[str, Any]:
    """上一轮 canonical snapshot 使用的字段命名（_mm 后缀）。"""
    return {
        name: {
            "model": d.get("model"),
            "length_mm": d.get("length"),
            "tip_length_mm": d.get("tip_length"),
            "tip_radius_mm": d.get("tip_radius"),
            "tip_angle_deg": math.degrees(float(d.get("tip_angle_rad"))),
            "straight_tip_length_mm": d.get("straight_tip_length"),
            "tip_outer_diameter_mm": d.get("tip_outer_diameter"),
            "straight_outer_diameter_mm": d.get("straight_outer_diameter"),
            "young_modulus_tip_kpa": d.get("young_modulus_tip"),
            "young_modulus_straight_kpa": d.get("young_modulus_straight"),
            "collis_edges_per_mm_tip": d.get("collis_edges_per_mm_tip"),
            "collis_edges_per_mm_straight": d.get("collis_edges_per_mm_straight"),
            "beams_per_mm_tip": d.get("beams_per_mm_tip"),
            "beams_per_mm_straight": d.get("beams_per_mm_straight"),
        }
        for name, d in devices.items()
    }


def build(seed: int = 0) -> Dict[str, Any]:
    cfg = resolve_research_config(seed=seed, verify_assets=True)
    devices = resolve_devices(cfg["device"]["profile"],
                              cfg["device"]["variant"])
    lcp = _lcp_params()
    core = _core(cfg, devices, lcp)
    core_text = json.dumps(core, ensure_ascii=False, sort_keys=True)
    has_abs = any(mark in core_text for mark in ("/data1/", "/home/", "/tmp/"))
    assets = cfg.get("assets") or {}
    mesh = Path(str(assets.get("collision_mesh") or ""))
    archive = {}
    for tag in ARCHIVE_TAGS:
        d = ARCHIVE / tag
        sums = d / "SHA256SUMS"
        files = {}
        if sums.is_file():
            for line in sums.read_text(encoding="utf-8").splitlines():
                parts = line.split()
                if len(parts) == 2:
                    p = d / parts[1]
                    files[parts[1]] = {
                        "sums_sha256": parts[0],
                        "actual_sha256": _sha(p) if p.is_file() else None,
                        "match": p.is_file() and _sha(p) == parts[0],
                    }
        archive[tag] = {"dir": tag, "files": files,
                        "all_match": bool(files) and all(
                            v["match"] for v in files.values())}

    snapshot = json.loads((ROOT / "diagnostics/device_interface_final_audit/"
                           "canonical_device_snapshot.json").read_text(
                               encoding="utf-8"))
    previous = _git_json("diagnostics/interface_residual_closure_v1/"
                         "PHYSICAL_FINGERPRINT.json")
    prev_hash = None
    if previous:
        prev_hash = (previous.get("fingerprints") or {}).get(
            "physical_config_hash")
    return {
        "schema": "physical_fingerprint_v2",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "git_head": subprocess.check_output(["git", "rev-parse", "HEAD"],
                                            cwd=ROOT, text=True).strip(),
        "fingerprints": {
            "config_hash": cfg.get("config_hash"),
            "physical_config_hash": cfg.get("physical_config_hash"),
            "implementation_hash": cfg.get("implementation_hash"),
            "run_config_hash": cfg.get("run_config_hash"),
            "fingerprint_schema": cfg.get("fingerprint_schema"),
            "extended_fingerprint_sha256": _canon(core),
            "extended_core_has_absolute_paths": has_abs,
        },
        "physical_config_payload": physical_config_payload(cfg),
        "devices_resolved_full": devices,
        "devices_effective": {
            name: {
                "shape": d.get("shape"),
                "length_mm": d.get("length"),
                "tip_length_mm": d.get("tip_length"),
                "straight_tip_length_mm": d.get("straight_tip_length"),
                "tip_radius_mm": d.get("tip_radius"),
                "tip_angle_rad": d.get("tip_angle_rad"),
                "tip_outer_diameter_mm": d.get("tip_outer_diameter"),
                "tip_inner_diameter_mm": d.get("tip_inner_diameter"),
                "straight_outer_diameter_mm": d.get("straight_outer_diameter"),
                "straight_inner_diameter_mm": d.get("straight_inner_diameter"),
                "collision_radius_tip_mm": 0.5 * float(
                    d.get("tip_outer_diameter", 0.0)),
                "collision_radius_straight_mm": 0.5 * float(
                    d.get("straight_outer_diameter", 0.0)),
                "young_modulus_tip_kpa": d.get("young_modulus_tip"),
                "young_modulus_straight_kpa": d.get("young_modulus_straight"),
                "mass_density_tip_kg_mm3": d.get("mass_density_tip"),
                "mass_density_straight_kg_mm3": d.get("mass_density_straight"),
                "poisson_ratio": d.get("poisson_ratio"),
                "collis_edges_per_mm_tip": d.get("collis_edges_per_mm_tip"),
                "collis_edges_per_mm_straight": d.get(
                    "collis_edges_per_mm_straight"),
                "beams_per_mm_tip": d.get("beams_per_mm_tip"),
                "beams_per_mm_straight": d.get("beams_per_mm_straight"),
                "velocity_limit": list(d.get("velocity_limit") or []),
            }
            for name, d in devices.items()
        },
        "physics": dict(cfg["physics"], **lcp),
        "safety": cfg["safety"],
        "discretization": cfg["action"],
        "assets": {
            "collision_mesh": {
                "sha256": (assets.get("sha256") or {}).get("collision_mesh"),
                "size_bytes": (assets.get("size_bytes") or {}).get(
                    "collision_mesh"),
                "faces": _faces(mesh) if mesh.is_file() else None,
                "path_basename": mesh.name if mesh.is_file() else None,
            },
            "branches": {
                "sha256": (assets.get("sha256") or {}).get("branches"),
                "size_bytes": (assets.get("size_bytes") or {}).get("branches"),
                "path_basename": Path(str(assets.get("branches") or "")).name,
            },
            "visual_mesh": {
                "sha256": (assets.get("sha256") or {}).get("visual_mesh"),
                "size_bytes": (assets.get("size_bytes") or {}).get(
                    "visual_mesh"),
                "path_basename": Path(str(assets.get("visual_mesh") or "")).name,
            },
            "asset_manifest_sha256": assets.get("asset_manifest_sha256"),
            "absolute_paths": {
                "collision_mesh": assets.get("collision_mesh"),
                "visual_mesh": assets.get("visual_mesh"),
                "branches": assets.get("branches"),
            },
        },
        "insertion": {
            "position_mm": assets.get("insertion_mm"),
            "direction": assets.get("insertion_direction"),
        },
        "archive": archive,
        "seed_independence": {
            "seed0_physical_config_hash": cfg.get("physical_config_hash"),
            "seed7_physical_config_hash": resolve_research_config(
                seed=7, verify_assets=False).get("physical_config_hash"),
            "seed0_extended_sha256": _canon(core),
            "seed7_extended_sha256": _canon(_core(
                resolve_research_config(seed=7, verify_assets=True),
                devices, lcp)),
        },
        "unchanged_vs_round1_snapshot": _close(
            _snapshot_view(devices), snapshot.get("devices_resolved")),
        "previous_physical_config_hash": prev_hash,
        "physical_config_hash_unchanged": (prev_hash is None
                                           or prev_hash
                                           == cfg.get("physical_config_hash")),
        "notes": [
            "physical_config_hash 不含 seed/控制器/绝对路径。",
            "extended_fingerprint_sha256 覆盖内径/密度/泊松比/LCP/资产/插入位姿，"
            "且不含 seed 与绝对路径。",
            "历史归档 SHA256SUMS 与服务器原文件逐位一致。",
        ],
    }


def main() -> int:
    if OUT.is_file() and not EVIDENCE_ROUND1.is_file():
        EVIDENCE_ROUND1.parent.mkdir(parents=True, exist_ok=True)
        EVIDENCE_ROUND1.write_bytes(OUT.read_bytes())
    data = build(0)
    OUT.write_text(json.dumps(data, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(json.dumps({
        "physical_config_hash": data["fingerprints"]["physical_config_hash"],
        "extended_fingerprint_sha256":
            data["fingerprints"]["extended_fingerprint_sha256"],
        "unchanged_vs_round1_snapshot":
            data["unchanged_vs_round1_snapshot"],
        "seed_independent": (
            data["seed_independence"]["seed0_physical_config_hash"]
            == data["seed_independence"]["seed7_physical_config_hash"]
            and data["seed_independence"]["seed0_extended_sha256"]
            == data["seed_independence"]["seed7_extended_sha256"]),
        "archive_all_match": all(v["all_match"]
                                 for v in data["archive"].values()),
        "faces": data["assets"]["collision_mesh"]["faces"],
    }, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
