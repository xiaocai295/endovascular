"""R04：物理配置指纹补全（内径/密度/泊松比/LCP/资产/插入位姿）。"""
from __future__ import annotations

import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
CLOSURE = HERE.parent
ROOT = CLOSURE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(CLOSURE / "tools"))

from _harness import Recorder  # noqa: E402

import physical_fingerprint as PF  # noqa: E402


def case_fields(rec):
    d = PF.build(0)
    eff = d["devices_effective"]
    ok = (
        all(k in eff["micro_guidewire"] for k in (
            "tip_inner_diameter_mm", "straight_inner_diameter_mm",
            "mass_density_tip_kg_mm3", "mass_density_straight_kg_mm3",
            "poisson_ratio", "velocity_limit"))
        and eff["micro_guidewire"]["tip_inner_diameter_mm"] == 0.0
        and eff["micro_guidewire"]["poisson_ratio"] == 0.49
        and d["physics"]["lcp_tolerance"] == 1e-4
        and d["physics"]["lmd_angle_cone"] == 0.02
        and len(d["insertion"]["position_mm"] or []) == 3
        and len(d["insertion"]["direction"] or []) == 3
        and bool(d["assets"]["collision_mesh"]["sha256"])
        and bool(d["assets"]["branches"]["sha256"])
        and d["assets"]["collision_mesh"]["faces"] == 181848
    )
    rec.check("R04-fields", "指纹含内径/密度/泊松比/LCP/资产/插入位姿",
              ok, f"lcp={d['physics']['lcp_tolerance']} "
                  f"faces={d['assets']['collision_mesh']['faces']}")


def case_seed_independence(rec):
    d0 = PF.build(0)
    d7 = PF.build(7)
    si = d0["seed_independence"]
    ok = (d0["fingerprints"]["physical_config_hash"]
          == d7["fingerprints"]["physical_config_hash"]
          and si["seed0_physical_config_hash"]
          == si["seed7_physical_config_hash"]
          and si["seed0_extended_sha256"] == si["seed7_extended_sha256"]
          and d0["fingerprints"]["extended_fingerprint_sha256"]
          == d7["fingerprints"]["extended_fingerprint_sha256"])
    rec.check("R04-seed", "不同 seed 不改变物理/扩展指纹", ok)


def case_path_independence(rec):
    d0 = PF.build(0)
    ok = (d0["fingerprints"]["extended_core_has_absolute_paths"] is False
          and d0["fingerprints"]["extended_fingerprint_sha256"]
          == d0["seed_independence"]["seed0_extended_sha256"])
    rec.check("R04-path", "指纹核心不含服务器绝对路径", ok)


def case_unchanged(rec):
    d = PF.build(0)
    ok = (d["unchanged_vs_round1_snapshot"] is True
          and d["physical_config_hash_unchanged"] is True
          and d["fingerprints"]["physical_config_hash"]
          == "f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e")
    rec.check("R04-unchanged", "物理构型与上一轮快照/指纹一致",
              ok, f"previous={d.get('previous_physical_config_hash')}")


def case_archive(rec):
    d = PF.build(0)
    files = sum(len(v["files"]) for v in d["archive"].values())
    ok = (files == 17 and all(v["all_match"] for v in d["archive"].values()))
    rec.check("R04-archive", "17 份归档文件 SHA256 全部匹配", ok,
              f"files={files}")


def case_source(rec):
    d = PF.build(0)
    srcs = d["physical_config_payload"]
    ok = (srcs.get("schema") == "research_backend_v1"
          and d["fingerprints"]["implementation_hash"]
          and d["physics"]["collision_model"] == "sphere_line"
          and d["physics"]["contact_distance_mm"] == 0.02
          and d["physics"]["alarm_distance_mm"] == 0.5
          and d["physics"]["friction"] == 0.1
          and d["physics"]["dt_simulation_s"] == 0.003)
    rec.check("R04-source", "物理/安全/离散固定参数与源码指纹存在", ok)


def main() -> int:
    rec = Recorder("r04_physical_fingerprint")
    try:
        case_fields(rec)
        case_seed_independence(rec)
        case_path_independence(rec)
        case_unchanged(rec)
        case_archive(rec)
        case_source(rec)
    except Exception:  # noqa: BLE001
        rec.check("R04-harness", "测试脚本自身未崩溃", False,
                  traceback.format_exc()[-2000:])
    return rec.finish()


if __name__ == "__main__":
    raise SystemExit(main())
