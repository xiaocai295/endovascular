"""P1：器械配置递归校验、参考路径校验、配置指纹语义。"""
from __future__ import annotations

import hashlib
import json
import sys
import tempfile
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT, CAND,
           ROOT / "diagnostics/multi_path_long_range_validation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from _harness import Recorder  # noqa: E402

from eve_bench import device_profile as DP  # noqa: E402
import research_config as RC  # noqa: E402
import research_entry as RE  # noqa: E402
import reference_path as RP  # noqa: E402

D2_TASK = ROOT / "diagnostics/practical_long_range_navigation_v3/tasks/task_A_branch_137.json"


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def case_device_baseline(rec):
    d = DP.resolve_devices("simplified_research_v1", "wire_tip_b_v1")
    g, c = d["micro_guidewire"], d["micro_catheter"]
    ok = (g["length"] == 300.0 and g["tip_radius"] == 1.0
          and abs(g["tip_angle_rad"] * 180 / np.pi - 72.0) < 1e-12
          and abs(g["tip_length"] - 1.2566370614359172) < 1e-15
          and g["tip_outer_diameter"] == 0.203
          and g["young_modulus_tip"] == 423600.0
          and g["young_modulus_straight"] == 423600.0
          and g["poisson_ratio"] == 0.49
          and g["collis_edges_per_mm_tip"] == 10.0
          and g["beams_per_mm_tip"] == 1.4
          and g["beams_per_mm_straight"] == 0.6
          and c["tip_outer_diameter"] == 0.5
          and c["young_modulus_tip"] == 79400.0
          and c["young_modulus_straight"] == 79400.0
          and c["length"] == 300.0)
    rec.check("P1-device-baseline", "B 型研究基线解析后参数完全不变",
              ok, f"g={ {k: g[k] for k in ('length','tip_radius','tip_length','tip_outer_diameter')} }")


def case_numeric_guards(rec):
    failures = []

    def must_raise(fn, name):
        try:
            fn()
        except DP.DeviceProfileError:
            return
        except Exception as exc:  # noqa: BLE001
            failures.append(f"{name}:wrong_exc={type(exc).__name__}")
            return
        failures.append(f"{name}:not_raised")

    must_raise(lambda: DP._number(float("nan"), "x"), "nan")
    must_raise(lambda: DP._number(float("inf"), "x"), "inf")
    must_raise(lambda: DP._number(True, "x"), "bool")
    must_raise(lambda: DP._number(-1, "x", positive=True), "negative")
    must_raise(lambda: DP._number(0.49, "x", nonnegative=True, lt=0.49),
               "poisson_limit")
    must_raise(lambda: DP._integer(1.5, "x"), "non_integer")
    must_raise(lambda: DP._boolean("true", "x"), "bool_type")
    must_raise(lambda: DP._check_keys({"a": 1}, {"b"}, "where"),
               "unknown_field")
    must_raise(lambda: DP._validate_override_keys(
        {"sim": {"r": 1.0}}, {"sim": {"r": {"nested": 1}}}, "v"), "dict_scalar")
    must_raise(lambda: DP._validate_override_keys(
        {"sim": {"r": {"v": 1}}}, {"sim": {"r": 1.0}}, "v"), "scalar_dict")
    rec.check("P1-device-guards",
              "拒绝 NaN/Inf/布尔/负值/非整数/未知字段/dict-scalar 互换",
              not failures, "; ".join(failures))


def case_unknown_everything(rec):
    bad = []
    try:
        DP.load_device_profile("simplified_research_v1", "no_such_variant")
        bad.append("unknown_variant")
    except DP.DeviceProfileError:
        pass
    try:
        DP.load_physics_profile("no_such_physics")
        bad.append("unknown_physics")
    except DP.DeviceProfileError:
        pass
    rec.check("P1-unknown-names", "未知 device variant / physics profile 显式失败",
              not bad, "; ".join(bad))


def case_diagnostic_not_silent(rec):
    try:
        RC.resolve_research_config(device_variant=None)
        blocked = False
    except RC.ResearchConfigError:
        blocked = True
    cfg_a = RC.resolve_research_config(device_variant=None,
                                       allow_diagnostic_devices=True)
    ok = (blocked
          and cfg_a["devices"]["micro_guidewire"]["tip_radius_mm"] == 2.0)
    rec.check("P1-diagnostic-devices",
              "A 型历史诊断需显式 opt-in，不得静默用于正式研究",
              ok, f"blocked={blocked} A_tip_radius="
                  f"{cfg_a['devices']['micro_guidewire']['tip_radius_mm']}")


def case_reference_paths(rec):
    line = RP.load_path("brain_branch_137")
    task = json.loads(D2_TASK.read_text(encoding="utf-8"))
    import runner_mp as R
    ref = R.load_reference(task)
    mm_ok = (abs(line.length - 119.0842232882729) < 1e-9
             and abs(ref.length - line.length) < 1e-12)
    bad = {}
    for units in ("cm", "", None):
        t = json.loads(json.dumps(task))
        t["reference_path"]["units"] = units
        try:
            R.load_reference(t)
            bad[str(units)] = "not_raised"
        except ValueError:
            pass
    rec.check("P1-reference-units",
              "mm/m 之外的参考路径单位被拒绝，合法路径数值不变",
              mm_ok and not bad, f"mm_ok={mm_ok} bad={bad}")


def case_task_info_guards(rec):
    good = RE._task_info(str(D2_TASK))
    failures = []
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        task = json.loads(D2_TASK.read_text(encoding="utf-8"))
        # 未知单位
        t1 = json.loads(json.dumps(task))
        t1["reference_path"]["units"] = "cm"
        p1 = tmp / "t1.json"
        p1.write_text(json.dumps(t1), encoding="utf-8")
        try:
            RE._task_info(str(p1))
            failures.append("units")
        except ValueError:
            pass
        # SHA 不匹配
        t2 = json.loads(json.dumps(task))
        t2["reference_path"]["sha256"] = "0" * 64
        p2 = tmp / "t2.json"
        p2.write_text(json.dumps(t2), encoding="utf-8")
        try:
            RE._task_info(str(p2))
            failures.append("sha")
        except ValueError:
            pass
        # 文件缺失
        t3 = json.loads(json.dumps(task))
        t3["reference_path"]["file"] = "data/ica_paths/nope.npy"
        p3 = tmp / "t3.json"
        p3.write_text(json.dumps(t3), encoding="utf-8")
        try:
            RE._task_info(str(p3))
            failures.append("missing")
        except FileNotFoundError:
            pass
        # 重复点/零长度段
        npy = tmp / "dup.npy"
        np.save(npy, np.array([[0.0, 0, 0], [0.0, 0, 0], [1.0, 0, 0]]))
        t4 = json.loads(json.dumps(task))
        t4["reference_path"].update({
            "file": str(npy), "units": "mm", "sha256": _sha(npy),
            "length_mm": 1.0, "n_points": 3,
            "start_mm": [0.0, 0.0, 0.0], "end_mm": [1.0, 0.0, 0.0],
            "goal_mm": [1.0, 0.0, 0.0],
        })
        p4 = tmp / "t4.json"
        p4.write_text(json.dumps(t4), encoding="utf-8")
        try:
            RE._task_info(str(p4))
            failures.append("duplicate")
        except ValueError:
            pass
        # 分支元数据重复
        t5 = json.loads(json.dumps(task))
        t5["branch_set"] = ["b1", "b1"]
        p5 = tmp / "t5.json"
        p5.write_text(json.dumps(t5), encoding="utf-8")
        try:
            RE._task_info(str(p5))
            failures.append("branch_dup")
        except ValueError:
            pass
    ok = (good["reference_path"]["sha_matches"] is True
          and good["task_id"] == "A_branch_137" and not failures)
    rec.check("P1-task-guards",
              "任务入口拒绝未知单位/SHA 不符/缺文件/重复点/重复分支",
              ok, f"failures={failures}")


def case_fingerprints(rec):
    c0 = RC.resolve_research_config(seed=0)
    c0b = RC.resolve_research_config(seed=0, verify_assets=True)
    c7 = RC.resolve_research_config(seed=7)
    ok = (c0["config_hash"] == c0b["config_hash"]
          and c0["physical_config_hash"] == c7["physical_config_hash"]
          and c0["implementation_hash"] == c7["implementation_hash"]
          and c0["run_config_hash"] != c7["run_config_hash"]
          and "diagnostics/brain_first_bifurcation_navigation/candidate_env/"
              "reference_path.py" in c0["implementation_sources"]
          and c0["fingerprint_schema"] == "research_fingerprints_v1")
    rec.check("P1-fingerprints",
              "physical 不受种子/资产校验影响；run 随种子变化；实现哈希含路径源码",
              ok, f"phys={c0['physical_config_hash'][:12]} "
                  f"run0={c0['run_config_hash'][:12]} "
                  f"run7={c7['run_config_hash'][:12]}")


def main() -> int:
    rec = Recorder("p1_profiles_paths")
    try:
        case_device_baseline(rec)
        case_numeric_guards(rec)
        case_unknown_everything(rec)
        case_diagnostic_not_silent(rec)
        case_reference_paths(rec)
        case_task_info_guards(rec)
        case_fingerprints(rec)
    except Exception:  # noqa: BLE001
        rec.check("P1-harness", "测试脚本自身未崩溃", False,
                  traceback.format_exc()[-2000:])
    return rec.finish()


if __name__ == "__main__":
    raise SystemExit(main())
