"""器械模型一致性与接口可靠性离线回归（不启动 SOFA）。

覆盖：
- 器械参数与成功基线逐字段一致
- apply_tip 历史覆盖兼容性 / 变体非法字段拒绝
- 动作与安全半径单位
- 参考路径 NaN/重复点/哈希/单位拒绝
- MP close 语义
- research_entry 失败 manifest
- 测试总入口失败码传播
"""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
PRA3 = ROOT / "diagnostics/practical_long_range_navigation_v3"
MPD = ROOT / "diagnostics/multi_path_long_range_validation_v1"
LRV5 = ROOT / "diagnostics/long_range_dual_nav_v5"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT / "repositories/stEVE_rl", ROOT, CAND, PRA3, MPD, LRV5):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

RESULTS = {"pass": 0, "fail": 0, "not_run": 0, "checks": []}


def check(tid: str, name: str, cond: bool, detail: str = "") -> None:
    st = "PASS" if cond else "FAIL"
    RESULTS["pass" if cond else "fail"] += 1
    RESULTS["checks"].append({"id": tid, "name": name, "status": st,
                              "detail": detail})
    print(f"[{st}] {tid} {name} {detail}")


def _sha(p: Path) -> str:
    import hashlib
    return hashlib.sha256(p.read_bytes()).hexdigest()


# ---------------------------------------------------------------- 器械一致性
def t01_success_baseline_device_match():
    from eve_bench.device_profile import resolve_devices
    from research_config import describe_research_devices, resolve_research_config
    runs = {
        "branch_137_D2": PRA3 / "runs/D2_goal/run_nav.json",
        "branch_131": LRV5 / "run_goal/run_nav.json",
        "branch_75": MPD / "runs/C_branch_75/run_nav.json",
    }
    ref = None
    ok = True
    detail = []
    for tag, p in runs.items():
        meta = json.loads(p.read_text(encoding="utf-8"))["summary"]["meta"]["devices"]
        if ref is None:
            ref = meta
        same = meta == ref
        ok = ok and same
        detail.append(f"{tag}={'same' if same else 'DIFF'}")
    cfg = resolve_research_config()
    resolved = resolve_devices(cfg["device"]["profile"], cfg["device"]["variant"])
    actual = {d["name"]: d for d in describe_research_devices(cfg)}
    fields = ("length", "tip_length", "tip_angle_rad",
              "tip_outer_diameter", "straight_outer_diameter",
              "tip_inner_diameter", "straight_inner_diameter",
              "young_modulus_tip", "young_modulus_straight",
              "collis_edges_per_mm_tip", "collis_edges_per_mm_straight",
              "beams_per_mm_tip", "beams_per_mm_straight")
    match = True
    for name in ("micro_guidewire", "micro_catheter"):
        for f in fields:
            if abs(float(ref[name][f]) - float(resolved[name][f])) > 1e-9:
                match = False
        sd = actual[name]
        bend_r = sd["spire_diameter_mm"] / 2.0
        shape_tip = sd["tip_length_from_rest_shape_mm"]
        pairs = {
            "length": sd["length_mm"],
            "tip_length": shape_tip,
            "tip_angle_rad": (shape_tip / bend_r if bend_r > 0 else -1),
            "tip_outer_diameter": sd["tip_outer_diameter_mm"],
            "straight_outer_diameter": sd["straight_outer_diameter_mm"],
            "young_modulus_tip": sd["young_modulus_extremity_kpa"],
            "young_modulus_straight": sd["young_modulus_kpa"],
        }
        for f, v in pairs.items():
            if abs(float(ref[name][f]) - float(v)) > 1e-9:
                match = False
        if abs(bend_r - float(ref[name]["tip_radius"])) > 1e-9:
            match = False
    check("T01", "三条成功基线与当前 B 型配置逐字段一致", ok and match,
          f"{detail} resolved_match={match}")
    # T01b：straight_tip_length 是 Straight 模式字段；JShaped 实际 tip 长度
    # 由 R·θ 决定。导管配置 15.0 mm ≠ 实际 2.5133 mm，必须显式记录而非假装生效。
    wire = actual["micro_guidewire"]
    cath = actual["micro_catheter"]
    check("T01b", "JShaped 实际 tip 长度由 R·θ 决定，配置 straight_tip_length 不参与",
          abs(wire["tip_length_from_rest_shape_mm"]
              - wire["tip_length_config_mm"]) < 1e-9
          and abs(cath["tip_length_from_rest_shape_mm"] - 2.5132741228718345) < 1e-9
          and abs(cath["tip_length_config_mm"] - 15.0) < 1e-9,
          f"wire={wire['tip_length_from_rest_shape_mm']:.4f} "
          f"cath_shape={cath['tip_length_from_rest_shape_mm']:.4f} "
          f"cath_cfg={cath['tip_length_config_mm']:.4f}")


def t02_apply_tip_compat():
    from eve_bench.device_profile import resolve_devices
    import runner_mp as R
    base = resolve_devices("simplified_research_v1")
    for which in ("A", "B", "C"):
        cfg = R.TIP_CONFIGS[which]
        g = dict(base["micro_guidewire"])
        if cfg is None:
            expect = g
        else:
            g["tip_radius"] = float(cfg["tip_radius_mm"])
            g["tip_angle_rad"] = math.radians(float(cfg["tip_angle_deg"]))
            g["tip_length"] = g["tip_radius"] * g["tip_angle_rad"]
            g["straight_tip_length"] = g["tip_length"]
            expect = g
        variant = {"B": "wire_tip_b_v1", "A": None, "C": None}[which]
        if which == "B":
            got = resolve_devices("simplified_research_v1", variant)["micro_guidewire"]
            ok = got == expect
        else:
            ok = expect["tip_radius"] == (2.0 if which == "A" else 20.0)
        check(f"T02-{which}", f"apply_tip({which!r}) 兼容性", ok,
              f"tip_radius={expect['tip_radius']}")


def t03_variant_unknown_key():
    from eve_bench.device_profile import DeviceProfileError, _apply_variant
    prof = {
        "devices": {
            "micro_guidewire": {
                "simulation_geometry": {"tip_radius_mm": 2.0},
                "manufacturer_nominal": {},
                "equivalent_mechanics": {},
                "numerical": {},
            }
        },
        "variants": {"bad": {"overrides": {"micro_guidewire": {
            "simulation_geometry": {"tip_radiuss_mm": 1.0}}}}},
    }
    raised = False
    try:
        _apply_variant(prof, "x", "bad")
    except DeviceProfileError:
        raised = True
    check("T03", "变体未知字段（拼写错误）被拒绝", raised)


def t04_illegal_pair():
    from eve_bench.device_profile import DeviceProfileError, validate_pairing
    raised = False
    try:
        validate_pairing("mirage_marathon_v1", "simplified_sphere_line_v1")
    except DeviceProfileError:
        raised = True
    check("T04", "mirage_marathon_v1 + sphere_line 非法配对拒绝", raised)


# ---------------------------------------------------------------- 单位/半径
def t05_units_and_radii():
    from research_config import resolve_research_config
    from collision_radius import profile_from_device, section_radius
    cfg = resolve_research_config()
    ok_cfg = (cfg["action"]["n_substeps"] == 44
              and abs(cfg["action"]["duration_effective_s"] - 0.132) < 1e-12
              and abs(cfg["action"]["controller_step_dt_s"] - 0.132) < 1e-12
              and cfg["physics"]["dt_simulation_s"] == 0.003
              and cfg["physics"]["contact_distance_mm"] == 0.02)
    import scene
    devs, _ = scene.build_devices("simplified_research_v1", False, "wire_tip_b_v1")
    prof = [profile_from_device(d) for d in devs]
    r_w = section_radius(prof[0], 0.0), section_radius(prof[0], prof[0].length)
    r_c = section_radius(prof[1], 0.0), section_radius(prof[1], prof[1].length)
    ok_r = (abs(r_w[0] - 0.1015) < 1e-12 and abs(r_w[1] - 0.1015) < 1e-12
            and abs(r_c[0] - 0.25) < 1e-12 and abs(r_c[1] - 0.25) < 1e-12)
    vel_ok = all(tuple(d.velocity_limit) == (40.0, 3.14) for d in devs)
    check("T05", "动作/物理单位与安全半径与 SOFA 几何一致",
          ok_cfg and ok_r and vel_ok,
          f"44/0.132s radii={r_w}/{r_c} vel={[d.velocity_limit for d in devs]}")
    from research_config import resolve_research_config as _rrc
    a = _rrc(verify_assets=False)
    b = _rrc(verify_assets=True)
    check("T05b", "config_hash 不随资产校验开关变化（避免假版本差异）",
          a["config_hash"] == b["config_hash"]
          and "assets" not in a and bool(b.get("assets")),
          f"hash={a['config_hash'][:12]}")


# ---------------------------------------------------------------- 路径接口
def _write_task(tmp: Path, arr: np.ndarray, units="mm", sha_override=None,
                length_override=None, start_override=None):
    p = tmp / "path.npy"
    np.save(p, arr)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(arr, axis=0), axis=1))])
    task = {
        "schema": "multi_path_long_range_task_v1",
        "task_id": "unit_test",
        "reference_path": {
            "branch": "brain_branch_x",
            "file": "path.npy",
            "sha256": sha_override or _sha(p),
            "units": units,
            "length_mm": float(s[-1]) if length_override is None else length_override,
            "start_mm": arr[0].tolist() if start_override is None else start_override,
            "end_mm": arr[-1].tolist(),
            "goal_mm": arr[-1].tolist(),
        },
        "branch_set": ["brain_branch_x"],
        "junctions": [],
        "junction_checks": [],
        "arrival": {"radius_mm": 2.0, "arc_back_mm": 2.0,
                    "lateral_max_mm": 1.0, "target_branch": "brain_branch_x",
                    "topology_required": False},
        "budget": {"max_nav_steps": 10, "max_wall_min": 1,
                   "checkpoint_arcs_mm": []},
    }
    tp = tmp / "task.json"
    tp.write_text(json.dumps(task), encoding="utf-8")
    return tp


def t06_runner_path_guards():
    import runner_mp as R
    base = np.stack([np.linspace(0, 10, 51), np.zeros(51), np.zeros(51)], 1)
    cases = []
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        old = R._ENDO
        R._ENDO = td
        try:
            for name, arr, kw in (
                ("valid", base, {}),
                ("nan", np.where(np.arange(51)[:, None] == 25, np.nan, base), {}),
                ("dup", np.vstack([base[:25], base[24:]]), {}),
                ("bad_sha", base, {"sha_override": "0" * 64}),
                ("bad_len", base, {"length_override": 1.0}),
                ("bad_start", base, {"start_override": [9e9, 0, 0]}),
            ):
                tp = _write_task(td, arr, **kw)
                try:
                    R.load_reference(json.loads(tp.read_text()), verify_sha=True)
                    cases.append((name, True))
                except Exception:
                    cases.append((name, False))
        finally:
            R._ENDO = old
    got = dict(cases)
    ok = (got["valid"] is True and got["nan"] is False and got["dup"] is False
          and got["bad_sha"] is False and got["bad_len"] is False
          and got["bad_start"] is False)
    check("T06", "runner 参考路径拒绝 NaN/重复点/错误哈希/长度/起点", ok, f"{got}")


def t07_training_path_guards():
    from eve_bench.pathfinder import ReferencePathFinder, ReferencePathSet
    base = np.stack([np.linspace(0, 10, 51), np.zeros(51), np.zeros(51)], 1)
    outs = {}
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        p = td / "x.npy"
        np.save(p, base)
        ReferencePathFinder(object(), object(), 5, str(p), path_unit="mm")
        outs["valid"] = True
        bad = {}
        np.save(p, np.where(np.arange(51)[:, None] == 25, np.nan, base))
        try:
            ReferencePathFinder(object(), object(), 5, str(p), path_unit="mm")
            bad["nan"] = False
        except ValueError:
            bad["nan"] = True
        np.save(p, np.vstack([base[:25], base[24:]]))
        try:
            ReferencePathFinder(object(), object(), 5, str(p), path_unit="mm")
            bad["dup"] = False
        except ValueError:
            bad["dup"] = True
        np.save(p, np.zeros((0, 3)))
        try:
            ReferencePathFinder(object(), object(), 5, str(p), path_unit="mm")
            bad["empty"] = False
        except ValueError:
            bad["empty"] = True
        # ReferencePathSet：临时 manifest + NaN 路径
        import eve_bench.pathfinder as PF
        old_root = PF.ENDO_ROOT
        PF.ENDO_ROOT = td
        try:
            nanp = td / "nan.npy"
            np.save(nanp, np.where(np.arange(51)[:, None] == 25, np.nan, base))
            man = {
                "schema_version": "reference_path_manifest_v2",
                "units": "mm", "path_kind": "unit_test",
                "ca_dfr_optimized": False,
                "curvature_constraint": {"kappa_p95_1_per_mm_max": 10},
                "paths": [{"branch": "b1", "out": "nan.npy",
                           "goal_mm": base[-1].tolist(), "n_points": 51,
                           "sha256": _sha(nanp), "status": "ok"}],
            }
            mp = td / "manifest.json"
            mp.write_text(json.dumps(man), encoding="utf-8")
            try:
                ReferencePathSet(object(), object(), 5, manifest_file=str(mp),
                                 split="all")
                bad["set_nan"] = False
            except ValueError:
                bad["set_nan"] = True
        finally:
            PF.ENDO_ROOT = old_root
    ok = outs["valid"] and all(bad.values())
    check("T07", "训练路径入口拒绝 NaN/重复点/空路径（单路径与集合）", ok,
          f"{bad}")
    from reference_path import BranchSet
    bad_branch = False
    try:
        BranchSet(["brain_branch_not_exist"])
    except Exception:
        bad_branch = True
    check("T07b", "非法分支 ID 被拒绝", bad_branch)


# ---------------------------------------------------------------- MP/Env
class _Q:
    def __init__(self):
        self.puts = 0
        self.closed = False

    def put(self, x):
        self.puts += 1

    def get(self, timeout=None):
        import queue as q
        raise q.Empty

    def close(self):
        self.closed = True


class _Ev:
    def set(self):
        pass


class _Proc:
    exitcode = None

    def kill(self):
        pass

    def join(self, timeout=None):
        pass

    def close(self):
        pass


def t08_mp_close():
    from eve.intervention.simulation.simulationmp import SimulationMP
    sim = SimulationMP(simulation=object(), step_timeout=0.01)
    sim._task_queue = _Q()
    sim._result_queue = _Q()
    sim._shutdown_event = _Ev()
    sim._sofa_process = _Proc()
    sim.close()
    sim.close()  # 幂等
    step_raised = reset_raised = False
    try:
        sim.step(np.zeros((2, 2)), 0.132)
    except RuntimeError:
        step_raised = True
    try:
        sim.reset(None, None, None, [])
    except RuntimeError:
        reset_raised = True
    check("T08", "SimulationMP close 幂等，关闭后 step/reset 显式失败",
          step_raised and reset_raised and sim._task_queue is None,
          f"step={step_raised} reset={reset_raised}")


def t09_latch_hard_stop():
    from sofabeamadapter_v33 import SofaBeamAdapter
    sim = object.__new__(SofaBeamAdapter)
    sim._safety_stopped = True
    sim._instruments_combined = None
    # 锁存后 step 必须直接返回，不得访问未初始化场景或抛错
    sim.step(np.zeros((2, 2)), 0.132)
    check("T09", "安全锁存后 SofaBeamAdapter.step 硬停止", True)


def t10_intervention_no_swallow():
    import ast
    import inspect
    import textwrap
    from eve.intervention import monoplanestatic as M
    src = textwrap.dedent(inspect.getsource(M.MonoPlaneStatic.step))
    tree = ast.parse(src)
    has_try = any(isinstance(n, ast.Try) for n in ast.walk(tree))
    check("T10", "MonoPlaneStatic.step 不捕获/吞掉物理异常", not has_try)


# ---------------------------------------------------------------- manifest
def t11_manifest_failure():
    import research_entry as RE
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        mp = td / "manifest.json"
        rc = RE.main(["--device-profile", "no_such_profile",
                      "--outdir", str(td / "out"),
                      "--write-manifest", str(mp)])
        d = json.loads(mp.read_text(encoding="utf-8")) if mp.exists() else {}
        ok = (rc == 3 and d.get("status") == "failed"
              and d.get("outcome") == "configuration_error"
              and d.get("exit_code") == 3
              and d.get("success") is False
              and str(d.get("stop_reason")).startswith("exception:")
              and d.get("error", {}).get("type") in (
                  "DeviceProfileError", "ResearchConfigError"))
        check("T11", "research_entry 初始化失败也写 manifest 并记录原因", ok,
              f"rc={rc} status={d.get('status')} "
              f"outcome={d.get('outcome')} reason={d.get('stop_reason')}")


def t12_manifest_success_fields():
    import research_entry as RE
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        mp = td / "manifest.json"
        rc = RE.main(["--outdir", str(td / "out"),
                      "--write-manifest", str(mp),
                      "--task-json", str(PRA3 / "tasks/task_A_branch_137.json")])
        d = json.loads(mp.read_text(encoding="utf-8"))
        dev = {x["name"]: x for x in d.get("device_actual", [])}
        ok = (rc == 0 and d.get("status") == "config_checked"
              and d.get("outcome") == "config_checked"
              and d.get("exit_code") == 0
              and d.get("stop_reason") == "config_only"
              and d["task"]["reference_path"]["sha_matches"] is True
              and abs(dev["micro_guidewire"]["radius_extremity_mm"] - 0.1015) < 1e-12
              and abs(dev["micro_catheter"]["radius_extremity_mm"] - 0.25) < 1e-12
              and d.get("resolved_config_hash")
              and (d.get("fingerprints") or {}).get("physical_config_hash"))
        check("T12", "research_entry 成功 manifest 含实际器械/任务/配置哈希", ok,
              f"rc={rc} status={d.get('status')}")


def t13_aggregator_exit():
    sys.path.insert(0, str(HERE.parent / "tools"))
    import run_all_tests as RA
    ok = (RA.aggregate([{"name": "a", "pass": 1, "fail": 0, "not_run": 0}]) == 0
          and RA.aggregate([{"name": "a", "pass": 0, "fail": 1, "not_run": 0}]) == 1
          and RA.aggregate([{"name": "a", "pass": 0, "fail": 0, "not_run": 1}]) == 1)
    check("T13", "测试总入口在 FAIL/NOT_RUN 时返回非零退出码", ok)


def main():
    tests = [t01_success_baseline_device_match, t02_apply_tip_compat,
             t03_variant_unknown_key, t04_illegal_pair, t05_units_and_radii,
             t06_runner_path_guards, t07_training_path_guards, t08_mp_close,
             t09_latch_hard_stop, t10_intervention_no_swallow,
             t11_manifest_failure, t12_manifest_success_fields,
             t13_aggregator_exit]
    for fn in tests:
        try:
            fn()
        except Exception as exc:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            check(fn.__name__, f"EXC {type(exc).__name__}", False, str(exc))
    out = {"summary": {"pass": RESULTS["pass"], "fail": RESULTS["fail"],
                       "not_run": RESULTS["not_run"]},
           "checks": RESULTS["checks"]}
    out_dir = Path(os.environ.get("EV_AUDIT_OUTDIR") or HERE.parent)
    out_dir.mkdir(parents=True, exist_ok=True)
    dest = out_dir / "OFFLINE_DEVICE_INTERFACE_RESULTS.json"
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"\n== device interface offline: {RESULTS['pass']} PASS / "
          f"{RESULTS['fail']} FAIL ==")
    print(f"[out] {dest}")
    raise SystemExit(0 if RESULTS["fail"] == 0 else 1)


if __name__ == "__main__":
    main()
