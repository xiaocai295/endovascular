"""修复前最小失败复现（只用 HEAD 源码，不改工作区）。

复现 F01/F02/F03/F04/F05 的历史缺陷，输出到
`diagnostics/interface_residual_closure_v1/logs/pre_fix_repro.log`。
"""
from __future__ import annotations

import ast
import json
import subprocess
import sys
import tempfile
import textwrap
import traceback
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
CLOSURE = HERE.parent
ROOT = CLOSURE.parents[1]
LOG = CLOSURE / "logs/pre_fix_repro.log"
LOG.parent.mkdir(parents=True, exist_ok=True)
LINES = []


def say(msg=""):
    print(msg)
    LINES.append(str(msg))


def old_source(rel):
    return subprocess.check_output(["git", "show", f"HEAD:{rel}"], cwd=ROOT,
                                   text=True)


def load_old_module(rel, name):
    src = old_source(rel)
    mod = type(sys)(name)
    mod.__file__ = str(ROOT / rel)
    exec(compile(src, mod.__file__, "exec"), mod.__dict__)
    return mod


def repro_f01():
    rel = "repositories/stEVE/eve/intervention/simulation/simulationmp.py"
    src = old_source(rel)
    tree = ast.parse(src)
    node = next(n for n in ast.walk(tree)
                if isinstance(n, ast.FunctionDef)
                and n.name == "_update_properties")
    fn_src = textwrap.dedent(ast.get_source_segment(src, node))
    ns = {}
    exec(compile(fn_src, rel, "exec"), ns)
    old_update = ns["_update_properties"]

    class Q:
        def __init__(self):
            self.puts = []

        def put(self, item):
            self.puts.append(item)

    class Dummy:
        def __init__(self):
            self._task_queue = Q()
            self.simulation_error = False
            self.step_timeout = 0.01
            self._dof_positions = "OLD"
            self._inserted_lengths = "OLD"
            self._rotations = "OLD"

        def _get_result(self, timeout, default_value=-1):
            # 模拟第一次 RPC 超时：_kill_sofa_process 已把队列置 None
            self._task_queue = None
            self.simulation_error = True
            return default_value

        def _invalidate_properties(self):
            self._dof_positions = None
            self._inserted_lengths = None
            self._rotations = None

    d = Dummy()
    try:
        old_update(d)
        say("[F01] 旧实现未抛异常（与缺陷描述不符）")
        return False
    except AttributeError as exc:
        say(f"[F01] 旧实现按预期抛 AttributeError 掩盖真实超时: {exc}")
        say(f"[F01] 此时 simulation_error={d.simulation_error}，"
            f"属性={d._dof_positions}/{d._inserted_lengths}/{d._rotations}")
        return True


def repro_f02():
    import eve_bench.run_manifest as RM
    try:
        RM.write_run_manifest(None, {"schema": "x"})
        say("[F02] 旧调用未抛异常（与缺陷描述不符）")
        return False
    except TypeError as exc:
        say(f"[F02] 未提供 manifest 路径时 Path(None) 复现: {exc}")
    rel = "diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py"
    mod = load_old_module(rel, "old_research_entry")
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        rc = mod.main(["--outdir", str(out)])
        files = sorted(p.name for p in out.iterdir()) if out.is_dir() else []
        say(f"[F02] 旧入口 rc={rc} outdir_files={files}")
        return rc != 0 and "run_manifest.json" not in files


class _Ctrl:
    def __init__(self):
        self.xtip = SimpleNamespace(value=[0.1, 0.0])
        self.rotationInstrument = SimpleNamespace(value=[0.3, 0.4])


class _Sim:
    def __init__(self, latch):
        self._instruments_combined = SimpleNamespace(m_ircontroller=_Ctrl())
        self._initial_safety_info = {"ok": True, "min_surface_gap": 1.5}
        self._num_collis_points = 3002
        self._safety_trace = []
        self._safety_stopped = False
        self.simulation_error = False
        self._latch = latch

    def instrument_tips(self):
        return [{"tip_pos_mm": [0, 0, 0], "tip_tangent": [0, 0, 1]}] * 2

    def step(self, action, duration):
        self._safety_trace.append({"ok": True, "min_surface_gap": 1.5})
        if self._latch:
            self._safety_stopped = True

    def close(self):
        pass


def repro_f03():
    rel = "diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py"
    mod = load_old_module(rel, "old_research_entry_f03")
    mod.build_research_scene = lambda cfg, seed: SimpleNamespace(
        sim=_Sim(True), meta={"fake": True}, devices=[object(), object()])
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        mp = Path(td) / "run_manifest.json"
        rc = mod.main(["--outdir", str(out), "--write-manifest", str(mp),
                       "--build-scene", "--confirm-physics", "--steps", "2"])
        m = json.loads(mp.read_text(encoding="utf-8"))
        say(f"[F03] 安全锁存后旧入口 rc={rc} status={m.get('status')} "
            f"stop_reason={m.get('stop_reason')}")
        return rc == 0 and m.get("status") == "ok"


class _OldMockSim(_Sim):
    def __init__(self):
        super().__init__(False)
        self._plan = None
        self._i = 0

    def step(self, action, duration):
        item = self._plan[self._i]
        self._i += 1
        self._instruments_combined.m_ircontroller.xtip.value = list(item["xtips_mm"])
        self._instruments_combined.m_ircontroller.rotationInstrument.value = list(
            item["rotations_rad"])
        self._tips = [
            {"tip_pos_mm": list(item["tip_pos_mm"]),
             "tip_tangent": list(item["tip_tangent"])},
            {"tip_pos_mm": list(item["cath_tip_pos_mm"]),
             "tip_tangent": list(item["cath_tip_tangent"])},
        ]
        gap = (item.get("safety") or {}).get("min_surface_gap")
        self._safety_trace.append({"ok": True, "min_surface_gap": gap})

    def instrument_tips(self):
        return self._tips


def _fake_old_scene(pre, plan):
    sim = _OldMockSim()
    sim._plan = plan
    sim._instruments_combined.m_ircontroller.xtip.value = list(
        pre["initial_xtips_mm"])
    sim._instruments_combined.m_ircontroller.rotationInstrument.value = list(
        pre["initial_rotations_rad"])
    sim._tips = [{"tip_pos_mm": list(t["tip_pos_mm"]),
                  "tip_tangent": list(t["tip_tangent"])}
                 for t in pre["initial_tips"]]
    return SimpleNamespace(sim=sim, meta={"fake": True},
                           devices=[object(), object()])


def repro_f04():
    rel = "diagnostics/device_interface_final_audit/tools/physical_prefix_regression.py"
    mod = load_old_module(rel, "old_physical_prefix")
    src_dir = (ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal")
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        run = tmp / "run"
        run.mkdir()
        for name in ("preflight.json", "task_used.json", "run_nav.json",
                     "actions.csv"):
            (run / name).write_bytes((src_dir / name).read_bytes())
        lines = (run / "actions.csv").read_text(encoding="utf-8").splitlines()
        (run / "actions.csv").write_text("\n".join(lines[:5]) + "\n",
                                         encoding="utf-8")
        import research_config as RC
        orig_build, orig_desc = RC.build_research_scene, RC.describe_research_devices
        plan = []
        for r in json.loads((run / "run_nav.json").read_text())["records"]:
            if int(r["step"]) in (1, 2, 3):
                plan.append(r)
        plan.sort(key=lambda r: int(r["step"]))
        RC.build_research_scene = (lambda cfg, seed:
                                   _fake_old_scene(
                                       json.loads((run / "preflight.json")
                                                  .read_text()), plan))
        RC.describe_research_devices = lambda cfg: []
        try:
            out = tmp / "old_result.json"
            rc = mod.main(["--run-dir", str(run), "--steps", "10",
                           "--out", str(out)])
            d = json.loads(out.read_text(encoding="utf-8"))
        finally:
            RC.build_research_scene = orig_build
            RC.describe_research_devices = orig_desc
        say(f"[F04] 请求 10 步但只有 3 个动作：旧工具 rc={rc} "
            f"steps_requested={d.get('steps_requested')} "
            f"status={d.get('status')} pass={d.get('pass')} fail={d.get('fail')}")
        return rc == 0 and d.get("steps_requested") == 3 and d.get("status") == "ok"


def repro_f05():
    rel = "diagnostics/device_interface_final_audit/tools/run_all_tests.py"
    mod = load_old_module(rel, "old_run_all")
    parsed = mod._parse("no test summary here")
    agg_zero = mod.aggregate([{"name": "x", "pass": 0, "fail": 0,
                               "not_run": 0, "required": True}])
    say(f"[F05] 无法解析时旧 _parse={parsed}；0/0/0 时旧 aggregate={agg_zero}")
    return parsed == {"pass": 0, "fail": 0, "not_run": 0} and agg_zero == 0


def main():
    results = {}
    for name, fn in (("F01", repro_f01), ("F02", repro_f02),
                     ("F03", repro_f03), ("F04", repro_f04),
                     ("F05", repro_f05)):
        try:
            results[name] = bool(fn())
        except Exception as exc:  # noqa: BLE001
            results[name] = False
            say(f"[{name}] 复现脚本异常: {type(exc).__name__}: {exc}")
            say(traceback.format_exc()[-1500:])
    say("")
    say(f"复现结果: {json.dumps(results, ensure_ascii=False)}")
    LOG.write_text("\n".join(LINES) + "\n", encoding="utf-8")
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
