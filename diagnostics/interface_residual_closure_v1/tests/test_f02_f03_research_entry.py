"""F02/F03：research_entry 的 manifest 默认路径与 outcome/退出码语义。

全部离线：不启动 SOFA；场景入口用假 scene 注入。
"""
from __future__ import annotations

import json
import sys
import tempfile
import traceback
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT, CAND):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from _harness import Recorder  # noqa: E402

import research_entry as RE  # noqa: E402


class _Ctrl:
    def __init__(self):
        self.xtip = SimpleNamespace(value=[0.1, 0.0])
        self.rotationInstrument = SimpleNamespace(value=[0.3, 0.4])


class _FakeSim:
    def __init__(self, initial_ok=True, latch_at=None, error_at=None):
        self._instruments_combined = SimpleNamespace(m_ircontroller=_Ctrl())
        self._initial_safety_info = {"ok": bool(initial_ok),
                                     "min_surface_gap": 1.5}
        self._num_collis_points = 3002
        self._safety_trace = []
        self._safety_stopped = False
        self.simulation_error = False
        self._latch_at = latch_at
        self._error_at = error_at
        self.steps = 0
        self.closed = False

    def instrument_tips(self):
        return [{"tip_pos_mm": [0.0, 0.0, 0.0],
                 "tip_tangent": [0.0, 0.0, 1.0]},
                {"tip_pos_mm": [0.0, 0.0, 0.0],
                 "tip_tangent": [0.0, 0.0, 1.0]}]

    def step(self, action, duration):
        self.steps += 1
        self._safety_trace.append({"ok": True, "min_surface_gap": 1.5,
                                   "substep": self.steps})
        if self._latch_at == self.steps:
            self._safety_stopped = True
        if self._error_at == self.steps:
            self.simulation_error = True

    def close(self):
        self.closed = True


def _scene(**kwargs):
    return SimpleNamespace(sim=_FakeSim(**kwargs), meta={"fake": True},
                           devices=[object(), object()])


class _Patch:
    def __init__(self, fn):
        self.fn = fn

    def __enter__(self):
        self.orig = RE.build_research_scene
        RE.build_research_scene = self.fn

    def __exit__(self, *exc):
        RE.build_research_scene = self.orig


def _manifest(outdir: Path):
    return json.loads((outdir / "run_manifest.json").read_text(encoding="utf-8"))


def case_config_only(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        rc = RE.main(["--outdir", str(out)])
        m = _manifest(out)
        ok = (rc == 0 and (out / "run_manifest.json").is_file()
              and m["status"] == "config_checked"
              and m["outcome"] == "config_checked"
              and m["exit_code"] == 0
              and m["success"] is None
              and m["arrival_evaluated"] is False
              and m["execution_scope"]["physics_scene_built"] is False)
        rec.check("F02-default-manifest", "未传 --write-manifest 时默认落到输出目录",
                  ok, f"rc={rc} status={m.get('status')} path={out}")


def case_refuse_overwrite(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        assert RE.main(["--outdir", str(out)]) == 0
        before = (out / "run_manifest.json").read_bytes()
        rc = RE.main(["--outdir", str(out)])
        after = (out / "run_manifest.json").read_bytes()
        rec.check("F02-refuse-overwrite", "拒绝覆盖历史 run 目录/manifest",
                  rc == 3 and before == after,
                  f"rc={rc} bytes_equal={before == after}")


def case_bad_config(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        rc = RE.main(["--outdir", str(out), "--device-variant",
                      "no_such_variant"])
        m = _manifest(out)
        rec.check("F03-config-error", "错误配置 → 3 / configuration_error",
                  rc == 3 and m["outcome"] == "configuration_error"
                  and m["status"] == "failed" and m["success"] is False,
                  f"rc={rc} outcome={m.get('outcome')}")


def case_init_failure(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"

        def _boom(cfg, seed):
            raise RuntimeError("fake scene build failure")

        with _Patch(_boom):
            rc = RE.main(["--outdir", str(out), "--build-scene",
                          "--confirm-physics"])
        m = _manifest(out)
        rec.check("F03-infrastructure-error", "初始化基础设施失败 → 8",
                  rc == 8 and m["outcome"] == "infrastructure_error"
                  and m["status"] == "failed",
                  f"rc={rc} outcome={m.get('outcome')}")


def case_initial_safety(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        with _Patch(lambda cfg, seed: _scene(initial_ok=False)):
            rc = RE.main(["--outdir", str(out), "--build-scene",
                          "--confirm-physics", "--steps", "1"])
        m = _manifest(out)
        rec.check("F03-initial-safety", "初始安全无效 → 6 / safety_stopped",
                  rc == 6 and m["outcome"] == "safety_stopped"
                  and m["status"] == "safety_stopped"
                  and m["success"] is False
                  and m["safety_stopped"] is True,
                  f"rc={rc} outcome={m.get('outcome')} status={m.get('status')}")


def case_safety_latch(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        with _Patch(lambda cfg, seed: _scene(latch_at=2)):
            rc = RE.main(["--outdir", str(out), "--build-scene",
                          "--confirm-physics", "--steps", "5"])
        m = _manifest(out)
        rec.check("F03-safety-latch", "运行中安全锁存 → 6 且绝不返回成功",
                  rc == 6 and m["status"] == "safety_stopped"
                  and m["outcome"] == "safety_stopped"
                  and m["success"] is False
                  and m["stop_reason"] == "safety_latch",
                  f"rc={rc} status={m.get('status')} reason={m.get('stop_reason')}")


def case_sim_error(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        with _Patch(lambda cfg, seed: _scene(error_at=1)):
            rc = RE.main(["--outdir", str(out), "--build-scene",
                          "--confirm-physics", "--steps", "3"])
        m = _manifest(out)
        rec.check("F03-simulation-error", "仿真异常 → 7（不与基础设施混淆）",
                  rc == 7 and m["outcome"] == "simulation_error"
                  and m["status"] == "simulation_error"
                  and m["success"] is False,
                  f"rc={rc} outcome={m.get('outcome')}")


def case_steps_unverified(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        with _Patch(lambda cfg, seed: _scene()):
            rc = RE.main(["--outdir", str(out), "--build-scene",
                          "--confirm-physics", "--steps", "2"])
        m = _manifest(out)
        scope = m["execution_scope"]
        rec.check("F03-arrival-unverified",
                  "完成步数但未做到达评估 → 9（不冒充成功）",
                  rc == 9
                  and m["outcome"] == "steps_completed_arrival_unverified"
                  and m["status"] == "steps_completed"
                  and m["success"] is None
                  and m["arrival_evaluated"] is False
                  and scope["physics_steps_executed"] == 2
                  and scope["action_source"] == "zero_action_smoke"
                  and scope["closed_loop_controller_executed"] is False
                  and scope["action_sequence_executed"] is False,
                  f"rc={rc} outcome={m.get('outcome')} steps="
                  f"{scope.get('physics_steps_executed')}")


def case_scene_smoke(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"
        with _Patch(lambda cfg, seed: _scene()):
            rc = RE.main(["--outdir", str(out), "--build-scene",
                          "--confirm-physics", "--steps", "0"])
        m = _manifest(out)
        rec.check("F03-scene-smoke", "场景冒烟完成（0 步）→ 0",
                  rc == 0 and m["outcome"] == "scene_smoke_completed"
                  and m["status"] == "scene_smoke_completed",
                  f"rc={rc} outcome={m.get('outcome')}")


def case_cancelled(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "run"

        def _interrupt(cfg, seed):
            raise KeyboardInterrupt()

        with _Patch(_interrupt):
            rc = RE.main(["--outdir", str(out), "--build-scene",
                          "--confirm-physics"])
        m = _manifest(out)
        rec.check("F03-cancelled", "人工取消 → 130 / cancelled",
                  rc == 130 and m["outcome"] == "cancelled"
                  and m["status"] == "cancelled",
                  f"rc={rc} outcome={m.get('outcome')}")


def case_exit_code_map(rec):
    expected = {
        "config_checked": 0, "scene_smoke_completed": 0, "target_reached": 0,
        "configuration_error": 3, "not_reached": 5, "safety_stopped": 6,
        "simulation_error": 7, "infrastructure_error": 8,
        "steps_completed_arrival_unverified": 9, "cancelled": 130,
    }
    bad = {k: (v, RE.outcome_exit_code(k)) for k, v in expected.items()
           if RE.outcome_exit_code(k) != v}
    rec.check("F03-exit-code-map", "退出码语义固定且覆盖全部 outcome",
              not bad, f"mismatch={bad}")


def main() -> int:
    rec = Recorder("f02_f03_research_entry")
    try:
        case_config_only(rec)
        case_refuse_overwrite(rec)
        case_bad_config(rec)
        case_init_failure(rec)
        case_initial_safety(rec)
        case_safety_latch(rec)
        case_sim_error(rec)
        case_steps_unverified(rec)
        case_scene_smoke(rec)
        case_cancelled(rec)
        case_exit_code_map(rec)
    except Exception:  # noqa: BLE001
        rec.check("F02F03-harness", "测试脚本自身未崩溃", False,
                  traceback.format_exc()[-2000:])
    return rec.finish()


if __name__ == "__main__":
    raise SystemExit(main())
