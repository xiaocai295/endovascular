"""机制实验入口：物理 / 安全层 / 记录 / 冻结任务全部复用 runner_v3 + runner_mp。

相对 runner_v3 的唯一差异：
1. 控制器换成 `mech_controller.MechController`（前缀行为仍由 V3Controller 原样生成，
   只在 J2 接管瞬间执行脚本化局部协议）；
2. 额外落盘 `mech_trace.jsonl` / `mech_events.json`（段级与试验级指标）。

不修改：scene / sofabeamadapter / vessel_safety / runner_mp 的任何一行。
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[1]
_V3 = _ROOT / "diagnostics/practical_long_range_navigation_v3"
for _p in (_HERE / "controllers", _V3, _ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import runner_v3                       # noqa: E402  (设置 sys.path / 分叉表 / 版本记录)
import runner_mp                       # noqa: E402
from mech_controller import MechController  # noqa: E402
from fsm_controller import FSMController    # noqa: E402

PLAN = None
USE_FSM = os.environ.get("MECH_CONTROLLER", "script") == "fsm"


def _load_plan() -> dict:
    p = os.environ.get("MECH_PLAN")
    if not p:
        return {}
    return json.loads(Path(p).read_text(encoding="utf-8"))


def _factory(*args, **kwargs):
    cls = FSMController if USE_FSM else MechController
    kw = dict(
        prac_mode=os.environ.get("PRAC_MODE", "prep"),
        prep_mm=runner_v3._f("PRAC_PREP_MM", 8.0),
        probe_omega=runner_v3._f("PRAC_PROBE_OMEGA", 2.4),
        probe_steps=runner_v3._i("PRAC_PROBE_STEPS", 2),
        align_tol=runner_v3._f("PRAC_ALIGN_TOL", 0.22),
        align_max=runner_v3._i("PRAC_ALIGN_MAX", 8),
        creep_v=runner_v3._f("PRAC_CREEP_V", 2.0),
        creep_after_mm=runner_v3._f("PRAC_AFTER_MM", 2.5),
        actuator=os.environ.get("PRAC_ACTUATOR", "wire"),
        cath_exposure_mm=runner_v3._f("PRAC_CATH_EXPO", 2.5),
        deadband=runner_v3._f("PRAC_DEADBAND", 0.20),
        g_min=runner_v3._f("PRAC_G_MIN", 0.15),
        servo=os.environ.get("PRAC_SERVO", "roll_error"),
        score_target=runner_v3._f("PRAC_SCORE_TARGET", 0.35),
        j2=dict(runner_v3.J2_CFG), jx=dict(runner_v3.JX_CFG), **kwargs)
    if USE_FSM:
        return cls(*args, **kw)
    return cls(*args, plan=PLAN, **kw)


runner_mp.MPController = _factory


class MPNavMech(runner_v3.MPNavV2):
    def _dump_j2(self) -> None:
        super()._dump_j2()
        try:
            self.ctrl.dump_mech(self.outdir)
        except Exception as exc:                       # noqa: BLE001
            print(f"[mech] dump failed: {exc}", flush=True)


def main() -> None:
    global PLAN
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True)
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--plan", default=None)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device-profile", default="simplified_research_v1")
    ap.add_argument("--physics-profile", default="simplified_sphere_line_v1")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--step-dt", type=float, default=44 * 0.003)
    ap.add_argument("--track-window-mm", type=float, default=4.0)
    ap.add_argument("--tip", default="B", choices=["A", "B", "C"])
    ap.add_argument("--probe-arc-mm", type=float, default=8.0)
    ap.add_argument("--max-nav-steps", type=int, default=None)
    ap.add_argument("--max-wall-min", type=float, default=None)
    ap.add_argument("--carina-roll", type=int, default=None)
    ap.add_argument("--carina-v", type=float, default=None)
    ap.add_argument("--creep-v", type=float, default=None)
    ap.add_argument("--v-open", type=float, default=None)
    ap.add_argument("--v-open-max-s", type=float, default=None)
    ap.add_argument("--v-open-kappa", type=float, default=None)
    ap.add_argument("--endgame-from", type=float, default=None)
    ap.add_argument("--endgame-exposure-min", type=float, default=None)
    ap.add_argument("--endgame-cath-max-v", type=float, default=None)
    ap.add_argument("--ego-push-v", type=float, default=None)
    ap.add_argument("--ego-push-v-hi", type=float, default=None)
    ap.add_argument("--ego-max-cycles", type=int, default=None)
    ap.add_argument("--enter-depth-mm", type=float, default=0.50)
    ap.add_argument("--enter-steps", type=int, default=3)
    ap.add_argument("--max-jr-starts", type=int, default=6)
    ap.add_argument("--max-jr-steps", type=int, default=160)
    ap.add_argument("--no-progress-window", type=int, default=80)
    ap.add_argument("--no-progress-gain", type=float, default=0.50)
    ap.add_argument("--no-progress-min-events", type=int, default=2)
    ap.add_argument("--no-entry-guard", action="store_true")
    args = ap.parse_args()
    if args.plan:
        os.environ["MECH_PLAN"] = args.plan
    PLAN = _load_plan()
    signal.signal(signal.SIGINT, runner_v3._on_signal)
    signal.signal(signal.SIGTERM, runner_v3._on_signal)
    MPNavMech(args).run()


if __name__ == "__main__":
    main()
