"""v2 运行入口：物理/安全/归档全部复用 runner_v3 + runner_mp，只替换控制器。

模式（环境变量 MECH_MODE）：
  ablation  消融实验（AblationController：材料上限小回撤 + 滚转 + 固定推进）
  tal       统一 TAL 恢复控制器（TALController：强制隔离历史 J2/J3）

启动时强制写 `versions_v2.json`（v2 计划书 §3.5）：控制器/runner/全部继承模块与资产的
SHA256、全部生效参数、legacy 禁用状态、Git HEAD 与工作区差异、Python 与 argv。
**写入失败或 legacy 未关闭 → 直接终止，不启动物理运行。**
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import signal
import subprocess
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[1]
_V1 = _ROOT / "diagnostics/dual_device_bifurcation_mechanism_v1"
_V3 = _ROOT / "diagnostics/practical_long_range_navigation_v3"
_V2C = _HERE / "controllers"
for _p in (_V2C, _V1 / "controllers", _V3, _ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import runner_v3                       # noqa: E402
import runner_mp                       # noqa: E402
from ablation_controller import AblationController   # noqa: E402
from tal_controller import TALController             # noqa: E402

MODE = os.environ.get("MECH_MODE", "ablation")
PLAN = None
CTRL = None


def _sha(p) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _git(*a):
    try:
        return subprocess.run(["git"] + list(a), cwd=str(_ROOT), capture_output=True,
                              text=True).stdout.strip()
    except Exception:
        return None


INHERIT = [
    "diagnostics/practical_long_range_navigation_v3/controller_v3.py",
    "diagnostics/practical_long_range_navigation_v1/controller_practical.py",
    "diagnostics/multi_path_long_range_validation_v1/controller_mp.py",
    "diagnostics/multi_path_long_range_validation_v1/runner_mp.py",
    "diagnostics/multi_path_long_range_validation_v1/branch_entry.py",
    "diagnostics/long_range_dual_nav_v3/controller_v4.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/sofabeamadapter_v33.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/vessel_safety_v4.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/reference_path.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/instrument_kinematics.py",
    "config/device_profile.json",
    "repositories/stEVE_bench/eve_bench/device_profile.py",
]


def _factory(*args, **kwargs):
    global CTRL
    common = dict(
        prac_mode=os.environ.get("PRAC_MODE", "prep"),
        prep_mm=runner_v3._f("PRAC_PREP_MM", 8.0),
        probe_omega=runner_v3._f("PRAC_PROBE_OMEGA", 2.4),
        probe_steps=runner_v3._i("PRAC_PROBE_STEPS", 2),
        align_tol=runner_v3._f("PRAC_ALIGN_TOL", 0.22),
        align_max=runner_v3._i("PRAC_ALIGN_MAX", 8),
        creep_v=runner_v3._f("PRAC_CREEP_V", 2.0),
        creep_after_mm=runner_v3._f("PRAC_AFTER_MM", 2.5),
        actuator=os.environ.get("PRAC_ACTUATOR", "both"),
        cath_exposure_mm=runner_v3._f("PRAC_CATH_EXPO", 2.5),
        deadband=runner_v3._f("PRAC_DEADBAND", 0.20),
        g_min=runner_v3._f("PRAC_G_MIN", 0.15),
        servo=os.environ.get("PRAC_SERVO", "roll_error"),
        score_target=runner_v3._f("PRAC_SCORE_TARGET", 0.35),
        j2=dict(runner_v3.J2_CFG), jx=dict(runner_v3.JX_CFG), **kwargs)
    if MODE == "tal":
        c = TALController(*args, **common)
        # 硬隔离验收：历史 J2/J3 必须彻底关闭
        assert c.j2_names == (), f"legacy j2_names 未关闭: {c.j2_names}"
        assert str(c.j2p.get("plan")) == "off", f"legacy plan: {c.j2p.get('plan')}"
        CTRL = c
        return c
    c = AblationController(*args, plan=PLAN, **common)
    CTRL = c
    return c


runner_mp.MPController = _factory


class NavV2(runner_v3.MPNavV2):
    def _log_versions(self) -> None:
        info = {
            "schema": "dual_device_bifurcation_mechanism_v2_versions_v1",
            "mode": MODE,
            "argv": sys.argv,
            "cwd": os.getcwd(),
            "python": sys.executable,
            "git": {"head": _git("rev-parse", "HEAD"),
                    "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
                    "status_short": _git("status", "--short"),
                    "diff_stat": _git("diff", "--stat")},
            "own_modules": {},
            "inherited_modules": {},
            "env": {k: v for k, v in os.environ.items()
                    if k.startswith(("PRAC_", "J2_", "J3_", "TAL_", "MECH_", "ABL_"))},
        }
        for rel in ("controllers/tal_controller.py", "controllers/ablation_controller.py",
                    "controllers/branch_state.py", "runner_mech_v2.py"):
            p = _HERE / rel
            if p.exists():
                info["own_modules"][rel] = {"path": str(p), "sha256": _sha(p)}
        for rel in INHERIT:
            p = _ROOT / rel
            if p.exists():
                info["inherited_modules"][rel] = {"sha256": _sha(p)}
        info["frozen_baseline_sha256"] = _sha(_HERE / "frozen_baseline.json")
        info["task_sha256"] = _sha(Path(self.task_path))
        if MODE == "tal" and CTRL is not None:
            info["tal_cfg"] = {k: CTRL.tal_cfg[k] for k in CTRL.tal_cfg}
            info["legacy_isolation"] = {
                "j2_names": list(CTRL.j2_names),
                "j2_plan": str(CTRL.j2p.get("plan")),
                "jx_names": {n: list(c.get("names") or ())
                             for n, c in CTRL.jx_cfg.items()},
                "legacy_calls": dict(CTRL.legacy_calls),
            }
        elif CTRL is not None:
            info["ablation_plan"] = CTRL.plan_cfg
        try:
            out = self.outdir / "versions_v2.json"
            out.write_text(json.dumps(info, ensure_ascii=False, indent=1,
                                      default=float), encoding="utf-8")
            if not out.exists():
                raise RuntimeError("versions_v2.json 未生成")
        except Exception as exc:                      # noqa: BLE001
            print(f"[v2] FATAL 版本记录失败，拒绝启动物理运行: {exc}", flush=True)
            raise SystemExit(2)
        if MODE == "tal":
            bad = [k for k, v in info.get("legacy_isolation", {}).items()
                   if k.endswith("_names") and v not in ([], {})]
            print(f"[v2] legacy isolation ok={not bad} j2_names={info['legacy_isolation']['j2_names']}"
                  f" plan={info['legacy_isolation']['j2_plan']}", flush=True)

    def _dump_j2(self) -> None:
        super()._dump_j2()
        try:
            if MODE == "tal":
                self.ctrl.dump_tal(self.outdir)
            else:
                self.ctrl.dump_mech(self.outdir)
        except Exception as exc:                     # noqa: BLE001
            print(f"[v2] dump failed: {exc}", flush=True)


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
    ap.add_argument("--max-jr-starts", type=int, default=0)      # legacy jr 禁用
    ap.add_argument("--max-jr-steps", type=int, default=0)
    ap.add_argument("--no-progress-window", type=int, default=80)
    ap.add_argument("--no-progress-gain", type=float, default=0.50)
    ap.add_argument("--no-progress-min-events", type=int, default=2)
    ap.add_argument("--no-entry-guard", action="store_true")
    args = ap.parse_args()
    if args.plan:
        os.environ["MECH_PLAN"] = args.plan
        PLAN = json.loads(Path(args.plan).read_text(encoding="utf-8"))
    signal.signal(signal.SIGINT, runner_v3._on_signal)
    signal.signal(signal.SIGTERM, runner_v3._on_signal)
    NavV2(args).run()


if __name__ == "__main__":
    main()
