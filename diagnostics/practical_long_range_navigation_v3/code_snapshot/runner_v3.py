"""Practical v2 运行入口：物理/安全/记录沿用 runner_mp，只替换控制器类。

相对 v1（runner_practical）的增量：
1. 控制器换成 `controller_v2.V2Controller`（J2 局部接管，其余继承 p2）；
2. **统一归档**：正常结束、SIGINT、SIGTERM、异常都走 `_finalize()`，
   避免再出现 p4/p5 被停止后缺 run_nav.json 的情况；
3. 额外落盘 `j2_events.jsonl`（J2 试验级证据）。

环境变量（除 PRAC_* 外新增）：
  J2_PLAN=phase|long|ratchet|off   J2_HANDOVER=jam|pre   J2_ACT_S=77.4
  J2_MAX_STEPS=132  J2_ROLL_MAX=6  J2_ROLL_RAD=1.31  J2_ROLL_OMEGA=2.5
  J2_PUSH_V=1.0  J2_PUSH_STEPS=5  J2_EXPO=2.5  J2_LONG_EXPO=6.0
  J2_KEEP_EXPO=3.2  J2_RELEASE_V=-2.5  J2_RELEASE_DEPTH=0.55
  J2_ENTER_V=0.55  J2_ENTER_DEPTH=2.0  J2_DITHER_W=0.0
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
import traceback
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[1]
_V1 = _ROOT / "diagnostics/practical_long_range_navigation_v1"
_MP = _ROOT / "diagnostics/multi_path_long_range_validation_v1"
_V3 = _ROOT / "diagnostics/long_range_dual_nav_v3"
_CAND = _ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (_HERE, _V1, _MP, _V3, _CAND, _ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import runner_mp                       # noqa: E402
import runner_practical                # noqa: E402  (设置 sys.path / E_SCALE)
from controller_v3 import V3Controller  # noqa: E402


def _f(name, default):
    v = os.environ.get(name)
    return float(default) if v is None or v == "" else float(v)


def _i(name, default):
    v = os.environ.get(name)
    return int(default) if v is None or v == "" else int(v)


def _s(name, default):
    v = os.environ.get(name)
    return default if v is None or v == "" else str(v)


def _b(name, default):
    v = os.environ.get(name)
    if v is None or v == "":
        return bool(default)
    return str(v).strip().lower() in ("1", "true", "yes", "on")


def _j2_cfg():
    return {
        "plan": _s("J2_PLAN", "phase"),
        "handover": _s("J2_HANDOVER", "jam"),
        "act_s": _f("J2_ACT_S", 77.4),
        "pre_enter_depth": _f("J2_PRE_ENTER_DEPTH", 0.0),
        "max_steps": _i("J2_MAX_STEPS", 132),
        "roll_max": _i("J2_ROLL_MAX", 6),
        "roll_rad": _f("J2_ROLL_RAD", 1.31),
        "roll_omega": _f("J2_ROLL_OMEGA", 2.5),
        "push_v": _f("J2_PUSH_V", 1.0),
        "push_steps": _i("J2_PUSH_STEPS", 5),
        "probe_steps": _i("J2_PROBE_STEPS", 3),
        "dither_w": _f("J2_DITHER_W", 0.0),
        "expo_target": _f("J2_EXPO", 2.5),
        "long_expo": _f("J2_LONG_EXPO", 6.0),
        "keep_expo": _f("J2_KEEP_EXPO", 3.2),
        "cath_retract_v": _f("J2_CATH_RETRACT_V", -1.8),
        "cath_retract_steps": _i("J2_CATH_RETRACT_STEPS", 12),
        "release_v": _f("J2_RELEASE_V", -2.5),
        "release_depth": _f("J2_RELEASE_DEPTH", 0.55),
        "release_retreat_mm": _f("J2_RELEASE_RETREAT_MM", 0.55),
        "release_steps": _i("J2_RELEASE_STEPS", 8),
        "enter_v": _f("J2_ENTER_V", 0.55),
        "enter_depth": _f("J2_ENTER_DEPTH", 2.0),
        "enter_steps": _i("J2_ENTER_STEPS", 3),
        "enter_budget": _i("J2_ENTER_BUDGET", 24),
        "enter_dither_w": _f("J2_ENTER_DITHER_W", 0.30),
        "deep_retry_steps": _i("J2_DEEP_RETRY_STEPS", 26),
    }


J2_CFG = _j2_cfg()

# J3 专用参数（只影响 J3，J2 仍用 J2_CFG；全部由环境变量显式给出）
JX_CFG = {
    "J2": dict(J2_CFG),
    "J3": {
        **{k: v for k, v in J2_CFG.items()},
        "names": ("J2", "J3"),
        "plan": _s("J3_PLAN", "phase"),
        "handover": _s("J3_HANDOVER", "jam"),
        "jam_min_depth": _f("J3_JAM_MIN_DEPTH", 0.25),
        "jam_pre_mm": _f("J3_JAM_PRE_MM", 0.80),
        "max_steps": _i("J3_MAX_STEPS", 110),
        "roll_max": _i("J3_ROLL_MAX", 5),
        "roll_rad": _f("J3_ROLL_RAD", 1.10),
        "push_v": _f("J3_PUSH_V", 0.9),
        "push_steps": _i("J3_PUSH_STEPS", 5),
        "enter_v": _f("J3_ENTER_V", 0.50),
        "enter_budget": _i("J3_ENTER_BUDGET", 26),
        "enter_timeout_push": _b("J3_ENTER_TIMEOUT_PUSH", True),
        "enter_budget_refresh": _i("J3_ENTER_REFRESH", 2),
        "release_require_all_outlets": _b("J3_RELEASE_ALL_OUTLETS", True),
        "release_half_roll_on_partial": _b("J3_HALF_ROLL", True),
        "require_sustained": _b("J3_REQUIRE_SUSTAINED", True),
        "entry_sustained_mm": _f("J3_SUSTAINED_MM", 0.30),
        "cfm_tol_mm": _f("J3_CFM_TOL", 0.10),
        "eval_tol_mm": _f("J3_EVAL_TOL", 0.10),
        "corridor_tol_mm": 0.0,
        "deep_enter_depth": _f("J3_DEEP_DEPTH", 3.50),
        "deep_enter_lead_mm": _f("J3_DEEP_LEAD", 0.30),
        "deep_enter_align_deg": _f("J3_DEEP_ALIGN", 45.0),
        "expo_target": _f("J3_EXPO", 2.5),
        "long_expo": _f("J3_LONG_EXPO", 6.0),
        "keep_expo": _f("J3_KEEP_EXPO", 3.2),
    },
}


def _factory(*args, **kwargs):
    return V3Controller(
        *args,
        prac_mode=os.environ.get("PRAC_MODE", "prep"),
        prep_mm=_f("PRAC_PREP_MM", 8.0),
        probe_omega=_f("PRAC_PROBE_OMEGA", 2.4),
        probe_steps=_i("PRAC_PROBE_STEPS", 2),
        align_tol=_f("PRAC_ALIGN_TOL", 0.22),
        align_max=_i("PRAC_ALIGN_MAX", 8),
        creep_v=_f("PRAC_CREEP_V", 2.0),
        creep_after_mm=_f("PRAC_AFTER_MM", 2.5),
        actuator=os.environ.get("PRAC_ACTUATOR", "wire"),
        cath_exposure_mm=_f("PRAC_CATH_EXPO", 2.5),
        deadband=_f("PRAC_DEADBAND", 0.20),
        g_min=_f("PRAC_G_MIN", 0.15),
        servo=os.environ.get("PRAC_SERVO", "roll_error"),
        score_target=_f("PRAC_SCORE_TARGET", 0.35),
        j2=dict(J2_CFG), jx=dict(JX_CFG),
        **kwargs)


runner_mp.MPController = _factory


class MPNavV2(runner_mp.MPNav):
    """统一归档：任何退出路径都写 run_nav.json / actions.csv / npz。"""

    def _log_versions(self) -> None:
        """固定并记录本轮实际加载的源码版本（防止 fixed/默认版本混用）。"""
        import hashlib
        import controller_v3
        import runner_v3
        import controller_practical as cp
        try:
            from controller_mp import MPController as _MPC
        except Exception:
            _MPC = None
        info = {
            "python": sys.executable,
            "sys_path_head": sys.path[:6],
            "controller_v3": {"file": controller_v3.__file__,
                              "sha256": hashlib.sha256(
                                  open(controller_v3.__file__, "rb").read()
                              ).hexdigest()},
            "runner_v3": {"file": runner_v3.__file__,
                          "sha256": hashlib.sha256(
                              open(runner_v3.__file__, "rb").read()).hexdigest()},
            "controller_practical": cp.__file__,
            "mp_controller": getattr(_MPC, "__module__", None),
            "env": {k: v for k, v in os.environ.items()
                    if k.startswith(("PRAC_", "J2_", "J3_"))},
            "jx_cfg": JX_CFG,
        }
        try:
            (self.outdir / "versions.json").write_text(
                json.dumps(runner_mp._jsonable(info), ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception:
            pass
        print("[v3] controller_v3 sha256=%s file=%s"
              % (info["controller_v3"]["sha256"][:16],
                 info["controller_v3"]["file"]), flush=True)

    def _dump_j2(self) -> None:
        try:
            ev = getattr(self.ctrl, "j2_events", None) or []
            with open(self.outdir / "j2_events.jsonl", "w", encoding="utf-8") as fh:
                for e in ev:
                    fh.write(json.dumps(runner_mp._jsonable(e),
                                        ensure_ascii=False) + "\n")
            st = getattr(self.ctrl, "j2", None)
            (self.outdir / "j2_final_state.json").write_text(
                json.dumps(runner_mp._jsonable(
                    {"active": st is not None,
                     "state": st,
                     "done": getattr(self.ctrl, "j2_done", {}),
                     "cfg": J2_CFG,
                     "prac_events": getattr(self.ctrl, "prac_events", [])[-80:]}),
                    ensure_ascii=False, indent=1), encoding="utf-8")
        except Exception as exc:
            print(f"[v2] j2 dump failed: {exc}", flush=True)

    def run(self):
        self.t_start = time.time()
        self.preflight()
        self._log_health("start", -1)
        _STATE["nav"] = self
        self._log_versions()
        # SOFA 在初始化时会安装自己的 SIGINT 处理器（打印回溯后终止），这里重新注册，
        # 但真正的停止通道是 STOP 文件 / 置位（见 controller_v2.step）。
        try:
            signal.signal(signal.SIGINT, _on_signal)
            signal.signal(signal.SIGTERM, _on_signal)
        except Exception:
            pass
        try:
            self.navigate()
        except KeyboardInterrupt:
            self.stop_reason = "interrupted"
            print("[v2] SIGINT/SIGTERM（强制）→ 统一归档", flush=True)
        except Exception as exc:                      # noqa: BLE001
            self.stop_reason = f"exception:{type(exc).__name__}"
            traceback.print_exc()
        finally:
            self.timing["run_s"] = time.time() - self.t_start
            try:
                self.safety_trace.extend(
                    self.sim._safety_trace[len(self.safety_trace):])
            except Exception:
                pass
            self._dump_j2()
            try:
                self._finalize()
            except Exception:                          # noqa: BLE001
                traceback.print_exc()


_STATE = {"nav": None}


def _on_signal(signum, frame):                        # noqa: ARG001
    """第一次信号：置位，让控制器在下一个控制步内返回 stop（不在 SOFA 调用中抛异常）。
    第二次信号：强制 KeyboardInterrupt。"""
    nav = _STATE.get("nav")
    if nav is not None and not getattr(nav, "_sigint_seen", False):
        nav._sigint_seen = True
        try:
            nav.ctrl.request_interrupt()
        except Exception:
            pass
        print(f"[v2] signal {signum} → 请求下一步干净停止", flush=True)
        return
    raise KeyboardInterrupt(f"signal {signum}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True)
    ap.add_argument("--outdir", required=True)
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
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    MPNavV2(args).run()


if __name__ == "__main__":
    main()
