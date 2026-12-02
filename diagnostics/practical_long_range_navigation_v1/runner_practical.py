"""Practical v1 运行入口：复用 runner_mp 的物理/安全/记录，只替换控制器类。

不修改任何历史文件：`runner_mp.MPController` 在本进程内被替换为
`controller_practical.PracticalController`（构造签名兼容）。参数经环境变量注入，
命令行参数与 runner_mp 完全一致。

环境变量：
  PRAC_MODE           prep | off                     （默认 prep）
  PRAC_PREP_MM        分叉前开始协议的弧长距离        （默认 10.5）
  PRAC_PROBE_OMEGA    标定滚转角速度 rad/s            （默认 2.4）
  PRAC_PROBE_STEPS    每向标定步数                    （默认 2）
  PRAC_ALIGN_TOL      对准容差 rad                    （默认 0.22）
  PRAC_ALIGN_MAX      对准最大步数                    （默认 8）
  PRAC_CREEP_V        穿分叉推进速度 mm/s             （默认 0.9）
  PRAC_AFTER_MM       越过分叉多少 mm 后交回常规       （默认 2.5）
  PRAC_ACTUATOR       wire | both                     （默认 wire）
  PRAC_CATH_EXPO      协议期间导管‑导丝材料伸出目标 mm （默认 3.0）
  PRAC_DEADBAND       滚转修正死区 rad                （默认 0.20）
  PRAC_G_MIN          判定“滚转有效”的最小传递增益     （默认 0.15）
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[1]
_MP = _ROOT / "diagnostics/multi_path_long_range_validation_v1"
_V3 = _ROOT / "diagnostics/long_range_dual_nav_v3"
_CAND = _ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (_HERE, _MP, _V3, _CAND, _ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import runner_mp                      # noqa: E402
from controller_practical import PracticalController  # noqa: E402


def _apply_e_scale() -> float:
    """可选的导丝等效弯曲刚度对照（单因素：只改 E，不改几何/直径/接触/安全）。

    只在 PRAC_E_SCALE != 1 时生效，并在 run_meta 里通过 argv/环境变量可追溯。
    依据：当前 423.6 MPa 是把 0.36 mm/43 MPa 器械按 E·d⁴ 折算到 0.203 mm 的等效值，
    比同直径镍钛丝（≈40 GPa）软约两个数量级，是本轮“分叉嵴把导丝拨进侧支”的
    直接候选因素之一。
    """
    s = float(os.environ.get("PRAC_E_SCALE", "1.0") or 1.0)
    if abs(s - 1.0) < 1e-9:
        return 1.0
    scene = runner_mp._scene
    orig = scene.resolve_devices

    def _patched(profile, _o=orig, _s=s):
        d = _o(profile)
        g = d["micro_guidewire"]
        g["young_modulus_tip"] = float(g["young_modulus_tip"]) * _s
        g["young_modulus_straight"] = float(g["young_modulus_straight"]) * _s
        return d

    scene.resolve_devices = _patched
    return s


E_SCALE = _apply_e_scale()


def _f(name, default):
    v = os.environ.get(name)
    return float(default) if v is None or v == "" else float(v)


def _i(name, default):
    v = os.environ.get(name)
    return int(default) if v is None or v == "" else int(v)


def _factory(*args, **kwargs):
    return PracticalController(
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
        cath_exposure_mm=_f("PRAC_CATH_EXPO", 3.0),
        deadband=_f("PRAC_DEADBAND", 0.20),
        g_min=_f("PRAC_G_MIN", 0.15),
        servo=os.environ.get("PRAC_SERVO", "roll_error"),
        score_target=_f("PRAC_SCORE_TARGET", 0.35),
        **kwargs)


runner_mp.MPController = _factory

if __name__ == "__main__":
    runner_mp.main()
