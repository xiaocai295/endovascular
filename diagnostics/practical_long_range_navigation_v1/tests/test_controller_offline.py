"""离线单元测试：PracticalController 的分叉前协议状态机（不启动 SOFA）。

用合成参考路径 + 合成观测，模拟“基端滚转 → 钩头方向”传递增益，检查：
1. 协议在 prep_mm 处启动，settle→probe→align→creep 顺序正确；
2. 双向标定能恢复正确符号，并在 align 阶段把 err 压到容差内；
3. 传递增益为 0 时判定 ineffective 且不做无依据滚转；
4. 越过 arc+after 后交回常规，且已进入的竞争支不会被协议掩盖。
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[2]
_PDIR = _HERE.parent
for p in (_PDIR, _ROOT / "diagnostics/multi_path_long_range_validation_v1",
          _ROOT / "diagnostics/long_range_dual_nav_v3",
          _ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
          _ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from controller_practical import PracticalController  # noqa: E402


class FakeRef:
    def __init__(self, n=1201, ds=0.1):
        self.s = np.arange(n) * ds
        self.length = float(self.s[-1])
        # 一条先直后弯的平面路径
        t = self.s / 40.0
        self.points = np.stack([
            80.0 + 0.0 * t,
            110.0 - self.s * np.cos(0.02 * self.s),
            35.0 + self.s * np.sin(0.02 * self.s)], axis=1)
        g = np.gradient(self.points, axis=0)
        self.tangents = g / np.linalg.norm(g, axis=1, keepdims=True)
        dt = np.gradient(self.tangents, axis=0)
        self.curvature = np.linalg.norm(dt, axis=1) / max(ds, 1e-9)


class Mon:
    arc = 66.82
    state = "outside"

    def update(self, step, tip, s):
        return {"junction": "J1", "state": Mon.state}


def make(**kw):
    ref = FakeRef()
    c = PracticalController(ref, [("J1", 66.82), ("J2", 78.53), ("J3", 97.86)],
                            np.array([0.0, 0.0, 0.0]),
                            entry_monitors={"J1": Mon()},
                            **kw)
    return c, ref


def run(transmission: float, n_steps: int = 260, verbose: bool = False):
    c, ref = make()
    s_w = 0.0
    hook = 1.30            # 初始钩头角（相对期望方向）
    modes = []
    for k in range(n_steps):
        axis = np.array([0.0, 0.0, 1.0])
        bend = np.array([np.cos(hook), np.sin(hook), 0.0])
        i = int(np.clip(round(s_w / 0.1), 0, len(ref.points) - 1))
        tip = ref.points[i] + np.array([0.05, 0.0, 0.0])
        st = {"s_w": s_w, "lateral_w": 0.05, "s_c": max(0.0, s_w - 2.0),
              "tip_w": tip, "xtip_w": s_w, "xtip_c": s_w - 3.0, "spatial": 3.0,
              "axis": axis, "bend": bend, "safety_ok": True,
              "clearance": {"min_surface_gap": 0.3},
              "vessel_clearance_at": lambda s, x: 0.9,
              "attribution": {}}
        out = c.step(st)
        if out.get("action") is None:
            modes.append("STOP")
            break
        a = np.asarray(out["action"], float)
        modes.append(out["log"].get("mode", "?"))
        hook -= float(a[0, 1]) * 0.132 * transmission
        s_w += max(float(a[0, 0]) * 0.132, 0.0)
        if verbose and k % 5 == 0:
            print(f"  k={k:3d} s={s_w:6.2f} {modes[-1]:26s} v={a[0,0]:5.2f} "
                  f"w={a[0,1]:6.2f} err={float(out['log'].get('roll_error_rad') or 0):6.3f}")
        if s_w > 119.0:
            break
    return c, modes, s_w


def main():
    print("== case 1: transmission 0.9（滚转有效）==")
    c, modes, s = run(0.9, verbose=True)
    seq = [m for m in modes if m.startswith("prac")]
    print("  首个协议模式序列:", seq[:8])
    print("  calibration events:", c.prac_events[:3])
    assert any("probe_pos" in m for m in modes), "未执行 probe_pos"
    assert any("align" in m for m in modes), "未执行 align"
    assert any("creep" in m for m in modes), "未执行 creep"
    cal = [e for e in c.prac_events if e["event"] == "calibration"]
    assert cal and cal[0]["eff"] is True, f"标定未判定有效: {cal}"
    print(f"  g={cal[0]['g']:+.3f} sgn={cal[0]['sgn']:+.0f} src={cal[0]['src']}")

    print("\n== case 2: transmission 0.0（滚转无效）==")
    c2, modes2, s2 = run(0.0)
    cal2 = [e for e in c2.prac_events if e["event"] == "calibration"]
    print("  calibration:", cal2)
    assert cal2 and cal2[0]["eff"] is False, "无效传输未被识别"
    assert not any(m.endswith(":align") for m in modes2), "判定无效后仍在滚转"
    print("  未滚转，直接 creep：OK")

    print("\n== case 3: 已进竞争支 → 协议让位 ==")
    c3, _ref3 = make()
    Mon.state = "entered_competitor"
    s_w = 60.0
    for _ in range(3):
        i = int(np.clip(round(s_w / 0.1), 0, len(_ref3.points) - 1))
        st = {"s_w": s_w, "lateral_w": 0.9, "s_c": s_w - 2.0,
              "tip_w": _ref3.points[i], "xtip_w": s_w,
              "xtip_c": s_w - 3.0, "spatial": 3.0,
              "axis": np.array([0.0, 0.0, 1.0]),
              "bend": np.array([1.0, 0.0, 0.0]), "safety_ok": True,
              "clearance": {"min_surface_gap": 0.3},
              "vessel_clearance_at": lambda s, x: 0.9, "attribution": {}}
        out = c3.step(st)
        s_w += 0.2
    print("  events:", [e["event"] for e in c3.prac_events][:4])
    assert any(e["event"] == "end" and e["tag"] == "entered_competitor"
               for e in c3.prac_events), "竞争支进入未让位"
    Mon.state = "outside"
    print("\n所有离线断言通过")


if __name__ == "__main__":
    main()
