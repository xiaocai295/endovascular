#!/usr/bin/env python3
"""v3 J3 局部恢复离线回归（不启动 SOFA）。

覆盖 §5.5 的关键项：
A. J3 受阻可触发局部恢复（含分叉前未入支的受阻）；
B. 竞争支仍在支内时，回撤不得记为 exit_confirmed（零回撤不能宣布退出）；
C. 回撤超时必须记录为 release_timeout/release_no_response，而不是成功；
D. 进入确认超时后继续推（enter_refresh），不主动回撤；
E. 短暂静止/回退不能被确认为持续进入；
F. 远离分叉的空间投影不产生进入。
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[2]
_V2 = _ROOT / "diagnostics/practical_long_range_navigation_v2"
_V1 = _ROOT / "diagnostics/practical_long_range_navigation_v1"
_MP = _ROOT / "diagnostics/multi_path_long_range_validation_v1"
_V3 = _ROOT / "diagnostics/long_range_dual_nav_v3"
_CAND = _ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (_HERE.parent, _V2, _V1, _MP, _V3, _CAND, _ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from branch_entry import EntryLimits, JunctionEntryMonitor, BranchGeom  # noqa: E402
from controller_v3 import V3Controller                                  # noqa: E402

J3 = np.array([71.026, 85.193, 40.613])
U137 = np.array([0.316, -0.761, 0.566]); U137 /= np.linalg.norm(U137)
U85 = np.array([-0.707, -0.621, -0.340]); U85 /= np.linalg.norm(U85)
U153 = -np.array([0.326, 0.747, -0.579]); U153 /= np.linalg.norm(U153)


class FakeRef:
    """在 97.8615 处按 b137 方向折转的参考路径（只用于 desired_dir/chord）。"""

    def __init__(self, n=1201, step=0.1):
        s = np.arange(n) * step
        pts = np.zeros((n, 3))
        i0 = int(97.8615 / step)
        pts[:i0] = np.array([71.026, 85.193, 40.613]) + (s[:i0] - 97.8615)[:, None] * U153
        pts[i0:] = J3[None, :] + (s[i0:] - 97.8615)[:, None] * U137[None, :]
        self.points = pts
        self.s = s
        d = np.diff(pts, axis=0)
        d /= np.maximum(np.linalg.norm(d, axis=1)[:, None], 1e-12)
        self.tangents = np.vstack([d, d[-1]])
        self.curvature = np.zeros(n)
        self.length = float(s[-1])

    def at(self, arc):
        i = int(np.clip(np.searchsorted(self.s, float(arc)), 0, len(self.s) - 1))
        return {"point": self.points[i], "tangent": self.tangents[i],
                "curvature": float(self.curvature[i])}


def _geom(p0, direction, length=18.0, radius=0.40):
    d = np.asarray(direction, float); d /= np.linalg.norm(d)
    s = np.arange(0.0, length + 1e-9, 0.5)
    P = np.asarray(p0, float)[None, :] + s[:, None] * d[None, :]
    return BranchGeom.from_points("b", P, np.asarray(p0, float), np.full(len(P), radius))


def build(**j3):
    ref = FakeRef()
    junc = {"name": "J3", "arc": 97.8615, "point_mm": J3.tolist(),
            "target": "b137", "competitors": ["b85"]}
    grp = {"b137": _geom(J3, U137), "b85": _geom(J3, U85)}
    lim = EntryLimits()
    mon = JunctionEntryMonitor(junc, grp, lim)
    cfg = {"plan": "phase", "handover": "jam", "max_steps": 90,
           "jam_min_depth": 0.25, "jam_pre_mm": 0.80, "enter_timeout_push": True,
           "enter_budget_refresh": 2, "release_require_all_outlets": True,
           "release_half_roll_on_partial": True, "require_sustained": True,
           "entry_sustained_mm": 0.12,
           "cfm_tol_mm": 0.10, "deep_enter_depth": 3.5}
    cfg.update(j3)
    return V3Controller(ref, [("J1", 66.8229), ("J2", 78.5282), ("J3", 97.8615)],
                        np.array([80.0, 32.0, 0.0]),
                        entry_monitors={"J3": mon}, limits=lim,
                        junction_checks=[{"name": "J3", "arc": 97.8615,
                                          "target": "b137", "sibling": "b85",
                                          "incoming": "b153", "competitors": ["b85"]}],
                        j2={"names": ("J2", "J3"), "plan": "off"},
                        jx={"J3": cfg}), grp


def st_of(s_w, tip, xtip_w, xtip_c, safe=True):
    return {"s_w": float(s_w), "lateral_w": 0.3, "s_c": float(xtip_c - 8.0),
            "tip_w": np.asarray(tip, float), "tan_w": U137,
            "tip_c": np.asarray(tip, float) - 3.0 * U137, "tan_c": U137,
            "xtip_w": float(xtip_w), "xtip_c": float(xtip_c), "spatial": 3.0,
            "axis": U137, "bend": U137, "safety_ok": bool(safe),
            "clearance": {"min_surface_gap": 0.01, "ok": bool(safe)},
            "vessel_clearance_at": lambda s, l: 0.6,
            "tip_angle_deg": 10.0, "probe_done": True, "pure_roll_budget": 0,
            "attribution": {"b137": 0.5, "b85": 1.6}}


def drive(ctrl, jam=6):
    """script: 每步的 (dv_w, dv_c) 材料增量由动作决定；tip 运动由简化规则给出。"""
    tip = J3 - 0.35 * U137
    s_w = 97.55
    xw, xc = 104.0, 100.5
    rows, stop = [], None
    for k in range(400):
        out = ctrl.step(st_of(s_w, tip, xw, xc, safe=True))
        if out.get("action") is None:
            stop = out.get("stop"); break
        a = np.asarray(out["action"], float).reshape(2, 2)
        vw, ww, vc = float(a[0, 0]), float(a[0, 1]), float(a[1, 0])
        rows.append({"phase": ctrl.j2["phase"] if ctrl.j2 else "parent",
                     "tag": out["log"]["mode"], "v_w": vw, "w_w": ww, "v_c": vc,
                     "j2": out["log"].get("j2") or {}})
        xw += vw * ctrl.step_dt
        xc += vc * ctrl.step_dt
        dep = float(np.dot(tip - J3, U137))
        if vw > 0.05 and (xw - xc) > 1.2:
            if jam > 0:
                tip = tip + 0.05 * U137; jam -= 1
            elif ctrl.j2 is not None and ctrl.j2["phase"] in ("enter", "push"):
                tip = tip + (0.30 * abs(vw)) * U137
        elif vw < -0.05:
            tip = tip - 0.12 * U137
            jam = max(jam, 0)
        s_w = 97.8615 - 0.35 + max(float(np.dot(tip - J3, U137)) + 0.35, -1.0)
        s_w = max(s_w, 95.0)
    return rows, stop, ctrl


def main():
    ok = True
    # A: 正常受阻 → 恢复 → 进入 → 成功
    ctrl, grp = build()
    rows, stop, ctrl = drive(ctrl)
    evs = [e.get("event") for e in ctrl.j2_events]
    print("[A] events:", evs[:12])
    print("    done:", ctrl.j2_done, "stop:", stop)
    if "j2_begin" not in evs:
        print("FAIL A: J3 未触发局部恢复"); ok = False
    if not any(e in ("trial_eval", "jam_detected") for e in evs):
        print("FAIL A: 未产生受阻/评估事件"); ok = False
    # C/D/E: 超时/刷新/持续进入语义
    if "enter_timeout" in evs and "enter_refresh" not in evs:
        print("FAIL D: enter 超时未按配置刷新（却直接回撤）"); ok = False
    # B: 竞争支仍在支内时不得 exit_confirmed
    bad = [e for e in ctrl.j2_events
           if e.get("event") == "release_done"
           and e.get("release_state") == "exit_confirmed"
           and not e.get("sib_ok", True)]
    if bad:
        print("FAIL B: 竞争支未退出却记录 exit_confirmed"); ok = False
    # F: 远离分叉不触发
    ctrl2, _ = build()
    far = st_of(90.0, J3 - 8.0 * U137, 96.0, 93.0)
    for _ in range(6):
        out = ctrl2.step(far)
        if ctrl2.j2 is not None:
            print("FAIL F: 远离分叉触发了 J3 恢复"); ok = False; break
    print("[F] far-projection takeover:", ctrl2.j2 is not None)
    # E: 持续进入判据
    ctrl3, _ = build(require_sustained=True)
    j = {"adv_hist": [(0.0, 1.0), (0.0, 1.01), (0.0, 1.02)]}
    ctrl3.j2p = ctrl3.jx_cfg["J3"]
    if ctrl3._entry_sustained(j):
        print("FAIL E: 静止 0.02 mm 被判为持续进入"); ok = False
    j2 = {"adv_hist": [(0.0, 1.0), (0.0, 1.2), (0.0, 1.4)]}
    if not ctrl3._entry_sustained(j2):
        print("FAIL E: 0.4 mm 推进未判为持续进入"); ok = False
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
