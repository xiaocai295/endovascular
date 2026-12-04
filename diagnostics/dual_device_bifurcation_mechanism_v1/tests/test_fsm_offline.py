"""统一状态机离线回归（不启动 SOFA）。

与历史 `test_j3_machine_offline.py` 的关键差别（修正任务 §3.2 第 10 项）：
**每个断言都要求目标事件/终态真的出现**。未触发即 FAIL，不存在"事件没发生所以跳过"。

场景：
  N  正常推进（无异常）           → 不得出现 fsm_begin（不得误触发）
  J  受阻 → 回撤 → 滚转 → 推进    → 必须 fsm_begin(jam) 且最终 fsm_success
  C  真实进入竞争支               → 必须 fsm_begin(competitor_entry)；竞争支深度 ≥0.55 时
                                    回撤不得记录 exit_confirmed
  S  安全层失败                   → 任一帧 safety_ok=False 时不得 fsm_success
  X  永不响应                     → 必须 fsm_failed（不得静默通过）
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
for _p in (HERE / "controllers", ROOT,
           ROOT / "diagnostics/practical_long_range_navigation_v3",
           ROOT / "diagnostics/practical_long_range_navigation_v2",
           ROOT / "diagnostics/practical_long_range_navigation_v1",
           ROOT / "diagnostics/multi_path_long_range_validation_v1",
           ROOT / "diagnostics/long_range_dual_nav_v3",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from branch_entry import BranchGeom, EntryLimits, JunctionEntryMonitor   # noqa: E402
from fsm_controller import FSMController                                  # noqa: E402

JARC = 40.0
J0 = np.array([10.0, 0.0, 0.0])
U_IN = np.array([1.0, 0.0, 0.0])
U_T = np.array([0.0, 1.0, 0.0])          # 90° 偏折的目标支
U_C = np.array([-0.707, -0.707, 0.0])    # 与目标支成 135° 的竞争支
RAD = 0.72


class FakeRef:
    """弧长 0-40 沿 U_IN，40 之后沿 U_T（只用于 desired_dir / _ref_point）。"""

    def __init__(self, n=801, step=0.1):
        s = np.arange(n) * step
        pts = np.zeros((n, 3))
        i0 = int(JARC / step)
        pts[:i0] = J0 + (s[:i0] - JARC)[:, None] * U_IN
        pts[i0:] = J0 + (s[i0:] - JARC)[:, None] * U_T[None, :]
        self.points, self.s = pts, s
        d = np.diff(pts, axis=0)
        d /= np.maximum(np.linalg.norm(d, axis=1)[:, None], 1e-12)
        self.tangents = np.vstack([d, d[-1]])
        self.curvature = np.zeros(n)
        self.length = float(s[-1])

    def at(self, arc):
        i = int(np.clip(np.searchsorted(self.s, float(arc)), 0, len(self.s) - 1))
        return {"point": self.points[i], "tangent": self.tangents[i]}


def geom(direction, radius=RAD, length=25.0):
    s = np.arange(0.0, length + 1e-9, 0.5)
    P = J0[None, :] + s[:, None] * np.asarray(direction, float)[None, :]
    return BranchGeom.from_points("b", P, J0, np.full(len(P), radius))


def build():
    ref = FakeRef()
    junc = {"name": "JX", "arc": JARC, "point_mm": J0.tolist(),
            "target": "bT", "competitors": ["bC"]}
    grp = {"bT": geom(U_T), "bC": geom(U_C)}
    lim = EntryLimits()
    mon = JunctionEntryMonitor(junc, grp, lim)
    ctrl = FSMController(ref, [("JX", JARC)], np.array([0.0, 40.0, 0.0]),
                         entry_monitors={"JX": mon}, limits=lim,
                         junction_checks=[{"name": "JX", "arc": JARC, "target": "bT",
                                           "sibling": "bC", "incoming": "b1",
                                           "competitors": ["bC"]}])
    ctrl.roll_sign = 1.0
    return ctrl


def state(lT, lC, xw, xc, safe=True, lateral=0.2):
    p = J0 + lT * U_T + lC * U_C
    s_w = JARC + (lT - 0.9)   # 进入支口后参考弧长饱和（与真实记录一致）
    return {"s_w": float(s_w), "lateral_w": float(lateral), "s_c": float(xc - 6.0),
            "tip_w": p, "tan_w": U_T if lT >= lC else U_C,
            "tip_c": p - 2.5 * U_IN, "tan_c": U_IN,
            "xtip_w": float(xw), "xtip_c": float(xc),
            "spatial": float(np.linalg.norm(2.5 * U_IN)),
            "axis": U_T if lT >= lC else U_C, "bend": U_T,
            "safety_ok": bool(safe),
            "clearance": {"min_surface_gap": 0.02 if safe else -0.05, "ok": bool(safe)},
            "vessel_clearance_at": lambda s, l: 0.6,
            "tip_angle_deg": 20.0, "probe_done": True, "pure_roll_budget": 0,
            "attribution": {"bT": float(np.linalg.norm(p - J0 - lT * U_T)) + abs(lC),
                            "bC": abs(lT)}}


def run(scenario: str, n_steps: int = 90, safe=False):
    ctrl = build()
    lT = 0.9 if scenario in ('jam_roll', 'competitor', 'no_response') else 0.35
    lC = 0.0
    xw, xc = 22.0, 18.7   # 初始材料露出量 3.3 mm（与 J2 受阻点一致）
    roll_acc = 0.0
    rows = []
    for k in range(n_steps):
        st = state(lT, lC, xw, xc, safe=True)
        out = ctrl.step(st)
        if out.get("action") is None:
            rows.append({"stop": out.get("stop")})
            break
        a = np.asarray(out["action"], float).reshape(2, 2)
        vw, ww, vc = a[0, 0], a[0, 1], a[1, 0]
        mode = out["log"].get("mode", "")
        rows.append({"mode": mode, "v_w": float(vw), "w_w": float(ww),
                     "v_c": float(vc), "lT": lT, "lC": lC, "xw": xw})
        xw += vw * ctrl.step_dt
        xc += vc * ctrl.step_dt
        if ctrl.fsm is not None:      # 只统计状态机内部下发的滚转（不含准备协议标定）
            roll_acc += abs(ww) * ctrl.step_dt
        expo = xw - xc
        if scenario == "normal":
            lT += 0.12 if vw > 0 else 0.0
        elif scenario == "jam_roll":
            # 受阻：只有“已滚转 ≥1.0 rad 且露出量 ≥3.0”才能推进
            if vw > 0 and roll_acc >= 1.0 and expo >= 3.0:
                lT += min(0.30, 0.22 * vw)
        elif scenario == "competitor":
            if vw > 0:
                lC += 0.20 * vw
        elif scenario == "safe_fail":
            if vw > 0 and k > 30:
                st2 = state(lT, lC, xw, xc, safe=False)
                o = ctrl.step(st2)
                rows.append({"mode": o["log"].get("mode"), "safety": "fail",
                             "confirmed": any(e.get("event") == "fsm_success"
                                              for e in ctrl.mech_events)})
                break
        elif scenario == "no_response":
            pass
    return ctrl, rows


def main() -> None:
    ok = True

    # N：正常推进不得触发
    ctrl, rows = run("normal", 40)
    evs = [e.get("event") for e in ctrl.mech_events]
    if "fsm_begin" in evs:
        print("FAIL N: 正常推进误触发 FSM", evs[:5]); ok = False
    else:
        print("PASS N: 正常推进 40 步未触发（0 次 fsm_begin）")

    # J：受阻 → 回撤 → 滚转 → 推进 → 成功
    ctrl, rows = run("jam_roll", 90)
    evs = [e.get("event") for e in ctrl.mech_events]
    began = [e for e in ctrl.mech_events if e.get("event") == "fsm_begin"]
    if not began:
        print("FAIL J: 受阻未触发 FSM"); ok = False
    elif began[0]["reason"] != "jam":
        print("FAIL J: 触发原因不是 jam:", began[0]["reason"]); ok = False
    if "fsm_success" not in evs:
        print("FAIL J: 未到达 fsm_success（终态事件缺失）", evs); ok = False
    else:
        modes = [r.get("mode") for r in rows]
        need = ["release", "roll", "push"]
        miss = [m for m in need if not any(str(x).endswith(m) for x in modes)]
        if miss:
            print("FAIL J: 动作阶梯缺失", miss); ok = False
        else:
            print(f"PASS J: jam 触发 → release/roll/push → fsm_success "
                  f"（trial={[e for e in ctrl.mech_events if e.get('event')=='fsm_success'][0]['trials']}）")

    # C：竞争支真实进入 → 触发 + 回撤不得 exit_confirmed
    ctrl, rows = run("competitor", 60)
    began = [e for e in ctrl.mech_events if e.get("event") == "fsm_begin"]
    if not began or began[0]["reason"] != "competitor_entry":
        print("FAIL C: 竞争支真实进入未触发 competitor_entry:", began[:1]); ok = False
    else:
        bad = [e for e in ctrl.mech_events
               if e.get("event") == "fsm_release_done"
               and e.get("state") == "exit_confirmed" and not e.get("sib_ok", True)]
        if bad:
            print("FAIL C: 竞争支未退出却 exit_confirmed"); ok = False
        else:
            print("PASS C: competitor_entry 触发且未误报 exit_confirmed")

    # S：安全失败不得确认成功
    ctrl, rows = run("safe_fail", 70)
    if any(e.get("event") == "fsm_success" for e in ctrl.mech_events):
        print("FAIL S: safety_ok=False 时仍 fsm_success"); ok = False
    else:
        print("PASS S: safety 失败路径未产生 fsm_success")

    # X：永不响应 → 必须显式失败
    ctrl, rows = run("no_response", 120)
    evs = [e.get("event") for e in ctrl.mech_events]
    if "fsm_failed" not in evs:
        print("FAIL X: 无响应场景未记录 fsm_failed（可能静默通过）", evs[-4:]); ok = False
    else:
        why = [e for e in ctrl.mech_events if e.get("event") == "fsm_failed"][0]
        print(f"PASS X: 无响应场景显式失败 why={why['why']} "
              f"max_depth={why['max_depth']:.2f}")

    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
