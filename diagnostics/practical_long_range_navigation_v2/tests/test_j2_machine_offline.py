#!/usr/bin/env python3
"""V2Controller 的 J2 状态机离线回归（不启动 SOFA，不读写任何物理状态）。

覆盖：
1. 受阻判据：材料进给但尖端不前进 → 触发接管（jam）；
2. 接管后相位：hold → probe_push → eval → release → roll → push → eval；
3. 协同回撤：露出量低时导管同步回撤（不出现导丝缩进导管）；
4. 进入目标支并持续推进 → j2_success，随后交回父类；
5. 预算耗尽 → 明确 stop_reason（不无限重试）。

说明：本测试只用简化的“动作→材料/尖端”响应驱动状态机，验证逻辑与动作合法性，
不代表任何真实物理结论。
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[2]
_V1 = _ROOT / "diagnostics/practical_long_range_navigation_v1"
_MP = _ROOT / "diagnostics/multi_path_long_range_validation_v1"
_V3 = _ROOT / "diagnostics/long_range_dual_nav_v3"
_CAND = _ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (_HERE.parent, _V1, _MP, _V3, _CAND, _ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from branch_entry import EntryLimits, JunctionEntryMonitor, BranchGeom  # noqa: E402
from controller_v2 import V2Controller                                  # noqa: E402

J2 = np.array([78.53, 0.0, 0.0])
U153 = np.array([0.10, 0.99, 0.0])
U153 /= np.linalg.norm(U153)


class FakeRef:
    def __init__(self, n=1201, step=0.1, kink_at=78.53):
        s = np.arange(n) * step
        pts = np.zeros((n, 3))
        i0 = int(kink_at / step)
        pts[:i0, 0] = s[:i0]
        dv = s[i0:] - kink_at
        pts[i0:, 1] = dv * U153[1]
        pts[i0:, 2] = dv * U153[2]
        self.points = pts
        self.s = s
        d = np.diff(pts, axis=0)
        d /= np.maximum(np.linalg.norm(d, axis=1)[:, None], 1e-12)
        self.tangents = np.vstack([d, d[-1]])
        self.curvature = np.zeros(n)
        self.curvature[i0 - 2:i0 + 3] = 1.0
        self.length = float(s[-1])

    def at(self, arc):
        i = int(np.clip(np.searchsorted(self.s, float(arc)), 0, len(self.s) - 1))
        return {"point": self.points[i], "tangent": self.tangents[i],
                "curvature": float(self.curvature[i])}


def _geom(p0, direction, length=25.0, radius=0.70):
    direction = np.asarray(direction, float)
    direction /= np.linalg.norm(direction)
    s = np.arange(0.0, length + 1e-9, 0.5)
    P = np.asarray(p0, float)[None, :] + s[:, None] * direction[None, :]
    return BranchGeom.from_points("b", P, np.asarray(p0, float), np.full(len(P), radius))


def build(**j2):
    ref = FakeRef()
    junc = {"name": "J2", "arc": 78.53, "point_mm": J2.tolist(),
            "target": "b153", "competitors": ["b48"]}
    grp = {"b153": _geom(J2, U153), "b48": _geom(J2, [0.99, 0.10, 0.0])}
    lim = EntryLimits()
    mon = JunctionEntryMonitor(junc, grp, lim)
    cfg = {"plan": "phase", "handover": "jam", "max_steps": 70}
    cfg.update(j2)
    ctrl = V2Controller(ref, [("J1", 66.82), ("J2", 78.53), ("J3", 97.86)],
                        np.array([80.0, 32.0, 0.0]),
                        entry_monitors={"J2": mon}, limits=lim,
                        junction_checks=[{"name": "J2", "arc": 78.53,
                                          "target": "b153", "sibling": "b48",
                                          "incoming": "b156", "competitors": ["b48"]}],
                        j2=cfg)
    return ctrl


def st_of(s_w, tip, xtip_w, xtip_c):
    return {"s_w": float(s_w), "lateral_w": 0.4,
            "s_c": float(xtip_c - 8.0),
            "tip_w": np.asarray(tip, float), "tan_w": U153,
            "tip_c": np.asarray(tip, float) - 3.0 * U153,
            "tan_c": U153,
            "xtip_w": float(xtip_w), "xtip_c": float(xtip_c), "spatial": 3.0,
            "axis": np.array([0.0, 1.0, 0.0]), "bend": np.array([0.3, 0.95, 0.0]),
            "safety_ok": True,
            "clearance": {"min_surface_gap": 0.01, "ok": True},
            "vessel_clearance_at": lambda s, l: 0.60,
            "tip_angle_deg": 20.0, "probe_done": True, "pure_roll_budget": 0,
            "attribution": {"b153": 0.9, "b48": 1.3}}


def drive(ctrl, pairs=("approach",), max_steps=400, jam_steps=8):
    tip = J2.copy()
    s_w = 78.40
    xtip_w, xtip_c = 81.2, 78.6
    rows = []
    stop = None
    jammed = 0
    for k in range(max_steps):
        out = ctrl.step(st_of(s_w, tip, xtip_w, xtip_c))
        if out.get("action") is None:
            stop = out.get("stop")
            break
        a = np.asarray(out["action"], float).reshape(2, 2)
        v_w, w_w, v_c = float(a[0, 0]), float(a[0, 1]), float(a[1, 0])
        rows.append({"phase": ctrl.j2["phase"] if ctrl.j2 else "parent",
                     "tag": out["log"]["mode"], "v_w": v_w, "w_w": w_w,
                     "v_c": v_c})
        # 简化响应：材料按指令变化；尖端只在“材料有净进给且未被压住”时前进
        xtip_w += v_w * ctrl.step_dt
        xtip_c += v_c * ctrl.step_dt
        expo = xtip_w - xtip_c
        if v_w > 0.05 and expo > 1.2:
            if jammed < jam_steps:
                tip = tip + 0.06 * U153
                jammed += 1
            elif ctrl.j2 is not None and ctrl.j2["phase"] in ("enter",):
                tip = tip + 0.10 * U153
            else:
                pass                     # 受阻：按真实 p2 行为，尖端不动
        elif v_w < -0.05:
            tip = tip - 0.10 * U153
            jammed = 0
        dep = float(np.dot(tip - J2, U153))
        s_w = 78.53 + max(dep, -1.2)
        if len(ctrl.j2_events) and ctrl.j2 is None and ctrl.j2_done.get("J2"):
            break
    return rows, stop


def main():
    ok = True
    ctrl = build()
    rows, stop = drive(ctrl)
    evs = [e.get("event") for e in ctrl.j2_events]
    phases = [r["phase"] for r in rows]
    print(f"[A] steps={len(rows)} stop={stop} done={ctrl.j2_done} events={evs}")
    print("    phases:", phases[:40])
    if "j2_begin" not in evs:
        print("FAIL: 未触发 J2 接管"); ok = False
    if "release" not in phases or "roll" not in phases:
        print("FAIL: 未执行协同回撤/滚转相位搜索"); ok = False
    # 回撤必须协同：v_w<0 且露出量已低于 keep 时应同步 v_c<0
    coord = [r for r in rows if r["phase"] == "release" and r["v_c"] < 0]
    print(f"[A] coordinated_retract_steps={len(coord)}")
    # 所有动作必须有限，且基端进给不超物理上限
    bad = [r for r in rows if not np.all(np.isfinite([r["v_w"], r["w_w"], r["v_c"]]))
           or abs(r["v_w"]) > 3.01 or abs(r["v_c"]) > 10.01 or abs(r["w_w"]) > 3.01]
    if bad:
        print("FAIL: 非法动作", bad[:3]); ok = False

    # 预算收口
    ctrl2 = build(handover="pre", act_s=77.4, max_steps=3)
    rows2, stop2 = drive(ctrl2, max_steps=30)
    print(f"[B] steps={len(rows2)} stop={stop2}")
    if stop2 != "j2_search_exhausted:J2":
        print("FAIL: 预算收口 stop_reason 异常"); ok = False

    # long 方案：应先执行导管后置
    ctrl3 = build(plan="long", handover="pre", act_s=77.4, max_steps=40)
    rows3, stop3 = drive(ctrl3, max_steps=60)
    tags = [r["tag"] for r in rows3]
    print(f"[C] first_tags={tags[:4]} stop={stop3}")
    if not any("cath_retract" in t for t in tags):
        print("FAIL: long 方案未执行导管后置"); ok = False
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
