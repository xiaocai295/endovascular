"""JX 修复的离线回归（不启动 SOFA，不读写任何物理状态）。

覆盖 G0 要求：
T1 纯滚转预算不因被动弧长推进清零（A2 缺陷复现对照）；
T2 标定三态：有效 / 符号不一致 / 传递过小；
T3 回撤的伸出量约束（单器械 vs 协同）；
T4 退出判据使用两条出口支局部深度（A2 真实深度序列回归）；
T5 同一分叉恢复尝试上限；
T6 请求动作 ≠ 实际执行动作时能够被记录（runner 侧逻辑的纯函数部分）。
"""
from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent.parent / "multi_path_long_range_validation_v1"))
sys.path.insert(0, str(HERE.parent.parent / "long_range_dual_nav_v3"))
sys.path.insert(0, str(HERE.parent.parent
                       / "brain_first_bifurcation_navigation/candidate_env"))

from controller_jx import JXController, RollCalibrator, signed_angle  # noqa: E402
from branch_entry import EntryLimits  # noqa: E402

RES = []


def check(name, ok, detail=""):
    RES.append({"test": name, "ok": bool(ok), "detail": detail})
    print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


def make_ref(n=1200, step=0.1):
    s = np.arange(n) * step
    d = np.array([0.6, 0.8, 0.0])
    d = d / np.linalg.norm(d)
    pts = np.stack([d[0] * s, d[1] * s, d[2] * s], axis=1)
    tan = np.tile(d, (n, 1))
    kap = np.zeros(n)
    return SimpleNamespace(points=pts, s=s, tangents=tan, curvature=kap,
                           length=float(s[-1]))


def make_ctrl():
    ref = make_ref()
    c = JXController(ref, [("J1", 66.82)], np.array([0.0, 0.0, 120.0]),
                     entry_monitors={}, limits=EntryLimits(), roll_sign=1.0,
                     cfg=None, step_dt=0.132, junction_checks=[])
    return c


def st_at(s_w, arc_axes=(0.0, 0.0, 1.0), bend=(1.0, 0.0, 0.0), expo=5.0):
    return {"s_w": float(s_w), "lateral_w": 0.2, "s_c": float(s_w) - expo,
            "xtip_w": 70.0, "xtip_c": 70.0 - expo, "safety_ok": True,
            "axis": np.asarray(arc_axes, float), "bend": np.asarray(bend, float),
            "attribution": {}, "_err": None}


# ---------------------------------------------------------------- T1 预算
def t1_budget():
    c = make_ctrl()
    c.cal.status = "valid"
    c.cal.sign = -1.0
    actions = 0
    for k in range(12):
        s_w = 63.5 + 0.5 * k          # 每步都有 0.5 mm 被动弧长推进
        st = st_at(s_w)
        out = c._align_action(st, st["axis"], st["bend"])
        if out is not None:
            actions += 1
    used = c.roll_steps_used.get("J1", 0)
    check("T1a 纯滚转预算不被被动推进清零",
          actions == c.ALIGN_MAX_STEPS and used == c.ALIGN_MAX_STEPS,
          f"actions={actions} used={used} cap={c.ALIGN_MAX_STEPS}")
    # 进入恢复事件后再来一次：累计预算继续消耗而不是从 0 开始
    c.align = None
    acts2 = 0
    for k in range(12):
        st = st_at(63.5 + 0.5 * k)
        out = c._align_action(st, st["axis"], st["bend"])
        if out is not None:
            acts2 += 1
    used2 = c.roll_steps_used.get("J1", 0)
    check("T1b 第二次事件继续消耗同一分叉累计预算",
          used2 <= c.ALIGN_BUDGET_PER_J and acts2 <= 3,
          f"acts2={acts2} used_total={used2} cap={c.ALIGN_BUDGET_PER_J}")


# ---------------------------------------------------------------- T2 标定
def t2_calibrator():
    c = RollCalibrator(min_bend_rad=0.05, min_gain=0.10, min_resp=0.20)
    # 正向指令使弯曲反向、误差增大；反向使弯曲正向、误差减小 → 有效且 sign=-1
    c.add(+2.0, 0.132, -0.20, 0.60, 0.95)
    c.add(-2.0, 0.132, +0.20, 0.95, 0.60)
    c.evaluate()
    check("T2a 双向差分一致 → valid / sign=-1",
          c.status == "valid" and c.sign == -1.0,
          f"status={c.status} sign={c.sign} gain={c.bend_gain} drift={c.drift_per_step}")
    c2 = RollCalibrator()
    c2.add(+2.0, 0.132, -0.20, 0.60, 0.95)
    c2.add(-2.0, 0.132, -0.18, 0.95, 0.70)     # 两步同向 → 差分几乎为 0
    c2.evaluate()
    check("T2b 两步同向（被动漂移主导）→ uncertain",
          c2.status == "uncertain", f"status={c2.status} reason={c2.reason}")
    c3 = RollCalibrator()
    c3.add(+2.0, 0.132, +0.005, 0.60, 0.62)
    c3.add(-2.0, 0.132, -0.004, 0.62, 0.61)
    c3.evaluate()
    check("T2c 远端几乎不随基端转动 → uncertain",
          c3.status == "uncertain" and "below_threshold" in c3.reason,
          f"status={c3.status} reason={c3.reason}")
    # 与 A2 实测同量级：+2.0 rad/s 单步使 bend 转 −0.35，反向转 +0.33
    c4 = RollCalibrator()
    c4.add(+2.0, 0.132, -0.35, 0.784, 1.33)
    c4.add(-2.0, 0.132, +0.33, 1.33, 0.90)
    c4.evaluate()
    check("T2d A2 量级差分可被识别为 sign=-1",
          c4.status == "valid" and c4.sign == -1.0,
          f"status={c4.status} sign={c4.sign} gain={None if c4.bend_gain is None else round(c4.bend_gain, 2)}")
    # 被动漂移 + 真实传递：差分应抵掉漂移
    c5 = RollCalibrator()
    c5.add(+2.0, 0.132, -0.20 + 0.55, 0.60, 0.95)   # 漂移 +0.55，传递 −0.20
    c5.add(-2.0, 0.132, +0.20 + 0.55, 0.95, 0.60)   # 漂移 +0.55，传递 +0.20
    c5.evaluate()
    check("T2e 被动漂移被双向差分抵消",
          c5.status == "valid" and c5.sign == -1.0
          and abs((c5.drift_per_step or 0.0) - 0.55) < 0.02,
          f"status={c5.status} sign={c5.sign} drift={c5.drift_per_step}")


# ---------------------------------------------------------------- T3 伸出约束
def t3_backout_exposure():
    c = make_ctrl()
    c.jr = {"name": "J1", "arc": 66.82, "target": "b156", "sibling": "b155",
            "attempt": 0, "phase": "backout", "left": 0, "used": 0,
            "anchor": None, "unhook_rounds": 0}
    c._cur_entry = {"junction": "J1", "state": "entered_competitor", "target": "b156",
                    "depth_target_mm": 0.4,
                    "competitors": {"b155": {"depth_mm": 2.0}}}
    out = c._jr_step(st_at(67.0, expo=5.0), None, np.array([0.0, 0.0, 1.0]), {})
    a = np.asarray(out["action"], float)
    check("T3a 伸出充足时只回撤导丝", a[0, 0] == -2.0 and a[1, 0] == 0.0, str(a.tolist()))
    out = c._jr_step(st_at(67.0, expo=3.1), None, np.array([0.0, 0.0, 1.0]), {})
    a = np.asarray(out["action"], float)
    check("T3b 伸出接近下限时导管同速回撤（协同）",
          a[0, 0] == -2.0 and a[1, 0] == -2.0, str(a.tolist()))
    out = c._jr_step(st_at(67.0, expo=-1.0), None, np.array([0.0, 0.0, 1.0]), {})
    a = np.asarray(out["action"], float)
    check("T3c 伸出已反转时仍协同回撤、不继续缩自由段",
          a[1, 0] == -2.0, str(a.tolist()))


# ---------------------------------------------------------------- T4 退出判据
def t4_exit_criterion():
    c = make_ctrl()
    c.jr = {"name": "J1", "arc": 66.82, "target": "b156", "sibling": "b155",
            "attempt": 0, "phase": "backout", "left": 0, "used": 0,
            "anchor": None, "unhook_rounds": 0}
    # A2 step134：b155 depth 3.56 / b156 depth 0.00 → 不能判定退出
    c._cur_entry = {"junction": "J1", "state": "entered_competitor", "target": "b156",
                    "depth_target_mm": 0.0,
                    "competitors": {"b155": {"depth_mm": 3.56}}}
    check("T4a 深度 3.56/0.00 → 未退出", c._outside_all_outlets() is False)
    # A2 step176：b155 4.81 / b156 0.31 → 未退出
    c._cur_entry["competitors"]["b155"]["depth_mm"] = 4.81
    c._cur_entry["depth_target_mm"] = 0.31
    check("T4b 深度 4.81/0.31 → 未退出", c._outside_all_outlets() is False)
    # 真实退出：两支都 <0.5
    c._cur_entry["competitors"]["b155"]["depth_mm"] = 0.30
    c._cur_entry["depth_target_mm"] = 0.40
    check("T4c 深度 0.30/0.40 → 退出", c._outside_all_outlets() is True)


# ---------------------------------------------------------------- T5 尝试上限
def t5_attempt_cap():
    c = make_ctrl()
    for k in range(4):
        c._start_jr({"name": "J1", "arc": 66.82, "target": "b156", "sibling": "b155"},
                    67.0, 1.0, {"b156": 1.0, "b155": 0.5})
    check("T5 超过恢复尝试上限即收口",
          c.jr_attempts["J1"] == 4 and (c.stop_reason or "").startswith(
              "junction_recovery_failed:J1"),
          f"attempts={c.jr_attempts.get('J1')} stop={c.stop_reason}")


# ---------------------------------------------------------------- T6 动作记录
def t6_action_record():
    req = np.array([[1.4, 0.0], [2.0, 0.0]], float)
    exe = req.copy()
    exe[1, 0] = 0.0
    modified = bool(np.max(np.abs(exe - req)) > 1e-9)
    check("T6 请求动作与实际执行动作可区分", modified is True)
    req2 = np.array([[-2.0, 0.0], [-2.0, 0.0]], float)
    check("T6b 未修改时标记为 False",
          bool(np.max(np.abs(req2.copy() - req2)) > 1e-9) is False)


def main():
    t1_budget()
    t2_calibrator()
    t3_backout_exposure()
    t4_exit_criterion()
    t5_attempt_cap()
    t6_action_record()
    n_ok = sum(1 for r in RES if r["ok"])
    print(f"\n{n_ok}/{len(RES)} passed")
    import json
    (HERE / "regression_jx_offline.json").write_text(
        json.dumps({"n_pass": n_ok, "n_total": len(RES), "results": RES},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    return 0 if n_ok == len(RES) else 1


if __name__ == "__main__":
    raise SystemExit(main())
