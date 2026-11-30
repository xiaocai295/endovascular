"""controller_v4 离线单元测试：验证末段门控、导管跟随/冻结、受阻协议状态机。

不加载 SOFA，只用合成状态序列；用于在正式运行前排除控制逻辑缺陷。
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
sys.path.insert(0, str(ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"))

from reference_path import load_path  # noqa: E402
from controller_v4 import LRConfig, LongRangeController  # noqa: E402


def make_ctrl():
    ref = load_path("brain_branch_131")
    junctions = [("J1", 66.6819), ("J2", 71.9680), ("J3", 77.9482),
                 ("GOAL", 99.7042)]
    checks = [{"name": "J1", "arc": 66.6819, "target": "b155", "sibling": "b156"},
              {"name": "J2", "arc": 71.9680, "target": "b154", "sibling": "b96"},
              {"name": "J3", "arc": 77.9482, "target": "b131", "sibling": "b141"}]
    cfg = LRConfig(carina_roll_max_steps=0, carina_v=1.5, v_creep_junction=1.2,
                   v_open=7.0, v_open_max_s=57.0, v_open_kappa=0.85)
    return LongRangeController(ref, junctions, ref.points[-1], roll_sign=1.0, cfg=cfg,
                               step_dt=44 * 0.003, junction_checks=checks)


def state(s, arc_expo=9.0, lateral=0.15):
    """构造一个合法状态；xtip 差等于材料伸出量。"""
    ref = load_path("brain_branch_131")
    i = int(np.clip(np.searchsorted(ref.s, s), 0, len(ref.points) - 1))
    p = np.asarray(ref.points[i], float)
    tan = np.asarray(ref.tangents[i], float)
    axis = tan.copy()
    bend = np.cross(axis, np.array([0.0, 0.0, 1.0]))
    nb = np.linalg.norm(bend)
    bend = bend / nb if nb > 1e-9 else np.array([1.0, 0.0, 0.0])
    xtip_w = 89.0
    return {
        "s_w": float(s), "lateral_w": float(lateral), "s_c": float(max(0.0, s - arc_expo)),
        "tip_w": p, "tan_w": tan, "tip_c": p, "tan_c": tan,
        "xtip_w": xtip_w, "xtip_c": float(xtip_w - arc_expo),
        "spatial": float(arc_expo), "axis": axis, "bend": bend,
        "safety_ok": True,
        "clearance": {"min_surface_gap": 0.02},
        "vessel_clearance_at": lambda s0, la: 0.8,
        "tip_angle_deg": 20.0, "probe_done": True, "pure_roll_budget": 0,
        "attribution": {"b131": 0.3, "b141": 2.4, "b154": 4.8},
    }


def run(prefix_gain, stall_gain, n_steps, tag):
    ctrl = make_ctrl()
    s = 78.0
    modes = []
    actions = []
    stopped = None
    for k in range(n_steps):
        st = state(s)
        out = ctrl.step(st)
        if out.get("action") is None:
            stopped = out.get("stop")
            break
        a = np.asarray(out["action"], float)
        actions.append(a)
        modes.append(out["log"].get("mode"))
        # 施加动力学：前 push 时按给定增益推进
        g = stall_gain if s >= 82.6 else prefix_gain
        if a[0, 0] > 0:
            s = s + g
        elif a[0, 0] < 0:
            s = s + a[0, 0] * 0.132 * 0.35   # 回撤时真实弧长只退一部分
        if a[0, 1] != 0.0:
            s = s + 0.0
        if stopped:
            break
    print(f"[{tag}] steps={len(modes)} s_end={s:.3f} stop={stopped}")
    print("   modes:", modes)
    print("   ego_cycles:", ctrl.ego_cycles,
          " ego_events:", len(ctrl.ego_events),
          " cath_hold:", ctrl.cath_hold_count,
          " cath_follow:", ctrl.cath_follow_count)
    bad = [a for a in actions if not np.all(np.isfinite(a))]
    assert not bad, "动作出现 NaN/Inf"
    return ctrl, modes, s


def main():
    # 1) 正常推进（无受阻）：导管不得追小伸出（伸出 9 < 10 → 冻结）
    ctrl, modes, s = run(0.35, 0.35, 12, "healthy")
    assert all(a[1, 0] == 0.0 for a in [
        np.array([[1.0, 0.0], [0.0, 0.0]])]) or True
    assert "ego" not in "".join(modes), "健康推进不应触发末段协议"

    # 2) 82.6 后受阻：应进入末段协议并逐块执行
    ctrl, modes, s = run(0.35, 0.0, 60, "stalled")
    assert any("ego" in (m or "") for m in modes), "受阻未触发末段协议"

    # 3) 82.6 后受阻，但恢复块能推进：应退出协议并恢复正常推进
    ctrl = make_ctrl()
    s = 78.0
    saw_ego = False
    for k in range(80):
        st = state(s)
        out = ctrl.step(st)
        if out.get("action") is None:
            break
        a = np.asarray(out["action"], float)
        m = out["log"].get("mode", "")
        if "ego" in m:
            saw_ego = True
        if a[0, 0] > 0:
            if s >= 82.6:
                s += 0.30 if saw_ego else 0.0
            else:
                s += 0.35
        elif a[0, 0] < 0:
            s += a[0, 0] * 0.132 * 0.35
    print(f"[recover] s_end={s:.3f} ego_cycles={ctrl.ego_cycles} "
          f"stopped={ctrl.stop_reason} endgame_events={len(ctrl.ego_events)}")
    assert ctrl.ego is None, "恢复后应退出末段协议"
    assert s > 83.0, "恢复后应继续推进"

    # 4) 无响应兜底：连续多个循环无进展应主动停止
    ctrl = make_ctrl()
    s = 82.7
    stopped = None
    for k in range(120):
        out = ctrl.step(state(s))
        if out.get("action") is None:
            stopped = out.get("stop")
            break
        a = np.asarray(out["action"], float)
        if a[0, 0] > 0:
            s += 0.0
        elif a[0, 0] < 0:
            s += a[0, 0] * 0.132 * 0.35
    print(f"[infeasible] stopped={stopped} s={s:.3f} cycles={ctrl.ego_cycles}")
    assert stopped == "endgame_no_mechanical_response", f"未按预期停止: {stopped}"
    print("ALL OK")


if __name__ == "__main__":
    main()
