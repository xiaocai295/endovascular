"""统一任务/观测/动作/终止接口（unified_long_range_navigation_v1）。

动作只允许 `[v_w, omega_w, v_c, omega_c]`（2×2 浮点数组）：
- 基端推进速度（mm/s）与基端滚转角速度（rad/s）；
- 禁止直接写 DOF、尖端坐标或血管网格。

终止语义统一为：
PASS / FAIL / SAFETY_STOP / SIMULATION_ERROR / CANCELLED / LIMIT / INCOMPLETE。

控制周期唯一来源：`N_SUBSTEPS × DT_SIMULATION = 44 × 0.003 = 0.132 s`。
历史上本文件写成 `1/7.5 = 0.1333…`，虽然 `int(duration/dt)` 仍截断为 44 个子步、
物理行为等同 0.132 s，但与控制器 `step_dt=0.132` 的记账口径不一致。
v2 起固定为 0.132，并由 runner 校验 `DURATION == step_dt == n_substeps × dt`。
"""
from __future__ import annotations

from typing import Any, Dict

import numpy as np

DT_SIMULATION = 0.003
N_SUBSTEPS = 44
DURATION = N_SUBSTEPS * DT_SIMULATION
TASK_SCHEMA = "multi_path_long_range_task_v1"

ACTION_LAYOUT = ("v_w", "omega_w", "v_c", "omega_c")
ACTION_SHAPE = (2, 2)
V_LIMIT_WIRE = 40.0
V_LIMIT_CATH = 40.0
W_LIMIT = 3.14


class ActionValidationError(ValueError):
    pass


def validate_action(action, duration: float = DURATION) -> np.ndarray:
    """校验并复制动作；任何非法输入在进入物理层前显式失败。"""
    a = np.asarray(action, dtype=float)
    if a.shape != ACTION_SHAPE:
        raise ActionValidationError(f"action 形状非法: {a.shape}")
    if not np.all(np.isfinite(a)):
        raise ActionValidationError("action 含 NaN/Inf")
    if not np.isfinite(duration) or float(duration) <= 0:
        raise ActionValidationError(f"duration 非法: {duration!r}")
    if abs(float(a[0, 0])) > V_LIMIT_WIRE or abs(float(a[1, 0])) > V_LIMIT_CATH:
        raise ActionValidationError(f"推进速度超限: {a[:, 0].tolist()}")
    if abs(float(a[0, 1])) > W_LIMIT or abs(float(a[1, 1])) > W_LIMIT:
        raise ActionValidationError(f"滚转速度超限: {a[:, 1].tolist()}")
    return np.array(a, dtype=float, copy=True)


def classify_stop(reason: Any, arrived: bool = False,
                  safety_stopped: bool = False,
                  simulation_error: bool = False) -> str:
    r = "" if reason is None else str(reason)
    if arrived and r == "goal_reached":
        return "PASS"
    if r.startswith("exception"):
        return "INCOMPLETE"
    if safety_stopped or r.startswith("safety"):
        return "SAFETY_STOP"
    if simulation_error or r.startswith("simulation"):
        return "SIMULATION_ERROR"
    if r in ("interrupted", "sigint", "sigterm", "sigquit", "user_stop",
             "stop_file"):
        return "CANCELLED"
    if r in ("max_nav_steps", "max_wall_min", "wall_budget", "no_net_progress",
             "incomplete_steps", "timeout") \
            or r.startswith(("step_timeout", "rss_limit", "thread_limit",
                             "mem_available_low", "disk_low")):
        return "LIMIT"
    return "FAIL"


def observation_contract() -> Dict[str, Any]:
    """runner 必须提供的观测字段（只读，不含可直接写入的状态）。"""
    return {
        "s_w": "wire arc length on reference (mm)",
        "lateral_w": "wire lateral deviation from reference (mm)",
        "s_c": "catheter arc length on reference (mm)",
        "xtip_w": "wire inserted length (mm)",
        "xtip_c": "catheter inserted length (mm)",
        "tip_w": "wire tip position in mm (3,)",
        "tip_c": "catheter tip position in mm (3,)",
        "axis": "wire tip tangent (unit, 3,) or None",
        "bend": "wire tip bend direction (unit, 3,) or None",
        "attribution": "per-branch nearest distance/nearest branch",
        "safety_ok": "current substep safety flag",
        "vessel_clearance_at": "local vessel clearance (mm)",
        "spatial": "wire-catheter spatial relationship metrics",
        "pure_roll_budget": "used pure-roll steps",
    }
