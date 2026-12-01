"""分叉归属与进入判定（独立模块，只读中心线；不改 controller_v4 / 物理 / 安全层）。

针对本轮 J1 失败暴露的两个观测/状态机缺陷：

1. **最近离散顶点距离**在分叉处不可用：两条分支共享分叉端点，尖端在分叉附近时
   `d_target == d_sibling`（逐位相等），任何“单帧距离优势”都会在等号处误判。
2. **判定缺少局部进入深度**：`d_target <= d_sibling` 既可能在分叉前成立（等于），
   也可能在真实误入后被饱和投影掩盖。

本模块给出：
- `BranchGeom`：分支中心线**从分叉端点定向**，提供连续线段投影（距离、自 J 起的
  局部弧长=进入深度、该处管腔半径、是否在管腔走廊内）；
- `JunctionEntryMonitor`：带滞回的逐 step 状态机，输出
  `approach / transition / entered_target / entered_competitor / inhibited`，
  只有**连续 3 步**满足“走廊内且深度 ≥ depth_min”才确认进入；
- `RetryLimits`：同一分叉跨事件的累计尝试/步数上限、窗口无净推进判定。

设计约束（与用户要求一致）：
- 不使用“目标路径弧长越过 J 至少 X mm”之类的全局弧长门限（真实误入会让目标弧长饱和）；
- 不以分支编号或单帧距离触发回撤；
- 判定不明确时保持 `transition`，由控制器做**有限**试探，不无限推进。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np


def _arc(p: np.ndarray) -> np.ndarray:
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def _tangents(p: np.ndarray) -> np.ndarray:
    u = np.diff(p, axis=0)
    u /= np.maximum(np.linalg.norm(u, axis=1)[:, None], 1e-12)
    return np.vstack([u, u[-1]])


def _curvature(p: np.ndarray, s: np.ndarray) -> np.ndarray:
    t = _tangents(p)
    k = np.zeros(len(p))
    if len(p) > 2:
        du = t[2:] - t[:-2]
        li = (np.diff(s)[1:] + np.diff(s)[:-1]) / 2.0
        k[1:-1] = np.linalg.norm(du, axis=1) / (2.0 * np.maximum(li, 1e-9))
        k[0], k[-1] = k[1], k[-2]
    return k


@dataclass
class BranchGeom:
    """从分叉端点定向的分支中心线。"""
    name: str
    P: np.ndarray
    s: np.ndarray
    T: np.ndarray
    kappa: np.ndarray
    R: Optional[np.ndarray] = None

    @classmethod
    def from_points(cls, name: str, P: np.ndarray, junction: np.ndarray,
                    radii: Optional[np.ndarray] = None):
        P = np.asarray(P, float)
        d0 = float(np.linalg.norm(P[0] - junction))
        d1 = float(np.linalg.norm(P[-1] - junction))
        flipped = d0 > d1
        if flipped:
            P = P[::-1]
            if radii is not None:
                radii = np.asarray(radii, float)[::-1]
        s = _arc(P)
        return cls(name, P, s, _tangents(P), _curvature(P, s),
                   None if radii is None else np.asarray(radii, float))

    @property
    def length(self) -> float:
        return float(self.s[-1])

    def project(self, p) -> Dict:
        """连续线段投影：距离 / 自 J 起的弧长（=局部进入深度）/ 该处半径 / 走廊内。"""
        p = np.asarray(p, float).reshape(3)
        A, B = self.P[:-1], self.P[1:]
        ab = B - A
        L2 = np.einsum("ij,ij->i", ab, ab)
        ap = p[None, :] - A
        t = np.clip(np.where(L2 > 1e-18,
                             np.einsum("ij,ij->i", ap, ab) / np.maximum(L2, 1e-18), 0.0),
                    0.0, 1.0)
        q = A + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=1)
        k = int(np.argmin(d))
        seg_len = float(np.linalg.norm(ab[k]))
        s_loc = float(self.s[k] + t[k] * seg_len)
        tan = (1 - t[k]) * self.T[k] + t[k] * self.T[k + 1]
        n = float(np.linalg.norm(tan))
        tan = tan / n if n > 1e-12 else self.T[k]
        rad = float("nan")
        if self.R is not None and len(self.R) == len(self.P):
            rad = float((1 - t[k]) * self.R[k] + t[k] * self.R[k + 1])
        inside = bool(np.isfinite(rad) and d[k] <= rad)
        # 投影截断在远端端点、但尖端在端外延续：按“仍在该支内”处理（尾端延伸 0.5 mm），
        # 避免导丝沿分支走到末端后被判为“离开分支”而丢失已确认的进入状态。
        beyond_end = bool(k == len(A) - 1 and t[k] >= 1.0 - 1e-9)
        if beyond_end and np.isfinite(rad) and d[k] <= rad + 0.5:
            inside = True
            s_loc = float(self.s[-1])
            rad = float(self.R[-1]) if self.R is not None else rad
        return {"d_mm": float(d[k]), "depth_mm": s_loc, "radius_mm": rad,
                "inside_corridor": inside, "tangent": tan.tolist(),
                "segment": int(k), "t": float(t[k]), "beyond_end": beyond_end}


@dataclass
class EntryLimits:
    """有限试探与停止阈值（全部显式，不允许 None）。"""
    enter_depth_mm: float = 0.50       # 确认进入所需的最小局部深度
    enter_steps: int = 3               # 连续帧数（滞回）
    exit_steps: int = 3                # 连续不满足才退出已确认状态
    max_jr_starts_per_junction: int = 6
    max_jr_steps_per_junction: int = 160
    no_progress_window: int = 80       # 观察窗口（步）
    no_progress_gain_mm: float = 0.50  # 窗口内净增益下限
    no_progress_min_events: int = 2    # 窗口内至少这么多次 jr/恢复事件


class JunctionEntryMonitor:
    """单个分叉的进入状态机（逐 step 调用 `update`）。"""

    def __init__(self, junction: Dict, grp: Dict[str, BranchGeom],
                 limits: Optional[EntryLimits] = None):
        self.name = str(junction["name"])
        self.arc = float(junction["arc"])
        self.target = junction["target"]
        self.competitors = list(junction.get("competitors") or [])
        self.grp = grp
        self.lim = limits or EntryLimits()
        self.cnt_target = 0
        self.cnt_comp = 0
        self.cnt_not_target = 0
        self.state = "approach"
        self.history: List[Dict] = []

    def update(self, step: int, p_tip, s_w: float) -> Dict:
        proj = {n: self.grp[n].project(p_tip)
                for n in [self.target] + self.competitors if n in self.grp}
        t = proj.get(self.target)
        comps = {n: proj[n] for n in self.competitors if n in proj}
        t_ok = bool(t and t["inside_corridor"] and t["depth_mm"] >= self.lim.enter_depth_mm)
        c_ok = {n: bool(v["inside_corridor"] and v["depth_mm"] >= self.lim.enter_depth_mm)
                for n, v in comps.items()}
        any_comp = any(c_ok.values())
        # 互斥：只有一方满足时计数
        self.cnt_target = self.cnt_target + 1 if (t_ok and not any_comp) else 0
        self.cnt_comp = self.cnt_comp + 1 if (any_comp and not t_ok) else 0
        if self.state == "entered_target":
            self.cnt_not_target = 0 if t_ok else self.cnt_not_target + 1
            if self.cnt_not_target >= self.lim.exit_steps:
                self.state = "transition"
        else:
            if self.cnt_target >= self.lim.enter_steps:
                self.state = "entered_target"
                self.cnt_not_target = 0
            elif self.cnt_comp >= self.lim.enter_steps:
                self.state = "entered_competitor"
            elif self.arc - 2.0 <= s_w <= self.arc + 1.5:
                self.state = "transition"
            elif s_w < self.arc - 2.0:
                self.state = "approach"
        # 已确认竞争支后，若目标支持续满足则切回
        if self.state == "entered_competitor" and self.cnt_target >= self.lim.enter_steps:
            self.state = "entered_target"
        out = {
            "junction": self.name, "state": self.state, "step": int(step),
            "s_w": float(s_w),
            "target": self.target,
            "d_target_mm": None if t is None else t["d_mm"],
            "depth_target_mm": None if t is None else t["depth_mm"],
            "target_inside": bool(t and t["inside_corridor"]),
            "competitors": {n: {"d_mm": v["d_mm"], "depth_mm": v["depth_mm"],
                                "inside": bool(v["inside_corridor"])}
                            for n, v in comps.items()},
            "competitor_entered": [n for n, ok in c_ok.items() if ok],
            "cnt_target": int(self.cnt_target), "cnt_comp": int(self.cnt_comp),
            "enter_depth_mm": self.lim.enter_depth_mm,
            "enter_steps": self.lim.enter_steps,
        }
        self.history.append(out)
        if len(self.history) > 400:
            self.history = self.history[-400:]
        return out


def build_junction_geoms(junction: Dict, branch_lines: Dict[str, np.ndarray],
                         branch_radii: Dict[str, np.ndarray]) -> Dict[str, BranchGeom]:
    """为目标支与全部竞争支建立“从分叉端点定向”的几何。"""
    jp = np.asarray(junction["point_mm"], float)
    names = [junction["target"]] + list(junction.get("competitors") or [])
    out = {}
    for short in names:
        full = short if short.startswith("brain_branch_") else f"brain_branch_{short[1:]}"
        if full not in branch_lines:
            continue
        out[short] = BranchGeom.from_points(full, branch_lines[full], jp,
                                            branch_radii.get(full))
    return out


class RetryBudget:
    """同一分叉跨 jr 事件的累计预算 + 窗口无净推进判定。"""

    def __init__(self, limits: Optional[EntryLimits] = None):
        self.lim = limits or EntryLimits()
        self.starts: Dict[str, int] = {}
        self.steps: Dict[str, int] = {}
        self.event_steps: List[int] = []
        self.arc_trace: List[tuple] = []
        self.stop_reason: Optional[str] = None

    def on_jr_start(self, name: str, step: int) -> bool:
        self.starts[name] = self.starts.get(name, 0) + 1
        self.event_steps.append(int(step))
        if self.starts[name] > self.lim.max_jr_starts_per_junction:
            self.stop_reason = f"junction_entry_failed:{name}_attempts_exhausted"
            return False
        return True

    def on_jr_step(self, name: str, step: int) -> bool:
        self.steps[name] = self.steps.get(name, 0) + 1
        if self.steps[name] > self.lim.max_jr_steps_per_junction:
            self.stop_reason = f"junction_entry_failed:{name}_budget_exhausted"
            return False
        return True

    def on_entry_confirmed(self, name: str) -> None:
        self.starts[name] = 0
        self.steps[name] = 0

    def on_recovery_event(self, step: int) -> None:
        self.event_steps.append(int(step))

    def update_progress(self, step: int, s_w: float,
                        in_recovery: bool = True) -> Optional[str]:
        self.arc_trace.append((int(step), float(s_w)))
        if len(self.arc_trace) > 4 * self.lim.no_progress_window:
            self.arc_trace = self.arc_trace[-4 * self.lim.no_progress_window:]
        if not in_recovery:
            return None
        win = [x for x in self.arc_trace if x[0] >= step - self.lim.no_progress_window]
        if len(win) < self.lim.no_progress_window - 2:
            return None
        # 窗口净推进 = 当前弧长 − 窗口起点弧长（不是 max−current，避免在峰值处误触发）
        gain = float(s_w) - float(win[0][1])
        n_ev = sum(1 for e in self.event_steps if e >= step - self.lim.no_progress_window)
        if gain < self.lim.no_progress_gain_mm and n_ev >= self.lim.no_progress_min_events:
            self.stop_reason = "no_net_progress"
        return self.stop_reason
