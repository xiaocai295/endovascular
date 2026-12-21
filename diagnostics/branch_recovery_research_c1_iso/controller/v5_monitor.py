"""V4 观测层：三值完整性 + 分岔身份 + 快速穿越认证（只读）。

在冻结 `JunctionEntryMonitor` 之上只增加证据字段，不改变其状态机：
- `observation_complete`：期望竞争支全部出现、深度与距离均为有限值；
- 深度可信度：`depth_corridor_consistent`（depth>0 但 dT 远超管腔半径时，
  该深度只作投影参考，不能当作真实进入）；
- `traversal_mm`：目标支内累计深度前沿（用于快速穿越的辅助证据）；
- `nearest` 与 `nearest_advantage_mm`：最近分支及目标支距离优势。

本文件不产生任何动作。
"""
from __future__ import annotations

import math
from typing import Dict

import numpy as np


def _finite(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


class V4EntryMonitor:
    def __init__(self, base, cfg: Dict):
        self.base = base
        self.cfg = dict(cfg or {})
        self.name = str(base.name)
        self.arc = float(base.arc)
        self.target = base.target
        self.competitors = list(base.competitors)
        self.grp = base.grp
        self.lim = base.lim
        self._max_depth = None
        self._depth_at_entry = None
        # 同一控制步只允许一次有效计数（如接管刷新 + 父类链重复更新同一物理观测）
        self._last_counted_step = None
        self._last_out = None

    def __getattr__(self, key):
        return getattr(self.base, key)

    def update(self, step: int, p_tip, s_w: float) -> Dict:
        if self._last_counted_step == int(step) and self._last_out is not None:
            return self._last_out
        out = self.base.update(step, p_tip, s_w)
        comps = out.get("competitors") or {}
        expected = set(str(x) for x in (self.competitors or []))
        present = set(str(x) for x in comps)
        depths = [_finite(v.get("depth_mm")) for v in comps.values()]
        dists = [_finite(v.get("d_mm")) for v in comps.values()]
        complete = bool(
            expected.issubset(present)
            and all(d is not None for d in depths)
            and all(d is not None for d in dists)
            and _finite(out.get("depth_target_mm")) is not None
            and _finite(out.get("d_target_mm")) is not None
            and out.get("junction") == self.name)
        out["observation_complete"] = complete

        dT = _finite(out.get("d_target_mm"))
        dep = _finite(out.get("depth_target_mm"))
        rad = None
        g = self.grp.get(self.target) if self.grp else None
        if g is not None:
            rad = _finite(g.project(p_tip).get("radius_mm"))
        out["target_radius_mm"] = rad
        out["depth_corridor_consistent"] = bool(
            dep is not None and dT is not None and rad is not None
            and float(dep) > 0.0 and float(dT) <= float(rad) + 0.30)

        known_d = [d for d in dists if d is not None]
        cmin = min(known_d) if known_d else None
        out["nearest_advantage_mm"] = (
            None if cmin is None or dT is None else float(cmin) - float(dT))

        if dep is not None and float(dep) >= float(
                self.cfg.get("capture_depth_mm", 0.50)):
            if self._max_depth is None:
                self._max_depth = float(dep)
                self._depth_at_entry = float(dep)
            elif float(dep) > float(self._max_depth):
                self._max_depth = float(dep)
        out["traversal_mm"] = (
            0.0 if self._max_depth is None
            else float(self._max_depth) - float(self._depth_at_entry or 0.0))
        self._last_counted_step = int(step)
        self._last_out = out
        return out


def wrap_monitors_v4(monitors: Dict, cfg: Dict) -> Dict[str, V4EntryMonitor]:
    return {str(n): V4EntryMonitor(m, cfg) for n, m in (monitors or {}).items()}
