"""研究版分叉进入监测器（M1 观测层修复，独立于冻结 v9）。

只包装既有 `JunctionEntryMonitor`，不修改其源文件、物理或安全层。

修复（对应任务 §4）：
1. **快速穿越漏判**：原状态机只认“连续 3 帧 inside 且深度≥enter_depth”。
   高速穿越时 `inside` 在口部抖动，b75 J1/J3 只到 2 帧。研究版增加
   “目标支内累计深度增量 ≥ traversal_min_mm（默认 1.0 mm）且当前深度
   ≥ traversal_confirm_depth_mm（默认 1.0 mm）且同帧距离优势成立”
   的认证通道；累计量不因单帧 inside 抖动清零。
2. **竞争支观测完整性**：每条观测记录 `observation_complete`，缺失任一
   预期竞争支即视为不完整；控制器的退出门控不得把不完整观测当作清空。
3. **确认时间戳**：穿越通道确认发生在满足累计量的那一帧；原 3 帧通道
   的确认帧仍是第 3 帧（状态机自身在 update 内切换）。

本文件只做观测，不产生动作。
"""
from __future__ import annotations

from typing import Dict, Optional

import numpy as np


class ResearchEntryMonitor:
    """包装一个 `JunctionEntryMonitor`，增加快速穿越与完整性证据。"""

    def __init__(self, base, rec: Dict):
        self.base = base
        self.name = str(base.name)
        self.arc = float(base.arc)
        self.target = base.target
        self.competitors = list(base.competitors)
        self.grp = base.grp
        self.lim = base.lim
        self.cfg = dict(rec)
        self._last_depth: Optional[float] = None
        self._max_depth: Optional[float] = None
        self._depth_at_entry: Optional[float] = None
        self._travelled_mm = 0.0
        self._traversal_frame: Optional[int] = None
        self._last_complete: Optional[bool] = None

    # 只读属性透传，避免复制状态导致与 runner 检查不一致
    def __getattr__(self, key):
        return getattr(self.base, key)

    # ------------------------------------------------------------------
    def update(self, step: int, p_tip, s_w: float) -> Dict:
        out = self.base.update(step, p_tip, s_w)
        expected = set(self.competitors)
        present = set((out.get("competitors") or {}).keys())
        finite = all(
            v.get("depth_mm") is not None
            and np.isfinite(float(v.get("depth_mm")))
            for v in (out.get("competitors") or {}).values())
        complete = bool(expected.issubset(present) and finite)
        out["observation_complete"] = complete
        self._last_complete = complete

        dep = out.get("depth_target_mm")
        dT = out.get("d_target_mm")
        comp_d = [float(v["d_mm"]) for v in (out.get("competitors") or {}).values()
                  if v.get("d_mm") is not None
                  and np.isfinite(float(v.get("d_mm")))]
        cmin = min(comp_d) if comp_d else None
        adv = bool(dep is not None and dT is not None and cmin is not None
                   and float(dT) <= cmin - float(
                       self.cfg.get("traversal_lead_mm", 0.05)))
        if dep is not None and np.isfinite(float(dep)) \
                and float(dep) >= float(self.cfg.get("enter_depth_mm", 0.50)):
            d = float(dep)
            if self._max_depth is None:
                self._max_depth = d
                self._depth_at_entry = d
            elif adv and d > float(self._max_depth):
                # F08：只用“深度前沿”累计，往复振荡不会重复增加
                self._max_depth = d
            self._last_depth = d
            self._travelled_mm = max(
                0.0, float(self._max_depth)
                - float(self._depth_at_entry or self._max_depth))
        # 不因离开走廊清零累计量（快速穿越时 inside 会抖动）
        out["traversal_mm"] = float(self._travelled_mm)
        confirm_depth = float(self.cfg.get("traversal_confirm_depth_mm", 1.0))
        need_mm = float(self.cfg.get("traversal_min_mm", 1.0))
        traversal_ok = bool(
            dep is not None and float(dep) >= confirm_depth
            and self._travelled_mm >= need_mm and adv and complete)
        if traversal_ok and self.base.state != "entered_target":
            self.base.state = "entered_target"
            self.base.cnt_target = max(int(self.base.cnt_target),
                                       int(self.base.cnt_not_target) + 1,
                                       int(self.lim.enter_steps))
            self._traversal_frame = int(step)
            out["state"] = "entered_target"
            out["traversal_confirmed"] = True
            out["cnt_target"] = int(self.base.cnt_target)
        else:
            out["traversal_confirmed"] = bool(
                self._traversal_frame is not None
                and int(step) == self._traversal_frame)
        out["traversal_frame"] = self._traversal_frame
        out["nearest_advantage_mm"] = (
            None if (dT is None or cmin is None) else float(cmin) - float(dT))
        return out


def wrap_monitors(monitors: Dict, rec: Dict) -> Dict[str, ResearchEntryMonitor]:
    return {str(n): ResearchEntryMonitor(m, rec) for n, m in (monitors or {}).items()}
