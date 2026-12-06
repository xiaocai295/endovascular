"""统一基础导航控制器（unified_long_range_navigation_v1）。

设计
----
- 继承 `controller_v3.V3Controller`：复用已通过真实长程验证的速度调制、
  滚转对准、导管跟随、分叉进入评估、推进受阻恢复与安全逻辑；
- **所有分叉使用同一套穿越策略**：`j2["names"]` 由任务的分叉列表动态生成，
  触发条件是相对当前分叉的几何窗口/真实受阻，不使用 J2/J3 绝对弧长；
- `handover="jam"`：`act_s`（历史绝对弧长）不参与接管；
- 不按目标 branch ID 选择动作序列：每个分叉的 target/sibling 只用于
  几何观测与到达判据，动作来自同一状态机；
- 日志增加 NORMAL/APPROACH/CROSSING/RELEASE/REALIGN 状态标签，便于统一评价。

物理/安全参数完全继承，不修改。
"""
from __future__ import annotations

from typing import Dict

from controller_v3 import V3Controller


class UnifiedController(V3Controller):
    def __init__(self, ref, junctions, goal_mm, **kw):
        names = tuple(str(n) for n, _ in junctions)
        crossing = dict(kw.pop("crossing", {}) or {})
        j2 = {"names": names, "plan": "phase", "handover": "jam"}
        j2.update(crossing)
        super().__init__(ref, junctions, goal_mm, j2=j2, **kw)

    # ------------------------------------------------------------------
    @staticmethod
    def _unified_state(log: Dict) -> str:
        mode = str(log.get("mode") or "")
        if mode.startswith(("recover", "jr_backout", "j2_release",
                            "j2_cath_retract", "j2_deep_retry")):
            return "RELEASE"
        if mode.startswith(("j2", "jr", "cf", "prac")):
            return "CROSSING"
        if mode.startswith(("pre_align", "carina", "jr_roll", "j2_roll",
                            "j2_align")):
            return "REALIGN"
        if mode.startswith("push"):
            return "NORMAL"
        return "APPROACH"

    def step(self, st: Dict) -> Dict:
        out = super().step(st)
        log = out.get("log")
        if isinstance(log, dict):
            log["state"] = self._unified_state(log)
            out["log"] = log
        return out
