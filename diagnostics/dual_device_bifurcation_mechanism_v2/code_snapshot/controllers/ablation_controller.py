"""v2 消融控制器：小回撤（材料量上限）+ 滚转 + 固定推进窗口。

相对 v1 的唯一实质修改（v2 计划书 §4.2）：
- 回撤结束条件改为**材料回撤量上限** + **环境步上限**双约束，
  不再使用"尖端后退 N mm"（v1 在受阻构型下为此回撤了 14.3 mm 材料）。
- 新增 `retract_material` 段类型，逐段记录实际材料/尖端/时间。
其余（快照、窗口指标、事件落盘）复用 v1 已验证实现。
"""
from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

_HERE = Path(__file__).resolve().parent
_V1C = _HERE.parents[1] / "dual_device_bifurcation_mechanism_v1/controllers"
if str(_V1C) not in sys.path:
    sys.path.insert(0, str(_V1C))

from mech_controller import MechController      # noqa: E402

OWNER_RELEASE = "TAL_RELEASE"
OWNER_ROLL = "TAL_ROLL"
OWNER_PROBE = "TAL_PROBE"
OWNER_SUPPORT = "TAL_SUPPORT"
OWNER_NORMAL = "NORMAL_NAV"


class AblationController(MechController):
    """段类型：mark / retract_material / roll / push / hold。"""

    def _plan_step(self, st: Dict) -> Dict:
        name = self.j2["name"]
        ps = self.plan_state
        if ps is None:
            ps = self.plan_state = {"seg": 0, "left": None, "seg_start": None,
                                    "trial_start": None, "trial_idx": -1,
                                    "trial_rows": [], "label": "plan", "rel": None}
            s0 = self._snap(st, name, "plan_start")
            ps["trial_start"] = s0
            self._mev({"event": "plan_begin", "junction": name, "snapshot": s0,
                       "n_segments": len(self.segments),
                       "plan": self.plan_cfg.get("name")})
        if ps["seg"] >= len(self.segments):
            self.stop_reason = "plan_done"
            self._mev({"event": "plan_end", "reason": "all_segments_done"})
            return {"action": None, "log": {"mode": "stopped_plan_done",
                                            "stop_reason": self.stop_reason}}
        seg = self.segments[ps["seg"]]
        kind = str(seg.get("kind"))
        if ps["left"] is None:
            ps["seg_start"] = self._snap(st, name, f"seg{ps['seg']}:{kind}:start")
            if kind == "roll" and not seg.get("n"):
                omega = abs(float(seg.get("omega", 2.5)))
                ps["left"] = int(math.ceil(abs(float(seg.get("psi", 1.31)))
                                           / max(omega * self.step_dt, 1e-9)))
            else:
                ps["left"] = int(seg.get("max_steps") or seg.get("n") or 1)
            if kind == "retract_material":
                ps["rel"] = {"x0": float(st["xtip_w"]), "s0": float(st["s_w"])}
            if kind == "mark":
                ps["trial_idx"] += 1
                self._mev({"event": "trial_mark", "trial": ps["trial_idx"],
                           "label": seg.get("label"), "snapshot": ps["seg_start"]})
                if ps["trial_idx"] > 0:
                    m = self._trial_metrics(ps["trial_start"], ps["seg_start"])
                    self._mev({"event": "trial_result", "trial": ps["trial_idx"] - 1,
                               "label": ps["label"], "metrics": m,
                               "start": ps["trial_start"], "end": ps["seg_start"]})
                ps["trial_start"] = ps["seg_start"]
                ps["label"] = seg.get("label") or f"trial{ps['trial_idx']}"
                ps["seg"] += 1
                ps["left"] = None
                return self._j2_action(st, 0.0, 0.0, 0.0, f"mark:{ps['label']}")
            self._mev({"event": "seg_begin", "seg": ps["seg"], "kind": kind,
                       "seg_cfg": seg, "snapshot": ps["seg_start"]})

        def done() -> bool:
            if ps["left"] is not None and int(ps["left"]) <= 0:
                return True
            if kind == "retract_material":
                used = abs(float(st["xtip_w"]) - float((ps["rel"] or {}).get("x0", 0.0)))
                return used >= float(seg.get("max_mm", 2.5))
            return False

        if kind not in ("hold", "mark") and done():
            b = self._snap(st, name, f"seg{ps['seg']}:{kind}:end")
            m = self._trial_metrics(ps["seg_start"], b)
            used = (abs(float(st["xtip_w"]) - float((ps["rel"] or {}).get("x0", 0.0)))
                    if kind == "retract_material" else None)
            self._mev({"event": "seg_end", "seg": ps["seg"], "kind": kind,
                       "metrics": m, "end": b,
                       "material_retract_mm": (None if used is None else round(used, 3)),
                       "seg_steps": (int(seg.get("max_steps") or seg.get("n") or 0)
                                     - int(ps["left"] or 0))})
            ps["seg"] += 1
            ps["left"] = None
            return self._j2_action(st, 0.0, 0.0, 0.0, f"seg{ps['seg'] - 1}_end")

        ps["left"] = int(ps["left"]) - 1
        gap = st.get("clearance", {}).get("min_surface_gap")
        self._gap_hist.append(gap)
        if len(self._gap_hist) > 400:
            self._gap_hist = self._gap_hist[-400:]
        if not bool(st.get("safety_ok")):
            self.stop_reason = "safety_fail_in_plan"
        if kind == "retract_material":
            v = -abs(float(seg.get("v", 2.5)))
            expo = float(st["xtip_w"]) - float(st["xtip_c"])
            v_c = v if expo <= 3.2 else 0.0
            return self._j2_action(st, v, 0.0, v_c, "retract_material")
        if kind == "roll":
            psi = float(seg.get("psi", 1.31)) * float(self.roll_sign)
            w = math.copysign(abs(float(seg.get("omega", 2.5))), psi)
            self.j2["roll_cmd"] += abs(w) * self.step_dt
            return self._j2_action(st, 0.0, w, 0.0, "roll")
        if kind == "push":
            v = float(seg.get("v", 0.9))
            return self._j2_action(st, v, 0.0, 0.0, "push")
        if kind == "hold":
            return self._j2_action(st, 0.0, 0.0, 0.0, "hold")
        return self._j2_action(st, 0.0, 0.0, 0.0, f"unknown:{kind}")

    def dump_mech(self, outdir) -> None:
        super().dump_mech(outdir)
        try:
            Path(outdir).joinpath("ablation_cfg.json").write_text(
                json.dumps(self.plan_cfg, ensure_ascii=False, indent=1),
                encoding="utf-8")
        except Exception:
            pass
