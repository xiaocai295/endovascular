"""Phase 2：只改微导管跟随的目标滞后（delta_ref），导丝控制完全不变。"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
import run_case as R  # noqa: E402


class SteerPolicyCath(R.SteerPolicy):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.delta_ref = float(os.environ.get("CATH_DELTA_REF", "10"))


class MultiStagePolicyCath(R.MultiStagePolicy):
    def __init__(self, stages, **kwargs):
        super().__init__(stages, **kwargs)
        # 只替换导管律的目标滞后，不动导丝的 v_w/omega/方向判据
        self.steer = SteerPolicyCath(
            v_push=kwargs.get("steer_v_push", 15.0),
            v_cath_max=kwargs.get("v_c", 12.0),
            no_recovery=True,
            lookahead_mm=kwargs.get("lookahead_mm", 10.0),
        )
