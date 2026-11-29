#!/usr/bin/env python
"""Phase 2 运行器：原 run_case.py + 仅改导管目标滞后（env CATH_DELTA_REF）。"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, HERE)
sys.path.insert(0, OLD)
import run_case as R  # noqa: E402
from controllers_cath import MultiStagePolicyCath  # noqa: E402

R.MultiStagePolicy = MultiStagePolicyCath

if __name__ == "__main__":
    R.main()
