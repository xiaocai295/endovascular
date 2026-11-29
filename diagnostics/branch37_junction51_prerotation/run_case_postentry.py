#!/usr/bin/env python
"""运行“固定成功前缀 + 进入后最小控制”case。

标准参数沿用 run_case.py；进入后的模式/分裂步/参考轨迹由环境变量控制：
  POST_REF, POST_MODE, POST_SPLIT, POST_VW, POST_HOLD, POST_ARC_GOAL
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
sys.path.insert(0, HERE)

import run_case as R  # noqa: E402
from controllers_postentry import ReplayThenPostPolicy  # noqa: E402

R.build_policy = lambda args: ReplayThenPostPolicy(args)

if __name__ == "__main__":
    R.main()
