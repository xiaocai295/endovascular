#!/usr/bin/env python
"""Phase 4 运行器：只改导丝预弯头端几何（独立敏感性分组，不与原配置混合）。

环境变量：
    GW_TIP_RADIUS      默认 2.0 mm
    GW_TIP_ANGLE_DEG   默认 72 deg
其余器械/物理参数与原配置相同。
"""
from __future__ import annotations

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
import run_case as R  # noqa: E402
import diag_lib as L  # noqa: E402
from eve_bench.cerebrovascular import MechanicalThrombectomy  # noqa: E402


def make_intervention_geom():
    radius = float(os.environ.get("GW_TIP_RADIUS", "2.0"))
    angle = float(os.environ.get("GW_TIP_ANGLE_DEG", "72.0"))
    return MechanicalThrombectomy(
        reference_path_file=L.PATH_FILE,
        path_unit="mm",
        path_lookahead_mm=10.0,
        guidewire_tip_radius=radius,
        guidewire_tip_angle=math.radians(angle),
        catheter_shape="jshaped",
        catheter_tip_length=15.0,
        catheter_tip_radius=2.0,
        catheter_tip_angle=math.radians(72.0),
        guidewire_young_modulus_tip=423600.0,
        guidewire_young_modulus_straight=83700.0,
        catheter_young_modulus_tip=79400.0,
        catheter_young_modulus_straight=79400.0,
        friction=0.1,
        dt_simulation=0.003,
        lcp_max_iterations=3000,
        lcp_build=False,
    )


L.make_intervention = make_intervention_geom

if __name__ == "__main__":
    R.main()
