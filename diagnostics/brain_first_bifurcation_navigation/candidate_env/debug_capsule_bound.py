"""调试：定位 capsule 弦偏差上界 h 异常偏大的具体区段（一次性诊断）。"""
from __future__ import annotations

import os
import sys
import json
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")
import numpy as np

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE))

from scene import build_scene  # noqa: E402
import instrument_kinematics as ik  # noqa: E402

records = []
_orig = ik.InstrumentKinematics.chord_deviation_bound


def _dbg(self, dev, xa, xb, dofs, pa, pb):
    h = _orig(self, dev, xa, xb, dofs, pa, pb)
    if h > 0.05:
        ba = self._beam_for(dev, xa)
        bb = self._beam_for(dev, xb)
        records.append({
            "xa": float(xa), "xb": float(xb),
            "beam_a": int(ba[0]), "bary_a": float(ba[1]),
            "beam_b": int(bb[0]), "bary_b": float(bb[1]),
            "h": float(h),
            "L_a": float(self.tables[dev].length_list[int(ba[0])]),
            "L_b": float(self.tables[dev].length_list[int(bb[0])]),
            "range_a": self.tables[dev].curv_abs[int(ba[0])].tolist(),
            "range_b": self.tables[dev].curv_abs[int(bb[0])].tolist(),
            "n_beams": int(self.tables[dev].n_beams),
        })
    return h


ik.InstrumentKinematics.chord_deviation_bound = _dbg

b = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True, seed=0)
sim = b.sim
act = np.array([[10.0, 0.0]])
for k in range(12):
    sim._safety_stopped = False
    t = time.time()
    sim.step(act.copy(), 1.0 / 7.5)
    tr = sim._safety_trace[-1]
    print(k, "xtip", round(float(sim._inserted_lengths[0]), 3),
          "gap", tr.get("min_surface_gap"),
          "cap", (tr.get("capsule_check") or {}).get("min_gap"),
          "hmax", (tr.get("capsule_check") or {}).get("max_chord_deviation_bound_mm"),
          "t", round(time.time() - t, 1), flush=True)
out = Path("../logs/capsule_debug.json")
out.write_text(json.dumps(records[:200], ensure_ascii=False, indent=1), encoding="utf-8")
print("n_records", len(records))
for r in records[:10]:
    print(json.dumps(r, ensure_ascii=False))
sim.close()
