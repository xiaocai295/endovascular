"""导出各检查点构型（人类可读 JSON）：尖端位置/切向、材料插入量、DOF 统计。"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rundir", default="results/main_R1R2")
    args = ap.parse_args()
    rd = Path(args.rundir)
    z = np.load(rd / "run_R1R2.npz", allow_pickle=True)
    cps = json.loads((rd / "checkpoints.json").read_text(encoding="utf-8"))
    out = {}
    for key, meta in cps.items():
        entry = dict(meta)
        tips_key = f"cp_{key}_tips_json"
        if tips_key in z:
            entry["tips"] = json.loads(str(z[tips_key]))
        dofs_key = f"cp_{key}_dofs"
        if dofs_key in z:
            d = np.asarray(z[dofs_key], float)
            entry["dofs_n"] = int(len(d))
            entry["dofs_first_mm"] = d[0, :3].tolist()
            entry["dofs_last_mm"] = d[-1, :3].tolist()
        safety_key = f"cp_{key}_safety_json"
        if safety_key in z:
            entry["safety"] = json.loads(str(z[safety_key]))
        for fk in ("coll", "radii", "active", "xpl", "ids", "xtips", "rotations"):
            k = f"cp_{key}_{fk}"
            if k in z:
                arr = np.asarray(z[k])
                entry[f"{fk}_shape"] = list(arr.shape)
                if fk in ("xtips", "rotations"):
                    entry[fk] = arr.tolist()
        out[key] = entry
    (rd / "checkpoint_configurations.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: {"step": v.get("step"), "arc_mm": v.get("arc_mm"),
                          "lateral_mm": v.get("lateral_mm")}
                      for k, v in out.items()}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
