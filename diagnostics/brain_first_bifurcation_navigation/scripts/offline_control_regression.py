"""纯离线回归：用历史真实动作/状态记录验证修正后的指标与受阻判定。

只读取已保存的 run_*.json，不推进任何物理。验证：
1. 连续线段投影能测出离散投影被量化掉的亚 0.1 mm 空间增量；
2. 受阻窗口只统计真正完成的推进动作（窗口起点=第一条推进动作执行前状态）；
3. Round 2 run 3 的四段真实增量与外部审查数值一致：
   - step 70–71：材料 +1.056 mm，空间 +0.0096 mm（应判受阻）
   - step 78–79：材料 +1.056 mm，空间 +0.0634 mm（不应判受阻；旧离散投影为 0.0）
   - step 80–81：材料 −0.792 mm，空间 −0.0378 mm（回退，不进入推进窗口）
   - step 82–85：材料 +1.584 mm，空间 −0.991 mm（恢复期后退，不进入推进窗口）
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parent
_ENDO = _ROOT.parents[2]
_CAND = _ROOT / "candidate_env"
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench", _CAND):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import PathTracker, load_path  # noqa: E402

EXPECT = {
    "70-71": {"material_mm": 1.056, "arc_mm": 0.0096},
    "78-79": {"material_mm": 1.056, "arc_mm": 0.0634},
    "80-81": {"material_mm": -0.792, "arc_mm": -0.0378},  # 回退为负
    "82-85": {"material_mm": 1.584, "arc_mm": -0.991},
}


def _records(path: Path):
    d = json.loads(path.read_text())
    return [r for r in d["records"] if int(r["step"]) >= 0]


def _arcs_continuous(recs, ref):
    """按时间顺序对保存的真实尖端位置做连续投影（窗口 6 mm，避免跳变）。"""
    tr = PathTracker(ref, window_mm=6.0)
    tr.reset(0)
    out = []
    for r in recs:
        pr = tr.project_continuous(np.asarray(r["tip_pos_mm"], float))
        out.append(float(pr["arc_mm"]))
    return np.asarray(out, float)


def _window(recs, arcs, a: int, b: int):
    """窗口 [a,b]：从 a 前一条记录到 b 的状态（只用于完整动作区间）。"""
    ia = next(i for i, r in enumerate(recs) if int(r["step"]) == a)
    ib = next(i for i, r in enumerate(recs) if int(r["step"]) == b)
    if ia == 0:
        return None
    mat = float(recs[ib]["xtips_mm"][0] - recs[ia - 1]["xtips_mm"][0])
    arc = float(arcs[ib] - arcs[ia - 1])
    p0 = np.asarray(recs[ia - 1]["tip_pos_mm"], float)
    p1 = np.asarray(recs[ib]["tip_pos_mm"], float)
    d = p1 - p0
    n = float(np.linalg.norm(d))
    return {
        "steps": f"{a}-{b}",
        "material_mm": mat,
        "arc_mm": arc,
        "spatial_mm": n,
        "direction_xyz": (d / n).tolist() if n > 1e-12 else None,
        "efficiency": (arc / mat) if abs(mat) > 1e-12 else None,
        "v_cmds": [recs[i]["action"][0] for i in range(ia, ib + 1)],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run3", default=str(_ROOT / "results/round2_bifurcation/run_round2.json"))
    ap.add_argument("--run1", default=str(_ROOT / "results/main_R1R2/run_R1R2.json"))
    ap.add_argument("--out", default=str(_ROOT / "results/round2_bifurcation/offline_control_regression.json"))
    args = ap.parse_args()

    ref = load_path("brain_branch_131")
    out = {"note": "纯离线：只读历史记录，不推进物理", "windows": {}, "checks": {}}
    for tag, path in (("run3", Path(args.run3)), ("run1", Path(args.run1))):
        if not path.exists():
            continue
        recs = _records(path)
        arcs = _arcs_continuous(recs, ref)
        wins = {}
        for a, b in ((70, 71), (78, 79), (80, 81), (82, 85)):
            step_a = int(recs[0]["step"])
            have = {int(r["step"]) for r in recs}
            if a not in have or b not in have:
                continue
            wins[f"{a}-{b}"] = _window(recs, arcs, a, b)
        out["windows"][tag] = wins

    # 与外部审查数值比对（仅 run3）
    checks = {}
    for key, exp in EXPECT.items():
        got = (out["windows"].get("run3") or {}).get(key)
        if got is None:
            checks[key] = {"status": "missing"}
            continue
        dm = abs(got["material_mm"] - exp["material_mm"])
        da = abs(got["arc_mm"] - exp["arc_mm"])
        checks[key] = {
            "expected": exp,
            "got_material_mm": got["material_mm"],
            "got_arc_mm": got["arc_mm"],
            "delta_material_mm": dm,
            "delta_arc_mm": da,
            "status": "PASS" if (dm <= 0.005 and da <= 0.005) else "FAIL",
        }
    out["checks"] = checks

    # 修正后的受阻窗口判定（只统计完整推进动作，窗口=2）
    stall_check = {}
    for tag, wins in out["windows"].items():
        rows = []
        for k, v in wins.items():
            if v["v_cmds"] and all(x > 0 for x in v["v_cmds"]):
                rows.append({"window": k, "arc_mm": v["arc_mm"],
                             "material_mm": v["material_mm"],
                             "stalled_at_0.05mm": bool(v["arc_mm"] < 0.05)})
        stall_check[tag] = rows
    out["stall_windows"] = stall_check

    # 旧离散投影对照（证明 78-79 的假受阻来自量化）
    d3 = json.loads(Path(args.run3).read_text())
    disc = {int(r["step"]): float(r["arc_mm"]) for r in d3["records"] if int(r["step"]) >= 0}
    disc_win = {}
    for a, b in ((70, 71), (78, 79)):
        if (a - 1) in disc and b in disc:
            disc_win[f"{a}-{b}"] = disc[b] - disc[a - 1]
    out["discrete_projection_windows"] = disc_win

    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    for k, v in checks.items():
        print(f"{k}: {v['status']}  material={v.get('got_material_mm')} "
              f"arc={v.get('got_arc_mm')}  (exp {EXPECT[k]})")
    print("discrete windows (old metric):", disc_win)
    print("stall windows (new metric):", json.dumps(stall_check, ensure_ascii=False))
    print("written", args.out)


if __name__ == "__main__":
    main()
