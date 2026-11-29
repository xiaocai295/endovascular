"""归因分析：三臂物理轨迹的首次/最大分歧，验证差异来自参考路径而非控制器或初始条件。"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent
RES = OUT / "results/pilot_branch75"


def load(arm):
    f = RES / f"branch75_{arm}_s0.json"
    if not f.exists():
        return None
    d = json.load(open(f, encoding="utf-8"))
    tips = np.array([r["tip"] for r in d["steps"]], dtype=float)
    s = np.array([r["s_mm"] for r in d["steps"]], dtype=float)
    v = np.array([r["v_cmd"] for r in d["steps"]], dtype=float)
    w = np.array([r["omega_cmd"] for r in d["steps"]], dtype=float)
    return {"tip": tips, "s": s, "v": v, "w": w, "summary": d["summary"]}


def main() -> int:
    data = {a: load(a) for a in ("coarse", "fixed", "cadfr")}
    if any(v is None for v in data.values()):
        print("三臂未全部完成")
        return 2
    ref = data["coarse"]
    n = min(len(d["tip"]) for d in data.values())
    print(f"公共步数 = {n}")
    print(f"{'pair':22s} {'first_div>0.01mm':>18s} {'first_div>0.05mm':>18s} {'max_tip_diff':>13s} {'max_act_diff':>13s}")
    pair_rows = []
    for a, b in (("coarse", "fixed"), ("coarse", "cadfr"), ("fixed", "cadfr")):
        da, db = data[a], data[b]
        m = min(len(da["tip"]), len(db["tip"]))
        dt = np.linalg.norm(da["tip"][:m] - db["tip"][:m], axis=1)
        dv = np.abs(da["v"][:m] - db["v"][:m])
        dw = np.abs(da["w"][:m] - db["w"][:m])
        first01 = int(np.argmax(dt > 0.01)) if (dt > 0.01).any() else -1
        first05 = int(np.argmax(dt > 0.05)) if (dt > 0.05).any() else -1
        row = {
            "pair": f"{a}-{b}", "n": m,
            "first_div_gt_0p01_step": first01,
            "first_div_gt_0p05_step": first05,
            "first_div_gt_0p01_s_mm": float(da["s"][first01]) if first01 >= 0 else None,
            "max_tip_diff_mm": float(dt.max()),
            "max_v_cmd_diff_mm_s": float(dv.max()),
            "max_omega_cmd_diff_rad_s": float(dw.max()),
            "n_steps_act_diff_gt_1e-9": int(((dv > 1e-9) | (dw > 1e-9)).sum()),
        }
        pair_rows.append(row)
        print(f"{row['pair']:22s} {str(row['first_div_gt_0p01_step']):>18s} "
              f"{str(row['first_div_gt_0p05_step']):>18s} {row['max_tip_diff_mm']:13.4f} "
              f"{row['max_v_cmd_diff_mm_s']:13.3f}")
    (RES / "attribution.json").write_text(
        json.dumps({"note": "同 seed/同控制器/同初始态；分歧只能来自参考路径几何",
                    "pairs": pair_rows}, ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
