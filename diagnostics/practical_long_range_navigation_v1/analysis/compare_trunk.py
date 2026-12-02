"""离线对比：成功路径 vs 失败路径在公共主干上的进给-推进关系（只读历史记录）。

不做任何物理运行，只读取历史 actions.csv / progress.json。
输出 JSON + 文本表，用于判定
  (a) slack = xtip_w - arc_w 在成功与失败 run 中是否有系统性差异；
  (b) 分叉前的“零输入被动推进”是否也出现在成功 run 中。
"""
from __future__ import annotations

import csv
import json
import os
import sys

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
RUNS = {
    "C_branch_75(success)": "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75",
    "regression_branch131(success)": "diagnostics/multi_path_long_range_validation_v1/runs/regression_branch131",
    "A_branch_137(fail)": "diagnostics/multi_path_long_range_validation_v1/runs/A_branch_137",
    "A2_branch_137_guard(fail)": "diagnostics/multi_path_long_range_validation_v1/runs/A2_branch_137_guard",
    "g2_controller(fail)": "diagnostics/junction_coupled_control_v1/runs/g2_controller",
    "v5_branch131(success)": "diagnostics/long_range_dual_nav_v5/run_goal",
}


def fnum(x):
    try:
        v = float(x)
        return v if np.isfinite(v) else np.nan
    except Exception:
        return np.nan


def load(run_dir):
    p = os.path.join(ROOT, run_dir, "actions.csv")
    if not os.path.exists(p):
        return None
    rows = list(csv.DictReader(open(p)))
    out = []
    for r in rows:
        out.append({
            "step": int(fnum(r.get("step"))),
            "mode": (r.get("mode") or "").strip(),
            "v_w": fnum(r.get("v_w_cmd")),
            "w_w": fnum(r.get("w_w_cmd")),
            "v_c": fnum(r.get("v_c_cmd")),
            "xtip": fnum(r.get("xtip_w_after")),
            "arc": fnum(r.get("arc_w_after")),
            "ds": fnum(r.get("response_ds_w")),
            "lat": fnum(r.get("lateral_mm")),
            "gap": fnum(r.get("min_gap_mm")),
            "eff": fnum(r.get("action_efficiency_w")),
        })
    return out


def summarize(name, rec):
    xt = np.array([r["xtip"] for r in rec], float)
    ar = np.array([r["arc"] for r in rec], float)
    vw = np.array([r["v_w"] for r in rec], float)
    ok = np.isfinite(xt) & np.isfinite(ar)
    xt, ar, vw = xt[ok], ar[ok], vw[ok]
    if len(xt) < 5:
        return None
    slack = xt - ar
    ds = np.diff(ar)
    dx = np.diff(xt)
    feed = np.where(np.isfinite(vw[1:]), vw[1:], 0.0) * 0.132
    # ds[i] / feed[i] 同为“第 i 步相对第 i-1 步”
    # 只在“正进给”的步上统计转化率
    m = feed > 0.02
    ratio = ds[m] / np.maximum(feed[m], 1e-9) if np.any(m) else np.array([])
    # 零输入步的被动推进
    z = (np.abs(feed) < 1e-6)
    passive = ds[z]
    s = {
        "name": name,
        "n_steps": int(len(xt)),
        "arc_final_mm": float(ar[-1]),
        "xtip_final_mm": float(xt[-1]),
        "slack_final_mm": float(slack[-1]),
        "slack_max_mm": float(np.nanmax(slack)),
        "slack_at_arc": {},
        "feed_total_mm": float(np.nansum(feed)),
        "advance_total_mm": float(np.nansum(ds)),
        "global_ratio": float(np.nansum(ds) / max(np.nansum(feed), 1e-9)),
        "ratio_median": float(np.median(ratio)) if ratio.size else None,
        "ratio_p10": float(np.percentile(ratio, 10)) if ratio.size else None,
        "ratio_p90": float(np.percentile(ratio, 90)) if ratio.size else None,
        "n_zero_feed_steps": int(np.sum(z)),
        "passive_advance_median_mm": float(np.median(passive)) if passive.size else None,
        "passive_advance_p95_mm": float(np.percentile(np.abs(passive), 95)) if passive.size else None,
    }
    for target in (20.0, 40.0, 50.0, 60.0, 66.8):
        i = int(np.searchsorted(ar, target))
        if 0 < i < len(ar):
            s["slack_at_arc"][f"{target:.0f}mm"] = float(slack[i])
    return s


def main():
    out = {}
    for name, d in RUNS.items():
        rec = load(d)
        if rec is None:
            out[name] = {"error": "actions.csv missing", "dir": d}
            continue
        s = summarize(name, rec)
        if s is None:
            out[name] = {"error": "too few rows", "dir": d}
            continue
        s["dir"] = d
        out[name] = s
    print(json.dumps(out, indent=1, ensure_ascii=False))
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                           "trunk_comparison.json"), "w") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()
