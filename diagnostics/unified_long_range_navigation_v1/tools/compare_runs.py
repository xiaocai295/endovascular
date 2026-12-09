"""两组真实运行逐步对照（用于第 107 步动作分歧与 J2 局部实验分析）。

只读 `actions.csv` / `run_nav.json`，输出：
- 首个动作差异步号及其前后 2 步的四通道命令；
- 首差时刻的状态差（弧长、横向、材料、旋转、最近分支）；
- 每个分岔的首次跨越/持续进入/离开；
- 滚转使用统计（导丝 vs 导管、各阶段累计）。

用法：
  python tools/compare_runs.py --a <runA> --b <runB> [--out cmp.json]
A 视为基线（例如历史 D2），B 为对照（例如统一控制器）。
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

KEYS = ("v_w_cmd", "w_w_cmd", "v_c_cmd", "w_c_cmd")


def _rows(run: Path):
    p = run / "actions.csv"
    if not p.is_file():
        exact = sorted(run.glob("actions*.csv"))
        if not exact:
            return []
        p = exact[0]
    with open(p, encoding="utf-8") as fh:
        return [r for r in csv.DictReader(fh)
                if str(r.get("v_w_cmd", "")).strip() != ""]


def _f(x, d=None):
    try:
        return float(x)
    except (TypeError, ValueError):
        return d


def _nav(run: Path):
    for name in ("run_nav.json", "run_nav.partial.json"):
        p = run / name
        if p.is_file():
            return json.loads(p.read_text(encoding="utf-8"))
    return {}


def _junction_table(summary):
    out = {}
    for j in summary.get("junctions") or []:
        out[j["name"]] = {
            "junction_arc_mm": j.get("junction_arc_mm"),
            "first_cross": j.get("first_projection_cross"),
            "sustained_entry": j.get("sustained_entry"),
            "target_hold_steps": j.get("target_hold_steps"),
            "left_target_after": j.get("left_target_after"),
        }
    return out


def _roll_stats(rows):
    st = {"n": len(rows), "w_w_nonzero": 0, "w_c_nonzero": 0, "both_roll": 0,
          "sum_abs_w_w_rad": 0.0, "sum_abs_w_c_rad": 0.0,
          "push_steps": 0, "retract_steps": 0}
    for r in rows:
        ww = _f(r.get("w_w_cmd"), 0.0)
        wc = _f(r.get("w_c_cmd"), 0.0)
        vw = _f(r.get("v_w_cmd"), 0.0)
        st["w_w_nonzero"] += int(abs(ww) > 1e-9)
        st["w_c_nonzero"] += int(abs(wc) > 1e-9)
        st["both_roll"] += int(abs(ww) > 1e-9 and abs(wc) > 1e-9)
        st["sum_abs_w_w_rad"] += abs(ww) * 0.132
        st["sum_abs_w_c_rad"] += abs(wc) * 0.132
        st["push_steps"] += int(vw > 0.01)
        st["retract_steps"] += int(vw < -0.01)
    return st


def compare(a: Path, b: Path, step_lo: int = 0, step_hi: int = 10 ** 9) -> dict:
    ra, rb = _rows(a), _rows(b)
    out = {"a": str(a), "b": str(b),
           "n_a": len(ra), "n_b": len(rb),
           "roll_a": _roll_stats(ra), "roll_b": _roll_stats(rb)}
    diffs = []
    for i in range(min(len(ra), len(rb))):
        sa = int(_f(ra[i].get("step"), -1))
        sb = int(_f(rb[i].get("step"), -1))
        if sa != sb:
            out["step_misalign"] = {"index": i, "a": sa, "b": sb}
            break
        if not (step_lo <= sa <= step_hi):
            continue
        ca = [_f(ra[i].get(k)) for k in KEYS]
        cb = [_f(rb[i].get(k)) for k in KEYS]
        if ca != cb:
            diffs.append({"index": i, "step": sa, "mode_a": ra[i].get("mode"),
                          "mode_b": rb[i].get("mode"),
                          "cmd_a": ca, "cmd_b": cb,
                          "arc_a": _f(ra[i].get("arc_w_after")),
                          "arc_b": _f(rb[i].get("arc_w_after")),
                          "lat_a": _f(ra[i].get("lateral_mm")),
                          "lat_b": _f(rb[i].get("lateral_mm")),
                          "xw_a": _f(ra[i].get("xtip_w_after")),
                          "xw_b": _f(rb[i].get("xtip_w_after")),
                          "xc_a": _f(ra[i].get("xtip_c_after")),
                          "xc_b": _f(rb[i].get("xtip_c_after"))})
    out["n_action_diffs"] = len(diffs)
    out["first_diff"] = diffs[0] if diffs else None
    out["first_diff_window"] = diffs[:6]
    na, nb = _nav(a), _nav(b)
    out["junctions_a"] = _junction_table(na.get("summary") or {})
    out["junctions_b"] = _junction_table(nb.get("summary") or {})
    for tag, nv in (("a", na), ("b", nb)):
        s = nv.get("summary") or {}
        out[f"summary_{tag}"] = {
            "stop_reason": s.get("stop_reason"),
            "arrived": s.get("arrived"),
            "n_control_steps": s.get("n_control_steps", s.get("n_env_steps")),
            "final_arc_mm": s.get("final_arc_mm"),
            "final_goal_distance_mm": s.get("final_goal_distance_mm"),
            "state_counts": s.get("state_counts"),
            "controller_params": s.get("controller_params"),
        }
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", required=True)
    ap.add_argument("--b", required=True)
    ap.add_argument("--out", default=None)
    ap.add_argument("--step-lo", type=int, default=0)
    ap.add_argument("--step-hi", type=int, default=10 ** 9)
    args = ap.parse_args(argv)
    res = compare(Path(args.a), Path(args.b), args.step_lo, args.step_hi)
    text = json.dumps(res, ensure_ascii=False, indent=1)
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
