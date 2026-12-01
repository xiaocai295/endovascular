"""新增多路径运行的机制统计（任务驱动：分叉/目标支/竞争支全部来自任务配置）。

对 `runs/*/` 中已完成的运行计算：
1. 每 10 mm 弧长窗口 × 导管状态（前推/保持/回撤）的 eta_w = Δs_w/Δu_w；
2. 每个真实分叉（进入前/进入后）的状态分类与持续误入事件；
3. 受阻/恢复块的真实远端响应（复用与历史分析相同的口径）。

输出：`new_runs_mechanism.json` 与 `new_runs_tables.md`。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from analyze_mechanisms import (  # noqa: E402
    attach_branch, classify_steps, recovery_analysis, step_features, summarize, table,
)

RUNS = ["A_branch_137", "B_branch_37", "C_branch_75", "A2_branch_137_guard",
        "regression_branch131"]


def load_run(d: Path):
    p = d / "run_nav.json"
    if not p.exists():
        return None, None
    data = json.loads(p.read_text())
    recs = [r for r in data["records"] if int(r.get("step", -1)) >= 0]
    task = json.loads((d / "task_used.json").read_text())
    return {"summary": data["summary"], "records": recs}, task


def key_of(n: str) -> str:
    return n.replace("brain_branch_", "b")


def junction_windows(task):
    js = task["junctions"]
    arcs = [float(j["arc_on_reference_mm"]) for j in js]
    out = []
    for i, j in enumerate(js):
        a = arcs[i]
        lo = (arcs[i - 1] + a) / 2.0 if i > 0 else max(0.0, a - 4.0)
        hi = (a + arcs[i + 1]) / 2.0 if i < len(js) - 1 else a + 8.0
        out.append((j["name"], a, lo, hi, key_of(j["outgoing_branch"]),
                    key_of(j["primary_competitor"]) if j.get("primary_competitor") else None))
    return out


def eta_tables(T, L):
    bins = []
    lo = 0.0
    while lo < L:
        hi = min(lo + 10.0, L)
        m = (T["arc"] >= lo) & (T["arc"] < hi) & T["fwd_w"]
        if int(m.sum()) > 0:
            row = {"window_mm": [lo, hi], "n_fwd": int(m.sum()),
                   "eta_all": summarize(T["eta_w"][m])}
            for cs in ("advancing", "held", "retracting"):
                mm = m & (T["cath_state"] == cs)
                row[cs] = ({"n": int(mm.sum()),
                            "eta": summarize(T["eta_w"][mm]),
                            "exposure_mean": (float(np.nanmean(T["exposure"][mm]))
                                              if int(mm.sum()) else None),
                            "kappa_mean": (float(np.nanmean(T["kappa"][mm]))
                                           if int(mm.sum()) else None)}
                           if int(mm.sum()) else None)
            bins.append(row)
        lo = hi
    return bins


def junction_table(T, task):
    per = {}
    ds3, du3 = step_features(T)
    for jn, a, lo, hi, tgt, sib in junction_windows(task):
        idx = np.flatnonzero((T["arc"] >= lo) & (T["arc"] <= hi))
        if len(idx) == 0 or sib is None:
            continue
        d_tgt = np.full(len(T["arc"]), np.nan)
        d_sib = np.full(len(T["arc"]), np.nan)
        for i in idx:
            d_tgt[i] = T["_branch"].get(tgt, np.full(len(T["arc"]), np.nan))[i]
            d_sib[i] = T["_branch"].get(sib, np.full(len(T["arc"]), np.nan))[i]
        rows = classify_steps(T, idx, ds3, du3, a, tgt, sib, d_tgt, d_sib, T["_nearest"])
        counts = {}
        for r in rows:
            counts[r["label"]] = counts.get(r["label"], 0) + 1
        episodes, in_ep = [], False
        for r in rows:
            if r["sustained_wrong"] and not in_ep:
                episodes.append({"step": r["step"], "arc": r["arc"],
                                 "margin": r["margin"], "lateral": r["lateral"]})
                in_ep = True
            elif not r["sustained_wrong"]:
                in_ep = False
        # 通过判定：进入后最近支为目标支且持续 >=3 步
        passed = None
        post = [r for r in rows if r["arc"] > a + 0.3]
        k = 0
        for r in post:
            k = k + 1 if r["nearest"] == tgt else 0
            if k >= 3:
                passed = {"arc": r["arc"], "step": r["step"]}
                break
        per[jn] = {"arc": a, "window": [lo, hi], "target": tgt, "sibling": sib,
                   "n_steps": len(rows), "counts": counts,
                   "sustained_wrong_steps": int(sum(r["sustained_wrong"] for r in rows)),
                   "episodes": episodes, "passed": passed,
                   "first_post_cross": ({**post[0]} if post else None)}
    return per


def junction_entry_diagnostics(run, task):
    """分叉入口诊断：进入瞬间的滚转误差、前 6 步滚转权限与是否进入目标支。

    只读取记录，不改变控制。用于区分“几何不可入”与“滚转权限不足/方向错误”。
    """
    recs = run["records"]
    arc = np.array([r["arc_mm"] for r in recs], float)
    out = {}
    dt_step = 0.132
    for j in task["junctions"]:
        jn = j["name"]
        a = float(j["arc_on_reference_mm"])
        idx = int(np.searchsorted(arc, a - 0.25, side="left"))
        if idx >= len(recs):
            out[jn] = {"reached": False}
            continue
        r = recs[idx]
        c = r.get("controller") or {}
        w6 = 0.0
        for q in recs[max(0, idx - 6):idx + 1]:
            act = q.get("action")
            if act is not None and len(act) >= 2:
                w6 += abs(float(act[1])) * dt_step
        tgt = key_of(j["outgoing_branch"])
        sib = key_of(j["primary_competitor"]) if j.get("primary_competitor") else None
        post = [q for q in recs[idx:] if q["arc_mm"] > a + 0.3]
        k = 0
        entered = False
        for q in post:
            nb = (q.get("branch") or {}).get("nearest")
            k = k + 1 if nb == tgt else 0
            if k >= 3:
                entered = True
                break
        first_wrong = None
        for q in post:
            if q["arc_mm"] > a + 5.0:
                break
            d = (q.get("branch") or {}).get("distances_mm") or {}
            if d.get(tgt) is not None and d.get(sib) is not None \
                    and float(d[sib]) + 0.35 < float(d[tgt]):
                first_wrong = {"step": q["step"], "arc": q["arc_mm"],
                               "lat": q["lateral_mm"]}
                break
        out[jn] = {"reached": True, "arc": a, "step": r["step"],
                   "arc_at_cross": float(r["arc_mm"]),
                   "lateral_at_cross": float(r["lateral_mm"]),
                   "mode_at_cross": r["mode"],
                   "roll_error_rad": c.get("roll_error_rad"),
                   "roll_cmd_abs_rad_last6": w6,
                   "target": tgt, "sibling": sib,
                   "entered_target": bool(entered),
                   "first_wrong_branch": first_wrong}
    return out


def main():
    res, lines = {}, []
    for name in RUNS:
        run, task = load_run(HERE / "runs" / name)
        if run is None:
            print(f"[skip] {name}: 未完成")
            continue
        T = attach_branch(table(run["records"]), run["records"])
        L = float(task["reference_path"]["length_mm"])
        item = {
            "task_id": task["task_id"], "length_mm": L,
            "route": task["route"], "stop_reason": run["summary"].get("stop_reason"),
            "arrived": run["summary"].get("arrived"),
            "max_safe_arc_mm": run["summary"].get("max_safe_arc_mm"),
            "final_arc_mm": run["summary"].get("final_arc_mm"),
            "final_goal_distance_mm": run["summary"].get("final_goal_distance_mm"),
            "eta_by_window": eta_tables(T, L),
            "junctions": junction_table(T, task),
            "junction_entry": junction_entry_diagnostics(run, task),
            "recovery": recovery_analysis(T),
            "stall_events": run["summary"].get("stall_events"),
            "endgame_events": run["summary"].get("endgame_events"),
        }
        res[name] = item
        print(f"[ok] {name}: stop={item['stop_reason']} arc={item['final_arc_mm']}")

        lines.append(f"\n## {name}（{task['task_id']}，L={L:.2f} mm）")
        lines.append("")
        lines.append(f"- 停止：{item['stop_reason']}；到达={item['arrived']}；"
                     f"最大安全进度={_f(item['max_safe_arc_mm'])} mm；"
                     f"最终弧长={_f(item['final_arc_mm'])} mm；"
                     f"目标距离={_f(item['final_goal_distance_mm'])} mm")
        lines.append("")
        lines.append("| 弧长窗口 | 正向步 | eta 中位 | eta IQR | 前推步 | 前推 eta | 保持步 | 保持 eta | 回撤步 | 回撤 eta |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|")
        for b in item["eta_by_window"]:
            def cell(k):
                d = b.get(k)
                if not d or not d["eta"].get("n"):
                    return "0", "—"
                return str(d["n"]), f"{d['eta']['median']:.3f}"
            na, ea = cell("advancing")
            nh, eh = cell("held")
            nr, er = cell("retracting")
            e = b["eta_all"]
            iqr = (f"{e['p25']:.3f}–{e['p75']:.3f}" if e.get("n") else "—")
            lines.append(f"| {b['window_mm'][0]:.0f}–{b['window_mm'][1]:.0f} | "
                         f"{b['n_fwd']} | {_f(e.get('median'))} | {iqr} | "
                         f"{na} | {ea} | {nh} | {eh} | {nr} | {er} |")
        lines.append("")
        lines.append("| 分叉 | 弧长 | 目标/竞争 | 进入后步数 | 正常 | 低效 | 支内受阻 | "
                     "方向不确定 | 标签歧义 | 误入候选 | 持续误入 | 通过 |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
        for jn, d in item["junctions"].items():
            c = d["counts"]
            lines.append(
                f"| {jn} | {d['arc']:.2f} | {d['target']}/{d['sibling']} | {d['n_steps']} | "
                f"{c.get('normal_advance', 0)} | {c.get('low_efficiency_advance', 0)} | "
                f"{c.get('constrained_in_correct_branch', 0)} | "
                f"{c.get('pre_entry_direction_unclear', 0)} | "
                f"{c.get('projection_label_ambiguity', 0)} | "
                f"{c.get('real_wrong_entry_candidate', 0)} | "
                f"{d['sustained_wrong_steps']} | "
                f"{'是' if d['passed'] else '否'} |")
        if item["recovery"]["blocks"]:
            lines.append("")
            lines.append("| 恢复块 | n | s 前→后 | Δs_w | Δu_w | 自由段压缩前→后 | 尖端夹角前→后 | 净空前→后 |")
            lines.append("|---|---|---|---|---|---|---|---|")
            for b in item["recovery"]["blocks"]:
                lines.append(
                    f"| {b['mode']} | {b['n']} | {b['s_before']:.2f}→{b['s_after']:.2f} | "
                    f"{b['ds_w_mm']:+.3f} | {b['du_w_mm']:+.3f} | "
                    f"{_f(b['free_minus_before'])}→{_f(b['free_minus_after'])} | "
                    f"{_f(b['tip_angle_before'])}→{_f(b['tip_angle_after'])} | "
                    f"{_f(b['gap_before'])}→{_f(b['gap_after'])} |")
        lines.append("")
        lines.append("| 分叉 | 弧长 | 进入步 | 进入横向 | 进入模式 | 滚转误差(rad) | 前6步滚转量(rad) | 目标/竞争 | 进入目标支 | 首次误入 |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|")
        for jn, d in item["junction_entry"].items():
            if not d.get("reached"):
                lines.append(f"| {jn} | — | — | — | — | — | — | — | 未到达 | — |")
                continue
            fw = d["first_wrong_branch"]
            fw_txt = "—" if fw is None else "step {}@{:.2f}mm".format(
                fw["step"], fw["arc"])
            lines.append(
                f"| {jn} | {d['arc']:.2f} | {d['step']} | {d['lateral_at_cross']:.2f} | "
                f"{d['mode_at_cross']} | {_f(d['roll_error_rad'], 2)} | "
                f"{d['roll_cmd_abs_rad_last6']:.2f} | {d['target']}/{d['sibling']} | "
                f"{'是' if d['entered_target'] else '否'} | {fw_txt} |")
    (HERE / "new_runs_mechanism.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    (HERE / "new_runs_tables.md").write_text(
        "# 新增多路径运行的机制统计\n" + "\n".join(lines) + "\n", encoding="utf-8")
    print("\n[write] new_runs_mechanism.json / new_runs_tables.md")


def _f(v, nd=3):
    if v is None:
        return "—"
    try:
        if not np.isfinite(v):
            return "—"
    except Exception:
        return str(v)
    return f"{float(v):.{nd}f}"


if __name__ == "__main__":
    main()
