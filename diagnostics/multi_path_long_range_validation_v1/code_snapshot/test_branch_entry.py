"""分叉归属修正的离线回归（不启动 SOFA、不改物理、不改 controller_v4）。

覆盖用户要求的 7 项：
T1 分叉公共端点不被直接认定为误入；
T2 连续线段投影不受离散采样密度影响（且与旧“最近顶点”口径的差异被量化）；
T3 已确认进入目标支能够被正确识别；
T4 真实进入竞争支仍能被检测（合成 + 真实轨迹）；
T5 恢复成功不因单帧距离变化而误判；
T6 重复恢复会触发有限停止（累计尝试/步数/无净推进）；
T7 branch_131 历史成功轨迹（v5）没有新增错误判定；C 的 5 个分叉同样无误判。

真实轨迹部分直接读 `runs/*/progress_at_stop.json` 与 v5 `run_nav.json`，
用新的 `JunctionEntryMonitor` 逐步回放，统计状态与误报。

输出 `entry_guard_regression.json` + 控制台 PASS/FAIL。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
BRANCHES = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"

import sys
sys.path.insert(0, str(HERE))
from branch_entry import (  # noqa: E402
    BranchGeom, EntryLimits, JunctionEntryMonitor, RetryBudget, build_junction_geoms,
)


def load_branches():
    data = json.loads(BRANCHES.read_text())["branches"]
    lines = {b["name"]: np.asarray(b["coordinates"], float) for b in data}
    radii = {b["name"]: np.asarray(b["radii"], float) for b in data}
    return lines, radii


def densify(P, step=0.05):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    n = int(np.ceil(s[-1] / step)) + 1
    ss = np.linspace(0, s[-1], n)
    return np.stack([np.interp(ss, s, P[:, k]) for k in range(3)], axis=1), ss


# --------------------------------------------------------------------- 合成
def synth_geoms(resample=0):
    jp = np.zeros(3)
    tgt = np.array([[0.0, 0, 0], [10.0, 0, 0]])
    cmp_ = np.array([[0.0, 0, 0], [0.0, 10.0, 0]])
    if resample:
        tgt, _ = densify(tgt, resample)
        cmp_, _ = densify(cmp_, resample)
    rt = np.full(len(tgt), 0.8)
    rc = np.full(len(cmp_), 0.8)
    g = {"b_t": BranchGeom.from_points("b_t", tgt, jp, rt),
         "b_c": BranchGeom.from_points("b_c", cmp_, jp, rc)}
    junc = {"name": "J1", "arc": 0.0, "target": "b_t", "competitors": ["b_c"]}
    return g, junc


def t1_shared_endpoint():
    g, junc = synth_geoms()
    mon = JunctionEntryMonitor(junc, g, EntryLimits())
    states = []
    for i, p in enumerate([[0.02, 0.01, 0], [0.03, -0.02, 0], [0.0, 0.02, 0],
                           [0.05, 0.0, 0], [0.10, 0.02, 0]]):
        es = mon.update(i, p, 0.0)
        states.append(es["state"])
    ok = all(s not in ("entered_competitor", "entered_target") for s in states)
    return ok, {"states": states,
                "note": "两分支共享端点，d_target≈d_sibling；深度<0.5mm 不确认进入"}


def t2_sampling_invariance():
    g0, _ = synth_geoms(resample=0)
    g1, _ = synth_geoms(resample=0.05)
    qs = [[0.3, 0.05, 0], [1.7, -0.1, 0], [5.2, 0.2, 0], [8.9, 0.0, 0], [0.0, 2.5, 0]]
    rows, ok = [], True
    for p in qs:
        a = g0["b_t"].project(p)
        b = g1["b_t"].project(p)
        d_ok = abs(a["d_mm"] - b["d_mm"]) < 1e-9
        s_ok = abs(a["depth_mm"] - b["depth_mm"]) < 1e-9
        ok = ok and d_ok and s_ok
        # 旧口径：最近顶点距离（稀疏折线）
        P = g0["b_t"].P
        d_vertex = float(np.min(np.linalg.norm(P - np.asarray(p, float)[None, :], axis=1)))
        rows.append({"p": p, "d_seg": a["d_mm"], "depth": a["depth_mm"],
                     "d_seg_dense": b["d_mm"], "d_vertex_sparse": d_vertex,
                     "vertex_minus_seg": d_vertex - a["d_mm"]})
    return ok, {"rows": rows,
                "note": "连续投影在 2 点/密采样下逐位一致；旧顶点口径在段中部会高估"}


def t3_target_entry():
    g, junc = synth_geoms()
    mon = JunctionEntryMonitor(junc, g, EntryLimits())
    seq = [[0.2, 0, 0], [0.4, 0, 0], [0.6, 0, 0], [0.9, 0, 0], [1.2, 0, 0]]
    states = [mon.update(i, p, 0.0)["state"] for i, p in enumerate(seq)]
    ok = states[-1] == "entered_target" and states[2] != "entered_target"
    return ok, {"states": states, "final": states[-1]}


def t4_competitor_entry():
    g, junc = synth_geoms()
    mon = JunctionEntryMonitor(junc, g, EntryLimits())
    seq = [[0, 0.2, 0], [0, 0.4, 0], [0, 0.6, 0], [0, 1.0, 0], [0, 1.5, 0]]
    states = [mon.update(i, p, 0.0)["state"] for i, p in enumerate(seq)]
    ok = states[-1] == "entered_competitor"
    return ok, {"states": states, "final": states[-1]}


def t5_single_frame_no_false_success():
    g, junc = synth_geoms()
    mon = JunctionEntryMonitor(junc, g, EntryLimits())
    seq = [[0.9, 0, 0], [0.05, 0, 0], [0.95, 0, 0], [0.05, 0, 0], [0.9, 0, 0]]
    states = [mon.update(i, p, 0.0)["state"] for i, p in enumerate(seq)]
    ok = "entered_target" not in states
    return ok, {"states": states,
                "note": "单帧进入不足以确认；需连续 3 帧"}


def t6_bounded_retry():
    lim = EntryLimits(max_jr_starts_per_junction=6, max_jr_steps_per_junction=160,
                      no_progress_window=80, no_progress_gain_mm=0.5,
                      no_progress_min_events=2)
    bud = RetryBudget(lim)
    started = 0
    for k in range(8):
        ok = bud.on_jr_start("J1", k * 10)
        started += 1
        if not ok:
            break
    stop1 = bud.stop_reason
    bud2 = RetryBudget(lim)
    reason = None
    for step in range(120):
        bud2.update_progress(step, 66.8 + 0.001 * (step % 3))
        if step % 20 == 0:
            bud2.on_jr_start("J1", step)
        reason = bud2.update_progress(step, 66.8 + 0.001 * (step % 3))
        if reason:
            break
    ok = (stop1 is not None and "attempts_exhausted" in stop1) and \
         (reason is not None and reason in ("no_net_progress",) or
          "attempts_exhausted" in str(bud2.stop_reason))
    return ok, {"attempts_stop": stop1, "no_progress_stop": bud2.stop_reason,
                "starts": started}


# --------------------------------------------------------------------- 真实轨迹
def replay_run(name, progress_path, task_path, lines, radii):
    task = json.loads(Path(task_path).read_text())
    prog = json.loads(Path(progress_path).read_text())
    recs = [r for r in prog["records"] if int(r.get("step", -1)) >= 0]
    mons = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"],
                "target": j["outgoing_branch"].replace("brain_branch_", "b"),
                "competitors": [c.replace("brain_branch_", "b")
                                for c in j.get("competitors") or []]}
        grp = build_junction_geoms(junc, lines, radii)
        mons[j["name"]] = JunctionEntryMonitor(junc, grp, EntryLimits())
    counts = {k: {"entered_target": 0, "entered_competitor": 0,
                  "transition": 0, "approach": 0} for k in mons}
    first_comp = {}
    for r in recs:
        s_w = float(r["arc_mm"])
        p = np.asarray(r["tip_pos_mm"], float)
        for k, mon in mons.items():
            if abs(s_w - mon.arc) > 12.0 and mon.state not in (
                    "entered_target", "entered_competitor"):
                continue
            es = mon.update(int(r["step"]), p, s_w)
            counts[k][es["state"]] = counts[k].get(es["state"], 0) + 1
            if es["state"] == "entered_competitor" and k not in first_comp:
                first_comp[k] = {"step": r["step"], "s_w": s_w,
                                 "depth_target": es["depth_target_mm"],
                                 "competitors": es["competitor_entered"]}
    return counts, first_comp


def main():
    lines, radii = load_branches()
    res = {}
    t1 = t1_shared_endpoint(); res["T1_shared_endpoint"] = {"pass": t1[0], **t1[1]}
    t2 = t2_sampling_invariance(); res["T2_sampling_invariance"] = {"pass": t2[0], **t2[1]}
    t3 = t3_target_entry(); res["T3_target_entry"] = {"pass": t3[0], **t3[1]}
    t4 = t4_competitor_entry(); res["T4_competitor_entry"] = {"pass": t4[0], **t4[1]}
    t5 = t5_single_frame_no_false_success(); res["T5_no_single_frame"] = {"pass": t5[0], **t5[1]}
    t6 = t6_bounded_retry(); res["T6_bounded_retry"] = {"pass": t6[0], **t6[1]}

    # T7：真实轨迹
    cases = [
        ("v5_branch_131", HERE / "runs/regression_branch131/progress.json",
         HERE / "tasks/task_REG_branch_131.json", False),
        ("C_branch_75", HERE / "runs/C_branch_75/run_nav.json",
         HERE / "tasks/task_C_branch_75.json", False),
        ("A_branch_137", HERE / "runs/A_branch_137/progress_at_stop.json",
         HERE / "tasks/task_A_branch_137.json", True),
        ("B_branch_37", HERE / "runs/B_branch_37/progress_at_stop.json",
         HERE / "tasks/task_B_branch_37.json", True),
    ]
    t7 = {}
    for name, prog, task, expect_wrong in cases:
        if not Path(prog).exists():
            continue
        counts, first = replay_run(name, prog, task, lines, radii)
        got_wrong = any(v["entered_competitor"] > 0 for v in counts.values())
        ok = (got_wrong if expect_wrong else not got_wrong)
        t7[name] = {"pass": bool(ok), "counts": counts, "first_competitor": first,
                    "expect_wrong_entry": expect_wrong}
    # v5 的 regression 只跑了 30 步（不到 J1），改用完整 v5 run_nav
    v5p = ENDO / "diagnostics/long_range_dual_nav_v5/run_goal/run_nav.json"
    if v5p.exists():
        counts, first = replay_run("v5_full", v5p,
                                   HERE / "tasks/task_REG_branch_131.json",
                                   lines, radii)
        got_wrong = any(v["entered_competitor"] > 0 for v in counts.values())
        t7["v5_full_branch_131"] = {"pass": not got_wrong, "counts": counts,
                                    "first_competitor": first,
                                    "expect_wrong_entry": False}
    res["T7_real_trajectories"] = t7

    all_pass = (t1[0] and t2[0] and t3[0] and t4[0] and t5[0] and t6[0]
                and all(v["pass"] for v in t7.values()))
    res["ALL_PASS"] = bool(all_pass)
    (HERE / "entry_guard_regression.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")

    for k, v in res.items():
        if k in ("ALL_PASS",):
            continue
        if k.startswith("T7"):
            for n, d in v.items():
                print(f"{'PASS' if d['pass'] else 'FAIL'}  T7:{n}  {d['counts']}  "
                      f"first_comp={d['first_competitor']}")
        else:
            print(f"{'PASS' if v['pass'] else 'FAIL'}  {k}")
    print(f"\nALL_PASS = {all_pass}")


if __name__ == "__main__":
    main()
