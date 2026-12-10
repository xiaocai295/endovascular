"""成功/失败轨迹回放回归（离线，不启动 SOFA）。

这是本轮最关键的回归：把**历史成功 D2 的真实 404 步状态序列**喂给当前
统一控制器，检查它不会把“正常成功路径”误判成受阻/误入竞争支/需要回撤；
再把**本轮失败 full2 的 332 步状态序列**喂进去，检查它不会在竞争支occupied
时继续推进，并给出明确停止原因。

动机：本轮控制器修改曾连续 4 次因“只在失败序列上验证”而遗漏分支
（release 目标支判据、enter 预算、J1 竞争支虚报、eval 阶段 `_unit` 未导入）。
本测试要求：任何一次修改都必须同时通过成功轨迹与失败轨迹。

运行：python3 tests/test_replay_trajectories.py
"""
from __future__ import annotations

import json
import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
ROOT = UNIFIED.parents[1]

sys.path.insert(0, str(HERE))
import numpy as np  # noqa: E402

from test_unified_recovery import (  # noqa: E402
    make_ctrl, load_task, load_records, st_from,
)

RESULTS = {"checks": [], "schema": "unified_replay_regression_v2"}
# 类型：regression=正常回归（成功/失败轨迹、进入评价、静态检查）
DEFAULT_KIND = "regression"
KIND_SEMANTICS = {
    "regression": "正常回归测试：PASS 表示当前实现满足该契约",
    "known_defect": "已知缺陷复现测试：PASS 表示缺陷仍存在，不代表已修复",
}


def check(cid, name, cond, detail="", kind=None):
    kind = kind or DEFAULT_KIND
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "kind": kind, "detail": str(detail)})
    print(f"[{st}][{kind}] {cid} {name} {detail}")


def _load_records(path: Path):
    d = json.loads(path.read_text(encoding="utf-8"))
    return [r for r in d["records"] if r["step"] >= 0]


def _replay(recs, task, watch_keys=("release_begin", "release_escalate",
                                    "wrong_entry", "prac_abort_competitor",
                                    "j2_exit_unverified")):
    ctrl = make_ctrl(task)
    events = []
    trace = []
    orig = ctrl._ev
    ctrl._ev = lambda ev: (events.append(ev), orig(ev))[1]
    stops = None
    err = None
    n = 0
    try:
        for r in recs:
            out = ctrl.step(st_from(r))
            n += 1
            es = ctrl._cur_entry or {}
            comps = es.get("competitors") or {}
            sib = max([float(v["depth_mm"]) for v in comps.values()
                       if v.get("depth_mm") is not None], default=None)
            a = out.get("action")
            trace.append({
                "step": int(r["step"]),
                "mode": (out.get("log") or {}).get("mode"),
                "v_w": None if a is None else float(a[0, 0]),
                "w_w": None if a is None else float(a[0, 1]),
                "v_c": None if a is None else float(a[1, 0]),
                "sib_depth": sib,
                "sib_lim": float(ctrl.rec["sib_enter_depth_mm"]),
                "target_depth": es.get("depth_target_mm"),
                "entry_state": es.get("state")})
            if out.get("stop"):
                stops = out["stop"]
                break
    except Exception:  # noqa: BLE001
        err = traceback.format_exc()[-900:]
    hits = [e for e in events if e.get("event") in watch_keys]
    return ctrl, events, hits, stops, err, n, trace


def _branch_depths(rec, target="b156", sib="b155"):
    d = (rec.get("branch") or {}).get("distances_mm") or {}
    return d.get(target), d.get(sib)


def t_success_trajectory():
    """历史成功 D2 的 404 步：无异常、无停止、不进入深回撤/退出失败，且能认证进入。

    注：D2 自身在 J2 就有一次“轻量释放+滚转”（第 192–201 步），因此不能要求
    零回撤；真正的不变量是：不升级到 deep_retract、不出现 exit_unverified、
    不反复恢复，并在随后认证 `j2_success`。
    """
    recs = _load_records(
        ROOT / "diagnostics/interface_residual_closure_v1/archive/"
              "branch_137_D2_goal/run_nav.json")
    ctrl, events, hits, stops, err, n, trace = _replay(recs, load_task())
    kinds = [e.get("event") for e in events]
    n_rel = kinds.count("release_begin")
    n_deep = kinds.count("release_escalate") + sum(
        1 for k in kinds if k == "deep_retract")
    n_unver = kinds.count("release_unverified")
    n_ok = kinds.count("j2_success")
    ok = (err is None and stops is None and n_rel <= 2 and n_deep == 0
          and n_unver == 0 and n_ok >= 1)
    check("P01", "成功轨迹（D2 404 步）不回撤升级、不退出失败、能认证进入", ok,
          f"n={n} stop={stops} release={n_rel} deep={n_deep} unverified={n_unver} "
          f"j2_success={n_ok} err={None if err is None else err[:160]}")


def t_success_target_inside_never_released():
    """成功轨迹中尖端在目标支内（dT < dS）时不得升级深回撤或判退出失败。"""
    recs = _load_records(
        ROOT / "diagnostics/interface_residual_closure_v1/archive/"
              "branch_137_D2_goal/run_nav.json")
    ctrl, events, hits, stops, err, n, trace = _replay(recs, load_task())
    inside = 0
    for r in recs:
        dT, dS = _branch_depths(r)
        if dT is not None and dS is not None and dT + 0.05 < dS:
            inside += 1
    kinds = [e.get("event") for e in events]
    bad = [k for k in kinds if k in ("release_escalate", "release_unverified",
                                     "j2_exit_unverified")]
    ok = (err is None and inside > 50 and not bad)
    check("P02", "成功轨迹中目标支内状态不升级深回撤", ok,
          f"target_closer_steps={inside} bad={bad[:5]}")


def t_failure_trajectory():
    """失败 full2 的 332 步：竞争支占据时**不得**再下发正向推进，且必须明确停止。

    这是本轮修正的核心：旧实现只检查“是否产生 j2 停止原因”，循环体为空
    （`for r in recs: pass`），因此即使控制器在竞争支内继续推进也会 PASS。
    新实现逐步检查真实动作权限：
    - 竞争支深度 >= `sib_enter_depth_mm` 的每一步，导丝正向命令必须为 0；
    - 该构型必须在轨迹中真实出现（否则测试无判别力，判 FAIL）；
    - 且最终必须给出明确的 J2 停止原因。
    """
    recs = load_records()
    ctrl, events, hits, stops, err, n, trace = _replay(recs, load_task())

    def _occupied(t):
        """竞争支真实占据：目标支未进入（深度<=0.25）且竞争支深度>=进入阈值。

        仅用竞争支投影深度不足以定义“占据”：分岔后两管腔走廊重叠时，尖端已在
        目标支深处（深度 5 mm 量级）仍会同时对竞争支报 0.5–0.9 mm 投影深度
        （本轨迹 9 步）。该情形不属于错误支占据，控制器继续推进是正确的。
        """
        td = t["target_depth"]
        return (t["sib_depth"] is not None and t["sib_depth"] >= t["sib_lim"]
                and (td is None or float(td) <= 0.25))

    occupied = [t for t in trace if _occupied(t)]
    bad = [t for t in occupied if (t["v_w"] or 0.0) > 0.01]
    # 目标支内部但竞争支投影同步 >阈值 的误报形态（记录，不算违规）
    proj_only = [t for t in trace
                 if t["sib_depth"] is not None
                 and t["sib_depth"] >= t["sib_lim"] and not _occupied(t)]
    proj_ok = all((t["target_depth"] or 0.0) > float(ctrl.rec["enter_depth"])
                  for t in proj_only)
    max_fwd = max([t["v_w"] for t in occupied if t["v_w"] is not None] or [0.0])
    modes = sorted({str(t["mode"]) for t in occupied})
    ok = (err is None and stops is not None and "j2" in str(stops)
          and len(occupied) >= 3 and not bad and proj_ok)
    check("P03", "失败轨迹（full2 332 步）竞争支占据时无正向推进且明确 J2 停止",
          ok,
          f"n={n} stop={stops} 真实占据步数={len(occupied)} "
          f"占据期正向命令={len(bad)} 最大正向={max_fwd} "
          f"占据期模式={modes} 目标支内投影误报={len(proj_only)}(全部在目标支内={proj_ok}) "
          f"err={None if err is None else err[:200]}")


def t_v9_entry_classes():
    """v9 真实 423 步轨迹：三个必要分岔都必须被监测器严格认证进入。

    用严格口径（JunctionEntryMonitor 状态机）复算归档观测，防止再用
    “投影领先 0.15 mm”把浅层/过渡状态说成已进入。
    """
    from entry_eval import evaluate_entry_log  # noqa: PLC0415
    run = UNIFIED / "results/final_b137_b3_v9"
    rows = [json.loads(line) for line in
            (run / "entry_states.jsonl").read_text(encoding="utf-8").splitlines()
            if line.strip()]
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    lim = ((nav["summary"].get("entry_guard") or {}).get("limits") or {})
    route = [jc["name"] for jc in
             (nav["summary"].get("preflight") or {}).get("junction_checks") or []]
    ev = evaluate_entry_log(rows, route,
                            enter_depth_mm=float(lim.get("enter_depth_mm") or 0.5),
                            enter_steps=int(lim.get("enter_steps") or 3))
    classes = ev["summary"]["classes"]
    obs_ok = all((ev["junctions"][n]["n_obs"] or 0) > 0 for n in route)
    ok = (route and obs_ok
          and all(classes.get(n) == "sustained_target" for n in route))
    check("P05", "v9 真实轨迹三个必要分岔均由监测器严格认证进入", ok,
          f"route={route} classes={classes} "
          f"max_depths={ {n: ev['junctions'][n]['max_target_depth_mm'] for n in route} }")


def t_shallow_not_counted():
    """b131_v8 的 J3 必须被判为 shallow_target，而不是“已进入”反例。

    该分岔 219 条观测、216 条 transition、entered_target=0、target_inside=0、
    最大目标深度 0.999 mm；旧投影判据给出 lead=0.1588 mm 并写成“持续进入”。
    """
    from entry_eval import evaluate_entry_log  # noqa: PLC0415
    run = UNIFIED / "results/final_b131_v8"
    rows = [json.loads(line) for line in
            (run / "entry_states.jsonl").read_text(encoding="utf-8").splitlines()
            if line.strip()]
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    lim = ((nav["summary"].get("entry_guard") or {}).get("limits") or {})
    route = [jc["name"] for jc in
             (nav["summary"].get("preflight") or {}).get("junction_checks") or []]
    ev = evaluate_entry_log(rows, route,
                            enter_depth_mm=float(lim.get("enter_depth_mm") or 0.5),
                            enter_steps=int(lim.get("enter_steps") or 3))
    j3 = ev["junctions"]["J3"]
    ok = (j3["entry_class"] == "shallow_target"
          and j3["n_entered_target"] == 0
          and j3["n_target_inside"] == 0
          and j3["n_transition"] >= 200
          and 0.9 < float(j3["max_target_depth_mm"]) < 1.1)
    check("P06", "b131_v8 J3 判定为浅层/过渡进入（非严格进入）", ok,
          f"class={j3['entry_class']} n={j3['n_obs']} trans={j3['n_transition']} "
          f"entered={j3['n_entered_target']} inside={j3['n_target_inside']} "
          f"max_depth={j3['max_target_depth_mm']}")


def t_b49_exit_without_recovery():
    """b49_v8：竞争支已退出（拓扑一致），之后未重新进入目标支。"""
    ev = _eval_run(UNIFIED / "results/final_b49_v8")
    j1 = ev["junctions"]["J1"]
    er = j1.get("exit_recovery") or {}
    e = j1.get("events") or {}
    ok = (j1["entry_class"] == "competitor_only"
          and j1["last_entered_competitor_step"] == 165
          and er.get("depth_clear_only") is True
          and er.get("clear_step") == 166
          and e.get("exit_confirmed_record_step") is not None
          and e.get("reenter_record_step") is None
          and (j1.get("competitor_recovery") or {}).get("recovered_to_target") is False)
    check("P07", "b49_v8 竞争支已退出但未恢复目标方向推进", ok,
          f"class={j1['entry_class']} last_comp={j1['last_entered_competitor_step']} "
          f"clear_step={er.get('clear_step')} exit={e.get('exit_confirmed_record_step')} "
          f"probe={None if not e.get('resume_probe') else e['resume_probe']['record_step']} "
          f"reenter={e.get('reenter_record_step')}")


def t_b75_fast_passage():
    """b75：5 个分岔全部认证进入，其中 J1/J3 属“快速穿越”（监测器 3 帧滞回未满）。

    证据：J1 深度 0.609→2.603 mm 单调增长、越过分岔 2.46 mm、同帧离 b155 比
    b156 近 1.67 mm；J3 深度 0.542→2.522 mm、越过分岔 2.70 mm、离 b24 比 b41 近 1.96 mm。
    拓扑路线 b1→b155→b96→b24→b22→b75 与声明路线逐步一致。
    """
    from entry_eval import CERTIFIED_CLASSES, evaluate_entry_log  # noqa: PLC0415
    run = UNIFIED / "results/final_b75_v9"
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    s = nav["summary"]
    rows = [json.loads(line) for line in
            (run / "entry_states.jsonl").read_text(encoding="utf-8").splitlines()
            if line.strip()]
    route = [(jc["name"], jc["arc"]) for jc in
             (s.get("preflight") or {}).get("junction_checks") or []]
    lim = ((s.get("entry_guard") or {}).get("limits") or {})
    rec = (s.get("controller_effective") or {}).get("recovery") or {}
    ev = evaluate_entry_log(
        rows, route,
        enter_depth_mm=float(lim.get("enter_depth_mm") or 0.5),
        enter_steps=int(lim.get("enter_steps") or 3),
        exit_depth_mm=float(rec.get("sib_exit_depth_mm") or 0.55),
        deep_depth_mm=float(rec.get("deep_enter_depth") or 2.0),
        records=[r for r in nav["records"] if r["step"] >= 0])
    cls = ev["summary"]["classes"]
    all_cert = all(cls.get(n) in CERTIFIED_CLASSES for n, _ in route)
    j1 = ev["junctions"]["J1"]["traversal"]
    j3 = ev["junctions"]["J3"]["traversal"]
    route_ok = [r["branch"] for r in s["topology_route"]] == \
        ["b1", "b155", "b96", "b24", "b22", "b75"]
    ok = (len(route) == 5 and all_cert and route_ok
          and cls["J1"] == "traversed_target" and cls["J3"] == "traversed_target"
          and j1["advance_mm"] >= 1.0 and j3["advance_mm"] >= 1.0
          and j1["deep_pass"] and j3["deep_pass"])
    check("P08", "b75 五个分岔全部认证（J1/J3 为快速穿越证据）", ok,
          f"classes={cls} evidence={ev['summary']['evidence']} "
          f"J1_advance={j1['advance_mm']} J3_advance={j3['advance_mm']} "
          f"route_ok={route_ok}")


def _eval_run(run, jns=None):
    from entry_eval import evaluate_entry_log  # noqa: PLC0415
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    s = nav["summary"]
    rows = [json.loads(line) for line in
            (run / "entry_states.jsonl").read_text(encoding="utf-8").splitlines()
            if line.strip()]
    route = [(jc["name"], jc["arc"]) for jc in
             (s.get("preflight") or {}).get("junction_checks") or []]
    lim = ((s.get("entry_guard") or {}).get("limits") or {})
    rc = (s.get("controller_effective") or {}).get("recovery") or {}
    return evaluate_entry_log(
        rows, route, enter_depth_mm=float(lim.get("enter_depth_mm") or 0.5),
        enter_steps=int(lim.get("enter_steps") or 3),
        exit_depth_mm=float(rc.get("sib_exit_depth_mm") or 0.55),
        deep_depth_mm=float(rc.get("deep_enter_depth") or 2.0),
        records=[r for r in nav["records"] if r["step"] >= 0])


def t_alignment_validated():
    """P09：观测对齐必须逐条弧长验证，字段存在不得当认证。

    b116/b22 的声明 control_step 与执行后记录相差 1；若直接用 control_step
    匹配只有 3/269、2/297 条一致。这里同时验证“正常对齐 offset=-1、
    n_invalid=0”与“弧长被破坏后 n_invalid=n_obs、complete=False”。
    """
    out = []
    ok = True
    for name in ("final_b116_v9", "final_b22_v9"):
        run = UNIFIED / "results" / name
        ev = _eval_run(run)
        al = ev["alignment"]
        out.append(f"{name}:{al['method']}/off={al['offset_mode']}"
                   f"/inv={al['n_invalid']}/{al['n_obs']}")
        ok = ok and al["complete"] and al["n_invalid"] == 0 \
            and al["offset_mode"] == -1
        # 破坏弧长：把记录的 arc_mm 全部平移 0.5 mm，必须全部判无效
        nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
        rows = [json.loads(line) for line in
                (run / "entry_states.jsonl").read_text(encoding="utf-8").splitlines()
                if line.strip()]
        broken = [dict(r) for r in nav["records"] if r["step"] >= 0]
        for r in broken:
            r["arc_mm"] = float(r["arc_mm"]) + 0.5
        ev2 = _eval_run_broken(run, rows, broken)
        out.append(f"{name}:broken_inv={ev2['alignment']['n_invalid']}")
        ok = ok and ev2["alignment"]["n_invalid"] == ev2["alignment"]["n_obs"] \
            and ev2["alignment"]["complete"] is False
    check("P09", "观测对齐必须经弧长验证（字段存在不算认证）", ok, " ".join(out))


def _eval_run_broken(run, rows, records):
    from entry_eval import evaluate_entry_log  # noqa: PLC0415
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    s = nav["summary"]
    route = [(jc["name"], jc["arc"]) for jc in
             (s.get("preflight") or {}).get("junction_checks") or []]
    lim = ((s.get("entry_guard") or {}).get("limits") or {})
    rc = (s.get("controller_effective") or {}).get("recovery") or {}
    return evaluate_entry_log(
        rows, route, enter_depth_mm=float(lim.get("enter_depth_mm") or 0.5),
        enter_steps=int(lim.get("enter_steps") or 3),
        exit_depth_mm=float(rc.get("sib_exit_depth_mm") or 0.55),
        deep_depth_mm=float(rc.get("deep_enter_depth") or 2.0),
        records=records)


def t_recovery_after_last_competitor():
    """P10：严格事件语义——深度清空候选 ≠ 拓扑一致退出；零动作/回撤不得认证推进恢复。

    修正点（2026-12-10）：
    - b22 的深度清空候选在 304，但最近分支直到 307 才离开 b41 → 退出确认 307；
    - 旧 resume 标签（b116 264 为 −2.5 回撤、b22 369 为零动作、b49 172 仅 0.02 mm 推进）
      不得再作为“有效推进恢复”；
    - 目标支重进入必须晚于退出确认，三条失败运行均为空。
    """
    ev116 = _eval_run(UNIFIED / "results/final_b116_v9")["junctions"]["J2"]["events"]
    ev22 = _eval_run(UNIFIED / "results/final_b22_v9")["junctions"]["J3"]["events"]
    ev49 = _eval_run(UNIFIED / "results/final_b49_v8")["junctions"]["J1"]["events"]
    ok = (
        # 候选 vs 拓扑退出（b22：304 候选 / 307 确认）
        ev22["depth_clear_candidate_record_step"] == 304
        and ev22["exit_confirmed_record_step"] == 307
        # 回撤中的弧长回升被识别为松弛，而不是推进恢复
        and (ev116.get("arc_gain_under_retraction") or {}).get("record_step") == 264
        and (ev116.get("arc_gain_under_retraction") or {}).get("v_w") < 0
        and ev116.get("resume_confirmed_record_step") != 264
        # 零动作下的弧长回升
        and (ev22.get("arc_gain_under_zero_action") or {}).get("record_step") is not None
        and (ev22.get("arc_gain_under_zero_action") or {}).get("v_w") is not None
        and abs((ev22.get("arc_gain_under_zero_action") or {}).get("v_w")) <= 0.05
        and ev22.get("resume_confirmed_record_step") != 369
        # b49：正向试探存在但不足以认证（0.02 mm 推进）
        and (ev49.get("resume_probe") or {}).get("record_step") == 172
        and ev49.get("resume_confirmed_record_step") is None
        # 三条失败运行都没有目标支重进入
        and ev116.get("reenter_record_step") is None
        and ev22.get("reenter_record_step") is None
        and ev49.get("reenter_record_step") is None
    )
    detail = []
    for tag, e in (("b116.J2", ev116), ("b22.J3", ev22), ("b49.J1", ev49)):
        detail.append(
            f"{tag}:cand={e['depth_clear_candidate_record_step']}"
            f",exit={e['exit_confirmed_record_step']}"
            f",probe={None if not e['resume_probe'] else e['resume_probe']['record_step']}"
            f",resume={e['resume_confirmed_record_step']}"
            f",reenter={e['reenter_record_step']}")
    check("P10", "退出需多帧拓扑一致；零动作/回撤不得认证推进恢复", ok,
          " ".join(detail))


def t_snapshot_members():
    """P11：新格式快照必须逐项校验 9 个必需源码（含 payload 内的哈希）。"""
    import sys as _sys  # noqa: PLC0415
    _sys.path.insert(0, str(UNIFIED / "tools"))
    from verify_run import verify  # noqa: PLC0415
    v = verify(UNIFIED / "results/final_b75_v9")
    d = (v.get("evidence") or {}).get("code_snapshot") or {}
    ok = (d.get("required") == 9 and d.get("n_members") == 9
          and not d.get("missing_members") and not d.get("member_mismatch")
          and v["status"] == "PASS")
    check("P11", "新格式快照 9 个必需源码逐项校验", ok,
          f"required={d.get('required')} members={d.get('n_members')} "
          f"missing={d.get('missing_members')} mismatch={d.get('member_mismatch')} "
          f"schema={d.get('schema')}")


def t_no_undefined_names():
    """控制器/runner 不允许出现未定义名字（曾因 `_unit` 未导入中止真实运行）。"""
    import ast
    bad = []
    for rel in ("controller_unified.py", "runner_unified.py", "entry_eval.py",
                "tools/verify_run.py", "tools/compare_runs.py",
                "tools/action_capability.py", "tools/analyze_run.py",
                "tools/make_regression_results.py", "tools/watch_run.py"):
        p = UNIFIED / rel
        src = p.read_text(encoding="utf-8")
        tree = ast.parse(src, filename=str(p))
        defined = set(dir(__builtins__)) | {"__name__", "__file__", "__doc__"}
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for a in node.names:
                    defined.add((a.asname or a.name).split(".")[0])
            elif isinstance(node, ast.ImportFrom):
                for a in node.names:
                    defined.add(a.asname or a.name)
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef,
                                   ast.ClassDef)):
                defined.add(node.name)
            elif isinstance(node, ast.arg):
                defined.add(node.arg)
            elif isinstance(node, ast.ExceptHandler):
                if node.name:
                    defined.add(node.name)
            elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store):
                defined.add(node.id)
        used = {n.id for n in ast.walk(tree)
                if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)}
        missing = sorted(used - defined)
        if missing:
            bad.append(f"{rel}:{missing}")
    check("P04", "静态检查无未定义名字", not bad, str(bad)[:600])


def t_observation_id_validated():
    """P12：声明的 observation_id_before/after 必须与累计物理子步一致。

    注入错误编号（统一 +44）后，对齐必须全部判无效，而不是因为字段存在就通过。
    """
    run = UNIFIED / "results/final_b116_v9"
    nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
    rows = [json.loads(line) for line in
            (run / "entry_states.jsonl").read_text(encoding="utf-8").splitlines()
            if line.strip()]
    recs = [r for r in nav["records"] if r["step"] >= 0]
    good = _eval_run_broken(run, rows, recs)
    bad_rows = [dict(r) for r in rows]
    for r in bad_rows:
        r["observation_id_before"] = 44  # 错误编号
        r["observation_id_after"] = 88
    bad = _eval_run_broken(run, bad_rows, recs)
    ok = (good["alignment"]["complete"] is True
          and good["alignment"]["n_invalid"] == 0
          and bad["alignment"]["n_invalid"] == len(bad_rows)
          and bad["alignment"]["complete"] is False)
    check("P12", "声明的物步子步编号必须与累计子步一致", ok,
          f"good_inv={good['alignment']['n_invalid']} "
          f"bad_inv={bad['alignment']['n_invalid']}/{len(bad_rows)} "
          f"bad_complete={bad['alignment']['complete']}")


def main():
    for fn in (t_success_trajectory, t_success_target_inside_never_released,
               t_failure_trajectory, t_v9_entry_classes, t_shallow_not_counted,
               t_b49_exit_without_recovery, t_b75_fast_passage,
               t_alignment_validated, t_recovery_after_last_competitor,
               t_snapshot_members, t_observation_id_validated,
               t_no_undefined_names):
        try:
            fn()
        except Exception:  # noqa: BLE001
            check(fn.__name__, "EXC", False, traceback.format_exc()[-900:])
    n_pass = sum(1 for c in RESULTS["checks"] if c["status"] == "PASS")
    n_fail = sum(1 for c in RESULTS["checks"] if c["status"] == "FAIL")
    by_kind = {}
    for c in RESULTS["checks"]:
        d = by_kind.setdefault(c["kind"], {"pass": 0, "fail": 0})
        d["pass" if c["status"] == "PASS" else "fail"] += 1
    RESULTS.update({"n_pass": n_pass, "n_fail": n_fail, "by_kind": by_kind,
                    "kind_semantics": KIND_SEMANTICS})
    (UNIFIED / "results/offline_replay_regression.json").write_text(
        json.dumps(RESULTS, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{n_pass} PASS / {n_fail} FAIL")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
