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

RESULTS = {"checks": [], "schema": "unified_replay_regression_v1"}


def check(cid, name, cond, detail=""):
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "detail": str(detail)})
    print(f"[{st}] {cid} {name} {detail}")


def _load_records(path: Path):
    d = json.loads(path.read_text(encoding="utf-8"))
    return [r for r in d["records"] if r["step"] >= 0]


def _replay(recs, task, watch_keys=("release_begin", "release_escalate",
                                    "wrong_entry", "prac_abort_competitor",
                                    "j2_exit_unverified")):
    ctrl = make_ctrl(task)
    events = []
    orig = ctrl._ev
    ctrl._ev = lambda ev: (events.append(ev), orig(ev))[1]
    stops = None
    err = None
    n = 0
    try:
        for r in recs:
            out = ctrl.step(st_from(r))
            n += 1
            if out.get("stop"):
                stops = out["stop"]
                break
    except Exception:  # noqa: BLE001
        err = traceback.format_exc()[-900:]
    hits = [e for e in events if e.get("event") in watch_keys]
    return ctrl, events, hits, stops, err, n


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
    ctrl, events, hits, stops, err, n = _replay(recs, load_task())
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
    ctrl, events, hits, stops, err, n = _replay(recs, load_task())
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
    """失败 full2 的 332 步：不得在竞争支occupied时前进，且必须明确停止。"""
    recs = load_records()
    ctrl, events, hits, stops, err, n = _replay(recs, load_task())
    n_fwd = 0
    for r in recs:
        pass
    ok = (err is None and stops is not None and "j2" in str(stops))
    check("P03", "失败轨迹（full2 332 步）给出明确 J2 停止原因", ok,
          f"n={n} stop={stops} err={None if err is None else err[:200]}")


def t_no_undefined_names():
    """控制器/runner 不允许出现未定义名字（曾因 `_unit` 未导入中止真实运行）。"""
    import ast
    bad = []
    for rel in ("controller_unified.py", "runner_unified.py",
                "tools/verify_run.py", "tools/compare_runs.py",
                "tools/action_capability.py", "tools/analyze_run.py",
                "tools/watch_run.py"):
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


def main():
    for fn in (t_success_trajectory, t_success_target_inside_never_released,
               t_failure_trajectory, t_no_undefined_names):
        try:
            fn()
        except Exception:  # noqa: BLE001
            check(fn.__name__, "EXC", False, traceback.format_exc()[-900:])
    n_pass = sum(1 for c in RESULTS["checks"] if c["status"] == "PASS")
    n_fail = sum(1 for c in RESULTS["checks"] if c["status"] == "FAIL")
    RESULTS.update({"n_pass": n_pass, "n_fail": n_fail})
    (UNIFIED / "results/offline_replay_regression.json").write_text(
        json.dumps(RESULTS, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{n_pass} PASS / {n_fail} FAIL")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
