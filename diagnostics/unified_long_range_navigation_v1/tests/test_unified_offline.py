"""统一导航系统离线测试（不启动 SOFA）。"""
from __future__ import annotations

import csv
import json
import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
ROOT = UNIFIED.parents[1]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
V3D = ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           CAND, V3D, V3D / "controllers", UNIFIED,
           ROOT / "diagnostics/long_range_dual_nav_v3",
           ROOT / "diagnostics/practical_long_range_navigation_v1",
           ROOT / "diagnostics/practical_long_range_navigation_v3",
           ROOT / "diagnostics/multi_path_long_range_validation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402

RESULTS = {"checks": []}
# 测试类型：contract=接口契约；regression=正常回归；known_defect=已知缺陷复现
DEFAULT_KIND = "contract"
KIND_SEMANTICS = {
    "contract": "接口契约测试：PASS 表示当前实现满足文档化契约",
    "regression": "正常回归测试：PASS 表示行为与已冻结基线一致",
    "known_defect": ("已知缺陷复现测试：PASS 表示缺陷**仍然存在且被稳定复现**，"
                     "不代表缺陷已修复；修复后该测试应转为 FAIL 并改写为回归测试"),
}


def check(cid, name, cond, detail="", kind=None):
    kind = kind or DEFAULT_KIND
    st = "PASS" if cond else "FAIL"
    RESULTS["checks"].append({"id": cid, "name": name, "status": st,
                              "kind": kind, "detail": str(detail)})
    print(f"[{st}][{kind}] {cid} {name} {detail}")


def case_action():
    from interface import ActionValidationError, validate_action
    good = np.array([[1.0, 0.2], [0.5, 0.0]])
    out = validate_action(good)
    bad = []
    for a in (np.zeros((2,)), np.zeros((3, 2)), np.array([[np.nan, 0], [0, 0]]),
              np.array([[50.0, 0], [0, 0]]), np.array([[0, 4.0], [0, 0]])):
        try:
            validate_action(a)
            bad.append("not_raised")
        except ActionValidationError:
            pass
    try:
        validate_action(good, 0.0)
        bad.append("duration")
    except ActionValidationError:
        pass
    ok = (np.allclose(out, good) and out is not good and not bad)
    check("U01", "动作形状/有限性/限速/duration 校验并复制",
          ok, f"bad={bad}")


def case_classify():
    from interface import classify_stop
    ok = (classify_stop("goal_reached", arrived=True) == "PASS"
          and classify_stop("safety_latch", safety_stopped=True) == "SAFETY_STOP"
          and classify_stop("simulation_error") == "SIMULATION_ERROR"
          and classify_stop("max_nav_steps") == "LIMIT"
          and classify_stop("interrupted") == "CANCELLED"
          and classify_stop("junction_entry_failed") == "FAIL")
    check("U02", "终止语义映射 PASS/FAIL/SAFETY/SIM/CANCELLED/LIMIT", ok)


def case_static():
    src = (UNIFIED / "runner_unified.py").read_text(encoding="utf-8")
    ctrl = (UNIFIED / "controller_unified.py").read_text(encoding="utf-8")
    ok = ("build_research_scene" in src
          and "resolve_research_config" in src
          and "apply_tip(" not in src
          and "_scene.VesselSafetyV2" not in src
          and "build_scene(" not in src.replace("build_research_scene(", "")
          and "brain_branch_137" not in ctrl
          and "brain_branch_75" not in ctrl
          and "brain_branch_131" not in ctrl)
    check("U03", "统一入口使用 research_config，无 apply_tip/安全类替换/分支专用动作",
          ok)


def case_controller():
    from controller_unified import UnifiedController
    from reference_path import Polyline, _arc_lengths, _curvature, _tangents
    import json as _json
    task = _json.loads((UNIFIED / "tasks/task_branch_137.json").read_text(
        encoding="utf-8"))
    rp = task["reference_path"]
    arr = np.load(ROOT / rp["file"]).astype(float) * 1000.0
    s = _arc_lengths(arr)
    ref = Polyline(rp["branch"], arr, s, _tangents(arr), _curvature(arr, s))
    juncs = [(j["name"], j["arc_on_reference_mm"])
             for j in task["junctions"]]
    ctrl = UnifiedController(ref, juncs, task["reference_path"]["goal_mm"],
                             entry_monitors={}, junction_checks=[])
    states = {m: ctrl._unified_state({"mode": m}) for m in (
        "push", "j2[J2:phase]:enter", "jr_backout[J2]", "pre_align_roll",
        "recover_L1:hold")}
    ok = (set(ctrl.j2_names) == {n for n, _ in juncs}
          and ctrl.j2p["handover"] == "jam"
          and ctrl.j2p["plan"] == "phase"
          and states["push"] == "NORMAL"
          and states["j2[J2:phase]:enter"] == "CROSSING"
          and states["jr_backout[J2]"] == "RELEASE"
          and states["pre_align_roll"] == "REALIGN")
    check("U04", "所有分叉共享同一几何穿越策略，状态标签正确",
          ok, f"names={ctrl.j2_names} states={states}")


def case_window_exit():
    from branch_state_v3 import JunctionStateEvaluatorV3 as J
    base = {"step": 1, "safety_ok": True,
            "competitors": {"c1": {"depth_mm": 0.1, "inside": False,
                                   "d_mm": 2.0, "radius_mm": 1.0,
                                   "missing": False}},
            "parent": {"inside": True, "in_junction_neighbourhood": True}}
    good = [dict(base, step=i, state="TARGET") for i in range(3)]
    unknown = [dict(base, step=i, state="TARGET") for i in range(3)]
    unknown[1] = dict(unknown[1], state="JUNCTION_UNKNOWN")
    r_ok = J.window_exit(good, "c1", 3, 0.5)
    r_bad = J.window_exit(unknown, "c1", 3, 0.5)
    ok = (r_ok.get("ok") is True and r_bad.get("ok") is False
          and "JUNCTION_UNKNOWN" in str(r_bad.get("why")))
    check("U05", "window_exit 明确拒绝 JUNCTION_UNKNOWN 作为退出证据",
          ok, f"good={r_ok.get('ok')} bad={r_bad.get('why')}")


def case_tasks():
    import runner_unified as R
    bad = []
    for name in ("task_branch_137.json", "task_branch_131.json",
                 "task_branch_75.json", "task_branch_49.json",
                 "task_branch_22.json"):
        p = UNIFIED / "tasks" / name
        try:
            t = R.load_task(p)
            ref = R.load_reference(t)
            if ref.length <= 0:
                bad.append(f"{name}:len")
        except Exception as exc:  # noqa: BLE001
            bad.append(f"{name}:{type(exc).__name__}")
    check("U06", "三条统一任务可加载且参考路径 SHA/形状/长度通过",
          not bad, f"bad={bad}")


def case_action_history():
    runs = {
        "branch_131": ROOT / "diagnostics/long_range_dual_nav_v5/run_goal",
        "branch_75": ROOT / "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75",
        "branch_137": ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal",
    }
    summary = {}
    for tag, d in runs.items():
        rows = [r for r in csv.DictReader(open(d / "actions.csv"))
                if str(r.get("v_w_cmd", "")).strip() != ""]
        stats = {"n": len(rows), "push": 0, "retract": 0, "roll": 0,
                 "cath_push": 0, "cath_retract": 0, "both_push": 0}
        for r in rows:
            vw = float(r["v_w_cmd"])
            ww = float(r.get("w_w_cmd") or 0.0)
            vc = float(r.get("v_c_cmd") or 0.0)
            stats["push"] += int(vw > 0.01)
            stats["retract"] += int(vw < -0.01)
            stats["roll"] += int(abs(ww) > 0.01)
            stats["cath_push"] += int(vc > 0.01)
            stats["cath_retract"] += int(vc < -0.01)
            stats["both_push"] += int(vw > 0.01 and vc > 0.01)
        summary[tag] = stats
    ok = (all(s["push"] > 0 and s["retract"] > 0 and s["roll"] > 0
              and s["cath_push"] > 0 for s in summary.values())
          and any(s["both_push"] > 0 for s in summary.values()))
    check("U07", "历史成功动作含推进/回撤/滚转/导管主动推进证据",
          ok, json.dumps(summary, ensure_ascii=False))


def main():
    for fn in (case_action, case_classify, case_static, case_controller,
               case_window_exit, case_tasks, case_action_history):
        try:
            fn()
        except Exception:  # noqa: BLE001
            check(fn.__name__, "EXC", False, traceback.format_exc()[-1500:])
    n_pass = sum(1 for c in RESULTS["checks"] if c["status"] == "PASS")
    n_fail = sum(1 for c in RESULTS["checks"] if c["status"] == "FAIL")
    by_kind = {}
    for c in RESULTS["checks"]:
        d = by_kind.setdefault(c["kind"], {"pass": 0, "fail": 0})
        d["pass" if c["status"] == "PASS" else "fail"] += 1
    RESULTS.update({"n_pass": n_pass, "n_fail": n_fail,
                    "n_not_run": 0, "by_kind": by_kind,
                    "kind_semantics": KIND_SEMANTICS})
    out = UNIFIED / "results/offline_tests.json"
    out.write_text(json.dumps(RESULTS, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(f"{n_pass} PASS / {n_fail} FAIL")
    return 0 if n_fail == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
