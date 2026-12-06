"""统一测试总入口：分级执行离线、Mock 调用链与（可选）真实物理回归。

F05 修复要点
-----------
- 优先读取结构化 JSON；解析失败/文件缺失/零测试 **明确失败**，不再当成
  "0 PASS / 0 FAIL / 0 NOT_RUN" 通过；
- 每个套件校验 returncode、预期测试数、实际测试数与结构化结果；
- 必需套件零测试、超时、缺产物 → 失败；
- `engineering_consolidation` 的 3 项 NOT_RUN 必须由其声明的其他套件
  PASS 覆盖（按检查 ID 逐一核验，不采信说明文字）；
- 已有物理产物必须经 `--mode validate-existing` 复核配置/代码/路径/动作
  哈希；UNVERIFIED/STALE 不计入当前版本 PASS；
- 历史物理证据与本轮新执行物理运行分开统计。

退出码：0 仅当离线门禁通过（且显式要求时物理门禁也通过）。
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

HERE = Path(__file__).resolve().parent
AUDIT = HERE.parent
ROOT = AUDIT.parents[1]
CLOSURE = ROOT / "diagnostics/interface_residual_closure_v1"
LOGS = CLOSURE / "logs"
LEGACY_OUT = CLOSURE / "results/legacy"
NEW_RESULTS = CLOSURE / "results"

SUMMARY_RE = re.compile(r"(\d+)\s*PASS\s*/\s*(\d+)\s*FAIL(?:\s*/\s*(\d+)\s*NOT_RUN)?")
CHECK_RE = re.compile(r"^\[(PASS|FAIL|NOT_RUN)\]\s+(\S+)")

# 3 项 NOT_RUN 的覆盖声明：必须能在指定套件里找到对应 PASS 检查。
NOT_RUN_COVERAGE = {
    "T15": [("tal_v32", "T32-F1"), ("tal_v32", "T32-F1c")],
    "T18": [("tal_v3_regression", "T1"), ("tal_v3_regression", "T2"),
            ("tal_v3_regression", "T13")],
    "T19": [("tal_v33", "T33-F"), ("tal_v33", "T33-F2")],
}


def _suite(name, cmd, required, kind, expected, json_path=None,
           timeout=1800, **extra):
    d = {"name": name, "cmd": cmd, "required": required, "kind": kind,
         "expected": int(expected), "json": (None if json_path is None
                                             else str(json_path)),
         "timeout": timeout}
    d.update(extra)
    return d


def suites(py: str) -> List[Dict[str, Any]]:
    return [
        _suite("f01_mp_properties",
               [py, str(CLOSURE / "tests/test_f01_mp_properties.py")],
               True, "subprocess_chain", 8,
               NEW_RESULTS / "f01_mp_properties.json", timeout=300),
        _suite("f02_f03_research_entry",
               [py, str(CLOSURE / "tests/test_f02_f03_research_entry.py")],
               True, "offline", 11,
               NEW_RESULTS / "f02_f03_research_entry.json", timeout=300),
        _suite("f04_physical_prefix_strict",
               [py, str(CLOSURE / "tests/test_f04_physical_prefix_strict.py")],
               True, "mock_acceptance", 15,
               NEW_RESULTS / "f04_physical_prefix_strict.json", timeout=900),
        _suite("f05_regression_entry",
               [py, str(CLOSURE / "tests/test_f05_regression_entry.py")],
               True, "offline", 9,
               NEW_RESULTS / "f05_regression_entry.json", timeout=300),
        _suite("p1_profiles_paths",
               [py, str(CLOSURE / "tests/test_p1_profiles_paths.py")],
               True, "offline", 7,
               NEW_RESULTS / "p1_profiles_paths.json", timeout=300),
        _suite("r04_physical_fingerprint",
               [py, str(CLOSURE / "tests/test_r04_fingerprint.py")],
               True, "offline", 6,
               NEW_RESULTS / "r04_physical_fingerprint.json", timeout=600),
        _suite("device_interface",
               [py, str(AUDIT / "tests/test_device_interface.py")],
               True, "offline", 18,
               LEGACY_OUT / "OFFLINE_DEVICE_INTERFACE_RESULTS.json"),
        _suite("engineering_consolidation",
               [py, str(ROOT / "diagnostics/engineering_consolidation_v1/tests/test_consolidation.py")],
               False, "offline", 31,
               LEGACY_OUT / "OFFLINE_TEST_RESULTS_consolidation.json"),
        _suite("tal_v31",
               [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v31_exit_adjust.py")],
               True, "offline", 7),
        _suite("tal_v32",
               [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v32_accounting.py")],
               True, "offline", 8),
        _suite("tal_v33",
               [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v33_guide.py")],
               True, "offline", 8),
        _suite("tal_v3_regression",
               [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v3_regression.py")],
               True, "offline", 23),
        _suite("frozen_baseline",
               [py, str(ROOT / "diagnostics/engineering_consolidation_v1/tools/frozen_baseline_check.py")],
               True, "offline", 20,
               LEGACY_OUT / "FROZEN_BASELINE_CHECK.json"),
    ]


def aggregate(results: List[Dict[str, Any]],
              require_physics: bool = False) -> int:
    """0 仅当离线门禁通过；物理门禁只在显式要求时参与。"""
    for r in results:
        cls = r.get("class", "offline")
        if cls == "physics":
            continue
        if int(r.get("fail", 0)) > 0 or r.get("error"):
            return 1
        if bool(r.get("required", True)) and int(r.get("not_run", 0)) > 0:
            return 1
    if require_physics:
        phys = [r for r in results if r.get("class") == "physics"]
        if not phys or phys[0].get("status") != "PASS":
            return 1
    return 0


def _parse_stdout(text: str) -> Dict[str, Any]:
    counts = {"pass": 0, "fail": 0, "not_run": 0}
    m = SUMMARY_RE.search(text)
    if m:
        counts = {"pass": int(m.group(1)), "fail": int(m.group(2)),
                  "not_run": int(m.group(3) or 0)}
    checks = {}
    for line in text.splitlines():
        cm = CHECK_RE.match(line.strip())
        if cm:
            checks[cm.group(2)] = cm.group(1)
    return {**counts, "checks": checks, "source": "stdout"}


def _parse_json(path: Path) -> Dict[str, Any]:
    data = json.loads(path.read_text(encoding="utf-8"))
    checks = {}
    for c in data.get("checks") or []:
        cid = str(c.get("id") or c.get("field") or "")
        status = c.get("status")
        if status is None:
            status = "PASS" if c.get("pass") else "FAIL"
        if cid:
            checks[cid] = status
    summary = data.get("summary") or {}
    n_pass = data.get("n_pass", data.get("pass", summary.get("pass")))
    n_fail = data.get("n_fail", data.get("fail", summary.get("fail")))
    n_not_run = data.get("n_not_run", data.get("not_run",
                                               summary.get("not_run", 0)))
    if n_pass is None or n_fail is None:
        raise ValueError("结构化结果缺少通过/失败计数")
    derived_pass = sum(1 for v in checks.values() if v == "PASS")
    derived_fail = sum(1 for v in checks.values() if v == "FAIL")
    derived_not = sum(1 for v in checks.values() if v == "NOT_RUN")
    if checks and (derived_pass != int(n_pass) or derived_fail != int(n_fail)
                   or derived_not != int(n_not_run)):
        raise ValueError(
            f"汇总计数与 checks 不一致: {n_pass}/{n_fail}/{n_not_run} vs "
            f"{derived_pass}/{derived_fail}/{derived_not}")
    return {"pass": int(n_pass), "fail": int(n_fail),
            "not_run": int(n_not_run), "checks": checks,
            "source": "json", "json": str(path),
            "artifact_integrity": data.get("artifact_integrity")}


def run_suite(spec: Dict[str, Any], env: Dict[str, str]) -> Dict[str, Any]:
    LOGS.mkdir(parents=True, exist_ok=True)
    log = LOGS / f"{spec['name']}.log"
    t0 = time.time()
    error = None
    text = ""
    rc = None
    try:
        p = subprocess.run(spec["cmd"], cwd=str(ROOT), stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, timeout=spec["timeout"],
                           check=False, env=env)
        text = p.stdout.decode("utf-8", "replace")
        rc = p.returncode
    except subprocess.TimeoutExpired as exc:
        text = (exc.stdout or b"").decode("utf-8", "replace") + "\n[TIMEOUT]"
        rc = 124
        error = f"timeout>{spec['timeout']}s"
    except OSError as exc:
        error = f"{type(exc).__name__}: {exc}"
        rc = -1
    log.write_text(text, encoding="utf-8")

    counts = {"pass": 0, "fail": 0, "not_run": 0, "checks": {}, "source": None}
    if error is None:
        jp = spec.get("json")
        if jp:
            path = Path(jp)
            if not path.is_file():
                error = f"missing_structured_result:{path}"
            else:
                try:
                    counts = _parse_json(path)
                except (ValueError, OSError, json.JSONDecodeError) as exc:
                    error = f"bad_structured_result:{type(exc).__name__}:{exc}"
        if error is None and not jp:
            counts = _parse_stdout(text)
            if counts["pass"] + counts["fail"] + counts["not_run"] == 0:
                error = "unparseable_test_summary"
    total = counts["pass"] + counts["fail"] + counts["not_run"]
    if error is None and total != spec["expected"]:
        error = (f"expected_count_mismatch:{total}!={spec['expected']}")
    if error is None and rc != 0 and counts["fail"] == 0:
        error = f"returncode_nonzero:{rc}"
    if error is not None and counts["fail"] == 0:
        counts["fail"] = 1
    return {
        "name": spec["name"], "class": "offline", "kind": spec["kind"],
        "required": bool(spec["required"]), "returncode": rc,
        "duration_s": round(time.time() - t0, 1),
        **{k: counts[k] for k in ("pass", "fail", "not_run")},
        "checks": counts.get("checks") or {},
        "result_source": counts.get("source"),
        "artifact_integrity": counts.get("artifact_integrity"),
        "error": error, "log": str(log),
    }


def check_not_run_coverage(results: List[Dict[str, Any]]) -> Dict[str, Any]:
    by_suite = {r["name"]: r for r in results}
    eng = by_suite.get("engineering_consolidation")
    if eng is None:
        return {"ok": False, "detail": "engineering_consolidation 缺失"}
    not_run = sorted([cid for cid, st in (eng.get("checks") or {}).items()
                      if st == "NOT_RUN"])
    if set(not_run) != set(NOT_RUN_COVERAGE):
        return {"ok": False,
                "detail": f"NOT_RUN 集合变化: {not_run}",
                "not_run_ids": not_run}
    missing = []
    for cid in not_run:
        options = NOT_RUN_COVERAGE[cid]
        if not any((by_suite.get(s, {}).get("checks") or {}).get(k) == "PASS"
                   for s, k in options):
            missing.append({"not_run": cid,
                            "expected_cover": [f"{s}:{k}" for s, k in options]})
    return {"ok": not missing, "not_run_ids": not_run,
            "uncovered": missing}


def _physics_not_run(reason: str, **extra) -> Dict[str, Any]:
    d = {"name": "physical_prefix_D2", "class": "physics", "kind": "physical",
         "required": False, "status": "NOT_RUN", "returncode": None,
         "pass": 0, "fail": 0, "not_run": 1, "duration_s": 0.0,
         "evidence_kind": "none", "detail": reason, "log": None}
    d.update(extra)
    return d


def run_physics(args, py: str, env: Dict[str, str],
                suite_spec_factory) -> Dict[str, Any]:
    tool = CLOSURE / "tools/physical_prefix_regression.py"
    if args.include_physics:
        # R01：每次真实运行使用独立目录，显式传 --out，避免读取上次残留。
        run_dir = Path(tempfile.mkdtemp(prefix="physical_run_",
                                        dir=str(CLOSURE / "results")))
        out = run_dir / "physical_prefix_current.json"
        spec = suite_spec_factory(
            "physical_prefix_current",
            [py, str(tool), "--mode", "physical",
             "--steps", str(args.physics_steps),
             "--run-dir", str(CLOSURE / "archive/branch_137_D2_goal"),
             "--out", str(out)],
            True, "physical", args.physics_steps + 1, out, timeout=2400)
        r = run_suite(spec, env)
        data = {}
        if out.is_file():
            try:
                data = json.loads(out.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                data = {}
        steps = data.get("steps") or []
        n_sub = data.get("resolved_config_summary", {}).get("n_substeps")
        checks = {
            "structured_result_present": bool(data),
            "evidence_kind_current": data.get("evidence_kind")
            == "current_physical_run",
            "mode_physical": data.get("mode") == "physical",
            "status_ok": data.get("status") == "ok",
            "steps_requested": data.get("steps_requested")
            == args.physics_steps,
            "steps_completed": data.get("steps_completed")
            == args.physics_steps,
            "steps_all_ok": data.get("steps_all_ok") is True,
            "no_fail": int(data.get("fail", 1)) == 0,
            "all_step_substeps": bool(steps) and all(
                int(s.get("n_substeps", -1)) == int(n_sub)
                and int(s.get("n_substeps_expected", -1)) == int(n_sub)
                and int(s.get("n_substeps_safety_ok", -1)) == int(n_sub)
                for s in steps),
            "all_substeps_safe": bool(steps) and all(
                s.get("all_substeps_safety_ok") is True
                and s.get("safety_ok") is True
                and s.get("safety_stopped") is False
                for s in steps),
        }
        val_out = run_dir / "physical_prefix_validation.json"
        try:
            vp = subprocess.run(
                [py, str(tool), "--mode", "validate-existing",
                 "--existing", str(out), "--steps", str(args.physics_steps),
                 "--out", str(val_out)],
                cwd=str(ROOT), stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, timeout=300, check=False)
            vdata = (json.loads(val_out.read_text(encoding="utf-8"))
                     if val_out.is_file() else {})
        except (OSError, subprocess.SubprocessError, ValueError):
            vp, vdata = None, {}
        checks["validator_current_ok"] = bool(
            vp is not None and vp.returncode == 0
            and vdata.get("status") == "ok"
            and vdata.get("freshness") == "CURRENT"
            and vdata.get("current_version_regression") is True)
        ok = (r["returncode"] == 0 and r["fail"] == 0 and all(checks.values()))
        r.update({"class": "physics", "status": "PASS" if ok else "FAIL",
                  "evidence_kind": data.get("evidence_kind"),
                  "run_dir": str(run_dir), "result_path": str(out),
                  "checks": checks})
        return r
    if args.use_existing_physics:
        val = CLOSURE / "results/physical_prefix_validation.json"
        cmd = [py, str(tool), "--mode", "validate-existing",
               "--existing", str(CLOSURE / "evidence/PHYSICAL_PREFIX_RESULT_round1.json"),
               "--steps", str(args.physics_steps), "--out", str(val)]
        p = subprocess.run(cmd, cwd=str(ROOT), stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, timeout=300, check=False)
        text = p.stdout.decode("utf-8", "replace")
        (LOGS / "physical_validate_existing.log").write_text(text,
                                                             encoding="utf-8")
        data = (json.loads(val.read_text(encoding="utf-8"))
                if val.is_file() else {})
        status = data.get("status", "unverified")
        fresh = data.get("freshness", "UNVERIFIED")
        if status == "ok":
            return {"name": "physical_prefix_D2", "class": "physics",
                    "kind": "physical", "required": False, "status": "PASS",
                    "returncode": 0, "pass": args.physics_steps, "fail": 0,
                    "not_run": 0, "duration_s": 0.0,
                    "evidence_kind": "historical_artifact",
                    "freshness": fresh, "detail": "historical artifact valid",
                    "log": str(LOGS / "physical_validate_existing.log")}
        return _physics_not_run(
            f"historical artifact {status}/{fresh}", returncode=p.returncode,
            evidence_kind="historical_artifact", freshness=fresh,
            log=str(LOGS / "physical_validate_existing.log"))
    return _physics_not_run(
        "未提供 --include-physics；本轮默认不重跑真实 SOFA")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--include-physics", action="store_true")
    ap.add_argument("--use-existing-physics", action="store_true")
    ap.add_argument("--require-physics", action="store_true")
    ap.add_argument("--physics-steps", type=int, default=10)
    ap.add_argument("--out", default=str(AUDIT / "regression_results_v2.json"))
    args = ap.parse_args(argv)
    py = sys.executable
    LOGS.mkdir(parents=True, exist_ok=True)
    LEGACY_OUT.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, EV_AUDIT_OUTDIR=str(LEGACY_OUT))

    results = [run_suite(s, env) for s in suites(py)]
    coverage = check_not_run_coverage(results)
    results.append({"name": "not_run_coverage", "class": "offline",
                    "kind": "coverage", "required": True,
                    "returncode": 0 if coverage["ok"] else 1,
                    "pass": 1 if coverage["ok"] else 0,
                    "fail": 0 if coverage["ok"] else 1,
                    "not_run": 0, "error": (None if coverage["ok"]
                                            else "not_run_coverage_failed"),
                    "checks": {}, "result_source": "derived",
                    "detail": coverage, "log": None, "duration_s": 0.0})

    physical = run_physics(args, py, env, _suite)
    require_physics = bool(args.require_physics or args.include_physics)
    physical["required"] = require_physics
    results.append(physical)

    print("\n== 测试总表 ==")
    for r in results:
        if r.get("class") == "physics":
            print(f"{r['name']:<28} {r.get('kind',''):<8} "
                  f"status={r.get('status'):<8} "
                  f"evidence={r.get('evidence_kind')} rc={r.get('returncode')}")
        else:
            print(f"{r['name']:<28} {r.get('kind',''):<8} "
                  f"PASS={r['pass']:<3} FAIL={r['fail']:<3} "
                  f"NOT_RUN={r['not_run']:<2} rc={r['returncode']} "
                  f"src={r.get('result_source')}"
                  + (f" error={r['error']}" if r.get("error") else ""))

    rc = aggregate(results, require_physics=require_physics)
    summary = {
        "schema": "interface_residual_regression_v2",
        "results": results,
        "offline_gate": rc,
        "physical_gate_required": require_physics,
        "physical": {k: physical.get(k) for k in
                     ("status", "evidence_kind", "freshness", "detail")},
        "acceptance_level": ("offline_only" if physical.get("status")
                             != "PASS" else "offline_and_physical"),
        "exit_code": rc,
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "note": ("离线/Mock PASS 不等于真实物理验收；历史物理证据与"
                 "本轮新执行物理运行分开统计；解析失败/零测试/缺产物"
                 "一律显式失败。"),
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, ensure_ascii=False, indent=1,
                              default=str), encoding="utf-8")
    print(f"[gate] offline={rc} physical={physical.get('status')} "
          f"level={summary['acceptance_level']}")
    print(f"[exit] {rc}  [out] {out}")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
