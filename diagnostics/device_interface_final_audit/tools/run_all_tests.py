"""统一测试总入口：分级执行离线、Mock 调用链与（可选）真实物理回归。

规则：
- 任一 FAIL → 退出码 1；
- 必需套件 NOT_RUN → 退出码 1；
- 真实物理回归默认 NOT_RUN，只有显式 --include-physics 才执行；
- 不把 Mock/离线 PASS 当作真实物理验收。
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict, List

HERE = Path(__file__).resolve().parent
AUDIT = HERE.parent
ROOT = AUDIT.parents[1]
LOGS = AUDIT / "logs"

SUMMARY_RE = re.compile(r"(\d+)\s*PASS\s*/\s*(\d+)\s*FAIL(?:\s*/\s*(\d+)\s*NOT_RUN)?")
JSON_RE = re.compile(r'\{"n_pass":\s*(\d+),\s*"n_fail":\s*(\d+)')


def aggregate(results: List[Dict[str, Any]]) -> int:
    """0 仅当没有 FAIL 且必需套件没有 NOT_RUN。"""
    for r in results:
        if int(r.get("fail", 0)) > 0:
            return 1
        if bool(r.get("required", True)) and int(r.get("not_run", 0)) > 0:
            return 1
    return 0


def _parse(stdout: str) -> Dict[str, int]:
    m = SUMMARY_RE.search(stdout)
    if m:
        return {"pass": int(m.group(1)), "fail": int(m.group(2)),
                "not_run": int(m.group(3) or 0)}
    m = JSON_RE.search(stdout)
    if m:
        return {"pass": int(m.group(1)), "fail": int(m.group(2)),
                "not_run": 0}
    return {"pass": 0, "fail": 0, "not_run": 0}


def run_suite(name: str, cmd: List[str], required: bool, kind: str,
              timeout: int = 1200) -> Dict[str, Any]:
    LOGS.mkdir(parents=True, exist_ok=True)
    log = LOGS / f"{name}.log"
    t0 = time.time()
    try:
        out = subprocess.run(cmd, cwd=str(ROOT), stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, timeout=timeout,
                             check=False)
        text = out.stdout.decode("utf-8", "replace")
        rc = out.returncode
    except subprocess.TimeoutExpired as exc:
        text = (exc.stdout or b"").decode("utf-8", "replace") + "\n[TIMEOUT]"
        rc = 124
    log.write_text(text, encoding="utf-8")
    counts = _parse(text)
    if rc != 0 and counts["fail"] == 0:
        counts["fail"] = 1
    return {"name": name, "kind": kind, "required": required,
            "returncode": rc, "duration_s": round(time.time() - t0, 1),
            **counts, "log": str(log)}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--include-physics", action="store_true")
    ap.add_argument("--use-existing-physics", action="store_true",
                    help="不重跑物理，读取已有 PHYSICAL_PREFIX_RESULT.json")
    ap.add_argument("--physics-steps", type=int, default=10)
    args = ap.parse_args(argv)
    py = sys.executable
    suites = [
        ("device_interface", [py, str(AUDIT / "tests/test_device_interface.py")],
         True, "offline"),
        ("engineering_consolidation",
         [py, str(ROOT / "diagnostics/engineering_consolidation_v1/tests/test_consolidation.py")],
         False, "offline"),  # 内部 3 项 NOT_RUN 已由其他套件覆盖
        ("tal_v31", [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v31_exit_adjust.py")],
         True, "offline"),
        ("tal_v32", [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v32_accounting.py")],
         True, "offline"),
        ("tal_v33", [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v33_guide.py")],
         True, "offline"),
        ("tal_v3_regression", [py, str(ROOT / "diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v3_regression.py")],
         True, "offline"),
        ("frozen_baseline", [py, str(ROOT / "diagnostics/engineering_consolidation_v1/tools/frozen_baseline_check.py")],
         True, "offline"),
    ]
    results = [run_suite(*s) for s in suites]
    if args.include_physics:
        if args.use_existing_physics:
            p = AUDIT / "PHYSICAL_PREFIX_RESULT.json"
            d = json.loads(p.read_text(encoding="utf-8")) if p.is_file() else {}
            ok = (d.get("status") == "ok" and int(d.get("fail", 1)) == 0)
            results.append({
                "name": "physical_prefix_D2", "kind": "physical",
                "required": True,
                "returncode": (0 if ok else 1),
                "pass": int(d.get("pass", 0)),
                "fail": int(d.get("fail", 1) if d else 1),
                "not_run": (0 if d else 1),
                "duration_s": d.get("total_s"),
                "log": str(AUDIT / "logs/physical_prefix_run2.log"),
            })
        else:
            results.append(run_suite(
                "physical_prefix_D2",
                [py, str(AUDIT / "tools/physical_prefix_regression.py"),
                 "--steps", str(args.physics_steps)],
                True, "physical", timeout=2400))
    else:
        results.append({"name": "physical_prefix_D2", "kind": "physical",
                        "required": True, "returncode": None, "pass": 0,
                        "fail": 0, "not_run": 1, "duration_s": 0.0,
                        "log": None})

    print("\n== 测试总表 ==")
    for r in results:
        print(f"{r['name']:<24} {r['kind']:<8} "
              f"PASS={r['pass']:<3} FAIL={r['fail']:<3} "
              f"NOT_RUN={r['not_run']:<2} rc={r['returncode']}")
    rc = aggregate(results)
    summary = {"results": results, "exit_code": rc,
               "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
               "note": ("离线/Mock PASS 不等于真实物理验收；"
                        "真实物理默认 NOT_RUN，需 --include-physics")}
    (AUDIT / "regression_results.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[exit] {rc}  [out] {AUDIT / 'regression_results.json'}")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
