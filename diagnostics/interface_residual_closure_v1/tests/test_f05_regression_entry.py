"""F05：测试总入口的严格性（解析失败/零测试/超时/缺产物/覆盖/历史证据）。"""
from __future__ import annotations

import json
import os
import sys
import tempfile
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
CLOSURE = HERE.parent
ROOT = CLOSURE.parents[1]
TOOLS = ROOT / "diagnostics/device_interface_final_audit/tools"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(HERE))

from _harness import Recorder  # noqa: E402

import run_all_tests as RA  # noqa: E402


def _spec(tmp: Path, name, code, expected, json_path=None, timeout=30):
    script = tmp / f"{name}.py"
    script.write_text(code, encoding="utf-8")
    return RA._suite(name, [sys.executable, str(script)], True, "synthetic",
                     expected, json_path, timeout=timeout)


def case_unparseable(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        spec = _spec(tmp, "synthetic_unparseable", "print('hello')\n", 3)
        r = RA.run_suite(spec, dict(os.environ))
        ok = (r["fail"] == 1 and r["error"] == "unparseable_test_summary")
        rec.check("F05-unparseable", "无法解析结果不得视为 0/0/0 通过",
                  ok, f"fail={r['fail']} error={r['error']}")


def case_zero_tests(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        code = "print('0 PASS / 0 FAIL / 0 NOT_RUN')\n"
        spec = _spec(tmp, "synthetic_zero", code, 0)
        r = RA.run_suite(spec, dict(os.environ))
        ok = (r["fail"] == 1 and r["error"] == "unparseable_test_summary")
        rec.check("F05-zero-tests", "零测试显式失败",
                  ok, f"fail={r['fail']} error={r['error']}")


def case_count_mismatch(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        spec = _spec(tmp, "synthetic_count", "print('3 PASS / 0 FAIL')\n", 5)
        r = RA.run_suite(spec, dict(os.environ))
        ok = (r["fail"] == 1
              and str(r["error"]).startswith("expected_count_mismatch"))
        rec.check("F05-count-mismatch", "实际测试数与预期不符显式失败",
                  ok, f"error={r['error']}")


def case_missing_json(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        spec = _spec(tmp, "synthetic_missing", "print('3 PASS / 0 FAIL')\n", 3,
                     json_path=tmp / "nope.json")
        r = RA.run_suite(spec, dict(os.environ))
        ok = (r["fail"] == 1
              and str(r["error"]).startswith("missing_structured_result"))
        rec.check("F05-missing-json", "缺结构化产物显式失败",
                  ok, f"error={r['error']}")


def case_timeout(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        spec = _spec(tmp, "synthetic_timeout",
                     "import time\ntime.sleep(5)\nprint('3 PASS / 0 FAIL')\n",
                     3, timeout=0.3)
        r = RA.run_suite(spec, dict(os.environ))
        ok = (r["fail"] == 1 and r["returncode"] == 124
              and str(r["error"]).startswith("timeout"))
        rec.check("F05-timeout", "超时显式失败",
                  ok, f"rc={r['returncode']} error={r['error']}")


def case_bad_json(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        jp = tmp / "bad.json"
        jp.write_text(json.dumps({
            "n_pass": 3, "n_fail": 0, "n_not_run": 0,
            "checks": [{"id": "a", "status": "PASS"},
                       {"id": "b", "status": "PASS"}]}), encoding="utf-8")
        spec = _spec(tmp, "synthetic_badjson", "print('x')\n", 3,
                     json_path=jp)
        r = RA.run_suite(spec, dict(os.environ))
        ok = (r["fail"] == 1
              and str(r["error"]).startswith("bad_structured_result"))
        rec.check("F05-json-inconsistent", "结构化汇总与 checks 不一致显式失败",
                  ok, f"error={r['error']}")


def case_aggregate(rec):
    base = [{"name": "a", "class": "offline", "required": True,
             "pass": 10, "fail": 0, "not_run": 0}]
    phys_bad = {"name": "p", "class": "physics", "required": False,
                "status": "UNVERIFIED", "pass": 0, "fail": 0, "not_run": 1}
    phys_ok = {"name": "p", "class": "physics", "required": False,
               "status": "PASS", "pass": 11, "fail": 0, "not_run": 0}
    ok = (RA.aggregate(base + [phys_bad]) == 0
          and RA.aggregate(base + [phys_bad], require_physics=True) == 1
          and RA.aggregate(base + [phys_ok]) == 0
          and RA.aggregate(base + [phys_ok], require_physics=True) == 0)
    rec.check("F05-aggregate", "历史 UNVERIFIED 物理证据不计入当前 PASS",
              ok)


def case_coverage(rec):
    good = [
        {"name": "engineering_consolidation",
         "checks": {"T15": "NOT_RUN", "T18": "NOT_RUN", "T19": "NOT_RUN"}},
        {"name": "tal_v32", "checks": {"T32-F1": "PASS"}},
        {"name": "tal_v3_regression", "checks": {"T13": "PASS"}},
        {"name": "tal_v33", "checks": {"T33-F": "PASS"}},
    ]
    bad = [dict(x) for x in good]
    bad[1] = {"name": "tal_v32", "checks": {"T32-F1": "FAIL"}}
    r_ok = RA.check_not_run_coverage(good)
    r_bad = RA.check_not_run_coverage(bad)
    rec.check("F05-not-run-coverage",
              "3 项 NOT_RUN 必须由指定套件 PASS 覆盖",
              r_ok["ok"] is True and r_bad["ok"] is False,
              f"ok={r_ok['ok']} bad={r_bad['ok']} "
              f"uncovered={r_bad.get('uncovered')}")


def case_validate_existing_tool(rec):
    sys.path.insert(0, str(CLOSURE / "tools"))
    import importlib
    import physical_prefix_regression as P
    importlib.reload(P)
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        legacy = CLOSURE / "evidence/PHYSICAL_PREFIX_RESULT_round1.json"
        rc_legacy = P.validate_existing(legacy, tmp / "legacy.json", 10)
        data = json.loads((tmp / "legacy.json").read_text(encoding="utf-8"))
        ok = (rc_legacy == 2 and data["status"] == "unverified"
              and data["freshness"] == "UNVERIFIED"
              and data["current_version_regression"] is False)
    rec.check("F05-legacy-unverified",
              "历史 v1 物理产物标 UNVERIFIED，不冒充当前版本 PASS",
              ok, f"rc={rc_legacy}")


def main() -> int:
    rec = Recorder("f05_regression_entry")
    try:
        case_unparseable(rec)
        case_zero_tests(rec)
        case_count_mismatch(rec)
        case_missing_json(rec)
        case_timeout(rec)
        case_bad_json(rec)
        case_aggregate(rec)
        case_coverage(rec)
        case_validate_existing_tool(rec)
    except Exception:  # noqa: BLE001
        rec.check("F05-harness", "测试脚本自身未崩溃", False,
                  traceback.format_exc()[-2000:])
    return rec.finish()


if __name__ == "__main__":
    raise SystemExit(main())
