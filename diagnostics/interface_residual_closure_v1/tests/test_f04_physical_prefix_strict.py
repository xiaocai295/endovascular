"""F04：physical_prefix_regression 严格验收逻辑（mock + 已有物理产物）。

不启动 SOFA：
- `--mode mock` 用真实子进程 + 假 scene 验证严格验收；
- `--mode validate-existing` 只读复核上一轮 v1 物理结果。
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
CLOSURE = HERE.parent
ROOT = CLOSURE.parents[1]
TOOL = CLOSURE / "tools/physical_prefix_regression.py"
RUN_DIR = (CLOSURE / "archive/branch_137_D2_goal")
LEGACY = ROOT / "diagnostics/device_interface_final_audit/PHYSICAL_PREFIX_RESULT.json"

sys.path.insert(0, str(HERE))
from _harness import Recorder  # noqa: E402


def _run(args, out: Path, timeout=300):
    cmd = [sys.executable, str(TOOL), *args, "--out", str(out)]
    started = time.time()
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout,
                       cwd=str(ROOT))
    data = json.loads(out.read_text(encoding="utf-8")) if out.is_file() else {}
    return p.returncode, data, (p.stdout + p.stderr), time.time() - started


def _copy_run(tmp: Path) -> Path:
    d = tmp / "run"
    d.mkdir(parents=True)
    for name in ("preflight.json", "task_used.json", "run_nav.json",
                 "actions.csv"):
        shutil.copy2(RUN_DIR / name, d / name)
    return d


def _mock(rec, case, steps=3, expect_rc=0, extra=(), timeout=300):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / f"{case}.json"
        rc, d, log, dur = _run(
            ["--mode", "mock", "--mock-case", case, "--steps", str(steps),
             "--max-step-s", "20", *extra], out, timeout=timeout)
        return rc, d, log, dur


def case_ok(rec):
    rc, d, log, _ = _mock(rec, "ok", steps=3)
    steps = d.get("steps") or []
    ok = (rc == 0 and d.get("status") == "ok"
          and d.get("schema") == "physical_prefix_regression_v2"
          and d.get("steps_requested") == 3
          and d.get("steps_completed") == 3
          and len(steps) == 3 and all(s["match"] for s in steps)
          and all(s["n_substeps"] == 44 for s in steps)
          and all(s["all_substeps_safety_ok"] for s in steps)
          and d.get("initial", {}).get("match") is True
          and d.get("baseline", {}).get("physics_match") is True
          and d.get("baseline", {}).get("device_match") is True)
    rec.check("F04-mock-ok", "合格前缀必须全部步骤/子步/初始全通过",
              ok, f"rc={rc} status={d.get('status')} {log.splitlines()[-1] if log else ''}")


def case_bad_substep(rec):
    rc, d, _, _ = _mock(rec, "bad_substep", steps=3, expect_rc=1)
    s2 = (d.get("steps") or [{}])[-1]
    ok = (rc == 1 and d.get("status") == "failed"
          and s2.get("all_substeps_safety_ok") is False
          and s2.get("match") is False
          and s2.get("first_bad_substep") == 9)
    rec.check("F04-bad-substep", "单子步不安全即失败（不只看最后子步）",
              ok, f"rc={rc} first_bad={s2.get('first_bad_substep')} "
                  f"all_ok={s2.get('all_substeps_safety_ok')}")


def case_latch(rec):
    rc, d, _, _ = _mock(rec, "latch", steps=3, expect_rc=1)
    s2 = (d.get("steps") or [{}])[-1]
    ok = (rc == 1 and d.get("stop_reason") == "safety_latch"
          and s2.get("safety_stopped") is True
          and d.get("steps_completed") != d.get("steps_requested"))
    rec.check("F04-safety-latch", "安全锁存不得 PASS",
              ok, f"rc={rc} stop={d.get('stop_reason')} "
                  f"completed={d.get('steps_completed')}")


def case_sim_error(rec):
    rc, d, _, _ = _mock(rec, "sim_error", steps=3, expect_rc=1)
    ok = (rc == 1 and d.get("stop_reason") == "simulation_error"
          and d.get("status") == "failed")
    rec.check("F04-sim-error", "仿真异常不得 PASS",
              ok, f"rc={rc} stop={d.get('stop_reason')}")


def case_nonfinite(rec):
    rc, d, _, _ = _mock(rec, "nonfinite", steps=3, expect_rc=1)
    ok = (rc == 1 and d.get("stop_reason") == "non_finite"
          and d.get("steps_completed") == 1)
    rec.check("F04-nonfinite", "实际值 NaN 立即失败",
              ok, f"rc={rc} stop={d.get('stop_reason')}")


def case_initial_bad(rec):
    rc, d, _, _ = _mock(rec, "initial_bad", steps=3, expect_rc=1)
    ok = rc == 1 and d.get("stop_reason") == "initial_check_failed"
    rec.check("F04-initial-safety", "初始安全无效不得 PASS",
              ok, f"rc={rc} stop={d.get('stop_reason')}")


def case_short_completion(rec):
    rc, d, _, _ = _mock(rec, "short_completion", steps=10, expect_rc=1)
    ok = (rc == 1 and d.get("stop_reason") == "incomplete_steps"
          and d.get("steps_completed") == 5
          and d.get("steps_requested") == 10
          and d.get("steps_completed_equals_requested") is False)
    rec.check("F04-incomplete-steps", "完成步数不足请求步数不得 PASS",
              ok, f"rc={rc} completed={d.get('steps_completed')} "
                  f"requested={d.get('steps_requested')}")


def case_timeout(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "hang.json"
        rc, d, _, dur = _run(
            ["--mode", "mock", "--mock-case", "hang", "--steps", "3",
             "--max-step-s", "2"], out, timeout=120)
        pid = d.get("child_pid")
        alive = bool(pid and Path(f"/proc/{pid}").exists())
        ok = (rc == 1 and d.get("stop_reason") == "step_timeout"
              and not alive and dur < 60)
        rec.check("F04-external-timeout",
                  "单步卡死由外部父进程 kill（非返回后检查）",
                  ok, f"rc={rc} stop={d.get('stop_reason')} "
                      f"child_alive={alive} dur={dur:.1f}s")


def case_insufficient_actions(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        run = _copy_run(tmp)
        lines = (run / "actions.csv").read_text(encoding="utf-8").splitlines()
        (run / "actions.csv").write_text("\n".join(lines[:5]) + "\n",
                                         encoding="utf-8")
        rc, d, _, _ = _run(
            ["--mode", "mock", "--mock-case", "ok", "--run-dir", str(run),
             "--steps", "10", "--max-step-s", "20"], tmp / "out.json")
        ok = (rc == 1 and d.get("stop_reason") == "insufficient_actions"
              and d.get("steps_requested") == 10
              and d.get("steps_completed") == 0)
        rec.check("F04-insufficient-actions", "动作不足显式失败且保留请求步数",
                  ok, f"rc={rc} stop={d.get('stop_reason')} "
                      f"requested={d.get('steps_requested')}")


def case_missing_field(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        run = _copy_run(tmp)
        nav = json.loads((run / "run_nav.json").read_text(encoding="utf-8"))
        for r in nav["records"]:
            if int(r["step"]) == 2:
                r.pop("cath_tip_pos_mm", None)
        (run / "run_nav.json").write_text(
            json.dumps(nav, ensure_ascii=False), encoding="utf-8")
        rc, d, _, _ = _run(
            ["--mode", "mock", "--mock-case", "ok", "--run-dir", str(run),
             "--steps", "3", "--max-step-s", "20"], tmp / "out.json")
        ok = (rc == 1 and d.get("stop_reason") == "missing_expected_field"
              and d.get("steps_completed") == 0)
        rec.check("F04-missing-field", "缺失期望字段不得视为零误差",
                  ok, f"rc={rc} stop={d.get('stop_reason')}")


def case_baseline_mismatch(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        run = _copy_run(tmp)
        pre = json.loads((run / "preflight.json").read_text(encoding="utf-8"))
        pre["physics"]["friction"] = 0.2
        (run / "preflight.json").write_text(
            json.dumps(pre, ensure_ascii=False), encoding="utf-8")
        rc, d, _, _ = _run(
            ["--mode", "mock", "--mock-case", "ok", "--run-dir", str(run),
             "--steps", "3", "--max-step-s", "20"], tmp / "out.json")
        ok = (rc == 1 and d.get("stop_reason") == "physical_config_mismatch")
        rec.check("F04-baseline-mismatch", "物理基线不一致显式失败",
                  ok, f"rc={rc} stop={d.get('stop_reason')}")


def _current_fixture(tmp: Path):
    """结构完整的 fixture：只用于验证验收逻辑，不代表真实物理证据。"""
    rc, d, _, _ = _run(["--mode", "mock", "--mock-case", "ok",
                        "--steps", "3", "--max-step-s", "20"],
                       tmp / "run.json")
    assert rc == 0
    d["evidence_kind"] = "current_physical_run"
    d["mode"] = "physical"
    d["run_dir"] = str(RUN_DIR)
    p = tmp / "fixture.json"
    p.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
    return p, d


def case_validate_mock_rejected(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        rc1, _, _, _ = _run(["--mode", "mock", "--mock-case", "ok",
                             "--steps", "3", "--max-step-s", "20"],
                            tmp / "run.json")
        rc2, v, _, _ = _run(["--mode", "validate-existing", "--existing",
                             str(tmp / "run.json"), "--steps", "3"],
                            tmp / "val.json")
        ok = (rc1 == 0 and rc2 == 1 and v.get("status") == "failed"
              and v.get("mock_evidence") is True
              and "mock_evidence_rejected" in v.get("failures", []))
        rec.check("F04-validate-mock-rejected",
                  "Mock 结果不得冒充真实物理证据",
                  ok, f"rc={rc2} status={v.get('status')} "
                      f"failures={v.get('failures', [])[:3]}")


def case_validate_substeps(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        p, d = _current_fixture(tmp)
        d["steps"][1]["n_substeps"] = 43
        p.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
        rc, v, _, _ = _run(["--mode", "validate-existing", "--existing",
                            str(p), "--steps", "3"], tmp / "val.json")
        ok = (rc == 1 and v.get("status") == "failed"
              and ("substeps_expected_44" in v.get("failures", [])
                   or "all_steps_strict" in v.get("failures", [])))
        rec.check("F04-validate-substeps",
                  "错误子步数（43）不得通过严格复核",
                  ok, f"rc={rc} failures={v.get('failures', [])[:4]}")


def case_validate_stale_hash(rec):
    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        p, d = _current_fixture(tmp)
        d["baseline"]["artifact_hashes"]["run_nav.json"] = "0" * 64
        p.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
        rc, v, _, _ = _run(["--mode", "validate-existing", "--existing",
                            str(p), "--steps", "3"], tmp / "val.json")
        ok = (rc == 1 and v.get("status") == "failed"
              and "artifact_hash:run_nav.json" in v.get("failures", []))
        rec.check("F04-validate-stale-hash",
                  "旧结果残留/哈希不符不得通过",
                  ok, f"rc={rc} failures={v.get('failures', [])[:4]}")


def case_validate_legacy(rec):
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "legacy.json"
        rc, v, _, _ = _run(["--mode", "validate-existing", "--existing",
                            str(LEGACY), "--steps", "10"], out)
        ok = (rc == 2 and v.get("status") == "unverified"
              and v.get("freshness") == "UNVERIFIED"
              and v.get("current_version_regression") is False
              and "schema_v2" in v.get("failures", []))
        rec.check("F04-validate-legacy",
                  "上一轮 v1 物理结果标记 UNVERIFIED（不冒充当前 PASS）",
                  ok, f"rc={rc} status={v.get('status')} "
                      f"freshness={v.get('freshness')}")


def main() -> int:
    rec = Recorder("f04_physical_prefix_strict")
    try:
        case_ok(rec)
        case_bad_substep(rec)
        case_latch(rec)
        case_sim_error(rec)
        case_nonfinite(rec)
        case_initial_bad(rec)
        case_short_completion(rec)
        case_timeout(rec)
        case_insufficient_actions(rec)
        case_missing_field(rec)
        case_baseline_mismatch(rec)
        case_validate_mock_rejected(rec)
        case_validate_substeps(rec)
        case_validate_stale_hash(rec)
        case_validate_legacy(rec)
    except Exception:  # noqa: BLE001
        rec.check("F04-harness", "测试脚本自身未崩溃", False,
                  traceback.format_exc()[-2000:])
    return rec.finish()


if __name__ == "__main__":
    raise SystemExit(main())
