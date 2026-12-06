"""本轮残余接口缺陷测试的最小公共记录器。

每个测试脚本把结构化结果写到 `results/<suite>.json`；
`run_all_tests.py` 优先读取该 JSON，而不是解析 stdout 正则。
"""
from __future__ import annotations

import json
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
CLOSURE = HERE.parent
RESULTS_DIR = CLOSURE / "results"


class Recorder:
    def __init__(self, suite: str):
        self.suite = suite
        self.checks = []
        self.n_pass = 0
        self.n_fail = 0
        self.n_not_run = 0

    def check(self, cid, name, cond, detail="", evidence=None):
        ok = bool(cond)
        status = "PASS" if ok else "FAIL"
        self.checks.append({
            "id": cid, "name": name, "status": status,
            "detail": str(detail),
            "evidence": evidence,
        })
        if ok:
            self.n_pass += 1
        else:
            self.n_fail += 1
        print(f"[{status}] {cid} {name} {detail}", flush=True)
        return ok

    def not_run(self, cid, name, why):
        self.n_not_run += 1
        self.checks.append({"id": cid, "name": name, "status": "NOT_RUN",
                            "detail": str(why), "evidence": None})
        print(f"[NOT_RUN] {cid} {name} {why}", flush=True)

    def finish(self) -> int:
        RESULTS_DIR.mkdir(parents=True, exist_ok=True)
        payload = {
            "suite": self.suite,
            "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "n_pass": self.n_pass,
            "n_fail": self.n_fail,
            "n_not_run": self.n_not_run,
            "checks": self.checks,
        }
        out = RESULTS_DIR / f"{self.suite}.json"
        out.write_text(json.dumps(payload, ensure_ascii=False, indent=1),
                       encoding="utf-8")
        print(f"{self.n_pass} PASS / {self.n_fail} FAIL / "
              f"{self.n_not_run} NOT_RUN", flush=True)
        return 0 if self.n_fail == 0 and self.n_not_run == 0 else 1
