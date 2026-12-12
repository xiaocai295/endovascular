"""生成 V3 源码/前缀/物理基线指纹（summary/fingerprints.json）。"""
from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
ROOT = HERE.parents[1]
FROZEN = ROOT / "diagnostics/unified_long_range_navigation_v1"


def sha(p: Path) -> str:
    try:
        return hashlib.sha256(Path(p).read_bytes()).hexdigest()
    except Exception:
        return ""


def git_head() -> str:
    try:
        return subprocess.check_output(
            ["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip()
    except Exception:
        return ""


def main() -> int:
    files = [HERE / n for n in (
        "research_controller.py", "research_monitor.py",
        "entry_eval_research.py", "runner_research.py",
        "REPORT_V3.md", "REPORT_CAUSAL_V3.md",
        "tests/test_research_v3_offline.py")]
    files += sorted((HERE / "tools").glob("*.py"))
    files += sorted((HERE / "launch").glob("*.sh"))
    frozen = FROZEN / "FROZEN_BASELINE.json"
    base = {}
    try:
        base = json.loads(frozen.read_text(encoding="utf-8"))
    except Exception:
        pass
    payload = {
        "schema": "branch_recovery_research_v3_fingerprints",
        "git_head": git_head(),
        "frozen_v9_baseline": {
            "reference_commit": base.get("reference_commit"),
            "physical_config_hash": (base.get("config_summary") or {}).get(
                "physical_config_hash"),
            "config_hash": (base.get("config_summary") or {}).get(
                "config_hash"),
        },
        "sources": {str(p.relative_to(HERE)): sha(p) for p in files},
        "prefixes": {p.name: sha(p) for p in
                     sorted((HERE / "prefixes").glob("*.json"))},
        "frozen_v9": {n: sha(FROZEN / n) for n in (
            "controller_unified.py", "runner_unified.py",
            "entry_eval.py", "FROZEN_BASELINE.json")},
    }
    out = HERE / "summary" / "fingerprints.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    print(json.dumps({"out": str(out), "git_head": payload["git_head"],
                      "n_sources": len(payload["sources"])},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
