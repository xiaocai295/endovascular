"""V5 策略指纹（批次前静态计算；与运行期 `v4_versions.json` 同一算法）。

构造规则统一在 `controller/v5_policy_hash.py`：
- `algorithm_config_hash`：跨任务算法配置指纹（不含任务/前缀/累计子步）；
- `policy_hash_v5`：算法 + 任务 + 前缀（单次运行策略指纹）；
- `physical_config_hash` / `run_config_hash`：沿用 research_config 冻结定义。

用法：
  python tools/fingerprints_v5.py --task tasks/task_branch_137.json \
      --prefix prefixes/b137_s188.json --intervention C1 \
      --physical-config-hash <frozen_hash> --out summary/fingerprints.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
ENDO = ROOT.parents[1]
for _p in (
        ROOT / "controller",
        ENDO / "diagnostics/unified_long_range_navigation_v1",
        ENDO / "diagnostics/long_range_dual_nav_v3",
        ENDO / "diagnostics/multi_path_long_range_validation_v1",
        ENDO / "diagnostics/practical_long_range_navigation_v1",
        ENDO / "diagnostics/practical_long_range_navigation_v3",
        ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from v5_policy_hash import (N_SUBSTEPS, SOURCES, STEP_DT_S,  # noqa: E402
                            compute_hashes)


def _sha(p: Path) -> str:
    try:
        return hashlib.sha256(Path(p).read_bytes()).hexdigest()
    except Exception:
        return ""


def _chain():
    import runner_unified as RU
    out = {}
    for name in RU.CONTROLLER_CHAIN:
        for d in RU.CHAIN_DIRS:
            p = ENDO / d / name
            if p.is_file():
                out[name] = {"path": str(p.relative_to(ENDO)),
                             "sha256": _sha(p)}
                break
    return out


def compute(task: Path, prefix: Path | None, intervention: str,
            physical_config_hash: str | None = None,
            actuator: str = "both", cath_exposure_mm: float = 2.5) -> dict:
    from controller_unified import RECOVERY_DEFAULTS
    from v5_controller import V5_DEFAULTS, V5_INTERVENTIONS
    inter = str(intervention).upper()
    cfg = dict(V5_DEFAULTS)
    cfg.update(V5_INTERVENTIONS.get(inter, {}))
    src = {n: _sha(ROOT / n) for n in SOURCES}
    chain = _chain()
    frozen = {
        "runner_unified.py": _sha(
            ENDO / "diagnostics/unified_long_range_navigation_v1/runner_unified.py"),
        "interface.py": _sha(
            ENDO / "diagnostics/unified_long_range_navigation_v1/interface.py"),
        "entry_eval.py": _sha(
            ENDO / "diagnostics/unified_long_range_navigation_v1/entry_eval.py"),
    }
    action_interface = {"actuator": actuator,
                        "cath_exposure_mm": float(cath_exposure_mm),
                        "step_dt_s": STEP_DT_S, "n_substeps": N_SUBSTEPS}
    task_id = None
    try:
        task_id = json.loads(Path(task).read_text(
            encoding="utf-8")).get("task_id")
    except Exception:
        pass
    hashes = compute_hashes(
        inter, cfg, dict(RECOVERY_DEFAULTS), physical_config_hash,
        src, chain, frozen, "V5Controller", action_interface,
        task_id=task_id, task_sha256=_sha(task),
        prefix=None if prefix is None else str(prefix),
        prefix_sha256=None if prefix is None else _sha(prefix))
    payload = {
        "intervention": inter,
        "research_sources": src,
        "frozen_chain": chain,
        "frozen_entry": frozen,
        "controller_class": "V5Controller",
        "effective_cfg": cfg,
        "recovery": dict(RECOVERY_DEFAULTS),
        "physical_config_hash": physical_config_hash,
        "action_interface": action_interface,
        "task": str(task),
        "task_id": task_id,
        "task_sha256": _sha(task),
        "prefix": None if prefix is None else str(prefix),
        "prefix_sha256": None if prefix is None else _sha(prefix),
        "algorithm_config_hash": hashes["algorithm_config_hash"],
        "policy_hash_v5": hashes["policy_hash_v5"],
    }
    return payload


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True)
    ap.add_argument("--prefix", default=None)
    ap.add_argument("--intervention", default="C3")
    ap.add_argument("--physical-config-hash", default=None)
    ap.add_argument("--actuator", default="both")
    ap.add_argument("--cath-exposure", type=float, default=2.5)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    payload = compute(Path(args.task), Path(args.prefix) if args.prefix else None,
                      args.intervention, args.physical_config_hash,
                      args.actuator, args.cath_exposure)
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(payload, ensure_ascii=False,
                                             indent=1), encoding="utf-8")
    print(json.dumps({"policy_hash_v5": payload["policy_hash_v5"],
                      "algorithm_config_hash": payload["algorithm_config_hash"],
                      "intervention": payload["intervention"]},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
