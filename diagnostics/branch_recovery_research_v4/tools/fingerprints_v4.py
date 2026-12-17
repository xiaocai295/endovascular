"""V4 策略指纹（批次前静态计算；与运行期 `v4_versions.json` 同一算法）。

修复 v3 中 E0/E1/E2/E3 策略哈希相同的问题：指纹绑定
- 研究源码（controller / monitor / runner）；
- 冻结依赖源码（继承链 + runner + interface + entry_eval）；
- 控制器类型；
- 生效干预配置与全部生效参数；
- 任务定义；
- 前缀及其哈希；
- 物理配置指纹（若提供）；
- 动作接口配置。
另给出不含任务/前缀的 `algorithm_config_hash`，用于证明“不同路径使用同一算法”。

用法：
  python tools/fingerprints_v4.py --task tasks/task_branch_137.json \
      --prefix prefixes/b137_s188.json --intervention C3 --out summary/fingerprints.json
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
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

SOURCES = ("controller/v4_controller.py", "controller/v4_monitor.py",
           "runner_v4.py")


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
    from v4_controller import V4_DEFAULTS, V4_INTERVENTIONS
    inter = str(intervention).upper()
    cfg = dict(V4_DEFAULTS)
    cfg.update(V4_INTERVENTIONS.get(inter, {}))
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
                        "step_dt_s": 0.132, "n_substeps": 44}
    alg = {"research_sources": src, "frozen_chain": chain,
           "frozen_entry": frozen, "controller_class": "V4Controller",
           "intervention": inter, "effective_cfg": cfg,
           "physical_config_hash": physical_config_hash,
           "action_interface": action_interface}
    algorithm_config_hash = hashlib.sha256(json.dumps(
        alg, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
    payload = dict(alg)
    payload["task"] = str(task)
    payload["task_sha256"] = _sha(task)
    payload["prefix"] = None if prefix is None else str(prefix)
    payload["prefix_sha256"] = (None if prefix is None else _sha(prefix))
    payload["algorithm_config_hash"] = algorithm_config_hash
    payload["policy_hash_v4"] = hashlib.sha256(json.dumps(
        payload, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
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
    print(json.dumps({"policy_hash_v4": payload["policy_hash_v4"],
                      "algorithm_config_hash": payload["algorithm_config_hash"],
                      "intervention": payload["intervention"]},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
