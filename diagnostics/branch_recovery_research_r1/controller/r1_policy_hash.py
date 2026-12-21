"""R1 策略指纹统一构造（与 V5 同一套规则，控制器类型与源码清单为 R1）。

与 V5 的差异仅在于：
- ``SOURCES`` 指向 R1 研究源码（重建版）；
- ``controller_class`` 为 ``R1Controller``（保证 R1 指纹与 C1 可区分）；
- 依赖的 C1 基线源码由 runner_r1.py 以 ``c1/`` 前缀并入 research_sources，
  使任何一侧改动都会改变 algorithm_config_hash（跨任务证明"同一算法"）。

字段约定与 v5_policy_hash.py 完全一致，禁止单侧改动序列化规则。
"""
from __future__ import annotations

import hashlib
import json
from typing import Any, Dict, Optional

STEP_DT_S = 0.132
N_SUBSTEPS = 44

# R1 研究源码清单（相对 R1 研究目录）；运行期与静态指纹工具必须一致
SOURCES = ("controller/r1_controller.py", "controller/r1_policy_hash.py",
           "runner_r1.py")

# C1 冻结基线（R1 直接依赖）；以 c1/ 前缀并入 research_sources
C1_BASE_SOURCES = ("controller/v5_controller.py", "controller/v5_monitor.py",
                   "controller/v5_policy_hash.py")


def _norm(o: Any) -> Any:
    if isinstance(o, dict):
        return {str(k): _norm(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_norm(v) for v in o]
    return o


def canonical_hash(payload: Dict) -> str:
    return hashlib.sha256(json.dumps(
        _norm(payload), sort_keys=True, ensure_ascii=False).encode()).hexdigest()


def algorithm_config_payload(intervention: str, effective_cfg: Dict,
                             recovery: Dict, physical_config_hash: Optional[str],
                             research_sources: Dict, frozen_chain: Dict,
                             frozen_entry: Dict, controller_class: str,
                             action_interface: Dict) -> Dict:
    return {
        "research_sources": research_sources,
        "frozen_chain": frozen_chain,
        "frozen_entry": frozen_entry,
        "controller_class": str(controller_class),
        "intervention": str(intervention).upper(),
        "effective_cfg": effective_cfg,
        "recovery": recovery,
        "physical_config_hash": physical_config_hash,
        "action_interface": action_interface,
    }


def compute_hashes(intervention: str, effective_cfg: Dict, recovery: Dict,
                   physical_config_hash: Optional[str],
                   research_sources: Dict, frozen_chain: Dict,
                   frozen_entry: Dict, controller_class: str,
                   action_interface: Dict,
                   task_id: Optional[str] = None,
                   task_sha256: Optional[str] = None,
                   prefix: Optional[str] = None,
                   prefix_sha256: Optional[str] = None) -> Dict:
    alg = algorithm_config_payload(
        intervention, effective_cfg, recovery, physical_config_hash,
        research_sources, frozen_chain, frozen_entry, controller_class,
        action_interface)
    algorithm_config_hash = canonical_hash(alg)
    policy = dict(alg)
    policy.update({
        "algorithm_config_hash": algorithm_config_hash,
        "task_id": task_id,
        "task_sha256": task_sha256,
        "prefix": prefix,
        "prefix_sha256": prefix_sha256,
    })
    return {"algorithm_config_hash": algorithm_config_hash,
            "policy_hash_r1": canonical_hash(policy)}
