"""BSF 策略指纹：在 V5 指纹之上增加独立模块字段（同一规范函数）。

字段约定（冻结）：
- algorithm_config_hash：算法配置指纹 = V5 同口径字段 + BSF 源码 + 开关 + 参数；
- policy_hash_bsf：单次运行策略指纹 = algorithm_config + 任务 + 前缀；
- 同时保留 parent_algorithm_config_hash（V5 口径）用于跨版本对账。

规则：任何一侧改动字段或序列化方式都必须同步改这里并重跑离线回归。
"""
from __future__ import annotations

import hashlib
import json
from typing import Any, Dict, Optional

from v5_policy_hash import (N_SUBSTEPS, SOURCES as V5_SOURCES, STEP_DT_S,
                            algorithm_config_payload, canonical_hash,
                            compute_hashes as compute_v5_hashes)

BSF_SOURCES = ("controller/bsf_controller.py", "controller/bsf_signals.py",
               "controller/bsf_policy_hash.py", "runner_bsf.py")


def _norm(o: Any) -> Any:
    if isinstance(o, dict):
        return {str(k): _norm(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_norm(v) for v in o]
    return o


def bsf_algorithm_payload(parent_payload: Dict, bsf_sources: Dict,
                          modules: str, bsf_cfg: Dict,
                          controller_class: str) -> Dict:
    out = dict(parent_payload or {})
    out.update({
        "bsf_sources": bsf_sources,
        "bsf_modules": str(modules).upper(),
        "bsf_cfg": bsf_cfg,
        "bsf_controller_class": str(controller_class),
    })
    return out


def compute_bsf_hashes(parent_payload: Dict, bsf_sources: Dict,
                       modules: str, bsf_cfg: Dict, controller_class: str,
                       task_id: Optional[str] = None,
                       task_sha256: Optional[str] = None,
                       prefix: Optional[str] = None,
                       prefix_sha256: Optional[str] = None) -> Dict:
    alg_payload = bsf_algorithm_payload(parent_payload, bsf_sources, modules,
                                        bsf_cfg, controller_class)
    algorithm_config_hash = canonical_hash(alg_payload)
    policy = dict(alg_payload)
    policy.update({
        "algorithm_config_hash": algorithm_config_hash,
        "task_id": task_id,
        "task_sha256": task_sha256,
        "prefix": prefix,
        "prefix_sha256": prefix_sha256,
    })
    return {"parent_algorithm_config_hash": parent_payload.get(
        "algorithm_config_hash") or canonical_hash(parent_payload),
        "algorithm_config_hash": algorithm_config_hash,
        "policy_hash_bsf": canonical_hash(policy)}
