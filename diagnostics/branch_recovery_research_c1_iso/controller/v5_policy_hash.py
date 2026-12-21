"""V5 策略指纹统一构造（运行期 v4_versions.json 与静态指纹工具共用同一规则）。

字段约定（冻结）：
- ``algorithm_config_hash``：算法配置指纹。只含研究源码、冻结依赖链、
  控制器类型、干预配置、全部生效参数、物理配置指纹与动作接口。
  不含任务 / 前缀 / 累计物理子步（实验结果），可跨任务证明"同一算法"。
- ``policy_hash_v5``：单次运行策略指纹 = algorithm_config + 任务 + 前缀。
- ``physical_config_hash`` / ``run_config_hash``：沿用
  research_config（research_fingerprints_v1）的冻结定义，本模块原样透传。

规则：任何一侧改动字段或序列化方式都必须同步改这里并重跑离线回归，
否则运行期与静态指纹将无法逐位对齐。
"""
from __future__ import annotations

import hashlib
import json
from typing import Any, Dict, Optional

STEP_DT_S = 0.132
N_SUBSTEPS = 44

# V5 研究源码清单（相对研究目录）；运行期与静态指纹工具必须一致
SOURCES = ("controller/v5_controller.py", "controller/v5_monitor.py",
           "controller/v5_policy_hash.py", "runner_v5.py")


def _norm(o: Any) -> Any:
    """确定性 JSON 归一：元组→列表；递归处理 dict/list；其余原样。"""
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
            "policy_hash_v5": canonical_hash(policy)}
