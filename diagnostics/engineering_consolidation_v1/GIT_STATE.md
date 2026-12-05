# Git 状态与可追溯性

## 1. 起止状态

| 项 | 起始 | 结束 |
|---|---|---|
| HEAD | `b2ceb4cae7111f97a5bd38664e99b0adaa43e4f0` | 同左（未提交） |
| 分支 | `main` | `main` |
| 远端 main | `b2ceb4c…e4f0` | 同左（未 push） |
| 工作区 | 干净 | 16 修改 + 4 新增（见下） |
| 暂存区 | 空 | 空（未 `git add`） |

## 2. 修改文件（16）

```text
 M config/device_profile.json
 M diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py
 M diagnostics/dual_device_bifurcation_mechanism_v3/controllers/tal_controller_v32.py
 M diagnostics/dual_device_bifurcation_mechanism_v3/controllers/tal_controller_v33.py
 M diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v32_accounting.py
 M diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v33_guide.py
 M diagnostics/practical_long_range_navigation_v3/controller_v3.py
 M launch_rl_train.sh
 M repositories/stEVE/eve/env.py
 M repositories/stEVE_bench/eve_bench/cerebrovascular.py
 M repositories/stEVE_bench/eve_bench/device_profile.py
 M repositories/stEVE_bench/eve_bench/pathfollowing.py
 M repositories/stEVE_rl/eve_rl/agent/single.py
 M repositories/stEVE_rl/eve_rl/replaybuffer/replaybuffer.py
 M repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py
 M train.sh
```

## 3. 新增文件

```text
?? diagnostics/brain_first_bifurcation_navigation/candidate_env/research_config.py
?? diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py
?? repositories/stEVE_bench/eve_bench/run_manifest.py
?? diagnostics/engineering_consolidation_v1/   （本目录全部报告/工具/测试）
```

## 4. Diff 统计

```text
16 files changed, 378 insertions(+), 49 deletions(-)
```

（不含 `diagnostics/engineering_consolidation_v1/` 的新增交付物。）

## 5. Whitespace / 格式

- `git diff --check` 仅对 `repositories/stEVE/eve/env.py` 报告 "trailing
  whitespace"：该文件原始版本就是 CRLF；Git 默认把行尾 CR 视为空白。
- 保持原文件 CRLF 风格（不整文件改成 LF，避免制造大量无关 diff）。
  使用 CRLF 感知检查通过：

```bash
git -c core.whitespace=cr-at-eol diff --check   # exit 0
```

- 其余修改文件均为 LF，无空白错误。

## 6. 未修改的冻结内容

- 物理参数：见 `FROZEN_BASELINE_CHECK.json`，20/20 字段通过。
- 历史产物 SHA256 未变，7 个关键历史文件（6 个 `run_nav.json` + 1 个 `task_used.json`）的
  `modified_by_this_round=false`。
- 未修改 `data/**`、`runs/**`、`code_snapshot/**`、`asrun_*/**`。
- 未修改 `runner_mp.py`、`runner_v5.py`、`sofabeamadapter_v33.py`、
  `vessel_safety_v2/v3/v4.py`、`branch_state_v3.py`。

## 7. 进程与资源

- 审计期间未启动 SOFA、仿真 worker 或 RL 训练。
- 结束时无本轮遗留进程：

```bash
ps -eo pid,ppid,etime,%cpu,%mem,cmd | grep -E \
  "MechanicalThrombectomy|runner_mp|runner_v5|runSofa|launch_rl" | grep -v grep
# 无输出
```

- 资源基线：128 核、1.0 TiB 内存（可用 ~968 GiB）、`/data1` 493 G 可用。

## 8. 未完成事项（如实登记）

1. 真实物理等价性验证：`UNVERIFIED`。
2. 训练后端迁移：`NOT_RUN`。
3. TAL v3.2/v3.3 合并：暂缓。
4. `data/ica_paths/brain` 旧格式：未修复（不擅自重建）。
5. 固定多路径通行率：`NOT_RUN`。

## 9. 提交建议

由用户审查后决定是否提交。建议提交信息：

```text
chore(engineering): 研究后端显式配置、TAL 预算/控制权修复、训练入口隔离

- 新增 research_config/research_entry/run_manifest
- device_profile 支持静态 variant（B 型导丝 R1.0/72°）
- TAL v3.2/v3.3 单段回撤预算双裁剪、控制权去重、v3.3 守卫作用域修复
- pathfollowing 投影缓存加入方向键
- 训练 env/启动器 fail-fast，Env 不再在无效物理状态上计算观测
- 新增 28 项离线回归与工程审计交付物
```
