# 最终验收（interface_residual_closure_v1）

基线：`e719e0a6636df061342c8a1adecfd182dc72f8f3`
（本轮开始前 HEAD = 远端 main；工作区仅有历史遗留未跟踪文件，未删除/未提交）
本轮未 `git commit`、未 `git push`、未改变仓库权限。

## 0. 结论摘要

| 验收层 | 结论 | 证据 |
|---|---|---|
| 器械配置一致性 | **PASS** | `PHYSICAL_FINGERPRINT.json`：B 型参数与上一轮快照逐项一致；三条成功基线 physics/tip/initial/device meta 完全一致 |
| 静态源码与离线测试 | **PASS** | 161 PASS / 0 FAIL / 3 NOT_RUN（3 项均被指定套件 PASS 覆盖）；`REGRESSION_RESULTS.json` |
| 真实子进程调用链测试 | **PASS** | F01 真实 OS 子进程 + 真实队列（8/8）；F04 父进程外部守护 + 子进程 mock（13/13） |
| 历史物理回归证据 | **10/10 匹配（上一轮 v1）**，严格 v2 判定 **UNVERIFIED** | `evidence/PHYSICAL_PREFIX_RESULT_round1.json`；`results/physical_prefix_validation.json` |
| 本轮新执行真实物理回归 | **NOT_RUN** | 本轮未改物理执行语义；按指令默认不重跑 |
| 长程闭环 / MP 真实 SOFA / 训练链 | **未验证（UNVERIFIED）** | 见第 6 节 |

**不得**把本文件读作“所有问题已解决”：真实物理、长程闭环、MP 真机后端与
训练链仍不在本轮验证范围内。

---

## 1. 器械配置一致性

- `physical_config_hash = f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e`
  （seed=0；`physical_config_hash` 不含 seed、控制器、服务器绝对路径）。
- `device_profile_values_unchanged_vs_round1_snapshot = true`
  （与 `diagnostics/device_interface_final_audit/canonical_device_snapshot.json`
  的 `devices_resolved` 逐字段一致，容差 1e-12）。
- B 型基线：导丝 300 mm / R1.0 mm / 72° / 外径 0.203 mm / E 423600 kPa；
  导管 300 mm / R2.0 mm / 72° / 外径 0.500 mm / E 79400 kPa；
  dt=0.003 s、44 子步、0.132 s、contact 0.02 mm、alarm 0.5 mm、摩擦 0.1、
  LCP 参数、安全容差/采样 0.02 mm 均未变。
- 三条成功基线（branch_131 / branch_75 / branch_137 D2）：
  `physics_equal_across_baselines=true`、
  `tip_geometry_equal_across_baselines=true`、
  `initial_state_equal_across_baselines=true`、
  `device_meta_equal_across_baselines=true`。
- 本轮对 `device_profile.py` 的修改只增加类型/数值校验，不修改任何材料数值；
  证据见 `PHYSICAL_FINGERPRINT.json` 与 `DEFECT_REGISTER.md` P1.2。

## 2. 静态源码与离线测试

总入口：`diagnostics/device_interface_final_audit/tools/run_all_tests.py`
（F05 修复版），离线总耗时 54.5 s，退出码 0。

| 套件 | 结果 | 来源 |
|---|---|---|
| f01_mp_properties | 8 PASS / 0 FAIL | JSON |
| f02_f03_research_entry | 11 PASS / 0 FAIL | JSON |
| f04_physical_prefix_strict | 13 PASS / 0 FAIL | JSON |
| f05_regression_entry | 9 PASS / 0 FAIL | JSON |
| p1_profiles_paths | 7 PASS / 0 FAIL | JSON |
| device_interface | 18 PASS / 0 FAIL | JSON |
| engineering_consolidation | 28 PASS / 0 FAIL / **3 NOT_RUN** | JSON |
| tal_v31 / v32 / v33 | 7 / 8 / 8 PASS | stdout |
| tal_v3_regression | 23 PASS | stdout |
| frozen_baseline | 20 PASS | JSON |
| not_run_coverage | 1 PASS | 派生校验 |
| **合计** | **161 PASS / 0 FAIL / 3 NOT_RUN** | `REGRESSION_RESULTS.json` |

3 项 NOT_RUN 覆盖核验（按检查 ID，不采信说明文字）：

- T15 → `tal_v32:T32-F1`（PASS）
- T18 → `tal_v3_regression:T13`（PASS）
- T19 → `tal_v33:T33-F`（PASS）

`frozen_baseline` 的 `artifact_integrity`：`all_present=true`、`all_unchanged=true`；
6 个无历史记录 SHA256 的文件标 UNVERIFIED（见第 4 节）。

## 3. 真实子进程调用链测试

- **F01**：`tests/test_f01_mp_properties.py` 使用真实
  `multiprocessing.Process` + 真实 `mp.Queue`，完全不依赖 SOFA：
  - 第 1/2/3 个属性读取阶段分别超时、分别 worker `os._exit`；
  - 队列失效注入：失败后只 put 一次即中止；
  - 全部失败路径：三属性全为 `None`、`_task_queue/_result_queue/_sofa_process`
    全释放、`_error_reason` 保留原始异常类型、`_error_detail` 保留消息；
  - 成功路径：三属性统一提交；`close()` 两次幂等且无存活子进程。
- **F04**：`tests/test_f04_physical_prefix_strict.py` 的 mock 模式同样在真实
  子进程中运行假 scene；`--mock-case hang` 证明单步卡死由**父进程外部**
  `kill`（2.8 s 内结束，`/proc/<pid>` 不存在），不是 `sim.step()` 返回后检查。

## 4. 历史物理回归证据

- 上一轮 D2 前缀：10 步，`pass=11 fail=0 status=ok`，逐位 0 差异；
  文件 `evidence/PHYSICAL_PREFIX_RESULT_round1.json`
  （sha256 见 `ARTIFACT_INTEGRITY.json`）。
- 按本轮严格 v2 规则只读复核：
  `results/physical_prefix_validation.json` → `status=unverified`、
  `freshness=UNVERIFIED`、`current_version_regression=false`。
  缺口：v1 无 `n_substeps`/逐子步安全/`physical_config_hash`/
  `implementation_hash`/`baseline` 哈希，无法证明“每个子步都安全”。
- 历史产物完整性（`ARTIFACT_INTEGRITY.json`）：
  - `historical_artifacts_untouched = PASS`（tracked 文件与暂存/未暂存差异检查）；
  - `all_required_present = PASS`（run_nav/preflight/actions 均存在）；
  - `historical_artifacts_verifiable = UNVERIFIED`：branch_75 的 5 个文件与
    D2 `run_meta.json` 未入库且无历史记录 SHA256；不伪造、不自动 PASS；
  - D2 的 preflight/task_used/run_nav/actions 用上一轮记录 SHA256 逐位复核一致。
- 归档已准备：`archive/{branch_131_run_goal,branch_75_C_branch_75,branch_137_D2_goal}/`
  含实际存在的 run_nav/preflight/actions/safety_trace/task_used/run_meta/versions
  与 `SHA256SUMS`；缺失文件记录在 `archive/ARCHIVE_MANIFEST.json`，未伪造。

## 5. 本轮新执行的真实物理回归

**NOT_RUN**。理由：

- 本轮修改集中在 `SimulationMP` 属性读取、`research_entry` 输出/退出语义、
  验收工具、配置校验与完整性报告；
- 未改 `SofaBeamAdapter.step()`、子步数、dt、LCP、安全函数、器械几何或路径；
- `PHYSICAL_FINGERPRINT.json` 证明物理指纹与上一轮完全一致。

因此按任务书“默认不重新跑 10 步 SOFA 前缀”，本轮未消耗物理预算
（0/30 min），也未启动任何 SOFA 进程。`run_all_tests --use-existing-physics`
的实测输出为 `status=NOT_RUN`、`evidence_kind=historical_artifact`、
`freshness=UNVERIFIED`、离线门禁仍为 0（历史证据不混入当前 PASS）。

## 6. 未验证项（UNVERIFIED / NOT_RUN）

1. **长程闭环导航**：本轮不训练、不调参、不重跑 259/361/405 步长程。
2. **MP 后端真实 SOFA**：F01 只验证进程/队列/属性语义，未启动
   `SimulationMP` + 真实 SOFA worker。
3. **训练链**：不启动强化学习训练、不验证训练后端。
4. **严格 v2 真实物理前缀**：需要重跑才能补齐逐子步安全与 v2 哈希；
   本轮按指令未执行。
5. **A/C 型历史诊断**：只验证“需显式 opt-in”，未做物理等价性回归。

## 7. 缺陷状态

| 缺陷 | 状态 | 修复后测试 |
|---|---|---|
| F01 MP 属性读取超时 | FIXED | 8/8 PASS |
| F02 默认 manifest | FIXED | 2/2 PASS |
| F03 安全终止退出语义 | FIXED | 9/9 PASS |
| F04 前缀严格验收 | FIXED | 13/13 PASS |
| F05 测试总入口 | FIXED | 9/9 PASS |
| P1.1 参考路径 | FIXED | 2/2 PASS |
| P1.2 器械配置 | FIXED | 3/3 PASS |
| P1.3 配置指纹 | FIXED | 1/1 PASS |
| P1.4 能力标注 | FIXED | 1/1 PASS |
| P1.5 历史完整性 | FIXED | frozen_baseline 20/20 PASS |

修复前复现：`logs/pre_fix_repro.log`（F01-F05 共 5/5 复现成功）。

## 8. 产物与 Git 状态

新增目录 `diagnostics/interface_residual_closure_v1/`：

- `DEFECT_REGISTER.md`、`SOURCE_REVIEW.csv`、`REGRESSION_RESULTS.json`、
  `PHYSICAL_FINGERPRINT.json`、`ARTIFACT_INTEGRITY.json`、本文件；
- `GIT_DIFF_SUMMARY.txt`、`logs/`（全部套件原始日志、修复前复现、物理前缀日志）、
  `results/`（结构化测试结果、严格 mock 10 步、历史验证）、
  `archive/`（关键 run 副本 + SHA256SUMS）、`evidence/`（上一轮物理结果副本）。

修改的受控文件（15 个，见 `GIT_DIFF_SUMMARY.txt`）：

- 源码：`simulationmp.py`、`research_entry.py`、`research_config.py`、
  `reference_path.py`、`runner_mp.py`、`device_profile.py`；
- 工具/测试：`run_all_tests.py`、`artifact_consistency.py`、
  `frozen_baseline_check.py`、`test_device_interface.py`、`test_consolidation.py`；
- 审计结果 JSON（由测试入口再生成）：`OFFLINE_DEVICE_INTERFACE_RESULTS.json`、
  `OFFLINE_TEST_RESULTS_consolidation.json`、`FROZEN_BASELINE_CHECK.json`、
  `regression_results.json`（历史版本可从 `e719e0a` 取得）。

未提交、未推送。工作区中历史遗留未跟踪文件保持原状。
