# 活动源码与历史依赖清单（2026-12-09）

本文件记录统一长程导航**当前实际生效**的源码、其历史依赖，以及本轮修改范围。
所有 SHA256 为 2026-12-09 13:00–14:30（Asia/Shanghai）工作区状态；
正式运行目录中的 `versions.json` / `code_snapshot.tar.gz` 会再绑定一份运行时刻副本。

## 1. 活动控制器继承链（按继承顺序，全部被 `runner_unified.py` 直接或间接导入）

| 文件 | 路径 | SHA256（前 16 位） | 字节 | 本轮改动 |
|---|---|---|---|---|
| `controller_v4.py` | `diagnostics/long_range_dual_nav_v3/` | `30c8d9c64a5ad84e` | 52,055 | 无 |
| `controller_mp.py` | `diagnostics/multi_path_long_range_validation_v1/` | `43dc6c00f90be58c` | 11,000 | 无 |
| `branch_entry.py` | `diagnostics/multi_path_long_range_validation_v1/` | `64595bf2f1d9b74d` | 11,674 | 无（仅被读取，`EntryLimits`/`JunctionEntryMonitor` 未改） |
| `controller_practical.py` | `diagnostics/practical_long_range_navigation_v1/` | `3fde56c220795e8a` | 23,550 | 无 |
| `controller_v3.py` | `diagnostics/practical_long_range_navigation_v3/` | `4e0a2dcdcb75559f` | 44,238 | 无 |
| `controller_unified.py` | `diagnostics/unified_long_range_navigation_v1/` | `8f77603a497d7971` | 51,960 | **仅 D-03 非有限值门控**（不改变任何阈值/相位/动作序列） |

继承顺序：`LongRangeController`(v4) → `MPController` → `PracticalController`
→ `V3Controller` → `UnifiedController`。

## 2. 活动运行与证据工具（本轮新增/修改）

| 文件 | SHA256（前 16 位） | 字节 | 说明 |
|---|---|---|---|
| `runner_unified.py` | `2f6f17a16fd6ff73` | 105,676 | `policy_hash` v2、`code_snapshot`、`entry_eval.json`；写入 `decision_step` / `observation_id_before|after`（执行前后物步子步）；`_entry_eval()` 传入分岔弧长与 records |
| `entry_eval.py` | `26e12e6d0389252f` | 28,230 | 六级进入分级；四元编号（decision_step / obs id before-after / aligned_record_step）逐条弧长验证；exit/resume/reenter 三事件；拓扑缺失不得通过 |
| `interface.py` | `798647e7861f612f` | 3,916 | 无 |
| `tools/verify_run.py` | `12a46590eab25bae` | 38,736 | V00–V15：严格认证；V08 纳入对齐有效性；V15 从 policy_payload 读哈希并校验 9 成员 |
| `tools/analyze_run.py` | `7660eb417509cb70` | 11,248 | 六级状态（PASS/FAIL/INCOMPLETE/UNVERIFIED/NOT_RUN/VERSION_MISMATCH）、`--rebuild` |
| `tools/make_regression_results.py` | `526861b705895b26` | 7,477 | 控制步计数、六级状态、统计口径与测试分类写入汇总 |
| `tools/watch_run.py` | `13805c8631102945` | 10,648 | v3：每轮 + 信号前二次身份复核、退出语义修正、归档余量 |
| `tools/compare_runs.py` | `1451423faa8f57f8` | 5,387 | 无 |
| `tests/test_replay_trajectories.py` | `c36945e745e8a67b` | 23,517 | P01–P08；`kind` 分类（regression） |
| `tests/test_unified_recovery.py` | `2c9f6a3a7548a8dc` | 32,470 | R01–R24；R19/R21/R22/R23/R24 标为 `known_defect` |
| `tests/test_unified_offline.py` | `f1c62120de6cbccd` | 9,220 | U01–U07；`kind=contract` |

> 冻结策略长程运行（`final_b137_b3_v9`、`final_b75_v9`）分别绑定到其运行时刻的
> `code_snapshot.tar.gz`；`final_b75_v9` 使用上一版 runner（`5672618a79901db1`），
> 之后仅新增证据层逻辑，不改变动作计算（见 §4 `config_digest`）。

## 3. 历史依赖（只读，不修改）

| 依赖 | 位置 | 用途 |
|---|---|---|
| `reference_path.py` | `diagnostics/brain_first_bifurcation_navigation/candidate_env/` | `Polyline`/`BranchSet`/`PathTracker`（路径与分支中心线） |
| `research_config.py` | 同上 | 冻结物理/器件/场景构建与实现指纹 |
| `vessel_safety_v4.py` | 同上 | 安全层 `VesselSafetyV4`（Sphere/Line + 胶囊细化） |
| `eve_bench.device_profile` | `repositories/stEVE_bench/` | 器件剖面（`simplified_research_v1`）与物理剖面（`simplified_sphere_line_v1`） |
| `stEVE` / `stEVE_bench` / `SOFA_v23.06.00_Linux` + `BeamAdapter` | `repositories/`、`sofa/` | 仿真后端（BeamAdapter 梁模型、LCP 求解器） |
| `config/device_profile.json` | 工程根 | 器件几何/材料参数 |
| 任务 JSON（`task_branch_*.json`） | `diagnostics/unified_long_range_navigation_v1/tasks/` | 路径、分叉、预算、到达判据（运行目录内复制为 `task_used.json`）；本轮新增 `task_branch_116.json`（同一冻结生成器） |
| 参考路径/分支 npz | `data/ica_paths/brain/` | 路径点（运行内校验 SHA256、长度、起终点） |

## 4. 冻结指纹

| 项 | 值 |
|---|---|
| `physical_config_hash` | `f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e` |
| 碰撞网格 SHA256（前 16） | `14de5d49…`（181,848 面） |
| 安全容差 / 采样步长 | −0.020 mm / 0.02 mm |
| 物理周期 | 44 子步 × 0.003 s = 0.132 s |
| 执行器 / 导管露出 | `both` / 2.5 mm |
| 行为配置摘要 `config_digest` | `ee4a3e1b0f1a6896…`（排除路径派生项与分岔数量后，v9 / b75 / b116 / b22 四者一致，由 `verify_run.py` 计算） |

## 4.1 统一控制器长程运行状态（2026-12-10）

| 运行 | 任务 | 步数 | 状态 | 认证 |
|---|---|---|---|---|
| final_b137_b3_v9 | A_branch_137 | 423 | PASS | 17/17 |
| final_b75_v9 | C_branch_75 | 444 | PASS | 17/17（J1/J3 traversed） |
| final_b116_v9 | D_branch_116 | 334 | FAIL | 15/17（J2 进入竞争支 b153） |
| final_b22_v9 | branch_22 | 406 | FAIL | 15/17（J3 进入竞争支 b41） |
| final_b131_v8 | REG_branch_131 | 369 | FAIL | 15/17（J3 shallow） |
| final_b49_v8 | branch_49 | 261 | FAIL | 15/17（J1 competitor_only） |

## 4.2 最终冻结版本

- **物理与控制行为冻结于提交 `998b1ae`**：物理指纹 `f86a9af3…`、控制器链 6 文件、
  `both/2.5`、v9 控制行为全部未变；
- 2026-12-10 仅离线修改**证据层**（`entry_eval.py`、`verify_run.py` V08/V15、
  `analyze_run.py` 的 `failure_layer`、测试与文档），不参与动作计算；
- 六条代表运行的重认证结果见 §4.1 与 `ANALYSIS_BRANCH_CONTRASTS.md` §1。

## 5. 源码可检出性

- 本轮修改前工作区对应提交：`f27bf00236f88535dbf8cc56e43a7b1f025dcf81`；
- v9、b131_v8、b49_v8 归档的 6 个控制器文件 SHA256 与该提交逐文件一致
  （`verify_run.py` V11 通过历史 blob 检索自动绑定，见各运行
  `verification_strict.json` 的 `evidence.source_commit_binding`）；
- 本轮修改后的源码不依赖 git 提交：正式运行在输出目录写入
  `code_snapshot.tar.gz`（9 个文件，mtime/uid/gid 归零，SHA256 记录在 `versions.json`）。
