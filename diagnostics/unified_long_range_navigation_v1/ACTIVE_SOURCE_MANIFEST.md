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
| `runner_unified.py` | `9e10c74a3c76edb9` | 104,819 | 新增：`policy_hash` v2、`policy_config`/`policy_hash_legacy`/`policy_config_hash`、`code_snapshot.tar.gz`、`entry_eval.json`、`strict_entry`/`entry_class`；`_entry_eval()` 传入分岔弧长与 records 以支持穿越证据 |
| `entry_eval.py` | `0fd9216af51bacd0` | 14,807 | 新增：分岔进入六级评价（sustained / traversed / competitor_only / shallow / transition / none） |
| `interface.py` | `798647e7861f612f` | 3,916 | 无 |
| `tools/verify_run.py` | `e46a732e815f8a2d` | 32,421 | 重写：V00–V14 严格认证（`policy_hash` 复算、源码 blob 绑定、心跳配对、胶囊精化界、穿越证据） |
| `tools/analyze_run.py` | `7660eb417509cb70` | 11,248 | 重写：六级状态（PASS/FAIL/INCOMPLETE/UNVERIFIED/NOT_RUN/VERSION_MISMATCH）、`--rebuild` |
| `tools/make_regression_results.py` | `2be07b6fdb174f6a` | 5,771 | 修正控制步计数与状态汇总 |
| `tools/watch_run.py` | `13805c8631102945` | 10,648 | v3：每轮 + 信号前二次身份复核、退出语义修正、归档余量 |
| `tools/compare_runs.py` | `1451423faa8f57f8` | 5,387 | 无 |
| `tests/test_replay_trajectories.py` | `cc836df94b442926` | 17,502 | 新增 P03 真实检查、P05/P06/P07/P08 |
| `tests/test_unified_recovery.py` | 见文件 | — | 新增 R19–R24（控制逻辑审查） |

> `branch_75` 正式运行（`results/final_b75_v9`）使用 `runner_unified.py` 的
> **上一版**（`5672618a79901db1`，`code_snapshot.tar.gz` 已逐字节保存）；
> 之后仅把分岔弧长与 records 传入 `_entry_eval()`，不改变任何动作计算。
> 运行期的 `entry_eval.json` 仍是监测器口径；权威结果是同目录
> `entry_eval_strict.json`（含穿越证据）。

## 3. 历史依赖（只读，不修改）

| 依赖 | 位置 | 用途 |
|---|---|---|
| `reference_path.py` | `diagnostics/brain_first_bifurcation_navigation/candidate_env/` | `Polyline`/`BranchSet`/`PathTracker`（路径与分支中心线） |
| `research_config.py` | 同上 | 冻结物理/器件/场景构建与实现指纹 |
| `vessel_safety_v4.py` | 同上 | 安全层 `VesselSafetyV4`（Sphere/Line + 胶囊细化） |
| `eve_bench.device_profile` | `repositories/stEVE_bench/` | 器件剖面（`simplified_research_v1`）与物理剖面（`simplified_sphere_line_v1`） |
| `stEVE` / `stEVE_bench` / `SOFA_v23.06.00_Linux` + `BeamAdapter` | `repositories/`、`sofa/` | 仿真后端（BeamAdapter 梁模型、LCP 求解器） |
| `config/device_profile.json` | 工程根 | 器件几何/材料参数 |
| 任务 JSON（`task_branch_*.json`） | `diagnostics/unified_long_range_navigation_v1/tasks/` | 路径、分叉、预算、到达判据（运行目录内复制为 `task_used.json`） |
| 参考路径/分支 npz | `data/ica_paths/brain/` | 路径点（运行内校验 SHA256、长度、起终点） |

## 4. 冻结指纹

| 项 | 值 |
|---|---|
| `physical_config_hash` | `f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e` |
| 碰撞网格 SHA256（前 16） | `14de5d49…`（181,848 面） |
| 安全容差 / 采样步长 | −0.020 mm / 0.02 mm |
| 物理周期 | 44 子步 × 0.003 s = 0.132 s |
| 执行器 / 导管露出 | `both` / 2.5 mm |
| 行为配置摘要 `config_digest` | `7d762f22f82e393b…`（v9 / b131_v8 / b49_v8 三者一致，由 `verify_run.py` 计算） |

## 5. 源码可检出性

- 本轮修改前工作区对应提交：`f27bf00236f88535dbf8cc56e43a7b1f025dcf81`；
- v9、b131_v8、b49_v8 归档的 6 个控制器文件 SHA256 与该提交逐文件一致
  （`verify_run.py` V11 通过历史 blob 检索自动绑定，见各运行
  `verification_strict.json` 的 `evidence.source_commit_binding`）；
- 本轮修改后的源码不依赖 git 提交：正式运行在输出目录写入
  `code_snapshot.tar.gz`（9 个文件，mtime/uid/gid 归零，SHA256 记录在 `versions.json`）。
