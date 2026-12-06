# 最终验收与冻结决定（interface_final_freeze_v1）

审查基线：`a1c7695a4f6fd74dbcc9f098968368e506ff2268`（本轮开始前 HEAD = 远端 main）
本轮未修改任何物理参数、控制策略、TAL 阈值或成功判据；未启动强化学习训练；
未开展新的双器械协调控制研究；未覆盖历史运行目录。

## 0. 冻结结论

**PASS — 正式冻结当前底层物理模型（simplified_research_v1 +
wire_tip_b_v1 + simplified_sphere_line_v1 + VesselSafetyV4）。**

R01–R05 全部修复并通过离线/负向/真实短程回归；真实 10 步与历史记录逐位一致。
后续只有出现明确的、可复现的底层物理缺陷时才允许重新打开该模型。

| 验收层 | 结论 | 证据 |
|---|---|---|
| 离线与故障注入 | **PASS**：169 PASS / 0 FAIL / 3 NOT_RUN（均已覆盖） | `REGRESSION_RESULTS.json` |
| 真实物理短程回归 | **PASS**：10/10 步，440/440 子步安全 | `results/physical_prefix_current.json` |
| 证据隔离 | **PASS**：真实 `current_physical_run`；Mock 判 `MOCK_EVIDENCE` | `results/physical_prefix_validation_current.json` |
| 物理构型未变 | **PASS**：`physical_config_hash=f86a9af...`；快照逐项一致 | `PHYSICAL_FINGERPRINT.json` |
| 历史归档完整性 | **PASS**：17 文件 SHA256 匹配，原目录未改 | `ARTIFACT_INTEGRITY.json` |
| 长程 405 步 / 新协调 / RL / MP 真机 | **NOT_RUN / UNVERIFIED** | 见第 5 节 |

## 1. R01–R05 修复状态

| 编号 | 问题 | 状态 | 关键证据 |
|---|---|---|---|
| R01 | 物理输出路径/残留结果 | FIXED | 独立临时目录 + `--out`；`include_physics` 自动门禁；真实 gate rc=0 |
| R02 | Mock 与真实物理证据隔离 | FIXED | Mock → FAIL；错误 43 子步 → FAIL；残留哈希 → FAIL；真实 → CURRENT |
| R03 | 统一归档读取 | FIXED | 默认 run-dir 指向归档；17 文件 SHA256 匹配 |
| R04 | 物理指纹补全 | FIXED | 内径/密度/泊松比/LCP/资产/插入位姿；seed 独立；扩展哈希 |
| R05 | 证据与 .gitignore | FIXED | 两个审计目录的 logs/results 显式纳入版本库 |

修复前复现 9/9 成功：`logs/pre_fix_repro.log`
（F01–F05 使用 `e719e0a` 基线；R01/R02/R04/R05 使用 `a1c7695` 基线）。

## 2. 离线与负向测试

总入口：`diagnostics/device_interface_final_audit/tools/run_all_tests.py`

| 套件 | 结果 |
|---|---|
| f01_mp_properties | 8 PASS |
| f02_f03_research_entry | 11 PASS |
| f04_physical_prefix_strict | 15 PASS |
| f05_regression_entry | 9 PASS |
| p1_profiles_paths | 7 PASS |
| r04_physical_fingerprint | 6 PASS |
| device_interface | 18 PASS |
| engineering_consolidation | 28 PASS / 3 NOT_RUN（T15/T18/T19 均被指定套件 PASS 覆盖） |
| tal_v31 / v32 / v33 | 7 / 8 / 8 PASS |
| tal_v3_regression | 23 PASS |
| frozen_baseline | 20 PASS |
| not_run_coverage | 1 PASS |
| **合计** | **169 PASS / 0 FAIL / 3 NOT_RUN** |

新增负向测试（结构化结果在 `results/f04_physical_prefix_strict.json`）：

- Mock 结果冒充真实物理 → `failed / MOCK_EVIDENCE`；
- 某步 43 子步 → `all_steps_strict` / `substeps_expected_44` 失败；
- 旧结果残留/哈希不符 → `artifact_hash:run_nav.json` 失败；
- 上一轮 v1 结果 → `UNVERIFIED`，不冒充当前 PASS。

## 3. 真实 10 步物理回归

- 任务/动作：branch_137 D2 历史 `task_used.json` + `actions.csv` 前 10 步；
- 器械：B 型导丝 R1.0 mm/72°、导管 R2.0 mm/72°，长度 300 mm；
- seed=0，固定初始相位，VesselSafetyV4，原始 dt/LCP/摩擦/contact/alarm；
- 初始化：`initial_match=True`，`initial_safety.ok=True`；
- 完成：10/10 控制步，每步 44 个实际物理子步，共 **440** 子步；
- 安全：440/440 子步 `ok=True`，0 个低于 -0.020 mm 容差；
- 数值：尖端位置、插入深度、滚转、切向、弧长、横向偏差、安全间隙
  与历史记录最大差异均为 **0.0**；
- 异常：无安全锁存、无 `simulation_error`、无非有限数值；
- 耗时：物理 446.4 s（单步 43.15–44.45 s）；含离线套件总墙钟约 593 s，
  低于 30 min 预算；外部 `timeout 1800` 未触发；
- 结果：`status=ok`、`pass=11`、`fail=0`、`stop_reason=steps_completed`；
- 严格复核：`status=ok`、`freshness=CURRENT`、`substeps_expected=44`、
  `substeps_actual=[44]`、`failures=[]`。

## 4. 物理参数与资产未改变

- `physical_config_hash = f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e`
  （与上一轮完全一致，不含 seed/控制器/绝对路径）；
- `extended_fingerprint_sha256 = dff6f169...`（覆盖内径/密度/泊松比/LCP/
  资产/插入位姿，不含 seed/绝对路径）；
- `unchanged_vs_round1_snapshot = true`；
- 碰撞网格 181848 面，SHA256 `14de5d49...`；
- 分支几何、可视网格、资产清单 SHA256 记录在 `PHYSICAL_FINGERPRINT.json`；
- 固定参数：dt=0.003 s、44 子步、0.132 s、contact 0.02 mm、alarm 0.5 mm、
  摩擦 0.1、LCP tolerance 1e-4、angleCone 0.02、安全容差/采样 0.02 mm
  均未改；
- 三条成功基线 physics/tip/initial/device meta 完全一致。

## 5. 未验证事项（明确边界）

1. **405 步完整长程**：本轮按指令未运行；
2. **新的双器械协调控制**：未开展；
3. **强化学习训练链**：未启动、未验证；
4. **SimulationMP + 真实 SOFA worker**：F01 只验证进程/队列/属性语义；
5. **非阻塞问题 N01–N04**：只记录，不重构旧训练链（见 `RESIDUAL_DEFECTS.md`）。

上述未验证项不影响本轮“底层物理模型冻结”的范围：冻结对象是
`simplified_research_v1 + wire_tip_b_v1 + simplified_sphere_line_v1 +
VesselSafetyV4` 及其固定参数/资产。

## 6. 证据与提交状态

本目录：

- `RESIDUAL_DEFECTS.md`、`SOURCE_REVIEW.csv`、`FINAL_ACCEPTANCE.md`；
- `REGRESSION_RESULTS.json`、`PHYSICAL_FINGERPRINT.json`、
  `ARTIFACT_INTEGRITY.json`；
- `results/physical_prefix_current.json`（真实物理结果）与
  `physical_prefix_validation_current.json`（CURRENT 复核）；
- `results/f04_physical_prefix_strict.json`、`f05_regression_entry.json`、
  `r04_physical_fingerprint.json`（结构化负向/指纹结果）；
- `logs/`（`pre_fix_repro.log`、真实物理门禁控制台、各套件原始日志）。

历史归档仍在 `diagnostics/interface_residual_closure_v1/archive/`，
本目录通过 SHA256 引用，不复制 17 MB 归档。

Git：本轮修改与新增仅本地提交，**不自动 push 远端**；未删除、未覆盖服务器
原始运行目录；未修改仓库权限。
