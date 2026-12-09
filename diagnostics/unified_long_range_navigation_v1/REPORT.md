# 统一双器械长程闭环导航基线报告（v9）

> 最终状态（2026-12-09）：branch_137 统一长程 **PASS**。
> `final_b137_b3_v9` 用 423 个控制步到达，距目标 1.999 mm，
> 独立认证 `verification.json` 14/14 全过（`verify_run.py` 退出码 0）。
> branch_131、branch_49 在 v8 批次仍 **FAIL**：前者 J3 进入后于第 301 步
> 离开目标支退回 b154；后者三个分叉均无持续进入，J1 反复重入竞争支 b155。
> 物理/安全基线全程未改变（`f86a9af3…`）。

## 1. 本轮目标与范围

- 同一控制器、同一参数体系下完成多路径真实长程导航；
- 物理基线保持 `simplified_research_v1 + wire_tip_b_v1 +
  simplified_sphere_line_v1 + VesselSafetyV4` 全部参数冻结；
- 不按 branch 使用不同参数，不放宽成功判据，不扩大参数搜索；
- 不启动强化学习，不改历史产物，不自动提交 git。

## 2. 冻结基线

见 `FROZEN_BASELINE.json`：

- `physical_config_hash = f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e`；
- 181848 面碰撞网格，SHA256 `14de5d49…`；
- 导丝 0.203 mm / R1.0 mm / 72°，导管 0.500 mm / R2.0 mm / 72°；
- dt=0.003 s、44 子步、0.132 s、contact 0.02 mm、alarm 0.5 mm、摩擦 0.1；
- 安全容差 −0.020 mm、采样步长 0.02 mm；
- 正式路径统一执行器 `actuator=both`、`cath_exposure_mm=2.5`；
  唯一的 `wire/3.0` 运行（`final_b137_b0_v7`）是 B0 控制变量对照，
  不参与正式路径判定。

## 3. 统一控制器与恢复状态机

- 控制器：`UnifiedController`（继承 `V3Controller`），所有分叉共用同一套
  几何触发穿越策略，`handover="jam"`，不使用绝对弧长接管；
- 状态标签：NORMAL / APPROACH / CROSSING / RELEASE / REALIGN（按模式标签
  显式映射，`j2_roll`/`j2_release` 不再被 "j2" 前缀吞掉）；
- 恢复层级：`release`（协同回撤）→ `deep_retract`（持续回撤）→ `roll` →
  `approach2`，每步校验竞争支出口是否清空；缺失观测不得认证退出；
- 控制器级累计预算 `_rec_cum`：回撤 45 mm / 滚转 32 rad / 恢复 260 步；
  连续 2 次无进展强制深回撤，≥4 次重试或 2 次深回撤 → `j2_no_progress:<name>`；
- 本轮 v8 修复项（`_competitors_clear`、`_competitor_captured`、
  `_deep_entry_ok`、`_after_release`、`_next_attempt`/`_account_progress`、
  分岔独立历史 `_hist_by`、`_unit` 导入等）逐条见 `DEFECT_FIX_MAP.md` D 节。

## 4. 真实动作能力（入口低约束段）

`results/action_capability_entry_v2/action_capability.json`：

- 20 控制步 / 880 物理子步，全部安全；
- 零动作、导丝推进/回撤、正反滚转、导管推进、双器械推进/回撤、
  卸载后重推全部 `response_ok`；
- 主干回撤能力（arc≈37.6 mm）：导丝单独回撤尖端切向位移方向错误
  （+0.892 mm），协同回撤尖端 −0.201/−0.868 mm 正确；短回撤后重推楔死，
  需要 ≥10 mm 持续回撤（`results/action_capability_retract_main_v1`、
  `results/j2_local_retract_diag_v1`）。该结论直接决定 `deep_retract`
  的最小回撤量，不改物理模型。

## 5. 前缀回归与历史对照

- D2 历史动作前 20 步真实回放：`results/d2_prefix20.json`，20/20 步、
  880 子步全部安全；
- 统一控制器前 20 步 vs 历史 D2：`results/dev20_vs_history_D2.json`，
  动作/xtips/rotations/尖端位置/弧长/横向偏差最大差异 **0.0**；
- 离线回归（2026-12-09 重跑）：`test_unified_recovery` 18/18、
  `test_replay_trajectories` 4/4（含 D2 404 步成功轨迹与 full2 332 步
  失败轨迹）、`test_unified_offline` 7/7。

## 6. 长程结果

### 6.1 branch_137：PASS（`results/final_b137_b3_v9`）

| 项目 | 结果 |
|---|---|
| 控制步 / 物理子步 | 423 / 18,612（= 423×44，逐周期复核一致） |
| 停止原因 | `goal_reached` |
| 最终弧长 | 117.134 / 119.084 mm |
| 目标距离 | **1.999 mm**（判据 ≤2.0） |
| 横向偏差 | 0.544 mm（判据 ≤1.0） |
| 拓扑归属 | 最近分支 **b137**（0.566 mm，`topology_evidence` 成立） |
| 分叉证据 | J1（b156）第 138 步、J2（b153）第 179 步、J3（b137）第 363 步持续进入；`confirmed_junctions=['J1','J2','J3']` |
| 安全 | 18,612 子步 `unsafe=0`、`n_below_tol=0`、最小间隙 −0.0117 mm、无锁存、`guard_events=[]` |
| 恢复使用 | `jr_starts` 全 0（未触发回撤恢复），J2 通过 5 次协同释放（192–246 步）后 `j2_restore`（247 步） |
| 单步耗时 | 均值 77.3 s、p95 107.9 s、最大 116.2 s；总耗时 32,685 s（9.08 h） |
| 资源 | 峰值 RSS 1,376 MB（阈值 4,096）、线程 1（阈值 32） |
| 独立认证 | `verify_run.py`：V00–V13 全 PASS，退出码 0 |

阶段时间线（`logs/final_b137_b3_v9.log`）：

| 阶段 | 步号 | 说明 |
|---|---|---|
| 直推 | 1–74 | 弧长 0→约 40 mm |
| L1 受阻恢复 | 75–91 | MicroRetract → hold → realign → retry_push |
| 直推 | 92–105 | 接近 J1 |
| J1 预处理 | 106–139 | settle/probe/measure → creep，第 138 步持续进入 b156 |
| 直推 | 140–142 | 接近 J2 |
| J2 预处理 | 143–187 | 第 179 步持续进入 b153 |
| J2 穿越 | 188–246 | hold → probe_push → 5 轮 release/approach2 → `j2_restore`（247） |
| 直推 | 248–271 | 接近 J3 |
| J3 预处理 | 272–361 | probe/align → creep（296–298 `pause_realign`）→ creep |
| J3 穿越 | 362–376 | approach → `j2_restore`（377），第 363 步持续进入 b137 |
| 终点段 | 378–423 | 直推至 `goal_reached`（弧长 117.134，距目标 1.999 mm） |

### 6.2 branch_131：FAIL（`results/final_b131_v8`）

| 项目 | 结果 |
|---|---|
| 控制步 / 子步 | 369 / 16,236 |
| 停止原因 | `j2_search_exhausted:J3` |
| 最终 / 最大弧长 | 77.372 / 78.948 mm（路线 99.704） |
| 目标距离 | 17.391 mm |
| 分叉 | J1（b155）128 步、J2（b154）141 步、J3（b131）194 步持续进入；**第 301 步离开目标支退回 b154** |
| 恢复 | J3 阶段 238–369：5 轮 release/deep_retract/roll/approach2，未恢复 |
| 状态分布 | NORMAL 91 / CROSSING 178 / RELEASE 54 / REALIGN 46 |
| 安全 | `unsafe=0`、`n_below_tol=0`、最小间隙 −0.0040 mm、无锁存 |
| 独立认证 | FAIL（V07 到达、V08 J3 未保持；其余 12 项 PASS） |

失败机制：J3 已真实进入（194 步），但在 261–288、298–320 的
`release → approach2` 与 341–344 的 `roll` 之后，尖端在 301 步退出目标支，
最近分支回到 b154，后续 `approach2` 出现“材料进、尖端退”，直到搜索预算耗尽。
说明 J3 的进入后保持（而非进入本身）是当前瓶颈。

### 6.3 branch_49：FAIL（`results/final_b49_v8`）

| 项目 | 结果 |
|---|---|
| 控制步 / 子步 | 261 / 11,484 |
| 停止原因 | `j2_search_exhausted:J1` |
| 最终 / 最大弧长 | 60.100 / 67.061 mm（路线 92.615） |
| 目标距离 | 21.317 mm |
| 分叉 | J1/J2/J3 **均无持续进入**（含 3 步领先 ≥0.15 mm 判据） |
| 恢复 | J1 阶段 130–261：release → deep_retract（138–166）→ roll → approach2 三轮循环 |
| 状态分布 | NORMAL 90 / CROSSING 77 / RELEASE 68 / REALIGN 26 |
| 安全 | `unsafe=0`、`n_below_tol=0`、最小间隙 8.7e-05 mm、无锁存 |
| 独立认证 | FAIL（V07 到达、V08 三个分叉全部未成立；其余 12 项 PASS） |

该运行的轨迹与 `final_b49_v7` **逐步完全一致**（同为 261 步、11,484 子步、
弧长 60.100 mm），说明 v8 的恢复改动没有改变 b49 的决策路径：它在 J1
分配的搜索预算内始终未能满足进入判据。

### 6.4 批次总表

| 运行 | 配置 | 步数 | 最终弧长 | 目标距离 | 停止原因 | 认证 |
|---|---|---|---|---|---|---|
| final_b137_b3_v9 | both/2.5，620 步 / 700 min | 423 | 117.134 | 1.999 | `goal_reached` | **PASS** |
| final_b137_b3_v8 | both/2.5，457 步 / 470 min | 385 | 101.348 | 16.550 | `wall_budget` | FAIL（仅预算截断，J1/J2/J3 均 PASS） |
| final_b137_b3_v7 | both/2.5，457 步 / 470 min | 219 | 86.559 | 26.071 | `safety_latch` | FAIL（胶囊细化 −0.348 mm，子步 9600） |
| final_b137_b0_v7 | wire/3.0（B0 对照） | 316 | 77.704 | 30.564 | `j2_search_exhausted:J2` | FAIL |
| final_b131_v8 | both/2.5 | 369 | 77.372 | 17.391 | `j2_search_exhausted:J3` | FAIL |
| final_b131_v7 | both/2.5 | 369 | 77.322 | 17.415 | `j2_search_exhausted:J3` | FAIL |
| final_b49_v8 | both/2.5 | 261 | 60.100 | 21.317 | `j2_search_exhausted:J1` | FAIL |
| final_b49_v7 | both/2.5 | 261 | 60.100 | 21.317 | `j2_search_exhausted:J1` | FAIL |

### 6.5 历史基线（不作为本轮统一实现 PASS）

| 运行 | 步数 | 最终弧长 | 目标距离 | 判定 |
|---|---|---|---|---|
| branch_137 D2 | 405 | 117.223 | 1.974 | PASS（历史，V3Controller） |
| branch_75 | 361 | 99.655 | 1.840 | PASS（历史，MPController） |
| branch_131 v5 | 259 | 97.840 | 1.997 | UNVERIFIED（缺 target/topology 字段） |

## 7. 运行规格与可追溯性

| 项 | 值 |
|---|---|
| 任务文件 SHA256 | `897e4f6e2c80a3b6…`（v9 与 v8 相同，任务文件未修改） |
| 物理指纹 | `f86a9af322f380c9…`（与冻结基线一致，V09 PASS） |
| `policy_hash` | `d458faa64c6d6254…`（源码+生效配置，V10 PASS） |
| 代码未改动 | `V11 changed_since_run=[]` |
| 运行预算 | v9：`max_nav_steps=620`、`max_wall_min=700`；v7/v8：457 / 470 |
| 归档 SHA256（前 16 位） | `run_nav.json ee891dc45d7e5377`、`safety_trace.csv f3214425f2277c98`、`verification.json 419068c9becff3c1`、`versions.json 91f8143557c625b2` |
| 源码 SHA256（前 16 位） | `controller_unified.py 8dbc2e037e493db1`、`runner_unified.py 27e990f6b6aab194` |
| 守护 | 每步资源自检（RSS/线程/可用内存/磁盘）+ 单步 600 s 超时 + 独立 watchdog（60 s 轮询，PID 三重校验）；本次全部未触发 |

## 8. 未验证事项

- branch_131 的 J3 进入后保持、branch_49 的 J1 进入：仍为控制层缺陷，未修复；
- branch_75 / branch_22 / branch_51 / branch_116 / branch_37 统一参数长程；
- 胶囊细化间隙为负（最小 −1.142 mm）但 `capsule_refined_pass` 全部通过，
  其判据语义需单独审计（v7 b137 的 `safety_latch` 即由此触发）；
- 强化学习训练链；`SimulationMP` + 真实 SOFA 后端。

## 9. 结论

- 冻结物理基线、统一接口、真实动作能力、前缀与离线回归全部 PASS；
- 统一控制器在 branch_137 取得**真实长程 PASS**：三个分叉全部持续进入，
  到达距目标 1.999 mm，18,612 子步零违规、零锁存、零恢复回撤；
- branch_131 / branch_49 仍 FAIL，失败层次在**分叉进入后的保持与出口清理**，
  不是物理/安全层；
- 本轮未通过修改物理参数、放宽判据或路径专用调参制造成功。

## 10. 产物

文档：`REPORT.md`、`DEFECT_FIX_MAP.md`、`FAILURE_ANALYSIS.md`、
`EXPERIMENT_PROTOCOL.md`、`CONTROLLER_DESIGN.md`、`INTERFACE_CONTRACT.md`、
`ACTION_CAPABILITY_REPORT.md`、`FROZEN_BASELINE.json`；
结果：`MULTI_PATH_RESULTS.csv`（v9 PASS 行已写入）、
`results/offline_*_tests.json`、`results/offline_replay_regression.json`；
运行目录：`results/final_b137_b3_v9|v8`、`final_b131_v8`、`final_b49_v8`
（含 `run_nav.json`、`safety_trace.csv`、`verification.json`、`verdict.json`、
`versions.json`、`run_meta.json`、`watchdog.log`）。
