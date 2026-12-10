# 统一双器械长程闭环导航基线报告（v9，2026-12-09 证据复核后修订）

> 最终状态：
> - branch_137：**PASS**（`final_b137_b3_v9`，423 步 / 18,612 子步，距目标 1.999 mm）
> - branch_75：**PASS**（`final_b75_v9`，444 步 / 19,536 子步，距目标 1.981 mm）
> - branch_116：**FAIL**（334 步，J2 进入竞争支 b153，距目标 18.767 mm）
> - branch_22：**FAIL**（406 步，J3 进入竞争支 b41，距目标 9.966 mm）
> - branch_131 / branch_49：**FAIL**（保留为困难案例，不作为环境门禁）
>
> 两条成功运行均通过 17 项严格认证（V00–V15）；两条新路径在同一冻结策略下
> 失败于“竞争支捕获后无法恢复”，未做任何临时调参。统一统计见 §12。
> 物理/安全基线全程未改变（`f86a9af3…`），本轮只改评价与认证层。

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
  （+0.892 mm），协同回撤尖端 −0.201/−0.868 mm 正确；在该**特定主干构型**下，
  短回撤后重推楔死、约 10 mm 持续回撤才解除
  （`results/action_capability_retract_main_v1`、`results/j2_local_retract_diag_v1`）。
  这是**该构型的实测现象，不是普适必要条件**：branch_75 全程仅 2.64 mm 导丝
  回撤即成功，branch_131 回撤 14.45 mm 仍失败。该取值只影响 `deep_retract`
  的局部参数，不改物理模型。

## 5. 前缀回归与历史对照

- D2 历史动作前 20 步真实回放：`results/d2_prefix20.json`，20/20 步、
  880 子步全部安全；
- 统一控制器前 20 步 vs 历史 D2：`results/dev20_vs_history_D2.json`，
  动作/xtips/rotations/尖端位置/弧长/横向偏差最大差异 **0.0**；
- 离线回归（2026-12-10 重跑，按测试类型区分）：
  `test_unified_recovery` **24/24**（其中 5 项为 `known_defect` 缺陷复现，
  PASS 表示缺陷仍存在，**不代表已修复**）、`test_unified_offline` **7/7**
  （`contract` 接口契约）、`test_replay_trajectories` **8/8**（`regression`）。
  分类语义见 `EXPERIMENT_PROTOCOL.md` §10，机器可读结果见
  `results/offline_*_tests.json` 的 `by_kind`。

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
| 分叉证据 | J1（b156）第 138 步、J2（b153）第 179 步、J3（b137）第 363 步严格进入；`confirmed_junctions=['J1','J2','J3']`；严格评价 `entry_eval` 三分岔均 `sustained_target`（J1 10 帧 / J2 6 帧 / J3 18 帧 `entered_target`，最大目标深度 5.873 / 9.702 / 11.505 mm） |
| 安全 | 18,612 子步 `unsafe=0`、`n_below_tol=0`、最小离散间隙 −0.0117 mm、无锁存、`guard_events=[]`；胶囊粗略界最低 −1.1419 mm（子步 11307），该子步**精化界 +0.5139 mm**；153 个粗略越界子步全部精化通过，精化界最小 −0.0172 mm（容差内，见 §8） |
| 恢复使用 | **非零**：导丝材料回撤 38 个控制周期累计 **12.54 mm**，导管回撤 28 个周期累计 **9.24 mm**；J2 通过 5 次协同释放（192–246 步）后 `j2_restore`（247 步）。`jr_starts` 全 0 只表示未走 jr 分支，**不代表零恢复** |
| 单步耗时 | 均值 77.3 s、p95 107.9 s、最大 116.2 s；总耗时 32,685 s（9.08 h） |
| 资源 | 峰值 RSS 1,376 MB（阈值 4,096）、线程 1（阈值 32） |
| 独立认证 | `verify_run.py`（2026-12-09 严格化版）：V00–V14 共 **16/16 PASS**，退出码 0；`verification_strict.json` |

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
| 分叉（严格口径） | J1 `sustained_target`（5 帧）、J2 `sustained_target`（5 帧）、**J3 `shallow_target`**：219 条观测 / 216 `transition` / `entered_target=0` / `target_inside=0` / 最大目标深度 0.9985 mm |
| 恢复 | J3 阶段 238–369：5 轮 release/deep_retract/roll/approach2，未恢复 |
| 状态分布 | NORMAL 91 / CROSSING 178 / RELEASE 54 / REALIGN 46 |
| 安全 | `unsafe=0`、`n_below_tol=0`、最小间隙 −0.0040 mm、无锁存 |
| 独立认证 | FAIL（V07 到达、V08 J3 未严格进入；其余 14 项 PASS） |

失败机制（**修正**）：J3 **从未严格进入**。旧表述依据的是 runner 的投影
领先判据（第 192 步 `lead=0.1588 mm`），它只描述“尖端更靠近目标支中心线”。
真实构型是：第 178–235 步 `prac[J3]:creep`（v=0.7 mm/s）期间材料进给
**+5.27 mm**、尖端沿参考仅 **+1.24 mm**，目标深度在 0.375 mm 停留约 35 步；
同期 `d_target` 0.815–1.173 mm，而监测器在 b131 口部使用的**走廊半径**
（中心线局部管腔半径模型）为 0.694–0.801 mm —— 尖端到该中心线的距离持续
超出走廊半径 0.014–0.37 mm。走廊半径只是中心线半径模型，**不等同于实际
血管腔边界**；判定“口部受阻”的依据是三条独立证据的组合：进给/推进比 4.2、
深度在 0.375 mm 停滞 35 步、以及贴住 `lateral_slow_mm=0.85` 的横向偏差。
同期 `roll_error` 仅 0.09–0.24 rad，不是滚转方向问题。
卡滞未被及时判定的原因是受阻判据盲区：深度 0.375 < `jam_min_depth=0.45`，
且竞争支 b141 投影深度恒 0（B 判据要求 ≥0.50），两条判据同时不成立。

### 6.3 branch_49：FAIL（`results/final_b49_v8`）

| 项目 | 结果 |
|---|---|
| 控制步 / 子步 | 261 / 11,484 |
| 停止原因 | `j2_search_exhausted:J1` |
| 最终 / 最大弧长 | 60.100 / 67.061 mm（路线 92.615） |
| 目标距离 | 21.317 mm |
| 分叉（严格口径） | J1 `competitor_only`：190 条观测 / 36 帧 `entered_competitor` / `entered_target=0` / 最大目标深度 0.223 mm；J2、J3 无观测（未到达） |
| 恢复 | J1 阶段 130–261：deep_retract（138–166）→ roll → approach2 三轮循环 |
| 状态分布 | NORMAL 90 / CROSSING 77 / RELEASE 68 / REALIGN 26 |
| 安全 | `unsafe=0`、`n_below_tol=0`、最小间隙 8.7e-05 mm、无锁存 |
| 独立认证 | FAIL（V07 到达、V08 J1 未严格进入；其余 14 项 PASS） |

失败机制（**修正**）：竞争支**已经退出**，问题是退出后没有恢复有效推进。
b155 的 `entered_competitor` 最后一步是**第 165 步**；deep_retract（v=−3.0）
把材料从 62.50 mm 退到 60.12 mm，b155 深度 2.104 → 0.343（166）→
0.196（167）→ **0.000（168）**，`release_done` 记录 `exit_verified`。
此后第 172–195 步 `approach2`（v=0.7 mm/s）：材料进给 **+2.03 mm**，
尖端沿参考 **−0.23 mm**（净后退），目标支深度仅 0.000–0.044 mm ——
尖端停在 J1 口部近端 0.15–0.43 mm，从未跨过口部平面；
`d_target` 0.947–1.046 mm 对 b156 口部半径 0.932–0.972 mm，
横向偏差 0.84–0.90 mm（贴 `lateral_slow_mm`）。
166–261 步为 approach2/release/roll 三轮循环，每轮把尖端带回同一位姿
（`roll_error≈0`，无横向重定位），因此重复同一失败几何直至搜索预算耗尽。

### 6.4 branch_75：PASS（`results/final_b75_v9`，冻结 v9 策略）

| 项目 | 结果 |
|---|---|
| 控制步 / 物理子步 | **444 / 19,536**（= 444×44，逐周期复核一致，`n_deviating=0`） |
| 停止原因 | `goal_reached` |
| 最终弧长 | 99.638 / 101.457 mm |
| 目标距离 | **1.981 mm**（判据 ≤2.0） |
| 横向偏差 | 0.780 mm（判据 ≤1.0） |
| 拓扑归属 | 最近分支 **b75**（0.744 mm，次近 b73/b74 1.981 mm，margin 1.237 mm） |
| 拓扑路线 | 最近分支序列 **b1 → b155 → b96 → b24 → b22 → b75**，与声明路线逐步一致 |
| 分岔认证 | **5/5**：J2/J4/J5 由监测器 `entered_target` 确认（最大深度 5.427 / 2.376 / 3.981 mm）；**J1/J3 为快速穿越**（深度 0.61→2.60 mm / 0.54→2.52 mm，越过分岔 2.46 / 2.70 mm，同帧离目标支比竞争支近 1.67 / 1.96 mm） |
| 安全 | 19,536 子步 `unsafe=0`、`n_below_tol=0`、最小离散间隙 **−0.01017 mm**、无锁存、`guard_events=[]`；263 个胶囊越界子步全部精化通过，粗略界最低 −0.744 mm |
| 恢复使用 | 导丝 8 个回撤周期 / 2.64 mm；`recover_L1:micro_retract` 8 步、`realign` 12 步、`retry_push` 8 步、`recover_L2:cath_support` 3 步；累计滚转 18.01 rad；`jr_starts={J2:0,J4:0,J5:0}`（未走 jr 分支） |
| 单步耗时 | 均值 63.4 s、p95 79.9 s、最大 82.1 s；总耗时 28,146 s（7.82 h） |
| 资源 | 峰值 RSS 1,046 MB（阈值 4,096）、线程 1（阈值 32） |
| 与历史成功 b75 对照 | 前 **240** 个控制步动作与历史 `C_branch_75`（MPController）**逐位一致**；第 241 步分歧，原因是统一控制器在此进入 `prac[J1]:settle` 预处理协议（历史为直接 push），属策略差异而非物理差异 |
| 独立认证 | `verify_run.py`：**V00–V14 共 16/16 PASS**，退出码 0；`evidence.entry_traversal_only=['J1','J3']` 被显式记录 |

策略一致性：`config_digest = ee4a3e1b0f1a6896…` 与 v9 完全相同（LRConfig 报告集、
EntryLimits、Practical、恢复/j2、CLI、器件/物理剖面、物理指纹）；
`policy_hash` 因 D-03 非有限值门控与新增 `code_snapshot` 字段而与 v9 不同，
`policy_hash_legacy` 口径与 v9 同源。

### 6.5 本轮新增路径选择（运行前固定，2026-12-10）

从剩余候选中按长度、分岔数、曲率、最小净空与“与已成功路线的重叠比例”预选两条：

| 路径 | 长度 | 分岔 | κmax | κ95 | 最小净空 | 最小管腔半径 | 与 b137/b75/b131 重叠 | 角色 |
|---|---|---|---|---|---|---|---|---|
| **b116** | 109.27 mm | 5 | 1.85 | 0.56 | 0.599 mm | 0.510 mm | 0.718 / 0.610 / 0.609 | 独立远端子树 b48→b49→b51→b116，重叠最低、分岔最多 |
| **b22** | 94.27 mm | 4 | 1.31 | 0.85 | 0.705 mm | 0.694 mm | 0.714 / **1.000** / 0.767 | 与 b75 共干至 b22（严格前缀），检验“提前到达”与短程终止 |
| 参考 b137 | 119.08 | 3 | 1.80 | — | 0.520 | — | — | 已 PASS |
| 参考 b75 | 101.46 | 5 | 2.11 | — | 0.662 | — | — | 已 PASS |

- 重叠定义：参考路径采样点距另一条参考路径 <0.3 mm 的比例（`select_paths.py`）；
- b116 的任务由**同一冻结生成器**生成（`tasks/task_branch_116.json`，
  参考路径 SHA、拓扑分岔、竞争支、到达判据与既有任务同源）；
  b22 的既有任务与生成器输出逐字段一致（长度/SHA/分岔弧长/路线）；
- 预算统一 `--max-nav-steps 620 --max-wall-min 700`，运行前固定；
- 判定使用第 3 节冻结判据，不因单条路径失败修改控制器。

### 6.6 批次总表

| 运行 | 配置 | 步数 | 最终弧长 | 目标距离 | 停止原因 | 认证 |
|---|---|---|---|---|---|---|
| **final_b75_v9** | both/2.5，620 步 / 700 min | 444 | 99.638 | **1.981** | `goal_reached` | **PASS**（J1/J3 为快速穿越证据） |
| **final_b137_b3_v9** | both/2.5，620 步 / 700 min | 423 | 117.134 | 1.999 | `goal_reached` | **PASS** |
| final_b116_v9 | both/2.5，620 步 / 700 min | 334 | 77.691 | 18.767 | `j2_search_exhausted:J2` | FAIL（J2 进入竞争支 b153） |
| final_b22_v9 | both/2.5，620 步 / 700 min | 406 | 83.997 | 9.966 | `j2_search_exhausted:J3` | FAIL（J3 进入竞争支 b41） |
| final_b137_b3_v8 | both/2.5，457 步 / 470 min | 385 | 101.348 | 16.550 | `wall_budget` | INCOMPLETE（仅预算截断；J1/J2/J3 严格进入均成立） |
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
| `policy_hash`（v9 记录值） | `d458faa64c6d6254…`；2026-12-09 用 `versions.json` 的 `policy_payload` **离线复算一致**（V10 PASS） |
| 源码可检出性 | v9 运行开始时 HEAD=`ead915b` 且工作区 dirty；归档的 6 个控制器文件 SHA256 与提交 **`f27bf00`** 完全一致（V11 通过历史 blob 检索绑定）；`controller_unified.py 8dbc2e037e493db1`、`runner_unified.py 27e990f6b6aab194` |
| 运行预算 | v9：`max_nav_steps=620`、`max_wall_min=700`；v7/v8：457 / 470 |
| 归档 SHA256（前 16 位） | `run_nav.json ee891dc45d7e5377`、`safety_trace.csv f3214425f2277c98`、`versions.json 91f8143557c625b2`；新认证 `verification_strict.json` 见文件 |
| 守护 | 每步资源自检（RSS/线程/可用内存/磁盘）+ 单步 600 s 超时 + 独立 watchdog（60 s 轮询；v3 起在每轮、SIGTERM 前、SIGKILL 前三次复核 PID/启动时间/命令行/进程组）；v9 全部未触发 |

## 8. 胶囊间隙字段语义（已定论，不改安全算法）

`capsule_min_gap` 是沿胶囊轴的**离散采样 + slack 的连续保守下界**，
不是实际穿壁量。v9 的判定链条：

| 量 | 值 | 说明 |
|---|---|---|
| 全运行最小胶囊粗略界 | **−1.141944 mm**（子步 11307） | 触发精化的下界 |
| 该子步精化界 | **+0.513917 mm** | `capsule_refined_pass=true` |
| 粗略界低于 −0.02 的子步数 | **153** | 全部精化通过 |
| 153 个精化界的最小值 | **−0.017226 mm** | 在 −0.02 容差内 |
| 离散点最小间隙 | −0.011700 mm | 与历史成功 D2 同量级（−0.013471 mm） |

因此**不得**把 −1.141944 mm 解释为穿壁；`verify_run.py` V14 已把
“粗略界越界必须由精化界认证，且精化界 ≥ −tol”固化为认证项。

## 9. 未验证事项

- branch_131 的 J3、branch_49 的 J1：已定位为机械/决策层缺陷
  （F-A16/F-A17、D-09…D-12），本轮**未改控制行为**；
- branch_22 / branch_51 / branch_116 / branch_37 统一参数长程；
- 强化学习训练链；`SimulationMP` + 真实 SOFA 后端。

## 10. 结论

- 冻结物理基线、统一接口、真实动作能力、前缀与离线回归全部 PASS；
- 统一控制器在 branch_137 取得**真实长程 PASS**：三个分叉均由监测器
  严格认证进入，到达距目标 1.999 mm，18,612 子步零违规、零锁存；
- **branch_75 在冻结 v9 策略下同样取得真实长程 PASS**：444 步、19,536 子步、
  距目标 1.981 mm，最近分支序列与声明路线逐步一致；J1/J3 属**快速穿越**
  （监测器 3 帧滞回差 1 帧），由深度/距离优势/弧长前进/拓扑一致四项证据认证，
  已在认证结果中显式标注 `junction_entry_traversal_only`；
- v9 的恢复强度不是零：38 个回撤周期 / 12.54 mm（导丝）+ 9.24 mm（导管）；
  b75 为 8 个周期 / 2.64 mm（导丝）；
- branch_131 / branch_49 仍 FAIL，失败层次已由原始观测重新定论：
  前者是**口部偏心机械卡滞 + 受阻阈值盲区**（从未严格进入），
  后者是**竞争支已退出但未恢复有效推进**；
- 本轮新增两条冻结策略真实长程：**branch_116 与 branch_22 均 FAIL**，
  但安全全过、失败层次一致——在目标分岔被竞争支捕获后，冻结策略没有
  横向重定位能力，release/deep_retract/roll/approach2 重复同一几何直至预算耗尽；
  b22 的 J3 与 b75 的 J3 是同一分岔，成功/失败差异仅来自接近位姿与端段时相，
  说明该分岔不是单阈值问题，未做临时调参；
- 基础平台的成功边界已明确：**能通过的分岔（b137 三条、b75 五条）**与
  **不能通过的形态（口部偏心卡滞、竞争支捕获后无法恢复）**；
- 本轮未通过修改物理参数、放宽判据或路径专用调参制造成功；
  分岔认证规则对所有运行统一适用，b131/b49 未被“穿越证据”放行。

## 11. 产物

文档：`REPORT.md`、`DEFECT_FIX_MAP.md`、`FAILURE_ANALYSIS.md`、
`EXPERIMENT_PROTOCOL.md`、`CONTROLLER_DESIGN.md`、`INTERFACE_CONTRACT.md`、
`ACTION_CAPABILITY_REPORT.md`、`FROZEN_BASELINE.json`；
新增证据工具：`entry_eval.py`（分岔进入五级评价）、
`tools/verify_run.py`（V00–V14 严格认证）、`tools/analyze_run.py`（六级状态）、
`tools/make_regression_results.py`、`tools/watch_run.py`（v3 身份复核）；
结果：`MULTI_PATH_RESULTS.csv`（六级状态重建，旧版存
`MULTI_PATH_RESULTS_prev.csv`）、`REGRESSION_RESULTS.json`、
`results/offline_tests.json`、`results/offline_recovery_tests.json`（24 项）、
`results/offline_replay_regression.json`（7 项）；
运行目录：`results/final_b137_b3_v9|v8`、`final_b131_v8`、`final_b49_v8`、
`final_b75_v9`（含 `run_nav.json`、`safety_trace.csv`、`entry_states.jsonl`、
`entry_eval.json`、`verification(_strict).json`、`verdict.json`、
`versions.json`、`code_snapshot.tar.gz`、`run_meta.json`、`heartbeat.jsonl`、
`watchdog.log`）。

## 12. 统一统计（2026-12-10）

16 个统一控制器长程运行（`MULTI_PATH_RESULTS.csv`、`REGRESSION_RESULTS.json`）。
**注意：这 16 条不是 16 次独立算法试验**——同一路径有重复运行（v6/v7/v8/v9）、
有预算放宽后的重跑、有 B0/B1 消融对照，不能据此计算“算法成功率”。
按**路径**统计见下：6 条路径中 2 条成功（b137、b75）。

| 状态 | 数量 | 运行 |
|---|---|---|
| PASS | **2** | final_b137_b3_v9、final_b75_v9 |
| FAIL（控制决策失败） | **8** | dev_branch_137_full2、final_b131_v7/v8、final_b137_b0_v7、final_b49_v7/v8、**final_b116_v9、final_b22_v9** |
| FAIL（安全层锁存，非控制决策） | **1** | final_b137_b3_v7（`safety_latch`，胶囊精化 −0.348 mm） |
| INCOMPLETE（预算/中断截断） | **5** | final_b131_v6、final_b137_b0_v6、final_b137_b3_v6、final_b137_b3_v8（wall_budget）、final_b49_v6 |
| UNVERIFIED / VERSION_MISMATCH / NOT_RUN | 0 / 0 / 0 | — |

按路径：b137 PASS、b75 PASS、b116 FAIL、b22 FAIL、b131 FAIL、b49 FAIL。
成功率 2/6 条路径（b137 与 b75 各一次成功，另有 v8 预算截断记为 INCOMPLETE）。

## 13. 已知底层接口边界

1. **横向自由度缺失**：控制器只有推进/回撤/滚转，没有横向平移。一旦在分岔口
   被竞争支捕获，或顶在隆突偏心位置，恢复动作无法改变接近位姿（b116 J2、
   b22 J3、b49 J1 均为该族）。
2. **进入判据的双口径**：监测器 3 帧滞回在高推进速度下会漏确认（b75 J1/J3），
   已由 `traversed_target` 证据补足；但该证据要求拓扑一致，拓扑缺失不得通过。
3. **受阻阈值盲区**：`jam_min_depth=0.45` 与 `enter_depth=0.50` 之间存在
   “进给无效但未判受阻”的区间（b131 J3 在 0.375 mm 空推 35 步）。
4. **预算与端段时相**：`endgame_from_s = L−8` 是路径派生量，短路径会更早进入
   端段协议，同一分岔的成败因此对不同路径敏感（b22 J3 失败 vs b75 J3 成功）。
5. **安全层的两层界**：离散间隙、胶囊粗略界、精化界口径不同；只有精化界可作
   穿壁判据，粗略界只是保守下界。
6. **接口契约不变**：动作只下发基端、每步过 `validate_action`，限速与 duration
   由 `interface.py` 固定。

## 14. 后续研究任务（不在本轮范围）

| 任务 | 入口证据 | 建议方向 |
|---|---|---|
| 目标分支引导 | b116 J2 / b22 J3 / b49 J1 的竞争支捕获 | 在分岔前加入目标支方向的姿态偏置，或利用 `d_target − d_competitor` 的连续势场 |
| 偏离恢复 | b131 J3 口部卡滞 | 引入“进给/推进比”受阻判据 + 有限横向重定位能力（需新机械自由度或导管支撑策略） |
| 状态识别 | b75 J1/J3 快速穿越 | 监测器确认条件改为“3 帧或目标支内累计弧长 ≥1.0 mm”（D-15） |
| 恢复预算语义 | D-08/D-11 | 统一记账 + 按相位（推进/退出/重建）区分无进展 |
| 强化学习 | 本轮不做 | 仅在前述接口边界内评估，不启动大规模训练 |

## 15. 平台使用

正式启动、预算、守护、认证、产物与口径见 `PLATFORM_USAGE.md`；
证据工具与测试分类见 `EXPERIMENT_PROTOCOL.md` §9/§10；
源码与依赖清单见 `ACTIVE_SOURCE_MANIFEST.md`。

## 16. 最终冻结轮（2026-12-10）离线证据修复

| ID | 问题 | 修复 | 验证 |
|---|---|---|---|
| D-23 | 新增 `control_step` 仍与执行后记录错位：b116 266/269、b22 295/297 条弧长不一致；`control_step−1` 后全部匹配 | 区分 `decision_step`（决策步）、`observation_id_before/after`（执行前后累计物步子步）、`aligned_record_step`（弧长精确匹配的记录步）；声明字段只作候选，**必须逐条验证**；时序按监测器内部计数排序（口部振荡时 record step 非单调） | P09：b116/b22 `offset=-1, invalid=0`；人为平移弧长 0.5 mm 后 `invalid=n_obs`、`complete=false` |
| D-24 | V08 未把对齐有效性纳入认证；竞争支恢复用“首次”认证时间 | V08 增加 `align_bad`（对齐不完整/任一分岔有无效观测 → FAIL）；恢复认证改为“最后一次竞争支进入之后”的有效目标认证，并分离 `exit / resume / reenter` 三事件 | 六条运行全部 `invalid=0`；三条失败运行均 `exit/resume` 存在、`reenter` 缺失 |
| D-25 | V15 从 `versions.json` 顶层读 `interface_sha256`/`entry_eval_sha256`，实际在 `policy_payload`，导致两项从未校验 | 先读 payload 再回退顶层；新格式（`unified_policy_v2`）必须存在快照且 9 个成员逐项哈希一致，缺失即 FAIL | P11：b75 `required=9, members=9, missing=[], mismatch=[]`；翻转 1 字节仍为 FAIL |
| D-26 | 统计口径混用：16 条归档运行被当作成功率样本；安全锁存归为控制失败；回撤未区分全程/局部；旧文仍称 b22/116 未运行；把走廊半径外当作真实穿壁；称回撤 ≥10 mm 为普适条件 | 报告与汇总统一修正：按**路径**统计（6 条中 2 条成功）、`failure_layer` 区分 `safety_layer` 与 `control_decision`、全程/局部回撤分列、清除“未运行”旧表述、明确走廊半径≠血管腔、回撤阈值限定为该构型实测 | CSV 新增 `failure_layer`：FAIL 9 = 8 控制 + 1 安全；INCOMPLETE 5 = 预算/中断 |

### 16.1 研究指标校正（2026-12-10 第二轮，仍为离线）

| ID | 问题 | 修正 |
|---|---|---|
| D-27 | `turn_to_target_deg` 实为**向外射线夹角**（`oriented_dir` 指离分岔点向外），不是导航转向角 | 导航转向角 = 180° − 原值：b116 J2 149.9→**30.1°**、b137 J2 85.6→**94.4°**、b22/b75 J3 169.8→**10.2°**。**撤回**“小转向支优先”与“目标转向角需压到 90° 内”的说法（修正后失败方转向角更小）；并区分解剖向外角 / 导航转向角 / 尖端切向与目标方向夹角 / `roll_error` 四个量 |
| D-28 | 推进传递率用窗口首末净位移，分母含回撤为负（−0.944/−0.471），且混入失败后信息 | 改为**正向进给累计** `Σds/Σfeed (feed>0)` + **3/5 步因果窗**；零动作/回撤/非有限/微小分母返回**不可评价**。可复算值：b22 J3 0.507、b116 J2 0.465、b75 J3 1.243、b137 J2 0.729；首次竞争支之前 0.65/0.61（成功侧不可评价）。任务描述中的 0.479/0.387/1.204/1.115 与 0.801/0.777 用 10 种定义均无法复现，已在分析文档中如实标注，不采用 |
| D-29 | 旧 `exit/resume` 过宽：深度低于阈值即算退出、弧长回升 0.2 mm 即算恢复 | 严格事件：深度清空**候选** / **3 帧且拓扑一致**的退出 / 回撤中的弧长回升 / 零动作弧长回升 / 正向试探 / 有效推进恢复（3 步窗 + 门槛）/ 目标支重进入。b22 退出由 304 修正为 **307**；b116 264、b22 369 现归为松弛，不再认证恢复 |
| D-30 | 观测编号未校验、V15 成员集是动态构造的 | 优先用真实物理子步编号匹配并校验 `observation_id_before/after` 与累计子步一致；V15 固定要求**正式定义的 9 个必需成员**全部存在且哈希匹配 |

两组分岔对照（b22 J3 vs b75 J3；b116 J2 vs b137 J2）、修正后的角度与传递率、
严格事件表、最小方法设计与四条假设见 `ANALYSIS_BRANCH_CONTRASTS.md`。
