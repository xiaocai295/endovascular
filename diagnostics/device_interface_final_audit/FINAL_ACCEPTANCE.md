# 最终验收报告

- 仓库：`/data1/wangtao/lerobot_training/endovascular`
- 起始/结束 HEAD：`b9bc1e303c2bce2a262d0a9af0e81c3f4c86a946`
  （上一轮收口提交，与远端 `main` 一致）
- 工作区：10 个修改文件 + `diagnostics/device_interface_final_audit/` 新增；
  另有一个**本轮之前已存在**的未跟踪文件
  `pace=cr-at-eol diff --check - env.py 是 CRLF 文件，需用该参数`
  （`more/less` 帮助文本被误重定向，非本轮产生，未删除）。
- 未提交、未推送；未启动 SAC/PPO；未修改原始实验产物。
- 状态码仅使用 PASS / FAIL / UNVERIFIED / NOT_RUN。

---

## 1. 最终验收总表

| 阶段 | 内容 | 结果 |
|---|---|---|
| Phase 0 | Git/历史产物/进程/资源审计 | PASS |
| Phase 1 | 器械配置矩阵、真实生效参数、依据分类 | PASS |
| Phase 2 | 接口缺陷复现与最小修复 | PASS（D01–D07 已修，D06 记录） |
| Phase 3 | 离线/调用链回归 | PASS（112 PASS / 0 FAIL / 3 内部 NOT_RUN） |
| Phase 4 | branch_137 D2 前 10 步真实 SOFA 回归 | PASS（11/11，逐项差 0.0） |
| Phase 5 | 交付物与 Git 状态 | PASS |

统一入口：`diagnostics/device_interface_final_audit/tools/run_all_tests.py`
最终退出码 **0**；`regression_results.json` 已记录。

```text
device_interface         offline  PASS=18  FAIL=0  NOT_RUN=0
engineering_consolidation offline PASS=28 FAIL=0  NOT_RUN=3（已由其他套件覆盖）
tal_v31                  offline  PASS=7   FAIL=0
tal_v32                  offline  PASS=8   FAIL=0
tal_v33                  offline  PASS=8   FAIL=0
tal_v3_regression        offline  PASS=23  FAIL=0
frozen_baseline          offline  PASS=20  FAIL=0
physical_prefix_D2       physical PASS=11  FAIL=0
```

---

## 2. 必须回答的问题

### Q1 历史脑血管实验是否一直使用同一构型？

**否。** 历史至少经历四代构型：

1. stEVE 初始 JShaped 默认（0.7/0.89 mm、R12.1、E17/80 MPa，主动脉通用）；
2. 脑血管分段直径模型（0.203/0.305、0.50/0.90、2/mm 碰撞、分段 E）；
3. 固定直径简化 A（0.203/0.203、0.50/0.50、10/mm、R2.0）；
4. 固定直径 + B 型（R1.0/72°）。

对 102 份 `run_nav.json` 统计：96 份 B、3 份 C（直头对照）、1 份 A
（probe）、2 份早期未记录 tip。**三条真实长程成功全部是 B 型**。

### Q2 当前正式脑血管实验是否使用统一的器械构型？

**是（代码级）。**
`runner_mp` 默认 B；`runner_v3` 继承 `runner_mp`；`runner_v5` 本轮把默认
从 A 修正为 B；`research_entry` 使用静态 variant `wire_tip_b_v1`。
训练链仍是旧 Point/Line Adapter，属于未迁移的独立链路，不冒充研究构型
（`cerebrovascular.py` 已 fail-fast）。

### Q3 当前真实生效的器械参数是什么？

见 `canonical_device_snapshot.json` / `DEVICE_MODEL_AUDIT.md` §1：

- 导丝：300 mm、0.203 mm 固定外径、实心、J-tip R1.0/72°、
  E=423600 kPa、密度 6.45e-6 kg/mm³、10/mm 碰撞、1.4/0.6 /mm 梁、
  40 mm/s + 3.14 rad/s。
- 导管：300 mm、0.50 mm 固定外径、实心、J-tip R2.0/72°、
  E=79400 kPa、密度 2.0e-6 kg/mm³、10/mm 碰撞、1.4/0.6 /mm 梁。
- 物理：Sphere+Line、contact 0.02、alarm 0.5、dt 0.003、
  LCP tol 1e-4 / maxIt 3000 / build_lcp False、friction 0.1。
- 动作：1/7.5 s 请求、44 子步、实际 0.132 s；控制器记账 0.132 s。

### Q4 每个关键参数的现实/文献/简化依据是什么？

| 参数 | 依据 |
|---|---|
| 0.203/0.305 mm、0.50/0.90 mm、内腔 0.33/0.381 mm | Mirage / Marathon 厂商标称 |
| E 423.6 / 83.7 MPa、79.4 MPa | Robertshaw 2025 的 Synchro 14（0.36 mm/43 MPa）与 Echelon 10（0.57 mm/47 MPa）按 E·d⁴ 等效换算；非实测 |
| 密度、泊松比 | 材料假设（NiTi 6450 kg/m³、聚合物 2000 kg/m³、ν=0.49） |
| J-tip R1.0/72°、R2.0/72° | 工程假设，非厂商几何 |
| 10/mm 碰撞、1.4/0.6 /mm 梁 | 数值离散要求/历史稳定值 |
| 40 mm/s、3.14 rad/s | stEVE 脑血管配置上限 |

### Q5 哪些历史实验与正式基线一致/不一致/缺证据？

- **一致**：96 个 `tip=B, device_profile=simplified_research_v1` 的运行，
  包括 branch_131/75/137 与 v2/v3 TAL 实验。
- **不一致**：`long_range_dual_nav_v2/probe_A`（A）；
  `practical_long_range_navigation_v1/runs/p3_straight_tip`（C，3 次）。
- **缺证据**：`long_range_dual_nav_v1`（tip 未记录）；分段直径模型时代的
  早期产物没有机器可读 `summary.meta.devices`，只能由源码快照确认。

### Q6 SOFA、安全层、控制器和 manifest 是否使用一致配置？

- 研究链：**是**。场景/Adapter/安全层/实际器械/动作步长均由同一显式配置
  解析；manifest 同时记录 `device_actual`、配置哈希、资产哈希、
  任务/路径哈希、控制器/动作哈希。
- 训练链：**否**（旧 Point/Line、旧观测），已明确隔离，未做假迁移。
- 安全半径：安全层直接使用 `WireRestShape` 的 `radius/_extremity`
  （0.1015/0.25 mm），与 SOFA 几何一致（T05）。

### Q7 哪些接口缺陷被确认、复现和修复？

见 `interface_defect_audit.md`：

- D01 `runner_v5` 默认 A → B（P1，已修）；
- D02 变体未知字段静默接受（P2，已修）；
- D03 路径 NaN/重复点未拒绝（P1，已修）；
- D04 `SimulationMP.close` 后静默空转/重开（P1，已修）；
- D05 `research_entry` 失败无 manifest、缺产物哈希（P1，已修）；
- D06 `straight_tip_length` 对 JShaped 不生效（P2，已记录，未改物理）；
- D07 测试总入口退出码（P2，已修）。

### Q8 哪些接口已经通过真实调用链验证？

branch_137 D2 前 10 步真实 SOFA 回归覆盖：

- 器械构建 → WireRestShape 实际参数 → Sphere/Line 映射；
- 安全层逐子步检查；
- 基端动作下发（导丝平移/旋转、导管平移）与 44 子步积分；
- 真实尖端/切向重建；
- 参考路径连续投影（双 tracker）；
- 初始状态与历史逐位一致。

**未经真实调用链验证**：MP worker 路径（本轮为单进程）、训练 BenchEnv
路径、控制器闭环动作（本轮为历史动作回放）、更长前缀与完整长程。

### Q9 修复后是否保持成功基线的物理行为？

**是（前缀级）。** 10/10 步：

| 比较项 | 最大差 | 容差 |
|---|---|---|
| `xtips`（插入深度） | 0.0 mm | 1e-6 |
| 器械旋转角 | 0.0 rad | 1e-12 |
| 导丝/导管尖端位置 | 0.0 mm | 1e-3 |
| 尖端切向 | 0.0 | 1e-3 |
| 参考路径弧长 | 0.0 mm | 1e-3 |
| 横向偏差 | 0.0 mm | 1e-3 |
| 相对伸出量（`xtip_w − xtip_c`） | 0.0 mm | 1e-6 |
| 最小实体间隙 | 0.0 mm | 1e-3 |

安全层 10/10 步 `ok=True`，无锁存。完整长程与控制闭环仍是 `UNVERIFIED`。

> 证据完整性说明：首轮 10 步物理运行已完成，`xtips`/尖端/安全间隙已逐位
> 一致；但首轮对比工具存在两个**工具级**缺陷——导丝/导管共用同一个
> `PathTracker`，以及把历史记录的单器械 `tip_pos_mm` 当成双器械列表比较。
> 修正为双 tracker + 按 `cath_tip_pos_mm` 逐器械比较后，完整重跑 10 步
> （445.3 s），得到上表 0.0 差异。首轮原始结果保留在
> `PHYSICAL_PREFIX_RESULT_run1_toolbug.json` 供审计；两次运行的物理量
> （xtips/尖端/间隙）本身一致。

### Q10 是否还有阻塞后续 TAL 研究的 P0 缺陷？

**没有未关闭的 P0 接口缺陷。** 仍存在的限制是已声明的模型简化
（固定直径、均匀刚度、实心梁、共享单梁、无内腔接触）和未验证路径
（MP/训练/长程），不是本轮引入的代码 P0。

### Q11 是否可以正式冻结物理环境及器械模型？

**可以，在明确范围内冻结：**

- 冻结：`simplified_research_v1` + `wire_tip_b_v1` +
  `simplified_sphere_line_v1` + `VesselSafetyV4`，以及上述全部物理/器械
  参数与资产 SHA256。
- 依据：三条成功基线参数一致；真实 10 步前缀逐位复现；离线 112 项通过。
- 不可声称：完整长程、MP、训练链、控制器闭环已等价验证。
- 使用纪律：任何新实验必须记录 `canonical_device_snapshot.json` 的
  `config_hash`；禁止在运行中 `apply_tip` 或 monkey patch 安全层。

---

## 3. 本轮 Git 变更摘要

```text
 M diagnostics/brain_first_bifurcation_navigation/candidate_env/reference_path.py
 M diagnostics/brain_first_bifurcation_navigation/candidate_env/research_config.py
 M diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py
 M diagnostics/long_range_dual_nav_v5/runner_v5.py
 M diagnostics/multi_path_long_range_validation_v1/runner_mp.py
 M repositories/stEVE/eve/intervention/simulation/simulationmp.py
 M repositories/stEVE_bench/eve_bench/device_profile.py
 M repositories/stEVE_bench/eve_bench/pathfinder.py
 M diagnostics/engineering_consolidation_v1/FROZEN_BASELINE_CHECK.json   （审计脚本刷新）
 M diagnostics/engineering_consolidation_v1/OFFLINE_TEST_RESULTS_consolidation.json（同上）
?? diagnostics/device_interface_final_audit/
```

`10 files changed, 386 insertions(+), 90 deletions(-)`（不含新增审计目录）。
无原始 run 产物、路径资产或 `code_snapshot` 被修改
（`artifact_consistency.json` 的 `historical_artifacts_untouched=PASS`）。

---

## 4. 资源与停止

- 物理阶段共执行 2 次 10 步前缀（首轮对比工具缺陷 + 修正后重跑），
  墙钟合计约 14.9 min，单进程单核，未并行多个 SOFA 实例；
  低于 30 min 预算，结束后无遗留 SOFA/worker 进程。
- 离线测试并发为串行子进程（套件内部无多进程扫描），未触发内存/磁盘阈值。
- 出现安全锁存即停止的逻辑已在工具中实现；本轮 10/10 步未触发。

## 5. 剩余限制与下一阶段

1. 完整 branch_137 / branch_131 长程复跑：`NOT_RUN`；
2. 控制器闭环（MPController/V3/TAL）真实行为：`NOT_RUN`；
3. MP 单 worker 故障注入的真实 SOFA 版本：`NOT_RUN`（仅离线 mock）；
4. 训练链迁移与 BenchEnv 等价：`NOT_RUN`；
5. 11–40 步前缀扩展：建议下一阶段先做 40 步，再决定是否全量。

本轮到此停止：不启动新的协调控制研究、不跑完整长程、不训练、不提交。
