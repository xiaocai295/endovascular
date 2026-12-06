# 统一双器械长程闭环导航基线报告

> 状态：branch_137 统一长程运行进行中；本报告在运行结束后更新最终判定。

## 1. 本轮目标与范围

- 建立同一控制器、同一参数体系下的基础双器械闭环导航系统；
- 完成真实物理基础动作能力验收与 D2 前 20 步前缀回归；
- 优先完成 branch_137 首条统一长程到达证据；
- 物理基线保持 `simplified_research_v1 + wire_tip_b_v1 +
  simplified_sphere_line_v1 + VesselSafetyV4` 全部参数冻结；
- 不启动强化学习，不开展新的协调控制理论，不改历史产物。

## 2. 冻结基线

见 `FROZEN_BASELINE.json`：

- `physical_config_hash = f86a9af...`（与上一轮完全一致）；
- 181848 面碰撞网格，SHA256 `14de5d49...`；
- 导丝 0.203 mm / R1.0 mm / 72°，导管 0.500 mm / R2.0 mm / 72°；
- dt=0.003 s、44 子步、0.132 s、contact 0.02 mm、alarm 0.5 mm、摩擦 0.1；
- 安全容差 −0.020 mm、采样步长 0.02 mm；
- 场景统一由 `resolve_research_config()` + `build_research_scene()` 构建。

## 3. 统一接口与控制器

- 任务/观测/动作/终止契约：`INTERFACE_CONTRACT.md`；
- 控制器：`UnifiedController`，所有分叉共享同一套几何触发穿越策略；
- 参数：`UNIFIED_CONTROLLER_DEFAULTS`，不读取历史 `task["controller"]`；
- 状态标签：NORMAL / APPROACH / CROSSING / RELEASE / REALIGN；
- 历史控制器与入口全部保留，未覆盖。

## 4. 真实动作能力（入口低约束段）

`results/action_capability_entry_v2/action_capability.json`：

- 20 控制步 / 880 物理子步，全部安全；
- 零动作、导丝推进/回撤、正反滚转、导管推进、双器械推进/回撤、
  卸载后重推全部 `response_ok`；
- 最小安全间隙满足 −0.020 mm 判据；
- 已知边界：导管极小插入（0.009 mm）时尖端重建报错，未修改冻结模型
  （见 `ACTION_CAPABILITY_REPORT.md` / `FAILURE_ANALYSIS.md`）。

## 5. 前缀回归与历史对照

- D2 历史动作前 20 步真实回放：`results/d2_prefix20.json`
  - 20/20 步完成，20×44=880 子步，全部安全，`fail=0`；
  - `evidence_kind=current_physical_run`。
- 统一控制器前 20 步 vs 历史 D2：
  `results/dev20_vs_history_D2.json`
  - 动作、xtips、rotations、tip 位置、弧长、横向偏差最大差异均为 **0.0**；
- 说明统一入口在早期与历史 V3 行为逐位一致。

## 6. 长程结果

| 路径 | 长度 | 状态 | 证据 |
|---|---|---|---|
| branch_137 | 119.084 mm | 进行中（`dev_branch_137_full2`） | 结果目录 |
| branch_131 | 99.704 mm | NOT_RUN | 等待 137 冻结后运行 |
| branch_75 | 101.457 mm | NOT_RUN | 等待 137 冻结后运行 |
| branch_49 | 92.615 mm | NOT_RUN | 第二阶段 |
| branch_22 | 94.265 mm | NOT_RUN | 第二阶段 |

历史基线（不作为本轮统一实现 PASS）：

- branch_137 D2：405 步，arc 117.223，gd 1.974，PASS（历史）；
- branch_75：361 步，arc 99.655，gd 1.840，PASS（历史）；
- branch_131：259 步，arc 97.840，gd 1.997，UNVERIFIED（v5 到达记录缺
  target_branch/topology_evidence）。

## 7. 未验证事项

- branch_131/branch_75 统一定参数长程运行；
- branch_49/branch_22 新路径长程；
- 更远分支（51/116/37）；
- 强化学习训练链；
- `SimulationMP` + 真实 SOFA 后端。

## 8. 产物

`FROZEN_BASELINE.json`、`INTERFACE_CONTRACT.md`、
`ACTION_CAPABILITY_REPORT.md`、`EXPERIMENT_PROTOCOL.md`、
`CONTROLLER_DESIGN.md`、`FAILURE_ANALYSIS.md`、
`REGRESSION_RESULTS.json`、`MULTI_PATH_RESULTS.csv`、`REPORT.md`；
运行目录含 task/preflight/run_meta/versions/run_nav/actions/safety_trace。
