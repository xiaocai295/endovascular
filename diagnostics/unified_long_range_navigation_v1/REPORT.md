# 统一双器械长程闭环导航基线报告

> 最终状态：branch_137 统一长程运行在 J2 失败（未到达）；本轮未取得
> 统一控制器的多路径长程 PASS。物理/安全基线未改变，失败证据完整保留。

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
- 场景统一由 `resolve_research_config()` + `build_research_scene()` 构建；
- 所有正式运行共享 `UNIFIED_CONTROLLER_DEFAULTS`，不读取历史
  `task["controller"]`。

## 3. 统一接口与控制器

- 任务/观测/动作/终止契约：`INTERFACE_CONTRACT.md`；
- 控制器：`UnifiedController`，所有分叉共享同一套几何触发穿越策略；
- 状态标签：NORMAL / APPROACH / CROSSING / RELEASE / REALIGN；
- `window_exit()` 明确拒绝 `JUNCTION_UNKNOWN` 作为退出证据；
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

### branch_137（统一控制器正式尝试）

运行：`results/dev_branch_137_full2/`

| 项目 | 结果 |
|---|---|
| 控制步 | 332 |
| 物理子步 | 14520 |
| 最终弧长 | 78.714 / 119.084 mm |
| 目标距离 | 28.055 mm |
| 停止原因 | `j2_search_exhausted:J2` |
| 到达 | **否（FAIL）** |
| 状态步数 | NORMAL 90 / APPROACH 2 / CROSSING 222 / RELEASE 16 / REALIGN 0 |
| 最小安全间隙 | −0.0040 mm（在 −0.020 容差内） |
| 低于容差子步 | 0 |
| 安全锁存 | 无 |
| 仿真错误 | 无 |
| 运行耗时 | 22296 s（约 6.2 h，单步均值 67.6 s） |

分叉证据：

- **J1（66.82 mm）：PASS**。第 132 步首次投影跨过，第 133 步起连续 3 步
  领先竞争支 ≥0.15 mm，目标支 b156 保持 57 步，最大弧长 78.587 mm。
- **J2（78.53 mm）：FAIL**。第 188 步首次投影跨过（最近仍为 b156），
  第 190 步离开目标支、最近变为竞争支 b48；随后进入
  `j2[J2:phase]` 的 roll/approach 搜索，横向偏差最大约 6.0 mm，
  未能重新持续进入目标支 b153，最终 `j2_search_exhausted:J2`。
- J3 未到达。

判定：物理/安全层面正常（0 个子步低于容差、无锁存、无仿真异常），
但控制器未完成 J2 进入，属于**控制策略失败**，不满足长程成功判据。
本轮不通过修改物理参数、放宽判据或路径专用调参制造成功。

### 其他路径

| 路径 | 长度 | 状态 | 说明 |
|---|---|---|---|
| branch_131 | 99.704 mm | NOT_RUN | 等待 branch_137 统一实现稳定后运行 |
| branch_75 | 101.457 mm | NOT_RUN | 同上 |
| branch_49 | 92.615 mm | NOT_RUN | 第二阶段 |
| branch_22 | 94.265 mm | NOT_RUN | 第二阶段 |

### 历史基线（不作为本轮统一实现 PASS）

| 运行 | 步数 | 最终弧长 | 目标距离 | 判定 |
|---|---|---|---|---|
| branch_137 D2 | 405 | 117.223 | 1.974 | PASS（历史，V3Controller） |
| branch_75 | 361 | 99.655 | 1.840 | PASS（历史，MPController） |
| branch_131 | 259 | 97.840 | 1.997 | UNVERIFIED（v5 记录缺 target/topology 字段） |

## 7. 未验证事项

- branch_131 / branch_75 统一参数长程；
- branch_49 / branch_22 新路径长程；
- branch_51 / branch_116 / branch_37；
- 统一控制器的 J2 进入策略修复与复现实验；
- 强化学习训练链；
- `SimulationMP` + 真实 SOFA 后端。

## 8. 结论

- 冻结物理基线、统一接口、真实动作能力、D2 前缀回归均 **PASS**；
- 统一控制器首条长程在 J2 **FAIL**，未取得多路径长程闭环成功；
- 失败层次定位在**控制器的分叉进入/重对齐策略**，不是物理/安全层；
- 全部失败证据已保留：`run_nav.json`、`actions.csv`、`safety_trace.csv`、
  `health.jsonl`、`versions.json`、`watchdog.log`、`verdict.json`；
- 本轮停止，不启动 branch_131/75 的正式运行，不进行无证据的路径专用调参。

## 9. 产物

`FROZEN_BASELINE.json`、`INTERFACE_CONTRACT.md`、
`ACTION_CAPABILITY_REPORT.md`、`EXPERIMENT_PROTOCOL.md`、
`CONTROLLER_DESIGN.md`、`FAILURE_ANALYSIS.md`、
`REGRESSION_RESULTS.json`、`MULTI_PATH_RESULTS.csv`、`REPORT.md`；
运行目录含 task/preflight/run_meta/versions/run_nav/actions/safety_trace。
