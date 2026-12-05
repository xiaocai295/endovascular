# 下一阶段最小真实物理验证计划（只设计，本轮不执行）

前提：本轮只完成代码/配置/离线回归。以下每一步都必须在真实 SOFA 环境执行，
并把结果写入新的 `diagnostics/physical_acceptance_v1/`，不得覆盖历史 run。

## 0. 通用约束

- 固定配置：`simplified_research_v1` + `wire_tip_b_v1` +
  `simplified_sphere_line_v1` + `VesselSafetyV4`，tol 0.02、step 0.02；
- 同一 seed、同一初始化、同一动作序列；不允许拼接运行；
- 每步记录 resolved config、源码哈希、资产哈希、run manifest；
- 安全失败与到达同时出现时，按安全失败处理；
- 单进程预算：先做短前缀（≤40 步），通过后再放长；
- 不修改物理参数、不放宽判据、不使用虚拟尖端引导。

## 1. 正式研究入口冒烟（最小）

```bash
source activate.sh
python diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py \
  --build-scene --confirm-physics --steps 5 \
  --outdir diagnostics/physical_acceptance_v1/smoke
```

通过标准：

- `resolved_config.json` 中 device variant / physics / safety 与预期一致；
- 场景构建成功，初始安全检查 `ok=true`，`n_substeps=44`；
- 5 步零动作无 NaN/Inf、无安全锁存、无 worker 重启；
- `run_manifest.json` 的 git_head / source_hashes / config_hash 非空。

## 2. 新旧执行链配置等价（短前缀）

- A 组：历史 `runner_mp.py --no-entry-guard`（保留 monkey patch），同一任务
  （branch_131 或 branch_137）固定 seed，跑 20–40 步；
- B 组：新入口/新配置，同一任务/seed/动作序列；
- 比较：初始 `xtips`、初始 rotation、前 6 节点位置、每步 `xtips`、
  `tip_pos_mm`、安全层 `min_surface_gap`；
- 通过标准：动作前缀逐位一致；`xtips` 差 ≤1e-6 mm；初始 rotation 一致；
  安全层结论一致；
- 不通过时：冻结差异证据，不调整物理参数，先定位配置/构造差异。

## 3. 安全锁存与 MP 异常传播（真实）

- 在短前缀中人为触发一次真实安全失败（选择历史已记录的失败点，不修改容差）；
- 验证：`_safety_stopped=True` 后不再 animate；日志/CSV 保留失败子步；
- 人为 kill worker 一次，验证 `simulation_error`、属性 None、episode 中止、
  有效前缀保留；
- 通过标准：不出现"失败被登记为成功"、不出现陈旧观测继续推进。

## 4. 三条历史成功基线回归

按 branch_131 → branch_75 → branch_137 顺序，使用历史任务 JSON/路径/SHA：

| 基线 | 关键检查 |
|---|---|
| branch_131 | 目标支 131、终点距离、安全子步、到达步数 |
| branch_75 | 同上 |
| branch_137 | J1/J2/J3 通过、D2_goal step 404 口径、gd 1.974 mm |

通过标准：与历史记录同量级（到达与否一致、弧长差 ≤1 mm、步数差 ≤5）；
若不一致，先判定是 B01 预算修复、配置差异还是物理差异。

## 5. 固定多路径通行筛查（统一基础控制器）

- 路径集：`brain_wire_only_train`（16 条）或指定的固定子集；
- 控制器：`MPController` + `branch_entry`，同一配置，不启用 TAL v3.3 新守卫；
- 每条路径固定 seed、固定预算（≥405 步）；
- 记录：到达/安全失败/超时/分支错误/最大弧长；
- 通过标准：形成可复现的失败类型分布，不以单条成功代替整体。

## 6. 最小控制修正（仅针对共同失败类型）

- 只允许一个因素一次修改；
- 先在离线回放/历史轨迹上验证不改变已成功动作序列；
- 修改必须有对应的新离线测试；
- 不新增分叉专用恢复旁路，不引入虚拟引导。

## 7. 短程 SAC 试点（仅在 1–6 通过后）

- 任务：短程、单分叉、可达路径；
- 预算：显式 `--train-max-steps/--eval-max-steps`，不得沿用 200 默认；
- 网络/奖励/学习率/探索噪声不变；
- 通过标准：动作不塌缩、无 NaN/穿壁、弧长持续推进；
- 失败则回到基础控制器，不扩大训练规模。

## 8. 多分叉长程扩展

- 在短程稳定后逐步增加分叉数量；
- 每条成功轨迹必须来自同一初始化/同一 SOFA 场景/同一配置的连续运行；
- 不以拼接局部成功替代完整轨迹。

## 9. 交付物

```text
diagnostics/physical_acceptance_v1/
  REPORT.md
  runs/<case>/{run_nav.json, safety_trace.csv, run_manifest.json, actions.csv}
  CONFIG_EQUIVALENCE.md
  MP_FAILURE_INJECTION.md
  BASELINE_REGRESSION.md
  MULTIPATH_SCREENING.md
  SAC_PILOT.md
```

## 10. 停止条件

- 原始产物被修改；
- 冻结参数变化；
- 安全失败被登记为成功；
- 新入口加载旧 Point/Line；
- 离线测试意外启动真实物理；
- 资源异常或影响其他用户；
- 历史评价无法解释地变化。

出现任一项立即停止并保留现场，不以更多报告替代修复。
