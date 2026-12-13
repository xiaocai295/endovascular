# V3.1 / E1b 收口报告（SOFA 双器械分岔恢复）

日期：2026-12-13
目录：`diagnostics/branch_recovery_research_v3_1`
性质：**最终最小方法收口**（不再新增机制）。V3 目录与产物未改动。

---

## 1. 本轮唯一改动（E1b）

V3 已把“前向权限”统一为

> 允许推进 = 安全 OK 且 观测完整 且 **未被竞争支真实捕获**
> 真实捕获 = 竞争支局部深度 ≥ 0.50 mm **且** dS < dT − 0.05 mm
> （仅投影深度越口、但几何上更远于目标支，不算捕获）

但该权限 V3 只用于 `approach2` 与 `m2r_push`；父状态机的 `push` 相位仍用旧的
`_competitors_clear`（竞争支深度 < 0.40 且连续 3 帧且拓扑通过）。b137 第 189 步
（目标深度 0.984、dT=0.911、b48 深度 0.475、dS=1.440）因此被误判“未退出”而强制回撤。

E1b 的改动（[research_controller.py](file:///data1/wangtao/lerobot_training/endovascular/diagnostics/branch_recovery_research_v3_1/research_controller.py#L966-L1008)）：

- 新增 `_v3_push_step`：复刻父类 `push` 的全部动作语义（left 递减、`push_v`、
  probe 提前结束、`_wrong_entry` 保护、`left<=0`→`eval`、预算预检），
  唯一区别是把 `comp_ok` 换成 `_forward_permission`；
- 在 `_j2_step` 中仅当 `phase == "push"`、非 E0 兼容、且干预项 `E1B` 启用时接管；
- **回撤/深回撤仍用严格退出判据**（深度 < 0.40、3 帧、拓扑最近分支非竞争支），
  未放宽任何退出认证，未改阈值、物理、安全、器件与冻结 v9 源码；
- 干预项键名为 `E1B`（启动脚本会对干预名 `upper()`，写成 `E1b` 会静默不命中，已修正并加了 T40 覆盖）。

## 2. 离线测试

`python tests/test_research_v3_offline.py` → **26/26 PASS**
（V3 原有 24 项 + T40/T40b）：

- T40：b137 第 189 步真实状态 → E1 进入 `release`，E1b 继续 `push`（v=1.0，left 3→2）；
- T40b 负向：同一 push 相位若竞争支真实捕获（深度 0.64、dS<dT）→ E1b 仍回撤
  （`release_reason=push_competitor_captured`），证明没有放宽捕获判据。

## 3. 真实实验设置

- 4 个独立进程（M2R / E1B），每进程 1 计算线程，独立目录、STOP、心跳、日志；
- 任务：`task_branch_{137,49,22,116}.json`；前缀：`b49_B_s140`、`b22_B_s280`、`b116_B_s208`；b137 无前缀；
- 批次启动前固定：`wall=720 min`，最大步数 450 / 300 / 441 / 369；
- 冻结指纹（四组一致）：v9 controller `8f77603a497d…`、v9 runner `2f6f17a16fd6…`、
  研究控制器 `a61ffcf7ee56…`；前缀 sha：b49 `36cca027ea28…`、b22 `11902ff67c8f…`、b116 `c27e8c7e288e…`；
- 策略哈希（含前缀）：b137 `cbdeab61e2d6`、b49_B `cfa9efcc16f6`、b22_B `d89262f5be66`、b116_B `bfb70cb45236`。

## 4. 结果总表（E1b vs 已归档 E1）

| 用例 | 是否 Goal | 停止原因 | 控制步/记录 | 最大弧长 | 最终弧长 | 最终目标距离 | E1 同项 |
|---|---|---|---|---|---|---|---|
| b137 | 否 | `m2r_search_exhausted:J2` | 281 / 286 | 80.019 | 76.661 | 31.267 | 313/316，79.891，76.460，31.473 |
| b49_B | 否 | `m2r_search_exhausted:J1` | — / 255 | 67.061 | 60.828 | 20.492 | 完全相同 |
| b22_B | 否 | `max_nav_steps` | — / 443 | 88.836 | 88.836 | **5.145** | 完全相同 |
| b116_B | 否 | `max_nav_steps` | — / 371 | 85.271 | 85.271 | 15.88 | 完全相同 |

**动作序列哈希**：b49_B / b22_B / b116_B 与 E1 **逐位一致**（E1b 在这三条路径上未改变任何动作）；
b137 不同（唯一受影响的运行）。

## 5. b137 因果链（唯一被 E1b 改变的运行）

| 步 | 事件 | 关键状态 |
|---|---|---|
| 188 | J2 接管（phase=hold） | 目标深度 1.028，dT 0.904，b48 深度 0.475 / dS 1.470，inside=False |
| 189–191 | **E1b 继续 push**（E1 在此刻 `push_not_clear` 回撤） | 深度 0.83→0.80，dT 0.94 |
| 192 | `trial_eval` = competitor（相对判据：dS 降 0.14、dT 升 0.04） | 深度 0.808，dS 1.330 |
| 192–197 | M2R 候选 1（0°）推进 3 步 → eval | 深度 0.842，`depth_below_enter`，reject |
| 197–198 | 候选 2 滚转 → `m2r_roll_blocked_not_clear: competitor_still_inside` | b48 深度 0.475（≥0.40），但 dS 1.35 ≫ dT 0.93、inside=False |
| 198 | 被迫 `release`（唯一一次） | 深度 0.818 |
| 198–281 | 回撤 + 后续候选（共 8 开始 / 7 评价 / 0 接受） | 目标深度无法再超过 ~1.0，dT 稳定在 ~0.9–2.4 |
| 281 | `m2r_search_exhausted:J2` | 最终目标距离 31.27 |

结论：E1b **确实消除了第 189 步的伪阻断**，但 b137 的失败不是该阻断造成的；
尖端在 J2 口部长期偏心（dT≈0.9 mm、`target_inside=False`、深度无法稳定超过 1 mm），
8 个候选 0 接受，属“口部偏心贴壁、推进无法转化为目标支深度”的几何/机械失败。
剩余唯一同类严格门控是 `roll`（全批次仅出现 1 次，即第 198 步）。
经决策**不再新增机制**，不运行 E1c；该门控保留。

## 6. b49_B：旧“伪阻断”假设被推翻

前缀结束第 142 步，竞争支 b155：深度 **2.232 mm**、距中心线 **0.182 mm**、`inside=True`；
目标支 dT 2.208 mm → 状态 `entered_competitor`。
E1b 的 `push_forward_denied: competitor_captured` 与 E1 的 `push_not_clear`
指向同一物理事实：**这是真实的错误支进入**，不是深度阈值残留导致的假阻断。
两者后续动作逐位一致，7 候选全部评价、0 接受，停止于 J1。b49_B 不属于 E1b 可修复的缺陷类。

## 7. b22_B / b116_B：零回归

| 用例 | E1b 关键事件 | 与 E1 对比 |
|---|---|---|
| b22_B | 282 `push_competitor_captured`（E1 标记为 `push_not_clear`，同一物理状态）；340 `approach2_wrong_entry`；**409 目标支进入确认 3 帧，深度 2.192** | 动作序列逐位一致；重进入观测 392，392→412 弧长 **+1.843 mm**，409→429 **+2.341 mm**；最终距离 5.145（E1 5.145） |
| b116_B | 210 `push_competitor_captured`；**296 进入确认 3 帧，深度 2.172**；296→316 弧长 **+1.193 mm**；369 步目标距离 15.88 | 动作序列逐位一致 |

## 8. 候选统计（`summary/candidates_v3_1_e1b.json`）

| 运行 | 计划 | 开始 | 评价 | 接受 | 拒绝 | 仅运输 | 中断 | 裁剪 | 未执行 | 开始未评价 |
|---|---|---|---|---|---|---|---|---|---|---|
| b137 | 7 | 8 | 7 | 0 | 7 | 0 | 1 | 0 | 0 | 1 |
| b49_B | 7 | 7 | 7 | 0 | 7 | 3 | 0 | 0 | 0 | 0 |
| b22_B | 7 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 6 | 0 |
| b116_B | 7 | 1 | 1 | 1 | 0 | 0 | 0 | 0 | 6 | 0 |

支撑调整（M3）：四组均未触发（support_begin=0），不需要集成支撑策略。

## 9. 安全、资源与一致性

- 安全：四组 `safety_stopped=False`；子步安全检查 12452 / 11088 / 19404 / 16236 条，**异常 0 条**；无非有限值记录；
- 一致性（`check_consistency.py`）：四组 `pass=true`，`n_material_mismatch / n_rotation_mismatch / n_direction_mismatch / n_missing_fields / n_fingerprint_mismatch / n_bad_substeps` 全部为 0；前缀接管步 141 / 281 / 209，接管误差检查无异常；
- 耗时：run_s = 18887 / 15969 / 29449 / 25110；单步 wall 均值 66.7 / 63.4 / 66.8 / 68.0 s，p95 80.2 / 75.7 / 75.6 / 79.4 s，与 V3 归档（66.1 / 65.8 s）一致；
- 主机：128 核，load1 ≈ 8.5，四进程各约 1 核 100%；资源采样 CSV 仅记录监控进程自身（工具只采 `v3_` 前缀目录），单进程实测 RSS 约 0.83–0.86 GB（运行期 `ps`）。

## 10. 最终最小方法（建议口径）

1. **动作权限统一**（采纳 E1b）：`approach / enter / approach2 / push` 只被
   “安全异常、观测不完整、真实捕获”阻断；真实捕获 = 深度 ≥ 0.50 且 dS < dT − 0.05。
2. **退出认证保持严格**（不改）：`release / deep_retract` 仍要求竞争支深度 < 0.40
   连续 3 帧且拓扑最近分支非竞争支；退出未认证不得进入推进/滚转后的“已退出”叙述。
3. **roll 门控不改**：全批次仅 b137 第 198 步触发 1 次；在“不新增机制”的决策下保留，
   并在论文中如实记为限制。
4. **不集成支撑（M3）**：四组真实运行均未触发，无证据支持其必要性。
5. **b137 的定性**：目标支口部偏心贴壁（dT≈0.9 mm、深度长期 ≤1 mm、8 候选 0 接受），
   属几何/机械层面的持续推进失败，不是状态机缺陷；E1b 已排除状态机侧的伪阻断。
6. 保留 V3 的 D31–D38 全部修复（滚转证据、几何判据、相位/预算、进入确认唯一计数、
   统一预算、支撑方向认证、fail-closed 优先级、认证工具口径）。

## 11. 产物索引

- 原始运行：`results/v31_e1b_{b137,b49_B,b22_B,b116_B}/`（run_nav、research_events、entry_states、safety_trace、timing、versions、manifest 等）
- 对比：`summary/e1b_vs_e1.json`；候选：`summary/candidates_v3_1_e1b.{json,csv}`；资源：`results/resource_samples_v3_1_e1b.csv`
- 离线测试：`results/offline_v3_1_tests.json`（26/26）
- 代码：`research_controller.py`（E1B / `_v3_push_step`）、`tests/test_research_v3_offline.py`（T40/T40b）、`launch/batch_v3_1_e1b.sh`
- 未推送 GitHub；V3 与历史 v1/v2 产物未覆盖。

## 12. 明确未做

- E1c（roll 相位改用真实捕获权限）：按决策不实施、不运行；
- 无前缀的完整长程大回归：本轮只做 4 组针对性验证（b22/b116 与 E1 逐位一致，已足以排除回归）；
- M3 支撑与任何新增协调算法：无证据支持，不引入。
