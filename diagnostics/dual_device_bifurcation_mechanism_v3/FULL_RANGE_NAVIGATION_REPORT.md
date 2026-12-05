# FULL_RANGE_NAVIGATION_REPORT — branch_137 完整长程（任务 B）

> 状态：`IN_PROGRESS`（运行中）；结果段在 run 结束后填定。

## 1. 配置（与冻结基线一致）

| 项 | 值 |
|---|---|
| 任务 | `tasks/task_A_branch_137.json`（sha `897e4f6e…`） |
| 参考路径 | `brain_branch_137_smoothed`，119.084223 mm |
| 目标 | `[79.9097, 72.1461, 51.301]`，到达判据不变（半径 2.0 mm / arc_back 2.0 mm / 横向 ≤1.0 mm / 拓扑） |
| 分叉 | J1 66.823（→b156 / b155）、J2 78.528（→b153 / b48）、J3 97.862（→b137 / b85） |
| 物理 | 181 848 面、contact 0.02 / alarm 0.5、dt 0.003×44、LCP 1e-4/3000、VesselSafetyV4（−0.02 mm） |
| 控制器 | `tal-v3`（`tal_controller_v3.py`，SHA 见 `versions_v3.json`） |
| 预算 | 550 环境步 / 620 min |
| 启动 | `MAX_STEPS=550 MAX_WALL_MIN=620 ./launch_v3.sh B_full_b137_r2 tal tal_b137_full.json` |

## 2. 与历史基线的逐位一致性（关键证据）

`B_full_b137_r2` 与 `D2_goal`（历史真实到达）在冻结 S0 段的逐位比对：

（运行中；每 10 分钟检查一次，最终值见 `analysis/` 与本文件）

已确认：

- step 1 弧长 `0.288898`、goal `52.469`（与 A_phase/D2_goal 相同）；
- step 14 滚转标定 `roll_sign=+1`、`measured_rotation=-0.0130778`（与 A_phase 相同）；
- step 75–91 的受阻恢复：动作序列与 legacy `recover_L1` 逐项一致
  （4×retract / 1×hold / 6×realign / 4×push / 1×eval），轨迹 `max_dev=0.000000 mm`；
- 截至最后一次检查（step 111）`max_dev=0.000000 mm`。

## 3. TAL 恢复事件

| 事件 | 期望（离线复算） | 实际 |
|---|---|---|
| J1 误触发 | 无 | **无**（`J1=COMPLETED`，S0 正常通过） |
| J2 触发 | record step 173 / `direction_divergence` | **record 172（ctl 170）**，`state=JUNCTION_UNKNOWN`，`depth_target=0.524`，`d_target=1.280`，`d_comp=1.383` |
| S1_UNLOAD | 8 步 / 2.64 mm | **8 步 / 2.64 mm**（`release_budget_end`，回撤后 `state=TARGET`） |
| S2 | 量子 + 确认（或确认推进） | trial1：roll 1.32 rad → push 5 → eval（`insufficient_advance` 0.189）→ cpush 3+3 → 观察窗口出现 `JUNCTION_UNKNOWN`（d_T 0.777 > R 0.664+0.10，走廊外，保守拒绝）；trial2：再 roll 1.32 rad → push → **确认成功** |
| J2 严格确认 | record 183–192 | **record 210（ctl 208）**，`kind=local_recovery`，`depth=5.181`，链 `t_enter_target=179 ≤ 208` |
| J3 | 正常 S0 通过（离线复算无触发） | **未按离线预期**：真实进入竞争支 `b85`（record 313 / ctl 312，depth 0.780，d_c 0.310，R 0.428，inside=true）→ `s1_exit` |
| J3 退出 | — | **失败**：三段回撤 2.64/3.96/4.29 mm，b85 深度 0.780 → 2.876 → 4.653 → 4.864；两次 ±1.32 rad 滚转无效 → `competitor_exit_no_response` |
| 到达 | goal_reached | **否** |

### 3.1 J3 失败的独立性

J3 的 `b85` 进入是本 run **没有历史回放**的真实场景（与 A2 的 A_phase 回放来源独立），
但失效机理与 A2 **完全同型**：`expo≈3.54 mm > keep_expo 3.2 mm` ⇒ 回撤只作用于导丝，
行程被自由段折叠吸收，竞争支投影深度反向增加。因此这不是单次随机，而是
v3 退出机制的**系统性物理-控制耦合缺陷**（`FAILURE_ANALYSIS.md` F-10/F-12）。

## 4. 结果

| 项 | 值 |
|---|---|
| run_id | `B_full_b137_r2`（tal SHA `8b1458e2`） |
| stop_reason | `stopped`（`tal_failed:J3:competitor_exit_no_response`） |
| 环境步 / 子步 | **337 / 14 784**（预算 550 / 620 min 内） |
| 最终弧长 / 目标欧氏距离 | **98.132 mm / 18.711 mm**（最大弧长 98.378；参考路径全长 119.084） |
| J1 / J2 / J3 真实通过 | **COMPLETED / COMPLETED / RECOVERING（失败）** |
| 最低间隙 / <−0.02 子步 / 精化失败 | **−0.0114 mm / 0 / 0** |
| legacy_effective_total | **0**（全程统计） |
| TAL 事件链（局部恢复） | `{enter_comp:null, exit_comp:null, enter_target:179, confirmed:208}`，`ordered=true`，`kind=local_recovery` |
| 与冻结基线逐位一致性 | step 1–171 **`max_dev=0.000000 mm`**（含 75–91 的自有受阻替换） |
| 等级 | **PARTIALLY_VERIFIED**（长程 82.4%、J1/J2 通过、无旁路；J3 真实错误支退出失败） |
