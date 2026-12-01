# 分叉归属缺陷确认与最小修正（含有限恢复预算）

本轮只做两件事：**确认 J1 失败的真相**、**修正分叉归属与无限恢复循环**。
物理、器械、安全层、原始路径资产、v5 成功基线、`controller_v4.py` 全部未改。

- 代码快照：`code_snapshot/`（含 SHA256SUMS 与 GIT_HEAD）
- 新增模块：`branch_entry.py`（连续投影 + 进入状态机 + 预算）、`controller_mp.py`（继承式修正）
- 离线诊断：`diagnose_j1.py` → `j1_diagnosis.json`
- 离线回归：`test_branch_entry.py` → `entry_guard_regression.json`；
  `test_controller_replay.py` → `controller_replay_regression.json`
- 正式验证：`runs/A2_branch_137_guard/`（`--no-entry-guard` 可复现 A/B 旧路径）

---

## 1. 停止 A/B 与数据归档

| 项 | A_branch_137 | B_branch_37 |
|---|---|---|
| PID | 3525204 | 3525215 |
| 停止方式 | SIGINT（用户要求） | SIGINT（用户要求） |
| 停止前已落盘 | `progress_at_stop.json/npz`、`safety_trace_at_stop.csv`、`health_at_stop.jsonl`、`run_meta.json`、`task_used.json`、`logs/*.log` | 同 |
| 最后记录步 / 最大弧长 | 407 / 67.424 mm | 407 / 67.359 mm |
| jr 周期数（首步） | 6（128, 211, 256, 318, 357, 391） | 7（128, 209, 246, 280, 312, 347, 381） |
| `jr_ok_settle` 次数 | 5 | 7 |
| 停止性质 | **人工停止，非安全失败、非 wall_budget、非到达** | 同 |
| 数据损失 | 检查点 DOF/碰撞点快照（内存中，`_finalize()` 未执行） | 同 |

归档脚本 `archive_partial_runs.py` 生成 `run_nav_partial.json`（`partial=true`）与
`MANUAL_STOP.json`，明确标注 `is_safety_failure=false / is_wall_budget=false / is_arrival=false`。

---

## 2. J1 机制的离线确认（结论：**真实进入竞争支 b155**，不是误判）

对 A/B 的 120–407 步，用三种口径比较（`j1_diagnosis.py`）：

| 口径 | A（b137） | B（b37） |
|---|---|---|
| 进入 b155 的最大局部深度 | **5.470 mm** | **5.470 mm** |
| 进入 b156 的最大局部深度 | 0.465 mm（仅过渡区） | 0.465 mm |
| 最近顶点 vs 连续投影 的平均差（b155 / b156） | 0.023 / 0.001 mm | 0.017 / 0.000 mm |
| 两种口径的分支判定翻转步数 | **0** | **0** |
| 首次确认竞争支 | step 129，depth(b156)=0.465 | step 129，depth(b156)=0.375 |

b155 全长 5.47 mm——深度 5.470 mm 意味着导丝**走完了整条 b155**。因此
A/B 属于“**真实错误分支进入**”，不是离散顶点距离造成的误判，也不是“已进入 b156 后被错误回撤”。

### 2.1 但确实存在一个观测/状态机缺陷（已复现）

`controller_v4._jr_step` 的评估判据是 `d_target <= d_sibling`。在分叉附近，两条分支
共享分叉端点，最近**顶点**距离逐位相等：

| 帧 | 弧长 | 记录 d(b155) | 记录 d(b156) | 判定 |
|---|---|---|---|---|
| A 231 | 65.52 | 1.3691 | 1.3691 | 相等 → `target_ok=True` |
| A 277 | 65.54 | 1.4214 | 1.4214 | 相等 → `target_ok=True` |
| B 192 | 65.48 | 1.3957 | 1.3957 | 相等 → `target_ok=True` |
| B 262 | 65.97 | 0.9450 | 0.9450 | 相等 → `target_ok=True` |

即：**分叉前的等距帧被当作“已进入目标支”**，`jr` 被清除、attempt 归零，
随后再次推入 b155 —— 这就是 5–7 次循环的直接原因。同时 `_jr_step` 回撤阶段的退出条件
`d_target + 0.2 < d_sibling` 也会在等距区附近提前触发。

---

## 3. 最小修正（独立模块，不改 controller_v4）

`branch_entry.py`：

- `BranchGeom`：分支中心线**从分叉端点定向**，提供连续线段投影
  （距离、自 J 起的弧长=局部进入深度、该处管腔半径、走廊判定、远端截断延伸 0.5 mm）。
- `JunctionEntryMonitor`：逐 step 状态机
  `approach / transition / entered_target / entered_competitor`；
  确认条件为**连续 3 帧**“走廊内且深度 ≥0.5 mm”，并有 3 帧滞回退出。
  分叉前等距帧深度≈0 → 只会是 `transition`，不会确认任何一支。
- `RetryBudget`：同一分叉**跨事件累计** `max_jr_starts=6`、`max_jr_steps=160`；
  80 步窗口内净推进 <0.5 mm 且 ≥2 次恢复事件 → `no_net_progress`。

`controller_mp.py`（继承 `LongRangeController`）：

1. `step()`：每步计算进入状态并更新预算；预算触发即返回 `action=None` 与明确 stop_reason。
2. `_wrong_branch()`：只有 `entered_competitor`（连续 3 帧）才触发回撤。
3. `_start_jr()`：登记累计尝试次数，超限直接置停止原因。
4. `_jr_step()`：回撤退出删除 `d_target+0.2<d_sibling`；评估只有 `entered_target` 才成功，
   否则 attempt++ 并受累计预算约束。

预算显式化：runner 在启动时对 `max_nav_steps` / `max_wall_min` 做非空、正数、有限校验；
局部预算（6 次尝试 / 160 步 / 80 步窗口）显著短于全局（457 步 / 470 min）。

---

## 4. 离线回归（全部通过）

### 4.1 几何与状态机（`entry_guard_regression.json`）

| 用例 | 内容 | 结果 |
|---|---|---|
| T1 | 两分支共享端点、尖端在端点附近（深度<0.5 mm） | 不确认任何一支（`transition`） |
| T2 | 连续投影 vs 密采样（0.05 mm） | 距离/深度逐位一致（<1e-9）；旧顶点口径在段中部高估 |
| T3 | 连续 3 帧进入目标支（深度 0.6/0.9/1.2 mm） | 第 3 帧起 `entered_target` |
| T4 | 连续 3 帧进入竞争支（0.6/1.0/1.5 mm） | `entered_competitor` |
| T5 | 单帧进出（0.9→0.05→0.95→0.05→0.9 mm） | **不确认**（无单帧误判） |
| T6 | 重复启动 8 次 / 窗口无净推进 | 第 7 次触发 `attempts_exhausted`；窗口规则触发 `no_net_progress` |
| T7 | 真实轨迹回放 | v5 全 3 分叉 `entered_target`、0 竞争；C 全 5 分叉 `entered_target`、0 竞争；A/B 在 J1 `entered_competitor`（b155）被正确检出 |

### 4.2 控制器级回放（`controller_replay_regression.json`）

把 A/B 已记录的 407 步状态序列分别喂给新旧控制器（动作不影响轨迹，只检验状态机）：

| 运行 | 旧 `controller_v4` | 新 `MPController` |
|---|---|---|
| A | 407 步**不停止**，`jr_ok_settle`×5 | **243 步停止**，`junction_entry_failed:J1`，0 次误判成功 |
| B | 407 步**不停止**，`jr_ok_settle`×7 | **229 步停止**，`junction_entry_failed:J1`，0 次误判成功 |

---

## 5. 正式冷启动验证（A_branch_137，修正后）

- 任务：`tasks/task_A_branch_137.json`（与 A 完全相同，未改路径/目标/物理）
- 启动：`launch_task.sh`，单进程单线程、setsid、seed 0、B 型尖端
- 代码：`code_snapshot/` 中 `runner_mp.py` + `controller_mp.py` + `branch_entry.py`
- 输出：`runs/A2_branch_137_guard/`、`logs/A2_branch_137_guard.log`
- 旧路径复现开关：`--no-entry-guard`（与 A/B 失败的 controller_v4 路径完全一致）

<!-- A2_RESULT_BEGIN -->
（运行中，结果待填）
<!-- A2_RESULT_END -->

---

## 6. 结论边界

- **观测缺陷**：确实存在（共享端点等距帧被当作进入目标支、单帧判据、回撤提前退出），
  已修正并用 T1–T6 覆盖；
- **真实错误分支进入**：A/B 在 J1 确实进入 b155（深度 5.47 mm，两种口径 0 翻转），
  这是**控制能力问题**，不是观测问题；
- **控制能力不足**：进入前滚转误差 2.64/1.58 rad 而可用滚转仅约 1.06 rad，
  且 A 的滚转方向探针在 8 mm 处失效（−0.013 rad < 0.05 阈值）。
  本轮不修改滚转策略，按“记录为分支引导控制问题”处理。
