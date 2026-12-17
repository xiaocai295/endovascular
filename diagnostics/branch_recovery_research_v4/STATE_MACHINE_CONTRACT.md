# V4 状态机契约（STATE_MACHINE_CONTRACT）

实现文件：`controller/v4_controller.py`
适用范围：单一分岔的恢复过程；正常导航（无可靠异常）不进入本状态机。

## 1. 状态与物理语义

| 状态 | 物理语义 | 进入条件 | 主要动作 | 退出条件 |
|---|---|---|---|---|
| `NORMAL` | 正常路径跟踪，无可靠异常 | 无活动恢复；未接管 | 冻结链路（速度调制/滚转/导管跟随/末段） | jam / capture → 接管 |
| `APPROACH` | 分岔前接近，尚未建立目标支进入 | 接管（jam 除外的 prep_end） | 接近速度 2.0/0.7 mm/s + 导管跟随 | 支口内→TARGET_TRANSITION；进入确认→TARGET_VERIFY；jam→JAMMED；捕获→COMPETITOR_CAPTURED |
| `TARGET_TRANSITION` | 支口内、有利浅层进入 | `in_mouth()==TRUE`（depth≥0.25 且 dT≤R+0.15） | 0.55 mm/s 连续推进 + 抖动 | 3 帧进入确认→TARGET_VERIFY；窗口结束→PROBE；捕获→COMPETITOR_CAPTURED |
| `JAMMED` | 有材料进给但空间推进不足 | `_jam_now()`（4 步窗口：进给≥0.22、弧长增益≤0.10、深度增量≤0.15） | 1 步零输入卸载 | 固定 1 步 → PROBE |
| `COMPETITOR_CAPTURED` | 已确认真实竞争支捕获 | `capture()==TRUE`（深度≥0.50 且 dS<dT-0.05 且观测完整） | 记录捕获证据 | 立即 → RELEASE（严格退出） |
| `RELEASE` | 正在协同回撤并卸载 | 捕获、支口无改善、显式回撤 | 导丝 -2.5 mm/s（第二层 -3.0）；露出量≤3.2 mm 时导管同步 | 真实材料回撤≥0.55 → `_post_release`；捕获历史需严格退出认证；第二层仍无卸载→STOP |
| `REAPPROACH` | 已回撤，尚未回到有效选支区 | `_post_release` 且不满足滚转条件 | 2.0/0.7 mm/s 重推；**只评价重新接近** | 进入选支区→PROBE；进入确认→TARGET_VERIFY；jam→PROBE（C2+）；循环上限→STOP |
| `REALIGN` | 位于有效选支区，执行有限相位搜索 | 选支区且窗口无改善且无捕获 | 纯滚转 ω=2.5 rad/s，绝对相位候选 | 候选接受→REAPPROACH；进入→TARGET_VERIFY；预算/候选耗尽→STOP |
| `PROBE` | 有界试探推进窗口 | 候选 0° / 滚转结束 / 重新进入选支区 / jam | 0.7 mm/s，3 步一个窗口 | 进入→TARGET_VERIFY；改善→继续（有界）；接受→REAPPROACH；无改善→RELEASE/REALIGN/REAPPROACH |
| `TARGET_VERIFY` | 正在确认目标支真实进入 | 首个满足进入条件的观测 | 0.55 mm/s + 抖动 | 3 个不同连续观测→TARGET_RECOVERED；超时→REAPPROACH（计 trial） |
| `TARGET_RECOVERED` | 目标支重新进入成立 | 3 帧进入确认 | 交回正常导航（`j2_done`） | 终态 |
| `STOP` | 安全/观测/预算/不可恢复异常 | 任意显式停止条件 | 无动作 | 终态 |

物理语义要求（与计划书 §5.1 一致）：`APPROACH` 与 `REAPPROACH` 不要求目标支深度
增长；`TARGET_TRANSITION` 保护已有构型；`COMPETITOR_CAPTURED` 与 `RELEASE` 必须
有可验证的捕获/退出证据。

## 2. 唯一控制权

- 每个控制步只有一个决策者：`_prac_step` 先判定冻结恢复层（jr/script/ego）；
  若其活动，V4 完全让出控制权；否则 V4 在 `j2` 活动时独占。
- 父类任何 `_j2_start` 路径统一重定向到 `_v4_start`（禁止建立第二套 j2 状态）。
- 父类 `_j2_step` / `_j2_success` / `_next_attempt` 均重定向到 V4 语义。
- 记录：`v4_begin`、`v4_transition`、`v4_handover`、`v4_target_recovered`、
  `v4_stop`，均含 `control_step`、`observation_id`、`v4_state`、`phase_source`。

## 3. 确认帧语义

- 物理观测编号 = `st["control_step"]`（每个控制步 = 44 个物理子步）。
- 进入确认：`entry_obs/entry_frames`，同一 `obs_id` 只计数一次；任一非 ok 观测
  立即清零；需要 `enter_frames=3` 个连续不同观测。
- 退出确认：`exit_obs/exit_frames`，同一 `obs_id` 只计数一次；需要
  `exit_frames=3` 且每帧竞争支深度<0.40、最近分支非竞争支、观测完整、安全。
- 两个计数器互不复用；`TARGET_VERIFY` 进入时清零重置。

## 4. 空间阶段（滚转/推进的适用条件）

`in_corridor()`：`d_target ≤ radius`（三值）
`in_mouth()`：`depth ≥ 0.25` 且 `d_target ≤ radius + 0.15`
`near_mouth()`：`depth ≥ 0.25` 且 `d_target ≤ radius + 0.40`（只用于“支口无改善→
短回撤”的决策，不用于滚转）
`in_selection_region()`：`in_corridor` 或 `in_mouth`，且尖端到分岔点 3D 距离
≤ 2.50 mm（三值）

滚转只在 `in_selection_region()==TRUE`（C2/C3）或“非支口内”（C1，保留 v9 语义）
且无捕获历史时允许。

## 5. 预算（统一账本）

单分岔：滚转 ≤8.0 rad、回撤 ≤24.0 mm、步数 ≤200；
跨分岔：滚转 ≤32.0 rad、回撤 ≤45.0 mm、恢复步数 ≤260；支撑 ≤8 步。
所有恢复动作经 `_act` 在动作前检查；超限显式 `v4_budget_exhausted` 停止。
`RELEASE` 另有单步回撤预检与“无捕获时不得退到分岔点后方 >0.60 mm”的保护。
回撤预算按导丝+导管合计；24.0 mm 覆盖冻结 v9 在同一分岔的 5 个卸载周期
（实测 20.46 mm，见 `audit/gate1_failure_rev1.md`）。
真实捕获退出使用独立的导丝回撤界 36.0 mm（v3.1 b22-B/J3 实测 30.29 mm），
认证完成前分层续拉，不得转入后续阶段。

## 6. 停止条件（显式）

`safety_not_ok`、观测未知且持续超过 3 步、方向观测缺失超过 3 步、
回撤未认证、重新接近循环超限、相位候选/滚转预算耗尽、未知相位、
前缀动作缺失/物理状态不匹配、步骤/墙钟预算耗尽。
任何停止都保留 `v4_events.jsonl`、`run_nav.json`、`safety_trace.csv`。
