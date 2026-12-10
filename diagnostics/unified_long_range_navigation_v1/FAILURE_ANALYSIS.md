# 失败与边界分析（unified_long_range_navigation_v1）

本文件只记录真实运行/真实证据中发现的问题，不把 Mock、短程或历史回放
当作长程成功。

## F-A01 导管极小插入时尖端重建边界（真实物理，已保留证据）

- 位置：`results/action_capability_entry/`（v1 能力脚本）
- 触发：导管 `v_c=3 mm/s` 推进一步，材料仅前进 0.009 mm；
  `instrument_tips()` 报
  `micro_catheter: xtip=0.009 已插入但插值梁列表为空`。
- 影响：脚本在 `cath_push` 段终止，前 5 段（零动作、导丝推进/回撤、
  正反滚转）已完成且安全。
- 判定：运动学重建的极小插入边界，不是碰撞/安全判据失败；
  正式控制器使用 8–10 mm/s 导管推进或保持 0，不进入该区间。
- 处理：**不修改冻结物理/运动学模型**；改用历史同量级导管命令重跑
  （`action_capability_entry_v2`），20 步/880 子步全部通过。
- 待办：若后续正式运行出现同类错误，再以最小复现决定是否打开冻结基线。

## F-A02 首次全量运行因墙钟预算主动停止（非物理失败）

- 运行：`dev_branch_137_full1_aborted_wallbudget_48steps`
- 原因：首版预算 `max_wall_min=360` 基于早期 44 s/步估计；
  实际含安全检查约 55 s/步，按 405 步估算会略超 6 h。
- 处理：在约 48 步（arc≈38.1 mm）主动 SIGTERM，保留
  preflight/versions/health/safety_trace/progress 等原始证据；
  以 `max_wall_min=600`、外部 `timeout 36000` 重新启动
  `dev_branch_137_full2`。
- 判定：工程预算问题，不是控制器/物理失败；该目录不作为结果行。

## F-A03 历史 branch_131 v5 到达记录缺少目标支字段

- 证据：`diagnostics/long_range_dual_nav_v5/run_goal/run_nav.json`
  的 `arrival.criteria` 没有 `target_branch`，也没有
  `topology_evidence`；只有 `arrival.branch.nearest=b131/margin=1.3435`。
- 影响：统一判定器无法独立核验“目标支归属/拓扑证据”，
  该历史运行在 `MULTI_PATH_RESULTS.csv` 标记 **UNVERIFIED**，
  不冒充 PASS（尽管其历史到达与安全记录完好）。
- 处理：保留原记录，不补写字段；后续统一运行使用带
  `target_branch` 与 `topology_evidence` 的到达记录。

## F-A04 branch_137 统一长程在 J2 失败（真实物理，控制层）

- 运行：`results/dev_branch_137_full2/`
- 结果：`arrived=false`、`stop_reason=j2_search_exhausted:J2`、
  332 控制步 / 14520 物理子步、最终弧长 78.714/119.084 mm、
  目标距离 28.055 mm。
- 分叉：
  - J1（66.82 mm）通过：第 132 步首次跨过，第 133 步起连续 3 步
    领先竞争支 ≥0.15 mm，目标支 b156 保持 57 步。
  - J2（78.53 mm）失败：第 188 步首次投影跨过时最近仍为 b156；
    第 190 步最近分支变为竞争支 b48，之后 `j2[J2:phase]` 的
    roll/approach2 搜索持续约 140 步，横向偏差最大约 6.0 mm，
    未能重新持续进入目标支 b153。
- 安全：最小安全间隙 −0.0040 mm（在 −0.020 容差内），
  0 个子步低于容差，无安全锁存、无 `simulation_error`、无非有限值。
- 状态分布：NORMAL 90 / APPROACH 2 / CROSSING 222 / RELEASE 16 /
  REALIGN 0。
- 失败层次：控制器分叉进入/重对齐策略，不是物理/安全层；
  不满足“目标距离 ≤2 mm、进度 ≥L−2、横向 ≤1 mm、目标支归属与
  分叉证据成立”的成功判据。
- 处理：保留完整证据，不做路径专用调参、不放宽判据、不改物理参数；
  branch_131/branch_75/branch_49/branch_22 在该批次未运行；
  其中 branch_75 已于 v9 冻结策略下 PASS，branch_22/116 随后已完成真实长程（FAIL，见 REPORT §6.7）。
- 后续最小实验建议（本轮不执行）：把 J1 与 J2 的接管时机/重对齐动作
  分开验证，确认是否由“J1 也使用 J2 搜索状态机”导致 J2 进入窗口错过；
  仅在最小复现证据成立后调整统一状态机，而不是改物理参数。

---

以下为本轮（2026-12-07 v2）在**同一份 full2 原始记录**上逐条复核后
确认的缺陷。全部有真实步号与数值证据，修复见 `DEFECT_FIX_MAP.md`，
离线负向测试见 `results/offline_recovery_tests.json`。

## F-A05 J2 预处理标定增益被夹紧到 g_min，开环滚转把误差放大

- 证据：`dev_branch_137_full2` 第 150 步 J2 标定 `g=0.15`（恰为 `g_min`，
  来自 `lateral_score` 回退分支，而非真实滚转传递测量；同一路径历史 D2
  在相同环节实测 `g=-0.6067`）。
- 第 151–158 步 `align`、159–198 步 `creep` 持续下发 `w=+1.5 rad/s`，
  `roll_error` 从 −0.55 rad **单调恶化**到 −2.22 rad（127°），
  而横向 score 从 0.39 降到 −1.54；尖端在分岔嵴处被锁住，滚转不再传递。
- 后果：钩头方向正好指向竞争支 b48（出口角 123.8°），第 189 步后
  尖端进入 b48。
- 结论：预处理对准缺少“滚转是否真的有效”的闭环判据，且没有在误差
  过大时禁止继续推进到分岔口。

## F-A06 竞争支进入的确认滞后导致多推 2.0 mm

- 证据：第 190 步 b48 真实深度 0.388 mm、第 191 步 0.716 mm，
  但 `JunctionEntryMonitor` 需要连续 3 步才确认 `entered_competitor`，
  第 197 步才确认；期间预处理协议仍以 v=0.7 mm/s 推进，
  b48 深度从 0.39 mm 增至 1.70 mm。
- 结论：协议终止不应依赖 3 步滞回状态，应直接用竞争支真实深度。

## F-A07 `_jam_now` 只认目标支深度，尖端在竞争支时永不判受阻

- 证据：第 199–330 步 `depth_target_mm` 恒为 0.0（尖端横向偏离参考路径，
  在分岔点投影饱和），b48 深度 2.0→3.3 mm；`jam_min_depth=0.45`
  永远不满足，因此 `approach2` 连续 38 个控制周期以 v=0.7–2.0 mm/s
  推进，导丝材料 +3.511 mm，参考弧长净推进 0.000 mm。
- 结论：受阻判据必须覆盖“目标支深度≈0 + 竞争支已占据 + 材料进给但
  真实弧长不推进”的构型。

## F-A08 `release` 退出判据在竞争支状态下恒真

- 证据：第 204 步进入 `release` 时 `depth=0.0 <= release_depth(0.55)`，
  第 213 步 `release_done` 的 `moved=0`、b48 深度仍 4.0 mm，
  但 `release_require_all_outlets=False` 使 `sib_ok` 恒真，
  于是判定 `partial_release` 并转入 roll/push。
- 第 205–212 步协同回撤中，b48 深度反而由 3.18 增至 3.92 mm
  （回撤释放了屈曲储能，尖端继续前进），横向偏差 3.2→4.19 mm。
- 结论：退出必须由竞争支真实深度认证；回撤量或目标支深度都不能作为
  退出证据。

## F-A09 `deep_retract` 用饱和的参考弧长判完成

- 证据：第 267–291 步 `s_w` 恒为 78.528 mm（= J2 弧长），
  `done = s_w <= arc-0.80` 永不成立；26 步预算耗尽后直接进入 `approach2`。
- 同期导丝材料回撤 9.9 mm、导管回撤 7.524 mm，b48 深度 6.68→2.79 mm
  （有明显进展但未退出），横向偏差先升到 7.29 mm 再降到 3.63 mm。
- 结论：错误支退出只能用竞争支深度评价；预算耗尽必须显式失败。

## F-A10 `approach2` 不校验错误支是否已退出

- 证据：第 292 步 `deep_done` 时 b48 深度 2.79 mm（未退出），
  第 293 步即进入 `approach2` 推进，b48 深度 2.35→3.27 mm，
  直到第 330 步 `j2_search_exhausted:J2`。
- 结论：错误分支未真实退出时禁止进入普通重新推进。

## F-A11 局部恢复没有累计预算

- 证据：第 199–330 步累计回撤 12.5 mm、滚转 >10 rad、132 个恢复步，
  全部只受单一 `max_steps=132` 约束，没有分项预算，也没有在
  退出失败时提前停止。
- 结论：步数/回撤/旋转/重试必须分别累计并在超限时显式停止。

## F-A12 控制步计数与状态映射错误

- `n_env_steps=332`，而 `n_substeps=14520=330×44`：`switch_nav` 与
  `stopped` 两条无动作记录被计入控制步。
- 状态统计 REALIGN=0、RELEASE=16，而实际有 116 步滚转与大量
  `j2...:release`；`_unified_state` 按前缀匹配，`j2_roll`/`j2_release`
  被 "j2" 前缀吞掉计成 CROSSING。
- 结论：控制步只统计真实动作周期；状态标签按模式标签显式映射。

## F-A13 控制周期口径不一致

- `interface.DURATION = 1/7.5 = 0.13333…`，控制器 `step_dt=0.132`；
  `SofaBeamAdapter.step` 用 `int(duration/dt)=44` 截断，物理行为等同
  0.132 s，但记账口径不一致（材料位移 = v×0.132，而非 v×0.13333）。
- 处理：`interface.DURATION` 固定为 `44×0.003=0.132`，runner 启动时
  强制校验三者一致；物理行为未改变（仍为 44 子步）。

## F-A14 执行器差异（第 107 步首个动作分歧）

- 逐步对照：前 106 步动作完全一致；第 107 步 D2 `w_c=2.4`、
  统一控制器 `w_c=0`（`actuator=both` vs `wire`）。
- D2 在 J2 标定得到真实增益 `g=-0.6067`，统一控制器在 wire 下只有夹紧值
  `g=0.15`；这是 F-A05 的直接诱因。
- 处理：统一默认改为 `both/2.5`（所有路径同一取值），并用 B0/B3
  控制变量实验度量（见 `results/compare_b3_vs_b0_vs_d2.json`）。

---

以下为 v7/v8 批次（2026-12-08）在真实长程运行中发现的问题。

## F-A15 b137 v7 在 arc≈86.6 触发安全锁存（胶囊细化判据）

- 运行：`results/final_b137_b3_v7`，第 219 步、弧长 86.559 mm 停止，
  `stop_reason=safety_latch`，`safety_stopped=true`。
- 关键数值：该步离散点采样 `min_surface_gap=+0.00995 mm`（在 −0.02 容差内），
  但连续胶囊细化报 `capsule_min_gap=−0.348 mm`，且该子步
  `capsule_refined_pass=false`（`n_refinement_failed_substeps=1`）。
- 判定：锁存由**胶囊细化**判据触发，不是离散采样越界；同一路段历史成功 D2
  的速度更低（v=3.0/2.0，横向 0.5 mm），而 b3 构型横向 0.69–0.80 mm。
- 处理：不改冻结安全模型、不放宽容差；v8 修复恢复判据后该构型不再复现
  （`final_b137_b3_v8`/`v9` 均 `n_refinement_failed_substeps=0`、无锁存）。
- 遗留（2026-12-09 已定论）：胶囊 `min_gap` 是**粗略连续保守下界**
  （沿胶囊轴离散采样 + slack），不能直接解释为“实际穿壁”。以 `v9` 为例：
  - 全运行最小粗略界 −1.141944 mm（子步 11307），该子步精化界为
    **+0.513917 mm**、`capsule_refined_pass=true`；
  - 粗略界低于 `−tol` 的子步共 **153** 个，全部精化通过；
  - 153 个精化界的最小值为 **−0.017226 mm**（仍在 −0.02 容差内）。
  因此判据以精化界为准，粗略界只用于触发精化；`verify_run.py` 的 V14 项
  固化了这一语义（粗略界低于容差必须由精化界认证，且精化界 ≥ −tol）。

## F-A16 branch_131 J3 从未严格进入：口部机械卡滞 + 受阻阈值盲区

- 运行：`results/final_b131_v8`（v7 表现相同）。
- **旧描述已作废**：此前写“J3（b131）第 194 步持续进入、第 301 步退出”，
  依据是 runner 的投影领先判据（`lead>=0.15 mm` 连续 3 步，第 192 步
  lead=0.1588 mm）。该判据只说明尖端更靠近目标支中心线，**不是进入认证**。
- 严格口径（`JunctionEntryMonitor` 状态机，`entries` 见
  `results/final_b131_v8/entry_states.jsonl`）：
  - J3 共 **219** 条观测，其中 **216** 条 `transition`、3 条 `approach`；
  - `entered_target=0`、`target_inside=0`（走廊内帧数 0）、`cnt_target` 恒 0；
  - 最大目标支深度 **0.9985 mm**（第 232–238 步），横距 `d_target`
    0.815–1.173 mm，而监测器在 b131 口部的**走廊半径**（中心线局部管腔
    半径模型）为 0.694–0.801 mm。尖端到该中心线的距离持续超出走廊半径
    0.014–0.37 mm。走廊半径是半径模型，**不等同于实际血管腔边界**；
    “从未进入”的判据是“监测器走廊内 + 深度阈值 + 连续帧”三者从未同时满足，
    并与下面的进给/推进比、深度停滞证据一致。
- 机械证据（第 178–235 步，`prac[J3]:creep`，v=0.7 mm/s）：
  材料进给 **+5.27 mm**，尖端沿参考只前进 **+1.24 mm**（进给/推进比 4.2），
  深度在 0.375 mm 处停留约 35 步（第 193–226 步），横向偏差 0.79–0.86 mm
  （贴住 `lateral_slow_mm=0.85`）。这是顶在 J3 隆突/壁面上的屈曲卡滞，
  不是滚转方向问题（同期 `roll_error` 仅 0.09–0.24 rad）。
- 决策层盲区：卡滞期间目标深度 0.375 mm < `jam_min_depth=0.45`，
  且 b131 竞争支 b141 投影深度恒 0（`max_competitor_depth_mm=0.0`），
  于是 `_jam_now` 两条判据（A 目标口部深度、B 竞争支占据）**同时不成立**，
  控制器继续以 0.7 mm/s 空推约 35 步；直到第 238 步才由
  `_j2_name_at` 几何窗口接管并进入 hold/release 循环。
- 判定：失败层次是**机械卡滞（口部偏心顶壁）+ 受阻判据阈值盲区**，
  不是“进入后保持失败”，也不是物理/安全层。
- 处理：本轮不改控制行为（保留 v9 基线）；该盲区与建议的最小修复
  （把“进给/推进比”纳入受阻判据，或按 `d_target − R` 判口部拥挤）
  记录在 `DEFECT_FIX_MAP.md` D-09，须作为新策略版本实施。

## F-A17 branch_49 J1：竞争支已退出，但未恢复有效推进

- 运行：`results/final_b49_v8` 与 `final_b49_v7`（逐步完全一致）。
- **旧描述已作废**：此前写“J1 反复重入竞争支 b155、始终未能满足进入判据”。
  事实是**退出成功、再推进失败**：
  - 竞争支 b155 的 `entered_competitor` 共 36 帧，最后一步是**第 165 步**；
  - deep_retract（v=−3.0）把材料从 62.50 mm 退到 60.12 mm，b155 深度
    2.104 → 0.343（166）→ 0.196（167）→ **0.000（168）**；
    `release_done` 记录 `exit_verified`（竞争支清空认证通过）。
  - 第 166 步起竞争支深度恒 0，此后再未重入。
- 退出后的真实问题（第 172–195 步，`approach2` v=0.7 mm/s）：
  材料进给 **+2.03 mm**，尖端沿参考 **−0.23 mm**（净后退）；
  目标支深度仅 0.000–0.044 mm（从未跨过 J1 口部平面，
  J1 弧长 66.68 mm，尖端停在 66.25–66.53 mm，即口部近端 0.15–0.43 mm）；
  `d_target` 0.947–1.046 mm，而 b156 口部半径 0.932–0.972 mm；
  横向偏差 0.84–0.90 mm（贴 `lateral_slow_mm`）。
- 循环结构：166–261 步为 `approach2` 64 步 / `release` 14 步 / `roll` 12 步
  的三轮循环，每轮都把尖端带回同一位姿（`roll_error≈0`，无横向重定位），
  因此永远重复同一失败几何，直至 `j2_search_exhausted:J1`。
- 判定：失败层次是**口部几何不可推进（顶在隆突上）且恢复动作缺少横向
  重定位能力**；“退出竞争支”这一环在 v8 已成立，不构成缺陷。
- 处理：本轮不重跑相同配置，不新增恢复层级；结论与最小假设检验
  （少量局部物理实验）见 `DEFECT_FIX_MAP.md` D-10。

## F-A18 b137 v8 被墙钟预算截断（INCOMPLETE，非控制/物理失败）

- 运行：`results/final_b137_b3_v8`，385 步 / 16,940 子步后
  `stop_reason=wall_budget`（470 分钟）。
- 事实：该运行 J1/J2/J3 全部通过严格进入判据（V08 PASS），
  无安全锁存、`unsafe=0`，停在弧长 101.348 mm、距目标 16.550 mm。
- 判定：纯资源预算问题；按本轮统一状态语义应记为 **INCOMPLETE**
  （证据不足），不是能力 FAIL。处理：**只**把运行预算放宽为
  `max_nav_steps=620`、`max_wall_min=700`，物理配置、判据、控制器代码
  全部不变（`task_sha256` 与 v8 相同），重跑为 `final_b137_b3_v9`，
  结果 PASS（423 步、距目标 1.999 mm）。

## F-A19 v9 首次启动失败：未加载工程环境（操作缺陷）

- 时间：2026-12-08 22:16，`runner_unified.py` 立即退出，
  `research_config.ResearchConfigError: 无法导入 eve_bench.device_profile
  （ModuleNotFoundError: No module named 'eve_bench'）`。
- 原因：启动命令没有 `source endovascular/activate.sh`，`PYTHONPATH`
  缺少 `repositories/stEVE_bench` 等路径。
- 影响：目标目录为空，未产生任何运行产物或脏数据；22:17 在正确环境下重启，
  PID/环境/预算均记录在 `run_meta.json`。
- 处理：后续所有正式运行必须先 `source activate.sh`，再启动 runner。

## F-A20 v9 的恢复动作统计口径修正（"零恢复"表述错误）

- 旧表述（REPORT v9 §6.1、§9）：`jr_starts` 全 0 → "未触发回撤恢复"、
  "零恢复回撤"。
- 事实（`results/final_b137_b3_v9/actions.csv` 逐行复算）：
  - 导丝材料回撤 **38 个控制周期**，累计 **12.54 mm**；
  - 导管材料回撤 **28 个控制周期**，累计 **9.24 mm**；
  - 另含 `recover_L1:micro_retract` 4 步、`release`/`deep_retract` 34 步、
    `roll` 与 `pause_realign` 等真实恢复动作。
- 原因：`jr_starts` 只统计 `controller_v4` 的**分叉重试**（jr）事件；
  v9 的分叉恢复走的是 `UnifiedController` 的 release/approach2 状态机，
  而 `recover_L1` 脚本动作又完全不计入 `RetryBudget`（见 D-08）。
  三个计数器互不覆盖，任何一个为 0 都不代表"没有恢复动作"。
- 结论：`jr_starts=0` 只能说明"未走 jr 分支"，**不能**表述为"零恢复"。
  v9 的真实恢复强度是 38 个回撤周期 / 12.54 mm（导丝）+ 9.24 mm（导管）。

## 证据复核总结（2026-12-09）

本轮在不重跑物理长程的前提下，对已有产物做了 4 类修正，均可在归档中复算：

| 旧表述 | 修正后 | 证据来源 |
|---|---|---|
| b131 J3 第 194 步"持续进入"、第 301 步退出 | J3 **从未严格进入**（219 观测 / 216 transition / entered_target=0 / inside=0 / 最大深度 0.9985 mm），口部偏心机械卡滞 + `jam_min_depth` 阈值盲区 | `results/final_b131_v8/entry_states.jsonl`、`actions.csv` |
| b49 "始终无法退出竞争支" | 竞争支**已退出**（最后 entered_competitor=165，b155 深度 168 步清零，exit_verified），失败在退出后**未恢复有效推进** | 同上 |
| v9 "`jr_starts=0`，零恢复回撤" | 38 个回撤周期 / 12.54 mm（导丝）、9.24 mm（导管） | `actions.csv` |
| v9 "胶囊最小间隙 −1.142 mm"（暗示穿壁） | 粗略保守下界 −1.141944 mm；对应子步 11307 精化界 **+0.513917 mm**；153 个粗略越界子步全部精化通过，精化界最小 −0.017226 mm（容差内） | `safety_trace.csv` |
| b137_v8 `wall_budget` 记 FAIL | 统一状态语义下为 **INCOMPLETE**（证据不足，非能力失败） | `analyze_run.py` 状态分级 |

## F-A21 branch_75 的 J1/J3：监测器 3 帧滞回 vs 快速穿越（观测缺陷，非物理失败）

- 运行：`results/final_b75_v9`（PASS，444 步、距目标 1.981 mm）。
- 现象：`JunctionEntryMonitor` 在 J1 与 J3 始终没有进入 `entered_target`
  （`cnt_target` 最高只到 **2**，要求 3 帧），因此若只认状态机，
  这两个分岔会被判“浅层进入”，整条运行会被误判 FAIL。
- 真实数据（`entry_states.jsonl` + `run_nav.json` 逐步对齐）：

  | 分岔 | 深度增长 | 越过分岔弧长 | 同帧距离 | 最近分支 |
  |---|---|---|---|---|
  | J1（目标 b155，竞争 b156） | 0.609 → **2.603 mm**（6 步单调） | **+2.46 mm** | d_b155=0.838 vs d_b156=2.508（近 1.67 mm） | b1→b155 |
  | J3（目标 b24，竞争 b41） | 0.542 → **2.522 mm**（13 步单调） | **+2.70 mm** | d_b24=0.815 vs d_b41=2.775（近 1.96 mm） | 全程 b24 |

  两处在第 274/275 步或第 393–400 步出现 `target_inside=0`（d 在 R≈0.7–0.8 mm
  上下浮动），把连续计数打断，所以状态机只到 2 帧。
- 判定：这是**状态识别的采样/滞回缺陷**（`enter_steps=3` 的帧计数在高推进速度
  下过粗），不是“尖端未进入”，也不是物理失败。全路线最近分支序列
  b1→b155→b96→b24→b22→b75 与声明路线逐步一致，且最终到达 b75（margin 1.24 mm）。
- 处理（仅评价层，不改控制）：`entry_eval.py` 新增 `traversed_target` 类别，
  用四项证据认证快速穿越——目标支深度 ≥ `deep_enter_depth`（2.0 mm，冻结参数）、
  同帧离目标支比任何竞争支近 ≥0.05 mm、越过分岔弧长 ≥1.0 mm、当步拓扑归属为目标支。
  `verify_run.py` V08 接受 `sustained_target` 或 `traversed_target`，
  并把“仅穿越证据”的分岔写入 `evidence.entry_traversal_only`。
- 未被放行的对照：b131_v8 J3 最大深度 0.9985 mm（<2.0，且 `advance=1.000`
  恰在门限）、b49_v8 J1 最大深度 0.223 mm，两者仍判 FAIL。
- 建议（v10，不改本轮）：监测器把“连续 3 帧”改为“连续 3 帧 **或**
  目标支内累计弧长 ≥1.0 mm”，可消除高速度下的漏确认，同时不影响现有反例。
