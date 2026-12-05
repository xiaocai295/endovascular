# FAILURE_ANALYSIS — 失败与根因（v3）

每条包含：位置 / 最后有效状态 / 失败动作 / 真实物理响应 / 可能原因 / 支持证据 /
反对证据 / 最小修复 / 可区分假设 / 需要的回归 / 是否重跑。

---

## F-1 v2 的竞争支符号错误（离线发现，已修复）

- **位置**：`v2/controllers/branch_state.py` `rel_lead` 与 `comp_hit` 判据
- **根因分类**：`BRANCH_CLASSIFICATION_ERROR`
- **证据**：A_phase/C_ratchet step 194–204 连续 11 帧真实处于 b48 走廊内
  （深度 1.46→3.16 mm，`adv_norm` −0.92…−3.25），v2 输出 0 帧 COMPETITOR
- **反对证据**：无（v2 报告"0 帧"曾被误读为"未误入"）
- **最小修复**：`adv_norm = q_C − q_T ≤ −rel_lead`；绝对/归一化双证据同向
- **回归**：T6/T7；已通过
- **是否重跑**：v3 全部重跑（不复用 v2 控制器）

## F-2 v2 缺失观测被认证为 TARGET（已修复）

- **位置**：`lead is None or lead >= lead_mm`
- **根因分类**：`OBSERVATION_ERROR`
- **证据**：T9（竞争支几何缺失 → v2 判 TARGET，v3 判 INVALID）
- **最小修复**：必需几何缺失/非有限/安全未知 → `OBSERVATION_INVALID`
- **回归**：T9

## F-3 历史"无 legacy 恢复"结论不成立（已修复）

- **位置**：v2 `versions_v2.json` 的 `legacy_calls` 是**启动时**快照
- **根因分类**：`CONTROLLER_INTERFACE_ERROR`（审计口径）
- **证据**：D2_goal/V2_TAL3/V2_WRONG2/A_phase 都含 16 步 `recover_L1:*`（step 76–91）
- **最小修复**：`_on_stall` 不再调用 legacy 脚本；运行结束写
  `legacy_effective_total`；监控与报告只看该字段
- **回归**：T2/T20/T22

## F-4 v3 第一版 B 组（`B_full_b137`）在 step 92 后与冻结 S0 分叉

- **位置**：`tal_controller_v3._stall_step`（通用受阻恢复）
- **最后有效状态**：record 91，`arc=55.0942`、`mode=stall_resume`（与 D2_goal 逐位一致）
- **失败动作**：record 92–94 正常 push（v=6.3）后，父类在 record 94 用**恢复前的旧锚**
  `anchor=55.5188` 判出 `gain=−0.099 < 0.055`，误触发第二次受阻恢复
- **真实物理响应**：record 92–94 弧长 55.17→55.42→55.52（正常推进 0.35 mm），
  并非真实受阻
- **可能原因**：legacy `_build_level` 脚本分支在**每个非正进给步**都会
  `self._push_anchor_s = None; self._push_steps = 0`；v3 的 `_stall_step` 只在
  `_on_stall` 入口清一次，而父类在受阻检测步之后又把锚设回受阻位置，导致恢复结束后
  用旧锚立即再次触发
- **支持证据**：B1 的 record 86–91 与 A_phase/D2_goal 逐位一致；record 92–94 动作相同；
  record 95 起分叉；`tal_trace` 第二条 `stall_unload_begin` 的 `s_w=55.4199`
  与 `anchor=55.5188` 的差恰为 −0.099
- **反对证据**：无（动作序列本身正确，问题在副作用状态）
- **最小修复**：`_stall_step` 每步清空推进锚（与 legacy 脚本分支语义一致）
- **可区分假设**：若修复后 record 92–200 与 D2_goal 逐位一致，则根因确认
- **回归**：全量 23 项仍 PASS；重跑 `B_full_b137_r2`，逐位比对 D2_goal
- **是否重跑**：是。B1 已优雅停止（STOP 文件记录 `SYSTEMIC_DEFECT_restart`），
  原始产物保留（102 步、`max_arc=55.5705`），不计为正式结果

> 该失败属于"**替换 legacy 模块时只对齐了动作序列、没有对齐副作用状态**"，
> 是本轮最有价值的工程教训之一。

## F-5 v2 `_begin` 方法名与父类签名冲突（潜在致命，已修复）

- **位置**：v2 提交态 `tal_controller.py:206`
- **根因分类**：`CONTROLLER_INTERFACE_ERROR`
- **证据**：父类 `PracticalController._prac_step` 调用 `self._begin(name, arc, s_w, st)`；
  子类若定义为 `_begin(st, js, reason)` 会在 J1 准备协议首步 TypeError；
  而 V2_TAL3 的 `run_nav` 存在完整 J1 协议 → as-run 版本必然是 `_tal_begin`
- **最小修复**：v3 使用 `_tal_begin`，并在 T2 中显式断言不存在 `_begin` 覆盖
- **回归**：T2/T3

## F-6 V2_WRONG2 未生成错误状态（历史，非本轮缺陷）

- **证据**：J2 最大走廊内竞争支深度 0.152 mm（<0.55），COMPETITOR 帧数 0
- **结论**：该 run 只能算局部恢复/泛化证据；本轮 Task A 改用 A_phase 的真实动作回放
- **是否重跑**：不需要（已由 Task A 替代）

## F-7 Task A 的 STOP 归档口径

- **现象**：STOP 文件触发停止时，`run_nav.summary.stop_reason` 记为 `interrupted`，
  而 STOP 文件 JSON 内的 `stop_reason` 才是真实原因
- **影响**：归档不丢数据，但两个字段需要一起读
- **处置**：报告与 `NEXT_RUN_PLAN.md` 明确说明；不改运行中的代码

## F-8 回放阶段不响应 STOP（已修复，A1 因此强制终止）

- **位置**：`runner_mech_v3._navigate_handoff` 的回放循环
- **现象**：A1 在 01:16 写入 STOP 后仍继续回放（01:17:49 仍推进到 step 112）
- **根因**：STOP 检查在 `V3Controller.step()` 内，而回放循环直接下发历史动作、
  **不调用** `ctrl.step()`；信号处理器也只置位 `controler.interrupt_requested`，
  同样只在 `step()` 内被读取
- **处置**：A1 按进程身份确认后 `kill -9`（已完成 112 步，`progress.json` 保留至 step 100，
  日志显示 `dev=0.00000`）；随后在回放循环内加入 STOP/中断检查
- **影响**：A1 不计为结果；A2 使用已修复 runner 重跑
- **回归**：回放中断路径已加入代码；无独立测试（需真实 SOFA），以 A2 的 STOP 行为验证

## F-9 A 第一版与 B 第二版控制器 SHA 不同（已处置）

- **现象**：A1 启动于 01:12（`tal=83e479db`），B2 启动于 01:05（`tal=8b1458e2`）；
  两者只差 F-4 的推进锚修复
- **处置**：为使"同一控制器版本"验收成立，A1 停止并以 `8b1458e2` 重跑（A2）
- **代价**：A 浪费约 2.3 进程小时；预算仍充足

## F-10 A2 真实错误支退出无响应（v3 真实物理结果，非旁路）

- **run**：`runs/A_wrong_exit_b137_r2`（`tal=8b1458e2`，2026-12-05 05:23 结束）
- **交接**：回放 201 步逐位一致（`max_dev=0.0000 mm`），评价器在记录步 201 判定
  连续 3 帧 `COMPETITOR`、b48 深度 2.511 mm（窗口 199–201）→ 同进程交接
- **结果**：`tal_failed:J2:competitor_exit_no_response`，
  `chain = {enter:199, exit:null, target:null, confirmed:null}`，
  `cum_retract=4.29 mm`，`progress[J2]=RECOVERING`（未认证退出），
  全程 `legacy_effective_total=0`
- **两段退出证据（关键）**：
  | 段 | 材料回撤 | b48 深度 | Δ深度 | d_c | R_c | inside | 调整 |
  |---|---|---|---|---|---|---|---|
  | seg0 | 2.64 mm | 3.557 | **+1.046** | 0.885 | 0.701 | false | roll −1.32 rad |
  | seg1 | 3.96 mm | 4.492 | **+0.485** | 0.586 | 0.694 | true | roll +1.32 rad |
  | seg2 | 4.29 mm | — | （预算触发） | — | — | — | — |
- **根因**：`expo≈3.9 mm > keep_expo 3.2 mm` ⇒ v3 的 S1_EXIT 只回撤导丝、导管不动；
  回撤行程被自由段折叠吸收，尖端在 b48 内沿支滑入，深度反而增加。这是**物理/构型
  层面的退出机制失效**，不是判据失效（`window_exit` 拒绝认证是正确的；`inside`
  在 seg0 已 false 但 depth 未降，按 R3 不得算退出）
- **衍生缺陷（已修，v3.1）**：v3 的"无响应调整"只做纯滚转；A2 两次滚转（±1.32 rad）
  均无深度响应。v3.1 改为 `cath_support`：3 步导管前进（v_c=+4.0，全程 ≤1.8 mm）
  缩短自由段，随后回撤改为 `v_c=v_w` 协同回撤
- **是否掩盖**：否。失败被完整记录，未将 `local_recovery` 冒充错误支恢复，
  未在 `progress` 中写入 `EXITED`/`COMPLETED`

## F-11 监控 PID 绑定硬编码导致 v3.1 被误停（基础设施缺陷，已修）

- **现象**：A3（`runner_mech_v31.py`）在 05:59:46 被 `monitor_v3.py` 判 `STARTUP_FAILED`
  并写入 `STOP`，回放 41 步后 `interrupted` 退出
- **根因**：`RunWatch.bind()` 用 `"runner_mech_v3.py" in cmd` 做身份校验，
  `runner_mech_v31.py` 不含该子串（`v31` vs `v3.`），故永远 `pid=None`
- **修复**：改为前缀匹配 `"runner_mech_v3" in cmd`（同时兼容 v3/v31）
- **影响**：A3 旧目录已归档为 `runs/_aborted/A_v31_monitor_pid_bug_41steps`
  （保留 `run_nav.json`/STOP 元信息，**不计入结果**）；修复后重跑 A3
- **代价**：约 0.6 进程小时
- **校验**：重启后 monitor 正常绑定（无 STARTUP_FAILED），A3 心跳正常

## F-12 B2 在 J3 真实进入 b85 后退出失败（与 F-10 同型，独立案例）

- **run**：`runs/B_full_b137_r2`（`tal=8b1458e2`，2026-12-05 08:0x 结束，337 步）
- **进入**：record 313（ctl 312），`competitor_entry b85`，depth 0.780，
  `d_c=0.310`，`R_c=0.428`，`inside=true`，`expo=3.535 mm`
- **退出**：三段回撤 2.64 / 3.96 / 4.29 mm，b85 深度 **0.780 → 2.876 → 4.653 → 4.864**
  （反向增加）；两次 ±1.32 rad 滚转无响应 → `competitor_exit_no_response`
- **与 F-10 的关系**：来源独立（B2 无历史回放；A2 来自 A_phase 回放），但机理同型：
  `expo > keep_expo 3.2` ⇒ 回撤只作用导丝，自由段折叠吸收行程
- **结论**：v3 的 S1_EXIT 在真实错误支中**系统性无效**，不是单次随机；
  这是本轮最重要的负面结论，也是 v3.1 `cath_support` 的唯一改动依据
- **安全**：最低间隙 −0.0114 mm（> −0.02），0 子步越界，0 精化失败
- **是否掩盖**：否。J2 以 `local_recovery` 如实区分；J3 未写 `EXITED`/`COMPLETED`；
  `legacy_effective_total=0`

## F-13 B2 的 J3 误入由分叉近区 `pause_realign` 侧移过冲引起（本轮定位）

- **现象**：B2 在 J3 口 lateral 由 0.54（s=97.28）升至 0.93（s=97.91），curv 0.50→0.86，
  angle 62°→80.5°；D2_goal 同段 lateral 稳定 0.71、curv 0.71、angle 64.7°
- **定位**：B2 在 s=97.28–97.68 执行了 3 步 `pause_realign`
  （`practical_long_range_navigation_v1/controller_practical.py:440`）：
  `|err| > err_pause` 时输出 `v=0` 的纯滚转，3 步内 lateral +0.24 mm；
  随后 creep 继续放大至 0.93，冲入 b85（b85 与 b137 夹角 86.8°）
- **反证**：B2 在 s=97.51 的 lateral 0.647 已与 D2_goal（0.66）相当，
  因此"接近段 lateral 不足"不是充分解释；过冲才是直接原因
- **影响**：这是执行层的真实缺陷，但属于"已注册的恢复动作在分叉近区的副作用"，
  不是评价器/判据错误（v3 仍正确检出 b85 进入并尝试退出）
- **处置**：v3.3 加入 `approach_overshoot` 识别与 `guide_pause_guard`
  （分叉近区 `d_j≤1.5 mm` 抑制纯滚转），**默认关闭**；
  物理效果需完整长程运行验证，本轮未验证
- **不得声称**：该守卫已改善长程完成率
