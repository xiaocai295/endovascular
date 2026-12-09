# 已确认缺陷 → 实际修复对照表（unified_long_range_navigation_v1 v9）

本表只列**由真实证据支持**并已修改的缺陷。每条给出：证据、缺陷、修复、
验证方式、证据文件。未修复或未验证的事项单列在文末，不并入本表。

参考基线：`dev_branch_137_full2`（330 个真实控制周期 / 14520 个物理子步，
`stop_reason=j2_search_exhausted:J2`），历史成功对照
`interface_residual_closure_v1/archive/branch_137_D2_goal`（404 步到达）。
当前终态：`results/final_b137_b3_v9` 独立认证 **PASS**（423 步、
18,612 子步、距目标 1.999 mm、J1/J2/J3 全部持续进入、零锁存）；
`final_b131_v8`、`final_b49_v8` 仍 FAIL，未修复项见文末。

---

## A. 工程可靠性（阶段 1）

| ID | 证据 | 缺陷 | 修复 | 验证 |
|---|---|---|---|---|
| E01 | `dev_branch_137_full2` 无 `exception.json`/`traceback.txt`；runner 主循环无 try/except | 异常时无法归档，进程消失只剩 `progress.json` | `run()` 改为 try/except/finally：写 `exception.json` + `traceback.txt`，`run_nav.json` 标 `partial=true`，`_emergency_dump()` 兜底写 `run_nav.partial.json`/`actions.partial.csv` | `runner_unified.py run/_emergency_dump`；离线导入检查 + 冒烟运行 |
| E02 | 历史运行靠外部 `timeout` 掐断 | SIGINT/SIGTERM 无干净退出路径 | `_install_signal_handlers()`：SIGINT/SIGTERM/SIGQUIT → 写 `STOP` 文件 + 置位；控制步内停止，`stop_reason=interrupted` | 同上 |
| E03 | 只有每 5 步 `progress.json` | 无法区分“长步”与“卡死” | 每控制步 `step_begin`/`step_end` 心跳（`heartbeat.jsonl`），含 wall、substeps、mode、arc、action | `results/*/heartbeat.jsonl` |
| E04 | 全量运行首版超墙钟预算被迫中止（F-A02） | 无单步超时/资源守护 | `--step-timeout-s`、RSS、线程、系统可用内存、磁盘五项逐步检查；超限写 `guard_events` 并以明确 reason 停止 | `_resource_guard`；`verification.json` V13 |
| E05 | 运行目录直接 `mkdir(exist_ok=True)` | 可能覆盖历史证据 | 目录非空直接拒绝启动（退出码 2） | 冒烟测试 |
| E06 | `n_env_steps=332` 而实际只有 330 个动作周期（14520/44=330） | `switch_nav` 与 `stopped` 两条无动作记录被计入控制步 | 新增 `n_control_steps`（只统计真实下发动作），`n_records`、`n_non_action_records` 分开统计 | `verify_run.py` V02；`full2` 归档被判 V02 FAIL |
| E07 | 历史 `DURATION = 1/7.5 = 0.1333…`，而 `step_dt = 0.132` | CLI/接口周期与真实物理周期口径不一致（虽都截断为 44 子步） | `interface.py` 固定 `DURATION = N_SUBSTEPS × DT_SIMULATION = 0.132`；runner 校验 `DURATION == step_dt == n_substeps×dt`，不一致拒绝启动 | 冒烟运行；本次启动时首次即拦截并修正 |
| E08 | 只归档 runner + controller_unified 的 SHA | 无法证明实际执行的控制器继承链 | `versions.json` 归档 6 个源文件 SHA256、`policy_hash`（源码+生效配置）、`task_hash`、`physical_config_hash`、`git_dirty`、PID/启动 ticks/pgid | `versions.json`；`verify_run.py` V09–V11 |
| E09 | watchdog 只按 `run_meta.pid` 杀进程 | 可能误杀复用 PID 的其他任务 | 三重身份校验（启动 ticks、cmdline 含 runner 与 outdir、pgid），不匹配只记录不发送信号；终止按**进程组** | `tools/watch_run.py`；`watchdog.log` 中 `identity_ok` |
| E10 | 只有自评 `verdict.json` | 成功认证依赖 runner 自报字段，缺失字段被当成“无异常” | 新增独立认证 `tools/verify_run.py`：从 `safety_trace.csv` 独立复算每周期 44 子步、全子步安全、分岔持续进入、到达/拓扑、心跳、版本；缺证据→INCOMPLETE，不判 PASS | 对 `full2` 判定 FAIL（V02/V07/V08/V10/V12），对冒烟运行 V02/V03/V12 PASS |
| E11 | `actions.csv` 只有指令 | 请求动作/校验动作/实际子步/材料位移/旋转/尖端响应混在一起 | `_record` 增加 `requested_action`、`action_validated`、`executed_substeps`、`material_delta_mm`、`rotation_delta_rad`、`arc_delta_mm`、`tip_delta_tangential_mm`、`nonfinite` | `verify_run.py` V03；`actions.csv` |

## B. 控制缺陷（阶段 2，全部由 full2 真实步号支持）

| ID | 证据（真实步号） | 缺陷 | 修复 | 验证 |
|---|---|---|---|---|
| C01 | 第 199–330 步：目标支深度恒 0.0、b48 深度 2.0→3.3，`approach2` 空推 38 步弧长净推进 0 | `_jam_now` 只认“目标支深度 ≥0.45”，尖端在竞争支时永远判不出受阻 | 新增“偏离目标支”受阻分支：目标深度≈0 且竞争支深度 ≥0.50、材料在进给（≥0.22 mm/4 步）而真实弧长不推进（≤0.10 mm） | `tests/test_unified_recovery.py` R01/R02（真实状态构造） |
| C02 | 第 213 步 `release_done` 时 `moved=0`、竞争支深度仍 4.0，却 `partial_release` 后进入 roll/push | `release` 完成判据用目标支深度（恒 0）或回撤量，未验证竞争支 | `_competitors_clear()`：**全部竞争支深度必须已知且 <0.55**；缺失/冲突观测一律不放行。目标支深度只用于“已进入目标支→成功”或卸载程度，不作为退出必要条件（历史成功 D2 的 release 结束时尖端已在目标支内，若把目标支也当出口会把成功路径判成未退出） | R04–R07、R15、R16、R12 |
| C03 | 第 267–291 步 `s_w` 恒 78.528（分岔点饱和），`deep_retract` 的 `s_w <= arc-0.80` 永不成立 → 预算耗尽后直接 `approach2` | 用饱和的目标路径弧长判断错误支退出 | 删除该判据；退出只由竞争支深度认证；预算耗尽且竞争支未清空 → `j2_exit_unverified` 明确停止 | R13（弧长恒定、竞争支深度 1.2） |
| C04 | 第 292–330 步 `approach2` 在竞争支未退出时继续推进 | 错误分支未真实退出即进入普通重推 | `approach2`/`roll`/`push` 每步要求 `_competitors_clear()`，否则退回回撤；并有 `approach2_steps`/`reapproach_max` 预算 | R12；full2 状态序列重放 R14 |
| C05 | 第 205–291 步共回撤 12.5 mm、滚转累计 >10 rad，无任何累计预算 | 局部恢复未纳入累计步数/回撤/旋转/重试预算 | 控制器级 `_rec_cum`（steps/retract_mm/roll_rad/cath_roll_rad/trials/recoveries）+ `_budget_stop()`，超限显式停止 | R11 |
| C06 | `_j2_hist` 全局单表，跨分叉共享 | 受阻历史未按分岔独立 | `_hist_by[name]`，按 `_step_idx` 去重；`_jam_now` 读当前分岔 | R08 |
| C07 | 第 151–198 步：标定 `g=0.15`（夹紧值，真实约 0.6），持续 +1.5 rad/s 使 `roll_error` −0.55→−2.22 rad，钩头最终正对 b48（123.8°） | 预处理对准用一次性增益开环滚转，无有效性监督；误差恶化仍继续推进到分岔口 | ①滚转有效性监督：同向连续 3 步 \|err\| 下降 <0.02 rad 即翻转相位方向（≤2 次），之后停用增益滚转；②分叉前 2.5 mm 内 \|err\|>1.0 rad 时暂停进给（≤6 步） | 代码 `_prac_step`；离线状态映射/默认值测试 R09/R10 |
| C08 | 第 190 步 b48 深度 0.388、第 197 步才确认进入，多推 2.0 mm | 预处理协议只在监测器 3 步滞回确认后才终止 | `prac_abort_competitor`：竞争支深度 ≥0.50 立即终止预处理，交给分岔恢复 | R14 事件序列含 `prac_abort_competitor` |
| C09 | 状态计数 NORMAL 90 / APPROACH 2 / CROSSING 222 / RELEASE 16 / REALIGN 0，而实际有大量 roll/release | `_unified_state` 按前缀匹配，`j2_roll`/`j2_release` 被 "j2" 吞掉 | 按模式标签显式映射（含 `[` 后缀剥离） | R09 |
| C10 | 第 107 步首个动作差异为导管滚转 `w_c`（D2=2.4，统一=0） | 执行器/露出量与历史成功配置不同（both/2.5 vs wire/3.0） | 统一默认改为 `actuator=both`、`cath_exposure_mm=2.5`；同时保留 CLI 覆盖用于 B0/B1/B2/B3 控制变量实验；**所有路径同一取值**，不按 branch 区分 | R10；`run_meta.controller_params` |
| C11 | full2 第 107 步后 J1 标定/对准行为与 D2 分叉 | 入口 20 步一致，但 107 步后相位演化不同（无导管滚转导致标定增益夹紧） | 由 C07+C10 共同覆盖；B0/B3 对照实验直接度量 | `tools/compare_runs.py`；B3/B0 运行 |

## C. 回撤能力判据（阶段 3）

| ID | 证据 | 缺陷 | 修复 | 验证 |
|---|---|---|---|---|
| A01 | `results/action_capability_entry_v2` 中 `wire_retract`/`both_retract` 标记 `response_ok` | v1 用“尖端位移范数”判响应，无法判断方向；“材料没动”与“尖端没动”混淆 | v2 判据：材料位移方向+幅值、基端旋转方向+幅值、**沿参考切向的有符号尖端位移**、每周期实际 44 子步且全安全；四项全过才 `response_ok`，否则给出具体失败类 | `tools/action_capability.py` v2；`results/action_capability_retract_main_v1` |
| A02 | 入口 20 步为低约束段 | 不能代表“尖端回撤能力” | 保持原证据不动；另在主干内 arc≈37 mm、导丝领先 8.8 mm 的构型做零保持/单独回撤/双器械回撤/回撤后重推/正反滚转对照 | 同上运行 |

---

## D. v7 批次暴露的通用判据缺陷（v8 已修，v9 验证）

| ID | 证据（真实运行） | 缺陷 | 修复 | 验证 |
|---|---|---|---|---|
| C12 | v7 b137 J1 之后：`s_w=68.36`、`d_b156=0.955`、`d_b155=1.571`，尖端仍在目标支内，但 b155 的投影深度 >1.5、`inside=True` | `_competitor_captured` 只看竞争支投影深度/inside，会把“贴壁重叠”虚报成已被竞争支捕获 | 判据改为**深度 ≥0.50 且 `dS < dT − 0.05`**（尖端离竞争支中心线明显更近）；缺失距离观测不认证 | 离线 R01/R02；v9 b137 J1 阶段未再误报，第 138 步正常进入 b156 |
| C13 | v7 b137 J3 阶段长时间 `prac[J3]:creep` 不推进（v8 同段 272–361 共 90 步） | 深度确认只要求目标支深度 ≥2.0，贴壁（`inside=False`）时反复“重对齐”，无法认证进入 | 新增 `_deep_entry_ok`：深度 ≥2.0 **且** `dS−dT ≥0.30` 即认证进入 | 离线 R03；v9 第 363 步 J3 持续进入 b137 |
| C14 | v7 b131 第 261 步 `release` 后第 300 步 `roll`，弧长 78.46→77.84，尖端被拉回竞争支 b154 | release 之后在目标支已有深度时仍执行滚转，滚转把尖端带出目标支 | `_after_release`：目标支深度 >0.25 时不再滚转，直接 `approach2` | v8 b131 仍在第 301 步退出 b154 → **该修复不足，缺陷保留**（见“未完成”） |
| C15 | v7 b49 J1 阶段 release→deep_retract→roll→approach2 连续 3 轮（v8 同段 130–261），无任何进展判据 | 恢复循环只受单一预算约束，重复无效尝试不会被提前终止 | `_account_progress`/`_next_attempt`：连续 2 次无进展强制深回撤；≥4 次重试或 2 次深回撤 → `j2_no_progress:<name>` 停止 | 离线 R11/R14；v8 b49 仍以 `j2_search_exhausted:J1` 结束（搜索预算先耗尽，未触及新判据） |
| C16 | v7 b137 J2 `release_done` 时目标支深度已 >0.55，但尖端已在目标支内 | 把目标支深度也当作“能否再次推进”的门控，会把成功路径判成未退出 | `_competitors_clear` 只对**竞争支**门控（目标支不参与）；另设 `_outlets_clear` 保留“目标支+竞争支全清”语义用于 release 完成判定 | 离线 R04–R07、R15、R16；v9 J2 在 5 轮 release 后正常 `j2_restore` |
| C17 | 上次真实运行在 eval 阶段因 `_unit` 未导入中止 | 控制器依赖未显式导入 | 从 `controller_v3` 显式导入 `_unit`；`tests/test_replay_trajectories.py` P04 增加未定义名字静态检查 | P04 PASS；v9 全程无异常 |
| C18 | v7 b137 因安全锁存中止时，最后一步子步数 <44、且最后一条子步 `ok=false` | 认证工具把“锁存导致的截断/单条 unsafe”误判为计数错误与漏检；多分岔路线中“离开 J1 目标支去进入下一路线分支”被误判为 J1 失败 | `verify_run.py`：锁存截断不算子步计数错误；锁存时允许唯一 unsafe 子步；分岔判据按路线顺序与目标支切换处理 | 对 v9 全 14 项 PASS；对 v7 b137 仍判 FAIL（锁存本身不可通过） |
| E13 | 2026-12-08 22:16 v9 首次启动即报 `ModuleNotFoundError: No module named 'eve_bench'` | 启动未加载工程环境（缺 `source activate.sh`） | 启动前必须 `source endovascular/activate.sh`；失败目录为空、未产生脏数据 | v9 22:17 重启成功，`run_meta.argv`/`versions.json` 记录完整 |

---

## 未完成 / 未验证（不并入上表）

- **branch_131 J3 进入后的保持**：v8 第 194 步持续进入 b131，第 301 步退回 b154；
  C14 的修复不足，需针对“J3 release→approach2 的出口清理与滚转相位”继续定位；
- **branch_49 J1 进入**：v7/v8 三次恢复循环均未满足进入判据，且两次运行逐步完全一致；
- branch_75 / branch_22 / branch_51 / branch_116 / branch_37 统一参数长程未运行；
- 胶囊细化间隙为负（最小 −1.142 mm）但 `capsule_refined_pass` 全为通过，
  与 v7 b137 `safety_latch` 的触发口径需要单独审计（不改冻结安全模型）；
- 导管 `xtip=0.009 mm` 插值梁为空（F-A01）：只做最小复现，不修改冻结模型；
- `SimulationMP` + 真实 SOFA 后端仍未验证（沿用上一轮结论）。
