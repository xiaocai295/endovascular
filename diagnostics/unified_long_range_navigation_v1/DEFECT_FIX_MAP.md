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
| C18 | v7 b137 因安全锁存中止时，最后一步子步数 <44、且最后一条子步 `ok=false` | 认证工具把“锁存导致的截断/单条 unsafe”误判为计数错误与漏检；多分岔路线中“离开 J1 目标支去进入下一路线分支”被误判为 J1 失败 | `verify_run.py`：锁存截断不算子步计数错误；锁存时允许唯一 unsafe 子步；分岔判据按路线顺序与目标支切换处理 | 对 v9 全 14 项 PASS；对 v7 b137 仍判 FAIL（锁存本身不可通过）；2026-12-09 用严格化后的 verify_run 重认证 v9 为 16/16 PASS（见 D-04） |
| E13 | 2026-12-08 22:16 v9 首次启动即报 `ModuleNotFoundError: No module named 'eve_bench'` | 启动未加载工程环境（缺 `source activate.sh`） | 启动前必须 `source endovascular/activate.sh`；失败目录为空、未产生脏数据 | v9 22:17 重启成功，`run_meta.argv`/`versions.json` 记录完整 |

---

## E. 本轮（2026-12-09）只读复核与最小必要收口

### E1. 已修复（工具/证据层，不改变 v9 控制行为）

| ID | 缺陷（证据） | 修复 | 离线回归 |
|---|---|---|---|
| D-01 | `tests/test_replay_trajectories.py` P03 的循环体为空（`for r in recs: pass`），只检查“是否出现 j2 停止原因”，即使控制器在竞争支内继续推进也会 PASS | P03 改为逐步检查真实动作权限：竞争支**真实占据**（目标深度 ≤0.25 且竞争支深度 ≥0.50）的 50 个控制步中，正向推进必须为 0；同时要求该构型至少出现 3 次（拒绝空判）；目标支内部的竞争支投影误报（17 步）显式区分 | P03 PASS：占据 50 步、正向推进 0、投影误报 17（全部 `target_depth > 2.0`） |
| D-02 | 分岔进入存在两套口径：runner `_junction_report` 用“投影领先 ≥0.15 mm × 3 步”，`JunctionEntryMonitor` 用“走廊内 + 深度 ≥0.50 + 连续 3 帧”；b131_v8 J3 在前者下“已进入”，后者从未进入 | 新增 `entry_eval.py`：五级分类 `sustained_target / competitor_only / shallow_target / transition_only / no_observation`，并给出竞争支退出后的恢复情况；runner 写入 `strict_entry` + `entry_class` + `entry_eval.json`；`verify_run.py` V08 只认 `sustained_target`，且报告“投影领先但严格未进入”的显式不一致 | P05（v9 三分岔全 sustained）、P06（b131 J3 shallow）、P07（b49 退出未恢复）；v9 V08 PASS，b131/b49 V08 FAIL |
| D-03 | 竞争支深度/距离为非有限值（NaN/Inf）时，`float(x) >= lim` 恒为 False，于是 NaN 被当作“已清空”并放行推进，违反“缺失观测不得认证退出”的既有契约 | `_competitors_clear` / `_outlets_clear` / `_competitor_captured` / `_j2_state` 统一先经 `_finite_or_none()`：非有限值等价于缺失，拒绝认证。**未改任何阈值、相位或动作序列** | R20 PASS（NaN/Inf/目标深度 NaN 全部拒绝）；3 个归档运行 832 条分岔观测中非有限值 0 条 → 对 v9 决策无影响 |
| D-04 | `verify_run.py` 在多处“缺失即默认通过”：`n_below_tol` 缺失按 0、`ok` 非法布尔不计 unsafe、容差硬编码、`policy_hash` 只判存在不复算、心跳只数条数不配对、分岔用投影判据 | 重写为 V00–V14 共 17 项：子步序号必须 0 起连续；`ok`/`n_below_tol` 严格解析；容差必须等于 0.02；胶囊粗略界低于容差必须由精化界认证（V14）；`policy_hash` 必须可复算且与 `controller_effective` 一致；源码与工作区或“历史中包含同一 blob 的提交”比对；心跳逐步成对；守护事件字段必须存在 | v9 16/16 PASS（含复算 `policy_hash=d458faa6…`）；b131/b49 仅 V07 到达与 V08 严格进入 FAIL |
| D-05 | `policy_hash` 只含 controller 链 + 执行器/露出量 + recovery/j2，缺 LRConfig（70 项）、EntryLimits、Practical 协议、CLI 行为参数；`git_dirty=true` 时源码不可检出 | `policy_hash` 升级为 v2（上述全部 + runner/interface/entry_eval 哈希 + 物理指纹），另记 `policy_hash_legacy`（v9 口径，可复算）与 `policy_config_hash`（仅行为配置，跨路径可比），并写确定性 `code_snapshot.tar.gz`（mtime/uid/gid 归零） | 冒烟运行验证 v2 哈希、legacy 哈希、config 哈希与 9 文件快照均可生成；v9 的 legacy 哈希可离线复算为 `d458faa6…` |
| D-06 | `make_regression_results.py` 用 `n_env_steps` 当控制步；状态只有 PASS/FAIL/NOT_RUN/UNVERIFIED，预算截断被记成 FAIL，缺 VERSION_MISMATCH | 控制步改用 `n_control_steps`（回退时标注来源）；`analyze_run.py` 引入 `PASS/FAIL/INCOMPLETE/UNVERIFIED/NOT_RUN/VERSION_MISMATCH` 六级并支持 `--rebuild` 重建 CSV；原 CSV 与各 `verdict.json` 分别备份为 `MULTI_PATH_RESULTS_prev.csv`、`verdict_prev.json` | 13 个长程运行重建：PASS 1 / FAIL 7 / INCOMPLETE 5（b137_b3_v8 由 FAIL 纠正为 INCOMPLETE） |
| D-07 | `watch_run.py` 只在启动时校验一次 PID 身份，随后直接 `killpg`；可能误杀 PID 复用后的其他任务；进程自然退出也写 `watchdog_stop.json` | 每轮循环 + SIGTERM 前 + SIGKILL 前三次复核 `start_ticks`/`cmdline`/`pgid`，并要求 pgid ≠ watchdog 自身进程组；僵尸按已退出处理；`process_exited` 不发信号不写 stop 文件；finalize 期 stall 上限放宽 `--finalize-grace-s` | b75 运行中实测身份校验 `(True,'',24408)`；日志逐轮记录 identity_ok |
| D-14 | b75 的 J1/J3 被监测器判 `shallow_target`（`cnt_target` 只到 2/3），但深度单调增至 2.60/2.52 mm、越过分岔 2.46/2.70 mm、同帧离目标支近 1.67/1.96 mm，最近分支全程为目标支——**快速穿越被 3 帧滞回漏确认** | `entry_eval.py` 增加 `traversed_target`：深度 ≥ `deep_enter_depth`(2.0，冻结参数) + 同帧距离优势 ≥0.05 mm + 越过分岔弧长 ≥1.0 mm + 拓扑归属为目标支；`verify_run` V08 接受该证据并显式记录 `entry_traversal_only`；**控制行为完全未改** | P08（b75 5/5 认证）；P06/P07 证明 b131 的 J3（0.9985 mm）与 b49 的 J1（0.223 mm）仍不放行；v9 仍 3/3 `sustained_target` |

### E2. 已确认但**本轮不修**的控制层缺陷（保持 v9 冻结基线）

| ID | 缺陷（离线复现） | 影响 | 建议的最小修复（须作为新策略版本） |
|---|---|---|---|
| D-08 | 恢复脚本动作未计入统一预算：`recover_L1:micro_retract` 下发 −2.5 mm/s，`_rec_cum["retract_mm"]` 仍为 0（R23） | `max_cum_retract_mm/roll_rad/steps` 低估真实恢复强度；v9 的 12.54 mm 导丝回撤中有一部分不在此预算内 | 把 `V3Controller` 的 script/jr/ego 动作统一送入 `_rec_cum` 记账（纯记账，不改动作） |
| D-09 | 竞争支“进入 0.50 / 退出 0.55”不是滞回对：深度 0.52 mm 同时满足 `_competitor_captured=True` 与 `_competitors_clear=True`（R19） | 0.50–0.55 mm 区间内，依赖 clear 放行的相位会放行；与“退出要比进入更难”的滞回语义相反 | 令 `sib_exit_depth_mm <= sib_enter_depth_mm`（如 0.40），并对 clear 要求连续 N 帧 |
| D-10 | `approach` / `enter` 相位不使用竞争支清空门控：竞争支深度 2.0 mm 时 `_competitors_clear=False`，但仍下发 +0.7 / +0.55 mm/s（R22）；`release` 相位单帧即可 `j2_success`，而 `enter` 需 3 帧（R21） | 门控在四个相位不一致，存在“单帧认证成功”和“未清空仍推进”的路径 | 四个相位统一 `_competitors_clear` 前置；`release` 的成功认证改为连续 `enter_steps` 帧 |
| D-11 | 无进展统计只按窗口净弧长：竞争支退出（先退后回，净 0）与纯空推（弧长恒定）给出同一个 `no_net_progress`（R24） | 无法区分“正在退出竞争支”与“无效空推”，恢复预算可能被正常退出消耗 | `RetryBudget.update_progress` 增加相位标签（push / exit / reestablish），只在 push 相位累计无进展 |
| D-12 | 分岔口受阻判据的深度盲区：b131 J3 实际卡滞深度 0.375 mm < `jam_min_depth=0.45`，且竞争支深度恒 0（B 判据要求竞争支 ≥0.50），两条判据同时不成立，空推 35 步（进给 5.27 mm / 推进 1.24 mm） | 机械卡滞在 0.45 mm 以下不可见；`enter_depth=0.50` 与 `jam_min_depth=0.45` 之间缺少“进给无效”判据 | 受阻判据增加“材料进给 ≥0.22 mm 且弧长增益 ≤0.10 mm 且 `d_target − R > 0`（中心在管腔外）”分支；不引入新层级 |
| D-15 | `JunctionEntryMonitor` 只按“连续 3 帧”确认进入：b75 的 J1/J3 因 `inside_corridor` 在口部抖动而漏确认（F-A21） | 高推进速度下会把真实穿越判成未进入，影响任何以监测器状态为门控的后续逻辑 | 确认条件改为“连续 3 帧 **或** 目标支内累计弧长 ≥1.0 mm”；属状态机改动，需 v10 并重跑 |

## 未完成 / 未验证（不并入上表）

- **branch_131 J3**：已定论为“从未严格进入 + 口部偏心机械卡滞 + 受阻阈值盲区”
  （F-A16），不再描述为“进入后保持失败”；修复属控制行为变更，需新策略版本；
- **branch_49 J1**：已定论为“竞争支已退出（第 165 步后深度清零、exit_verified），
  但退出后未恢复有效推进”（F-A17）；重复运行相同配置无信息量，本轮不再重跑；
- branch_22 / branch_51 / branch_116 / branch_37 统一参数长程未运行；
- 胶囊粗略下界与精化界的口径已定论（F-A15、verify_run V14），不改冻结安全模型；
- 导管 `xtip=0.009 mm` 插值梁为空（F-A01）：只做最小复现，不修改冻结模型；
- `SimulationMP` + 真实 SOFA 后端仍未验证（沿用上一轮结论）。

## F. 2026-12-10 证据层收口（只改评价/认证，不改控制行为）

| ID | 缺陷（证据） | 修复 | 回归/证据 |
|---|---|---|---|
| D-16 | `entry_eval` 的穿越认证在拓扑证据缺失时默认通过：`nearest is None` 也算 `topology_ok` | 拓扑证据必须存在且等于目标支，缺失即 `topology_ok=False`（不可用穿越证据认证）；无 records 的历史运行同样不得通过 | P05–P08 仍成立；无 records 的构造用例返回未认证 |
| D-17 | 分岔观测步号与 `run_nav` 控制步错位：控制器内部计数从 −1 起，滚转标定步再多差 1；b75 实测 272/276 条观测满足 `record_step = entry_step + 1` | 新运行由 runner 写入 `control_step`；历史运行按参考弧长做单调精确匹配（容差 1e-6 mm），输出 `alignment.method/offset_mode/n_unmatched`，对齐不完整写入 `reasons` | 四个归档运行对齐后 `offset_mode=1`、`n_unmatched=0`；认证步统一为控制步口径 |
| D-18 | 分岔评价只看单点进入，缺“必要分支顺序”和“竞争支退出后恢复”的证据 | `entry_eval` 增加：认证步严格递增、到达分岔前 1.0 mm 处最近分支须为上一目标支、进入竞争支后必须最终认证目标支；任一不满足 V08 FAIL | b131（缺 J3）、b49（竞争支未恢复）均被正确判 FAIL；v9/b75 PASS |
| D-19 | `verify_run` 只比较快照文件自身哈希，不校验快照内部源码，且快照损坏只记 reason 不改变认证 | 新增 V15：快照存在时必须自洽（文件哈希 + 9 个成员各自的 SHA256 与 `controller_chain`/`runner`/`interface`/`entry_eval` 归档值一致）；损坏/缺成员 → FAIL | 负向测试：翻转 1 字节后 V15 FAIL、`code_snapshot_corrupt`；原样副本 PASS |
| D-20 | 测试把“已知缺陷复现 PASS”与“功能正常 PASS”混在一起，容易被读成缺陷已修复 | 三个测试套件统一引入 `kind`：`contract` / `regression` / `known_defect`；汇总输出 `by_kind` 与语义说明；R19/R21/R22/R23/R24 标为 `known_defect` | recovery 24（known_defect 5）、contract 7、replay 8；汇总 JSON 含 `test_kinds` |
| D-21 | 报告中把“超出监测器走廊半径”写成“在血管腔外”，口径不严谨 | 统一改为“超出监测器走廊半径（中心线半径模型）”，并明确判定口部受阻依赖进给/推进比 + 深度停滞 + 横向偏差三条证据组合 | `REPORT.md` §6.2、`FAILURE_ANALYSIS.md` F-A16 |
| D-22 | 安全间隙、控制步、累计回撤、分岔认证、版本配置在各文档中口径不一致 | `EXPERIMENT_PROTOCOL.md` §9 给出唯一口径表；`REGRESSION_RESULTS.json` 写入 `metrics_definitions`；控制步统一 `n_control_steps`（`n_env_steps` 为兼容字段） | 汇总脚本与认证工具均按该口径输出 |

| D-23 | 观测编号与执行后记录错位（b116 266/269、b22 295/297） | `decision_step`/`observation_id_before|after`/`aligned_record_step` 四元编号，逐条弧长验证；时序按内部计数 | P09 |
| D-24 | V08 未纳入对齐有效性；恢复用首次认证 | 对齐无效即 FAIL；恢复取最后一次竞争支之后的认证；exit/resume/reenter 分离 | P10 + 六运行 invalid=0 |
| D-25 | V15 读错字段，interface/entry_eval 从未校验 | 从 `policy_payload` 读取；v2 必须 9 成员逐项一致 | P11 + 翻转字节负向测试 |
| D-26 | 统计口径混用（16 运行当成功率、锁存归控制失败、回撤不分全程/局部、旧“未运行”表述、走廊≠管腔、10 mm 普适） | 报告/汇总统一修正，新增 `failure_layer` | `MULTI_PATH_RESULTS.csv` 分布 |

| D-27 | 转向角误用向外射线夹角；并据此宣称小转向支优先 | 导航转向角 = 180°−原值；撤回该说法；四量分列（解剖角/转向角/尖端切向夹角/roll_error） | 六任务修正值表；失败方转向角反而更小 |
| D-28 | 传递率分母含回撤为负、混入失败后信息 | 正向进给累计 + 3/5 步因果窗；不可评价规则 | 可复算值与不可复现数字差异已标注 |
| D-29 | exit/resume 判据过宽（深度阈值即退出、弧长回升即恢复） | 候选/3 帧拓扑退出/松弛/试探/有效推进/重进入六分；b22 退出 304→307 | P07/P10 |
| D-30 | 观测编号未校验；V15 成员集动态构造 | 优先真实子步编号并校验 before/after；V15 固定 9 成员 | P12 / P11 |
