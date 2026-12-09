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
  branch_131/branch_75/branch_49/branch_22 均未运行。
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
- 遗留：胶囊 `min_gap` 可为负（v9 最小 −1.142 mm）而细化整体判通过，
  两者口径关系需要单独审计。

## F-A16 branch_131 在 J3 进入后被拉回竞争支（v7/v8 同一失败）

- 运行：`results/final_b131_v8`（v7 表现相同）。
- 事实：J1（b155）第 128 步、J2（b154）第 141 步、J3（b131）第 194 步
  均取得“连续 3 步领先 ≥0.15 mm”的持续进入证据；但第 301 步最近分支
  回到 b154，`verify_run.py` 判 `J3:left_target@301->b154`。
- 过程：J3 阶段 238–369 步共 5 轮 release（243–249、262–264、290–296、
  321–340（其中 322–339 升级为 deep_retract）、368–369 被停止打断）
  与 approach2（251–260、266–288、298–320、345–367），341–344 还执行了 roll；
  最终 `j2_search_exhausted:J3`，弧长 77.372 mm、距目标 17.391 mm。
- 判定：失败层次在**进入后的保持**（release 后出口清理、approach2 期间
  “材料进、尖端退”），不是进入评估本身，也不是物理/安全层。
- 处理：保留证据；`_after_release` 已改为“目标支深度 >0.25 时不滚转”，
  但 v8 仍在第 301 步退出，说明该修复不足，缺陷保留待下一轮定位。

## F-A17 branch_49 J1 无法持续进入（v7/v8 逐步完全一致）

- 运行：`results/final_b49_v8` 与 `final_b49_v7`。
- 事实：两次运行均为 261 步、11,484 子步、最终弧长 60.100 mm、
  距目标 21.317 mm、`j2_search_exhausted:J1`，状态分布
  NORMAL 90 / CROSSING 77 / RELEASE 68 / REALIGN 26 完全相同。
- 过程：J1 预处理 creep（117–126）→ `pause_realign`（127–129）→
  release（131–137）→ deep_retract（138–166）→ roll → approach2（172–194）
  → release（196–202）→ roll → approach2（208–230）→ release（232–238）
  → roll → approach2（244–261）结束；三轮循环均未满足进入判据。
- 判定：v8 的恢复改动没有改变该路径的任何决策，属于**未覆盖的失败模式**；
  J1 搜索预算先耗尽，新的 `j2_no_progress` 判据未触及。
- 处理：不作路径专用调参；作为下一轮的首要缺陷（J1 进入判据与竞争支
  出口清理）。

## F-A18 b137 v8 被墙钟预算截断（非控制/物理失败）

- 运行：`results/final_b137_b3_v8`，385 步 / 16,940 子步后
  `stop_reason=wall_budget`（470 分钟）。
- 事实：该运行 J1/J2/J3 全部通过独立认证的持续进入判据（V08 PASS），
  无安全锁存、`unsafe=0`，停在弧长 101.348 mm、距目标 16.550 mm。
- 判定：纯资源预算问题。处理：**只**把运行预算放宽为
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
