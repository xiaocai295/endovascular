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

## F-A04 待定：branch_137 统一长程运行

- 运行：`dev_branch_137_full2`（进行中）
- 若出现分叉进入失败/无净推进/安全锁存，将在本节记录：
  失败步、弧长、横向偏差、模式、动作、最小安全间隙、
  竞争支深度与重试预算消耗。
- 若成功，本节标记为“无长程失败”，并保留完整轨迹。
