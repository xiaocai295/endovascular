# NEXT_RUN_PLAN — 后续运行计划与可直接续跑的配置

## 1. 当前正式 run

| run_id | 模式 | 配置 | 预算 | 用途 |
|---|---|---|---|---|
| `A_wrong_exit_b137_r2` | handoff | `configs/tal_wrong_exit.json` | 320 步 / 520 min | **已完成**：交接 step 201（b48 depth 2.511），退出无响应 → `competitor_exit_no_response`（见 `FAILURE_ANALYSIS.md` F-10） |
| `B_full_b137_r2` | tal | `configs/tal_b137_full.json` | 550 步 / 620 min | branch_137 完整长程（J2 已通过，向 J3/目标推进） |
| `A_wrong_exit_b137_v31` | handoff | `configs/tal_wrong_exit_v31.json` | 320 步 / 520 min | **第三槽位**：v3.1 单因素对照（`exit_adjust_mode=cath_support`），同一 A_phase 回放与同一交接判据 |

启动命令（可原样复现）：

```bash
cd /data1/wangtao/lerobot_training/endovascular
PDIR=diagnostics/dual_device_bifurcation_mechanism_v3
V3_REPLAY_RUN=$PWD/diagnostics/practical_long_range_navigation_v2/runs/A_phase \
MAX_STEPS=320 MAX_WALL_MIN=520 V3_REPLAY_TOL_MM=0.05 \
  $PDIR/launch_v3.sh A_wrong_exit_b137_r2 handoff tal_wrong_exit.json

MAX_STEPS=550 MAX_WALL_MIN=620 \
  $PDIR/launch_v3.sh B_full_b137_r2 tal tal_b137_full.json

V3_REPLAY_RUN=$PWD/diagnostics/practical_long_range_navigation_v2/runs/A_phase \
MAX_STEPS=320 MAX_WALL_MIN=520 V3_REPLAY_TOL_MM=0.05 \
  $PDIR/launch_v31.sh A_wrong_exit_b137_v31 handoff tal_wrong_exit_v31.json
```

## 2. 第三槽位（按 A/B 结果分支）

| 条件 | 首选实验 | 目的 | 预算 |
|---|---|---|---|
| A 成功、B 成功 | `branch_75` 跨路径（`tasks/task_C_branch_75.json`，`endgame_from = L−8 = 93.4569`） | 冻结方法跨路径迁移 | 450 步 / 480 min |
| A 成功、B 未达目标 | branch_137 复验（同 seed 或 seed=1） | 区分"预算/单次随机"与"方法失败" | 550 步 / 620 min |
| A 失败于退出 | v3.1 退出策略变体（见 §3） | 单一根因对照（退出机制） | 320 步 / 520 min |
| A 失败于重对齐 | v3.1 相位策略（`push_steps`/`psi` 单因素） | 区分相位与退出 | 320 步 / 520 min |
| 预算不足 | 不启动；归档并给出续跑配置 | 遵守 18 h 墙钟 / 36 进程小时 | — |

## 3. 已预留的 v3.1 变体（未运行，不改变 v3 结论）

若 A 以 `competitor_exit_no_response` 失败，最小单因素变体为：

```text
exit_adjust_mode = "cath_support"   # 当前 v3 为 "roll"
  调整段：3 步导管前进（v_c=+4.0 mm/s，缩短自由段/卸载折叠）
  然后继续分段回撤（露出量 ≤3.2 mm 时协同回撤）
其余参数不变
```

假设：错误支内"材料回撤但尖端/深度无响应"的根因是自由段折叠把回撤行程吸收；
导管前进可缩短自由段，使回撤传递到尖端。该假设与 v3 的"滚转调整"互斥，
可用单次对照区分。

## 4. 跨路径统一参数规则（不得逐路径调参）

```text
endgame_from = max(0, L − 8 mm)          # 取代固定 111.084（branch_137）
max_nav_steps = ceil(L / 0.30) + 120     # 覆盖停靠/恢复余量
max_wall_min  = 1.6 × 预估（按 70 s/步）
TAL 全部阈值/预算保持不变
```

branch_75：`L=101.4569` → `endgame_from=93.4569`，`max_nav_steps=459`。

## 5. 复现与审计清单

每个正式 run 必须齐备：

```text
versions_v3.json / resolved_config.json / run_meta.json / preflight.json
run_nav.json / actions.csv / progress.npz / safety_trace.csv / health.jsonl
tal_events.json / tal_episodes.json / control_ownership_final.json
versions_final_v3.json / heartbeat.json / stdout.log / stderr.log
SHA256SUMS.txt（make_sums_v3.sh）
```

## 6. 禁止事项（继续有效）

- 不直接写 DOF、不设置尖端坐标、不关碰撞、不放宽安全容差；
- 不修改冻结物理与参考路径/目标；
- 不为提高成功率而事后改阈值；单次修复只针对一个根因；
- 不无限重试；同一失败模式连续两次后必须换可区分假设。
