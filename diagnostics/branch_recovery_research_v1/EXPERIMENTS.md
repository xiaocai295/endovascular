# 局部真实物理实验配置（2026-12-10）

## 1. 初始状态构建

不使用 checkpoint 作为动态状态。每个实验进程：

1. 相同 `seed=0` 冷启动；
2. 逐步回放归档 `run_nav.json` 的**已验证动作** `action`；
3. 每一步比较 `arc ≤0.05 mm`、`xtip ≤0.10 mm`、`tip ≤0.10 mm`；
4. 到 `N+1` 决策步校验接管状态（同一容差），然后由 M1/M2 接管；
5. 接管时清零决策层状态（j2/prac/jr/script/ego/预算），保留真实进入监测
   历史；M1 与 M2 从同一物理状态、同一干净决策状态开始。

前缀 JSON 结构见 `prefixes/*.json`，包含 `actions`、逐 step `before` 期望值、
`handover_expected`、`action_sha256`、容差。

## 2. 四条局部实验

| 实验 | 路径 / 分叉 | 归档 | 前缀 N | 接管步 | 状态定义 | 总步预算 | 墙钟预算 |
|---|---|---|---|---|---|---|---|
| b116-A | J2（b156→b48，竞争 b153） | `final_b116_v9` | 195 | 196 | 分叉前正常接近（`prac[J2]:creep`，弧长 77.92 mm，竞争支深度 0） | 315 | 450 min |
| b116-B | 同上 | `final_b116_v9` | 208 | 209 | 已真实进入竞争支 b153（深度 0.806 mm，`entered_competitor` 4 帧） | 328 | 450 min |
| b22-A | J3（b96→b24，竞争 b41） | `final_b22_v9` | 265 | 266 | 分叉前正常接近（弧长 82.17 mm，竞争支深度 0） | 385 | 520 min |
| b22-B | 同上 | `final_b22_v9` | 280 | 281 | 已真实进入竞争支 b41（深度 1.444 mm，`entered_competitor` 多帧） | 400 | 520 min |

每个状态都运行 M1 与 M2，预算完全相同；M1/M2 仅决策层不同。
实验段统一 120 个控制步（前缀之外），用于覆盖 M2 的 6 候选枚举与必要的
释放/重试；该预算在任何接管结果出现之前固定。

### 2.1 真实初始状态数值（来自归档）

| 状态 | `s_w` (mm) | 目标支深度 (mm) | 竞争支深度 (mm) | 进入状态 |
|---|---|---|---|---|
| b116 A（step 195 后） | 77.921 | 0.000 | 0.000 | transition |
| b116 B（step 208 后） | 78.963 | 0.388 | 0.806 | entered_competitor |
| b22 A（step 265 后） | 82.171 | 0.000 | 0.000 | transition |
| b22 B（step 280 后） | 84.055 | 0.555 | 1.444 | entered_competitor |

接管时刻实际值由 `research_events.jsonl` 的 `research_handover` 与
`research_prefix_mismatch.json`（若存在）记录；容差内才继续。

## 3. 运行命令与目录

```
diagnostics/branch_recovery_research_v1/
  prefixes/{b116_A_s195,b116_B_s208,b22_A_s265,b22_B_s280}.json
  results/m1_b116_A_s195 ... results/m2_b22_B_s280
  logs/*.log  *.pid  *.watchdog.log
```

启动脚本：

```bash
bash launch/start_run.sh MODE TASK PREFIX OUTDIR MAX_NAV_STEPS MAX_WALL_MIN TAG
bash launch/start_watchdog.sh OUTDIR TAG
```

每个进程独立：

- 输出目录（非空拒绝启动）；
- `setsid` 进程组 + `nohup`；
- `STOP` 文件（runner 内逐控制步检查）；
- `logs/<tag>.log` 与 `heartbeat.jsonl`；
- 任务配置副本 `task_used.json`；
- `watch_research.py`（60 s 轮询、身份三重校验、stall 1500 s、启动宽限 1200 s）；
- runner 内每步 RSS 4096 MB / 线程 32 / 可用内存 2048 MB / 磁盘 5 GB /
  单步 600 s 守护；
- 线程限制 `OMP/OPENBLAS/MKL/NUMEXPR=1`。

## 4. 并行资源策略

- 初始 4 个 M1 进程；实测每个 `RSS≈633 MB`、`nlwp=1`、`CPU≈100%`（单核）、
  早期步时约 43 s；系统 128 核、1 TB 内存、负载 <1。
- 在实测基础上扩展到 8 个进程（4×M1 + 4×M2），仍只占 8 核、约 5 GB 内存，
  未占满服务器，也未触碰其他用户任务。
- 若出现内存/线程/单步异常，只终止对应实验目录的进程组，不影响其他实验。

## 5. 验收指标（七项分开）

由 `tools/analyze_local.py` 输出：

1. `1_target_first_entry`：接管后首次正确目标支进入（监测器或穿越证据）；
2. `2_competitor_topology_exit`：最后一次竞争支进入后的拓扑一致退出；
3. `3_effective_push_recovery`：退出后的有效推进恢复（3 步因果窗）；
4. `4_target_reentry`：最后一次竞争支之后的目标支重进入；
5. `5_continued_push`：重进入后的持续弧长推进（20 步窗）；
6. `6_full_target_arrival`：完整目标到达（`arrived` 且距离 ≤2 mm）；
7. `7_safety_recovery_cost`：最小间隙、低于容差子步、回撤量、滚转量、恢复步数。

禁止把“退出竞争支”“回撤中被动弧长增加”“单次试探成功”当作目标支恢复。
M1 vs M2 由 `tools/compare_modes.py` 在同初始状态校验后对比。

## 6. 停止条件

- `max_nav_steps` / `max_wall_min`；
- `m2_search_exhausted` / `j2_search_exhausted` / `j2_no_progress`；
- 安全锁存、仿真异常、非有限状态；
- 前缀不匹配（`prefix_mismatch` / `prefix_handover_mismatch`）；
- 重复无效动作 / 无净进展（runner 与控制器双重判据）；
- 资源守护超限。

任何停止都保留完整 `run_nav.json`、`actions.csv`、`safety_trace.csv`、
`heartbeat.jsonl`、`research_events.jsonl`，不删除失败实验。

## 7. 后续（仅在本轮结果支持时）

- b49 J1、b131 J3 的局部实验：复用同一前缀/对比方法；
- b137、b75 成功回归：验证 M1/M2 不破坏已成功路径；
- 失败路径长程：仅在局部机制有效后运行；
- 不自动推送 GitHub。
