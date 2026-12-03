# REPORT — branch_137 最终攻关 v3：继承 D_p2exact、突破 J3、到达固定目标

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 起始 Git HEAD：`c06269fba77998643933434d5b481df7ceea1a16`（与任务给定一致）
- 本轮目录：`diagnostics/practical_long_range_navigation_v3/`
- 历史目录（v1/v2）**只读**，未改动任何历史文件；`git diff` 为本轮唯一新增目录。

---

## 1. 结论摘要

**branch_137 固定目标已到达。** `D2_goal` 在**单次连续真实物理运行**中：

| 项 | 结果 | 门槛 |
|---|---|---|
| `stop_reason` | **`goal_reached`** | — |
| 导丝尖端到固定目标欧氏距离 | **1.9742 mm** | ≤ 2.0 |
| 参考路径进度 | **117.2228 mm** | ≥ 117.0842 |
| 横向偏差 | **0.464 mm** | ≤ 1.0 |
| 最终目标分支 | **b137**（b137 距离 0.46，b85 16.3） | b137 |
| J1 / J2 / J3 | **全部 `sustained_entry=True`**（target_max_arc 77.99 / 97.48 / 117.22） | 三段均需真实通过 |
| 安全 | 最低间隙 **−0.01347 mm**，**0 子步低于 −0.02 mm** | 全子步通过 |
| 规模 | 405 环境步 / 17 776 物理子步 / 8.56 h | — |

- 前 334 步（覆盖 J1、J2 全部及 D 的历史终点 96.135 mm）与 `D_p2exact`
  **逐位一致**（`first_divergence=None`，tipmax 0.00e+00）。
- J2 由与 D 相同的“协同回撤 + 1.32 rad 相位改变 + 低速重推”确认（depth 6.277、
  d_target 0.547）；J3 由准备协议的正常 creep 直接越过（37.5° 转角逐 J2 平缓），
  未触发 J3 恢复模块。
- 全程未修改器械、物理、安全层、参考路径与到达判据；无 DOF 写入、无构型重置、
  无轨迹拼接。

---

## 2. 版本与配置审计

### 2.1 源码版本判定（回应 §3.2 的哈希疑问）

| 文件 | git blob | 说明 |
|---|---|---|
| `practical_long_range_navigation_v2/controller_v2.py` | `922ad20d` | **D_p2exact 实际加载的版本**（as-run） |
| `code_snapshot/controller_v2_fixed.py` | `d34acc6c` | 之后加入 `corridor_tol`/`_sib_depth_ok` 的版本 |
| `practical_long_range_navigation_v2/runner_v2.py` | `6820fc15` | D 实际入口 |
| `code_snapshot/runner_v2_fixed.py` | `b4a3dd9b` | 仅 trace 落盘差异 |

判定依据（不是靠报告描述）：
1. D 的 `run_meta.json` argv 指向 `practical_long_range_navigation_v2/runner_v2.py`，
   该入口 `from controller_v2 import V2Controller`，即 `controller_v2.py`；
2. D 启动时刻（2026-12-02 23:31）该文件尚未包含 `corridor_tol_mm` / `_sib_depth_ok`；
3. 现行 `controller_v2.py` 中 `trial_eval` 仍为 `R+0.10`、`enter` 仍为严格
   `js["inside"]`，与 D 的 J2 记录（trial 1 在 d=0.760 判 inside、enter 在 d=0.76
   未确认而超时）完全一致。

### 2.2 本轮固定版本

- `controller_v3.py` = `922ad20d`（D 的 as-run 版本）+ J3 泛化；
  所有新增行为由**逐分叉开关**控制，J2 的开关取值与 D 完全一致；
- `runner_v3.py` 在启动时写入 `runs/<run>/versions.json`：解释器、controller/runner
  绝对路径与 SHA256、继承的 `PracticalController`/`MPController` 模块、
  全部 `PRAC_*`/`J2_*`/`J3_*` 环境变量、逐分叉生效参数；
- 冻结任务 JSON 与 v2 逐字节相同（`tasks/task_A_branch_137.json`）。

### 2.3 实际生效配置（与 D 一致）

`PRAC_ACTUATOR=both`、`PRAC_CATH_EXPO=2.5`、`J2_PLAN=phase`、`J2_HANDOVER=jam`、
`J2_ROLL_RAD=1.31`、`J2_MAX_STEPS=132`、`--seed 0 --endgame-from 111.0842232882729`；
seed=0 初始旋转 `[4.002148315014479, 1.6951199159934145]`、3002 碰撞点。

---

## 3. D 成功前段的恢复与校验

- 冒烟 run（4 步）与 D **逐位一致**：`first_divergence=None`（maxdiff ≤ 1e-9）。
- 正式 run 用 `analysis/check_prefix.py` 每 10 分钟自动比对，
  检查点：step 106 / 107（滚转探针）/ 140 / 175 / 187 / 188 / 200 / 226 / 255
  （J2 成功）/ 290 / 300 / 320 / 333（96.135 mm）。

（正式 run 的逐位比对结果见 §6）

---

## 4. D 停止前状态与 E/F 末段诊断

### 4.1 D 停止前 22 个环境步（step 312–333）

| 指标 | 观测 |
|---|---|
| 控制模式 | 全程 `prac[J3]:creep`，无 `probe/align/pause_realign` |
| 参考弧长 | 92.663 → **96.135 mm**，稳定 +0.158 mm/步 |
| 材料进给 | 导丝 97.30→102.84，导管 93.83→99.09，**同步跟随** |
| 露出量 | 3.47–3.75 mm（稳定，无追赶异常） |
| 基端旋转 | 8.65 rad 恒定（无滚转介入） |
| 真实尖端 | 持续沿 b153→J3 方向前进，`d137` 与 `d85` 同步由 5.10 降到 1.84 mm |
| 横向偏差 | 0.64–0.68 mm |
| 安全检查 | 间隙 +0.008…+0.017 mm，全部通过 |
| 目标距离 | 22.34 → 19.87 mm |

结论：**D 停止时仍在稳定向 J3 推进，没有任何停滞、无 b85 偏离趋势、无导管过度追赶**；
停止原因是 400 min 墙钟预算（`wall_budget`），不是机械或策略障碍。
因此 J3 采取“先正常推进、受阻再介入”的分级策略（§6.2），不做预先大幅修改。

### 4.2 E/F 末段

- `E_tol` 在 step 237 停止于 `measure_pos`（J3 准备段的 probe 阶段），arc 90.608；
- `F_goal` 多跑 15 步，但多出的步数全部消耗在 `probe_neg / measure_neg / creep`
  早期（arc 在 90.51–90.57 之间往返，probe 正负推拉本身不产生净弧长），
  因此**没有增加最大路径进度**——与“预算/机制差异”无关，是 J3 准备协议的
  零净位移阶段。

---

## 5. 本轮工程修正（只服务 J3/到达，不动 J1/J2）

| 项 | 修正 |
|---|---|
| J3 泛化 | 局部恢复模块从 `names=("J2",)` 扩展为逐分叉表；J3 用任务 JSON 的 arc/target/competitor/中心线，独立历史、独立预算、独立计数 |
| 进入判据 | `trial_eval` 与 `enter` 统一走 `_corridor_ok(d ≤ R + tol)`；`tol>0` 时强制要求安全层通过；新增 `require_sustained`（连续净推进） |
| 第二确认口径 | 深度 ≥ 3.5 mm + 安全通过 + 领先竞争支 ≥ 0.30 mm + 尖端运动方向与支轴 ≤ 45°，**不放宽走廊半径** |
| 回撤四态 | `exit_confirmed / partial_release / release_timeout / release_no_response`；J3 要求**全部支口深度 < 0.55** 才算退出；部分/超时用半角滚转 |
| 进入超时 | J3 不再主动回撤，改为有限刷新继续推（≤2 次），避免丢掉已进入的好构型 |
| 双器械保护 | 回撤时露出量 ≤ 3.2 mm 则导管同步回撤；禁止导丝缩进导管 |
| 监控 | `stop_session` 三参数调用修正；STOP 只在首次创建（计时不被刷新）；新增进程小时上限；墙钟到达后先 STOP 再退出 |

离线回归（`tests/test_j3_machine_offline.py`，PASS）：

- J3 受阻可触发（含分叉前 0.8 mm 内未入支的受阻）；
- 竞争支仍在支内时**不会**记录 `exit_confirmed`；
- 回撤超时记录为 `release_timeout/no_response`，不记为成功；
- 进入超时按配置 `enter_refresh`（不主动回撤）；
- 静止 0.02 mm 不算持续进入，0.4 mm 才算；
- 距 J3 8 mm 的远离投影**不触发**恢复。

---

## 6. 正式运行 D2_goal

### 6.1 到达轨迹（关键检查点）

| step | arc (mm) | 目标距离 (mm) | 横向 (mm) | 模式 | 说明 |
|---|---|---|---|---|---|
| 107 | 60.366 | — | — | `prac[J1]:probe_pos` | 与 D 逐位一致（rot 5.3749，含导管同滚） |
| 141 | 70.461 | 37.61 | 0.52 | `push` | J1 通过 |
| 187 | 79.381 | — | — | `j2_begin` | 受阻接管，depth 0.991、d_target 0.909（与 D 同值） |
| 211 | 82.172 | — | — | `eval_enter` | 单次滚转后 depth 3.646（+2.482 mm） |
| 255 | 84.605 | — | — | `j2_success` | depth 6.277、d_target **0.547** |
| 281 | 90.478 | 24.62 | 0.50 | `prac[J3]:probe_neg` | J3 准备段（与 D 同值） |
| 336 | 96.705 | 19.46 | 0.66 | `prac[J3]:creep` | **超越 D 的历史最远点 96.135** |
| 351 | 99.532 | 17.56 | 0.58 | `prac[J3]:creep` | **J3 通过**：b137 0.61 / b85 1.77 |
| 361 | 100.690 | 16.77 | 0.55 | `push` | J3 准备结束，恢复正常导航 |
| 386 | 107.312 | 11.63 | 0.40 | `push` | b137 0.49 / b85 9.06 |
| 396 | 114.343 | 4.69 | 0.28 | `push` | 末段（`endgame_from_s=111.084` 已生效） |
| 404 | **117.223** | **1.974** | **0.464** | `push` | **goal_reached** |

### 6.2 分叉证据（`analysis/entry_evidence_v3.json`，±12 mm 邻域 + 连续中心线段投影）

| 分叉 | 结论 | 目标支 | 最大局部深度 | 合格帧 |
|---|---|---|---|---|
| J1 | **PASS** | b156 | 11.35 mm | 41 |
| J2 | **PASS** | b153 | 12.21 mm | 58 |
| J3 | **PASS** | b137 | 11.68 mm | 5 |

runner 独立复核：`J1 target_hold_steps=40 / J2=165 / J3=61`，
`left_target_after` 三段均为空（从未离开目标支）。

### 6.3 J3 处理

D 停止前仍在稳定推进（§4.1），因此没有预先修改控制。实际运行中 J3 采用
**第一级：原正常导航**——准备协议的 creep（0.7 mm/s）在 37.5° 分叉处直接进入 b137，
b85 距离由 1.35 增大到 9.06；J3 局部恢复模块全程未触发（`j2_begin` 仅出现 J2 一次）。
这与 J2（85°）需要相位恢复形成清晰对照，说明恢复机制按实际几何需要触发，而不是机械套用。

### 6.4 末段

`endgame_from_s = 111.0842`（= L − 8）在 step ~390 生效；末段仍以 `push` 前进，
目标距离由 4.69 → 1.974 mm，横向 0.28 → 0.464 mm，无“刚过 J3 就冻结导管”的问题。

---

## 7. 安全与资源

### 7.1 安全审计（`run_nav.json` summary 原字段）

| 项 | 值 |
|---|---|
| 物理子步 | 17 776 |
| 最低表面间隙 | **−0.013471 mm**（> −0.02） |
| 负间隙子步 | 98（集中在 b153/b137 窄管段，均未超限） |
| 低于 −0.02 mm 的子步 | **0** |
| 连续实体局部精化 | 215 次，**失败 0 次** |
| 胶囊采样峰值/上限 | 4 020 / 动态上限，绑定 0，中止 0 |
| 安全锁存 | 无未处理锁存 |
| 末段认证状态 | 最后一步安全 ok，`goal_reached` 即在该状态下成立 |

### 7.2 资源与预算

| 项 | 值 |
|---|---|
| 正式进程 | 1 个（D2_goal），每进程 1 线程 |
| RSS | 0.62–0.75 GB |
| 系统可用内存 | ≥ 960 GB；Swap 0 |
| GPU | 未使用（`CUDA_VISIBLE_DEVICES=""`，监控采样 0 MB） |
| 磁盘 | ≥ 480 GB 可用 |
| 单步耗时 | 均值 76.3 s |
| 本轮墙钟 | 13:16 审计开始 → 22:22 运行结束 ≈ **9.1 h**（≤ 14 h） |
| SOFA 进程小时 | D2_goal 8.56 h + 冒烟 0.1 h + 一次 5 步重启 0.15 h ≈ **8.8 h**（≤ 24 h） |
| 并发正式进程 | 1（≤ 2） |
| 资源阈值触发 | 无 |
| 遗留进程 | 无（monitor 在 run 结束后自行退出，prefix watcher 已停止） |

---

## 8. 收口问答

1. **是否准确复现 D_p2exact 的实际成功版本？** **是**。
   `controller_v3.py` 以 D 实际加载的 `controller_v2.py`（git blob `922ad20d`）为基线，
   新增行为全部由逐分叉开关控制且 J2 取值与 D 一致；`versions.json` 记录
   controller/runner 绝对路径与 SHA256、继承模块与全部环境变量。
   实测：前 **334 步逐位一致**（`first_divergence=None`），含 step 107 滚转探针、
   J1、J2 接管（79.3808368）与 J2 全部相位（188/189/192/193/201/202/206/211/212/235/236）。
2. **J1、J2 是否保持真实通过？** **是**。J1：target_max_arc 77.99、hold 40 步；
   J2：`j2_success`（depth 6.277、d_target 0.547、d_sib 6.18）、hold 165 步。
3. **是否真实通过 J3？** **是**。step 351 时 b137 0.61 mm / b85 1.77 mm，
   `sustained_entry=True`、hold 61 步、target_max_arc 117.22；
   `entry_evidence_v3.py` 判 PASS（最大局部深度 11.68 mm）。
4. **是否最终到达 branch_137 固定目标？** **是，`goal_reached`**：
   距固定目标 **1.9742 mm**、弧长 **117.2228 mm**、横向 **0.464 mm**、目标支 b137。
5. **最终成功或失败的直接原因？** 成功。直接原因：(a) 精确复现 D 的前缀（含
   `PRAC_ACTUATOR=both`）；(b) J2 沿用 D 的“协同回撤 + 1.32 rad 相位 + 低速重推”；
   (c) J3 几何更平缓（37.5° vs 85°），准备协议的正常 creep 即可通过，不需要额外恢复；
   (d) 末段阈值改为 L−8，末段未被提前冻结。
6. **是否始终使用同一套固定器械及物理配置？** **是**。B 型 R1.0/72°、导丝 0.203/导管 0.500、
   原始刚度、181 848 面网格、Triangle+Line+Point / Sphere+Line、dt=0.003×44、
   LCP 1e-4/3000、VesselSafetyV4（−0.02/0.02）、seed=0 初始旋转
   `[4.002148315014479, 1.6951199159934145]`、3002 碰撞点。
7. **是否存在轨迹拼接、DOF 写入或构型重置？** **没有**。单进程、单场景、从入口冷启动，
   连续 405 步；无 DOF/位置写入、无状态重初始化、无历史轨迹拼接。
8. **是否全程满足原始安全认证标准？** **是**：17 776 子步中 0 个低于 −0.02 mm，
   最低 −0.01347 mm；局部精化 215 次 0 失败；胶囊预算未绑定、未中止；无锁存。
9. **本轮实际消耗？** 墙钟约 **9.1 h**；SOFA 进程小时约 **8.8 h**（预算 14 h / 24 h）。
10. **是否存在遗留进程或资源异常？** 无：run 结束后 monitor 自行退出，prefix watcher 已停止，
    无 GPU/Swap/内存/线程异常，未触碰其他用户任务。
11. **哪些代码可作为后续统一工程基线冻结？**
    `controller_v3.py`（J2/J3 逐分叉局部恢复、四态回撤、统一走廊+安全口径、双器械保护）、
    `runner_v3.py`（`versions.json` 版本锁定 + 统一归档 + STOP 通道）、
    `launch_v3.sh`（显式固定 `PRAC_ACTUATOR=both` 与全部分叉参数）、
    `monitor_v3.sh`（STOP 计时不被刷新、进程小时上限）、
    `analysis/check_prefix.py`（前缀漂移早期发现）、`analysis/entry_evidence_v3.py`（±12 mm 邻域证据）。

---

## 9. 产物

- `REPORT.md`（本文件）
- `controller_v3.py` / `runner_v3.py` / `launch_v3.sh` / `monitor_v3.sh` / `start_monitor.sh`
- `code_snapshot/`：以上源码副本 + 依赖模块清单 + `git_diff_tracked.patch`（空 = 未改已跟踪文件）
- `runs/D2_goal/`：`run_nav.json`、`actions.csv`、`run_nav.npz`、`safety_trace.csv`、
  `preflight.json`、`run_meta.json`、`timing.json`、`entry_states.jsonl`、`j2_events.jsonl`、
  `j2_final_state.json`、`health.jsonl`、`progress.json`、`versions.json`、`checkpoints.json`
- `runs/smoke_v3/`：4 步确定性冒烟（与 D 逐位一致）
- `analysis/`：`entry_evidence_v3.py/.json`（±12 mm 邻域、双口径）、`check_prefix.py` +
  `prefix_watch.log`、`summary_table_v3.py/.md`、`jx_trials.py/.md`、`stat.sh`
- `tests/test_j3_machine_offline.py`（J3 触发/竞争支回撤/超时/持续进入/远离投影，PASS）
- `analysis/curves.png`（路径进度 / 目标距离 / 材料进给-尖端响应三条曲线）
- `logs/`、`runs/_monitor/monitor.csv`（30 s 采样）
- `GIT_STATE.md`、`SHA256SUMS.txt`
