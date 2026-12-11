# 方法定义与成熟方法复用（M0–M3）

本文件定义 M0–M3、参考研究的使用方式、修改文件与参数。所有动作仍为四维
基端命令；不新增横向自由度，不直接写器械节点，不修改物理/安全参数。

## 1. M0：冻结 v9 原方法

M0 是 `diagnostics/unified_long_range_navigation_v1/` 中已冻结的
`UnifiedController` 与其全部参数（`UNIFIED_CONTROLLER_DEFAULTS`、
`RECOVERY_DEFAULTS`、`both/2.5 mm`、`policy_hash`）。

真实长程结果（不再重跑，作为对照基线）：

| 运行 | 结果 | 关键事实 |
|---|---|---|
| `final_b137_b3_v9` | PASS | 423 步，距目标 1.999 mm，J1/J2/J3 严格进入 |
| `final_b75_v9` | PASS | 444 步，距目标 1.981 mm，J1/J3 快速穿越 |
| `final_b116_v9` | FAIL | J2 进入竞争支 b153，`j2_search_exhausted:J2` |
| `final_b22_v9` | FAIL | J3 进入竞争支 b41，`j2_search_exhausted:J3` |
| `final_b131_v8` | FAIL | J3 从未严格进入，口部卡滞 |
| `final_b49_v8` | FAIL | J1 竞争支已退出，但未恢复有效推进 |

M0 的缺陷与证据见 `AUDIT.md` §4。

## 2. M1：必要基础判据修复（保留原方向控制与恢复机制）

M1 只修判据与记账，不新增搜索层级。逐项对应任务 §4：

| 编号 | 修复 | 实现位置 | 默认/行为 |
|---|---|---|---|
| M1-1 | 竞争支进入/退出阈值不重叠 | `ResearchController._competitors_clear` | enter=0.50，exit=0.40，连续 `sib_exit_frames=3` 帧 |
| M1-2 | 竞争支未退出时动作权限一致 | `ResearchController._j2_step` | `approach`/`enter` 捕获即 `release`；不再正向推进 |
| M1-3 | 禁止单帧进入认证 | `ResearchController._j2_success` / `_entry_confirm` | 连续 `enter_steps=3` 帧；不足退回 `enter` |
| M1-4 | 分岔口部推进受阻盲区 | `ResearchController._jam_now` | 深度∈[0.10, 0.45)、`dT−R ≥ −0.05`、口部 ±0.5/1.0 mm、进给≥0.22/弧长≤0.10 |
| M1-5 | 恢复预算遗漏 | `ResearchController.step` / `_account_action` | script/jr/ego/j2 动作统一计入 `_rec_cum`（不重复） |
| M1-6 | 无进展统计相位语义 | `ResearchController._account_progress` | push / exit / reestablish 分相；只有 push 计入停止 |
| M1-7 | 快速穿越漏判 | `research_monitor.ResearchEntryMonitor` | 连续 3 帧 **或** 目标支累计深度 ≥1.0 mm（且距离优势+完整性） |
| E1 | 三帧确认时间戳 | `entry_eval_research` | 认证时间取连续 3 帧的第 3 帧；退出取 3 帧窗口第 3 帧 |
| E2 | 最后一次竞争支后的重进入 | `entry_eval_research` | 只认 `record_step > last_competitor` 的确认 |
| E3 | 逐步正向材料进给 | `entry_eval_research` | 窗口内每步 `v>0.05, feed>0.05, ds>0` |
| E4 | 竞争支观测完整性 | `entry_eval_research` | 退出候选/确认帧必须包含全部竞争支且深度有限 |

M1 **不改变**：分叉前预处理、速度调制、导管跟随、roll/release/deep_retract
的基本动作取值、安全层、物理。

## 3. M2：目标方向反馈 + 有限交替滚转搜索 + 试探推进 + 响应记忆

M2 只在 M1 无法恢复时启用，复用既有 `roll/push/eval/release/approach2`
相位，不新建第二套状态机。

### 3.1 目标支方向反馈

- 方向依据：目标支口部切向 `BranchGeom.T[0]` 与尖端钩头方向 `bend` 的
  `roll_error`（不是静态解剖角，也不是参考路径前视方向）。
- 在分叉前 3 mm 内，若 `|err| > 0.35 rad` 且当前动作在正向推进，则：
  - 暂停进给；
  - 用 `w = clip(-0.8·err/(|g_est|·dt), ±2.5 rad/s)` 做纯滚转；
  - 每个分岔最多 4 步，之后交回原 `creep`。
- `g_est` 来自候选滚转后的 `Δerr/Δroll` 在线估计；未知时按 `-sign(err)` 给
  首个候选方向。

### 3.2 有限交替滚转搜索

候选固定为 6 个（每分岔最多 2 轮）：

| # | 指令滚转 | 幅值 | 步数（2.5 rad/s, dt=0.132） |
|---|---|---|---|
| 1 | `+base·2.5` | 0.60 rad | 2 |
| 2 | `−base·2.5` | 0.60 rad | 2 |
| 3 | `+base·2.5` | 1.20 rad | 4 |
| 4 | `−base·2.5` | 1.20 rad | 4 |
| 5 | `+base·2.5` | 1.31 rad | 4 |
| 6 | `−base·2.5` | 1.31 rad | 4 |

`base` 由目标方向误差符号决定。每轮总滚转 ≤6.22 rad；控制器级上限
`max_cum_roll_rad=32 rad` 与 M2 单分岔 `m2_max_roll_rad=8 rad` 双重约束。

### 3.3 试探推进与接受判据

每个候选滚转后执行 3 步 `v_w=0.7 mm/s` 试探（受 `_competitors_clear` 门控）：

- 进入认证：连续 3 帧满足 M1-3 → `j2_success`；
- 接受：`Δdepth ≥ 0.15 mm` **或** `Δs ≥ 0.10 mm` → 回到 `approach2`；
- 竞争支重新捕获：先 `release` 退出，再进入下一候选；
- 拒绝：下一候选。

### 3.4 动作响应记忆

记忆键：`junction | round(s_w,1) | round(depth,1) | omega`。

记录：`Δdepth / Δs / ΔdT / ΔdS / Δroll / roll_gain / verdict`。

规则：同一键已有 `n≥1` 且 `gain<0.05 mm` 时，跳过该候选（近似相同状态下
不重复已明确无效的动作）；状态改变（s_w/depth 变）则重新允许。

### 3.5 搜索预算与停止

- 6 候选 × 2 轮/分岔；
- 单分岔累计滚转 ≤8 rad；
- 控制器级恢复预算（步数/回撤/滚转）仍生效；
- 耗尽 → `m2_search_exhausted:<J>`，不静默继续。

## 4. M3：有限导管支撑位置调整（仅在 M2 失败后）

M3 只允许两个支撑位置，每个位置后只重复 2 个滚转候选：

| 位置 | 动作 | 目的 |
|---|---|---|
| 1 | 导管后退 2.0 mm/s × 8 步 | 增大自由段，降低折叠构型约束 |
| 2 | 导管前进 1.5 mm/s × 6 步 | 增加近端支撑，改善推力传递 |

约束：

- 仍只下发基端命令，经 `validate_action()`；
- 支撑动作计入 `_rec_cum`；
- 受 `VesselSafetyV4`、单步超时、RSS/线程/内存/磁盘守护；
- 两个位置都失败 → `m3_search_exhausted:<J>`。

M3 不默认启用；只有 M2 在局部实验中没有改善时才运行。

## 5. 参考研究与方法复用边界

| 参考 | 核心方法思想 | 本研究实际复用 | 未复用/不复制 |
|---|---|---|---|
| [arXiv:2610.21481](https://arxiv.org/abs/2610.21481) | 中心线图 + 尖端投影得到 progress/deviation/direction；规则控制器做递送、选支、试探、回滚、恢复 | 直接用 `s_w/lateral/d_target/d_sib/roll_error` 构成同一类几何反馈；选支用目标支方向；试探推进与回滚复用现有相位 | 不复制 2D DSA 图像分割与控制阈值；不引入图像管线 |
| [10.3390/bioengineering13080848](https://doi.org/10.3390/bioengineering13080848) | 荧光感知→血管坐标状态估计→分支归属→机器人动作 | 复用“血管坐标状态”口径（弧长/横向/分支归属）；分叉进入按目标支深度+距离优势+拓扑 | 不训练分割网络；不复制冠脉平台参数 |
| [10.1007/s10439-026-04315-2](https://doi.org/10.1007/s10439-026-04315-2) | 器械推进自动化与机械平台设计 | 复用“仅基端驱动、支撑位置影响传递”的工程原则（M3） | 不复制机械结构、材料与动作阈值 |
| [10.1007/s11548-025-03339-8](https://doi.org/10.1007/s11548-025-03339-8) | SOFA 双器械安全导航；安全指标纳入评价 | 复用双器械 SOFA 场景与安全评价口径；坚持安全层独立认证 | **不启动 SAC/PPO/MPC/MPPI/大网络**；不复制其奖励与动作参数 |

结论：M1/M2 的“几何反馈 + 有限滚转搜索 + 试探推进 + 回撤恢复”属于上述
成熟方法的同类思想；本研究只复用思想与现有实现，不复制其他平台的物理参数。

## 6. 修改/新增文件与必要性

| 文件 | 类型 | 必要性 |
|---|---|---|
| `research_controller.py` | 新增 | M1/M2/M3 的唯一实现；继承 `UnifiedController`，不抢占动作权限 |
| `research_monitor.py` | 新增 | M1-7 快速穿越 + 观测完整性；包装而非修改冻结监测器 |
| `entry_eval_research.py` | 新增（复制后修 E1–E4） | 离线认证时间戳/重进入/逐步进给/完整性；冻结 `entry_eval.py` 不动 |
| `runner_research.py` | 新增 | 以库方式复用冻结 runner；只替换控制器类与评价函数 |
| `tools/make_prefix.py` | 新增 | 构建“冷启动 + 真实历史动作前缀”配置与逐步期望状态 |
| `tools/analyze_local.py` | 新增 | 七项局部验收指标 |
| `tools/compare_modes.py` | 新增 | M1/M2 同初始状态对照 |
| `tools/watch_research.py` | 新增（复制后改入口名） | 独立 watchdog 身份校验 |
| `tests/test_research_offline.py` | 新增 | 15 项离线负向/回归测试 |
| `launch/start_run.sh`、`launch/start_watchdog.sh` | 新增 | 独立目录/进程组/日志/STOP/守护 |
| `AUDIT.md`、`METHODS.md`、`EXPERIMENTS.md`、`REPORT.md` | 新增 | 审计、方法、配置与结果记录 |

未修改任何冻结 v9 源文件、任务文件、物理/安全配置或历史产物。

## 7. 关键参数（研究版生效值）

### M1

| 参数 | 值 |
|---|---|
| `sib_enter_depth_mm` | 0.50 |
| `sib_exit_depth_mm` | **0.40**（v9 为 0.55） |
| `sib_exit_frames` | **3** |
| `jam_mouth_min_depth_mm` | 0.10 |
| `jam_mouth_slack_mm` | −0.05 |
| `jam_mouth_back_mm` / `fwd_mm` | 0.50 / 1.00 |
| `traversal_min_mm` / `traversal_confirm_depth_mm` | 1.00 / 1.00 |
| `enter_steps` | 3（复用） |
| `max_cum_retract_mm` / `roll_rad` / `recovery_steps` | 45 / 32 / 260（复用） |

### M2 追加

| 参数 | 值 |
|---|---|
| `m2_roll_omega` | 2.50 rad/s |
| `m2_radii` | 0.60, 0.60, 1.20, 1.20, 1.31, 1.31 rad |
| `m2_push_v` / `m2_push_steps` | 0.70 mm/s / 3 |
| `m2_max_cycles` | 2 |
| `m2_accept_depth_mm` / `m2_accept_arc_mm` | 0.15 / 0.10 |
| `m2_guidance_err_rad` / `win_mm` / `max_steps` | 0.35 / 3.0 / 4 |
| `m2_max_roll_rad` | 8.0 |

### M3 追加

| 参数 | 值 |
|---|---|
| `m3_supports` | 导管 −2.0 mm/s × 8 步；+1.5 mm/s × 6 步 |
| `m3_radii` | 0.60, 0.60 rad |

## 8. 与冻结 v9 的独立性

- 研究版源文件全部在 `branch_recovery_research_v1/`；
- 运行目录写入 `research_manifest.json`、`research_versions.json`、
  `code_snapshot.tar.gz`；
- `research_policy_hash` 绑定研究源码 SHA256、模式、前缀 SHA256 与生效
  recovery 配置；
- 冻结 v9 的 `controller_unified.py` / `runner_unified.py` / `entry_eval.py`
  SHA256 同时记录，便于逐项对账。
