# 源码与物理基线审计（branch_recovery_research_v1）

审计时间：2026-12-10；对象：`endovascular` 工程当前工作区与冻结 v9 基线。
本文件只记录**实际读到的源码与真实归档证据**，不引用未运行的结论。

## 1. 版本与工作区

| 项 | 值 |
|---|---|
| `endovascular` HEAD | `926936d4705092f7d2175fc8d015bc27cf1e3541` |
| 最近提交 | `926936d fix(analysis): 分岔角度按导航转向角修正、正向进给传递率与严格事件语义` |
| 工作区跟踪文件 | 无修改（`git status --short` 仅两条历史遗留未跟踪文件） |
| 正式入口 | `diagnostics/unified_long_range_navigation_v1/` |
| 冻结运行 | `final_b137_b3_v9`、`final_b75_v9`（PASS）；`final_b116_v9`、`final_b22_v9`、`final_b131_v8`、`final_b49_v8`（FAIL） |

研究版不修改上述任何文件；所有新增源码位于
`diagnostics/branch_recovery_research_v1/`，运行目录内另存
`code_snapshot.tar.gz` 与 `research_versions.json`。

## 2. 物理基线（全部冻结，未改）

来自 `unified_long_range_navigation_v1/FROZEN_BASELINE.json`：

| 项 | 值 |
|---|---|
| 器件剖面 / 变体 | `simplified_research_v1` + `wire_tip_b_v1` |
| 物理剖面 | `simplified_sphere_line_v1` |
| `physical_config_hash` | `f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e` |
| 碰撞网格 | 181,848 面，SHA256 `14de5d49…` |
| 导丝 | 0.203 mm，R1.0 mm / 72°，E=423.6 MPa |
| 导管 | 0.500 mm，R2.0 mm / 72°，E=79.4 MPa |
| 时间步 | `dt=0.003 s`，44 子步/控制周期，0.132 s |
| 碰撞 | contact 0.02 mm，alarm 0.5 mm，friction 0.1，`build_lcp=false`，LCP tol 1e-4 / 3000 iter |
| 安全层 | `VesselSafetyV4`，容差 −0.020 mm，采样步长 0.02 mm |
| 执行器 / 导管露出 | `both` / 2.5 mm |

研究版只改变**决策判据与搜索策略**，不改变上表任何一项，也不直接写器械节点、
尖端位置或内部物理状态。动作仍为四维基端命令，经 `interface.validate_action()`
校验后由同一 SOFA 场景执行。

## 3. 活动控制器继承链与实际执行路径

继承链（`ACTIVE_SOURCE_MANIFEST.md`）：

```
LongRangeController (controller_v4.py)
  └─ MPController (controller_mp.py)
       └─ PracticalController (controller_practical.py)
            └─ V3Controller (controller_v3.py)
                 └─ UnifiedController (controller_unified.py)
                      └─ ResearchController / M2 / M3（本研究新增）
```

### 3.1 正常推进与滚转

- `controller_v4.LongRangeController.step()`：计算 `desired_dir(s)`、`roll_error`、
  速度调制、导管跟随门控（`_cath_gate`）、受阻恢复脚本（`script`）与 endgame。
- `desired_dir(s)` 在分叉前会从“前视弦方向”平滑过渡到目标出口方向；
  `roll_error(axis, bend, desired)` 给出钩头方向与期望方向的带符号夹角。
- 速度由曲率、分叉窗口、横向偏差和目标距离共同调制；这些逻辑全部被研究版继承。

### 3.2 分叉前预处理（PracticalController）

`controller_practical.PracticalController._prac_step()`：

1. 分叉前 8 mm 进入 `settle → probe(±2.4 rad/s, 2 步) → measure → align → creep`；
2. `probe` 用于标定滚转增益 `g`；`align` 用 `g` 做有限滚转；
3. `creep` 分段 1.5 / 1.2 / 0.7 mm/s；
4. 导管按露出量跟随。

研究版**不新建第二套预处理**，M1 直接复用；M2 只在该链条之后追加有限的目标
方向反馈（≤4 步/分岔）。

### 3.3 分叉接管与穿越（V3Controller / UnifiedController）

`controller_v3.V3Controller._prac_step()`：

- `_j2_name_at(s_w)` 判断是否在分叉几何窗口 `(arc−1.5, arc+3.5)`；
- `_jam_now(name)` 判断受阻（材料在进给、参考弧长不增、目标深度停滞/竞争支占据）；
- `_j2_start()` 建立分叉状态，`_j2_step()` 执行相位：
  `hold → push/probe → eval → roll → approach2 → enter`，
  失败时 `release → deep_retract → roll → approach2`。

`controller_unified.UnifiedController` 在其上增加：

| 机制 | 位置 | 作用 |
|---|---|---|
| `_competitors_clear` | `controller_unified.py` | 只有竞争支全部深度已知且 <0.55 才允许 roll/push/approach2 |
| `_outlets_clear` | 同上 | release 完成时目标支+竞争支全部清空（严格语义） |
| `_competitor_captured` | 同上 | 竞争支深度 ≥0.50 **且** `dS < dT−0.05` 才判捕获 |
| `_deep_entry_ok` | 同上 | 深度 ≥2.0 且领先竞争支 ≥0.30 时认证进入（贴壁可用） |
| `_after_release` | 同上 | 目标深度 >0.25 时不再滚转，直接 approach2 |
| `_next_attempt` / `_account_progress` | 同上 | 连续无进展升级深回撤；≥4 次重试或 2 次深回撤显式停止 |
| `_finite_or_none` | 同上 | NaN/Inf 等价于缺失，不得认证退出 |

### 3.4 分叉进入观测（MPController / branch_entry）

`controller_mp.MPController.step()` 每步调用 `_update_entry()`：
对每个分叉调用 `JunctionEntryMonitor.update()`，输出
`approach / transition / entered_target / entered_competitor`，
并用 `RetryBudget` 统计同分叉跨事件重试。

`JunctionEntryMonitor.update()` 的确认条件：
`target_inside ∧ depth ≥ 0.50 ∧ 连续 3 帧`；
退出条件：已确认后连续 3 帧不满足。该实现是 v9 的权威进入口径。

### 3.5 离线认证（entry_eval / verify_run）

- `entry_eval.evaluate_entry_log()`：把监测观测按弧长对齐到控制步，输出
  `sustained_target / traversed_target / competitor_only / shallow_target /
  transition_only / no_observation`，并计算退出、恢复推进与重进入事件。
- `tools/verify_run.py`：V00–V15 独立认证；V08 只认 `sustained_target`
  或 `traversed_target`，且要求对齐有效、顺序正确、竞争支进入后最终恢复。

## 4. 已确认缺陷（真实证据支持）

| ID | 缺陷 | 真实证据 | 研究版处理 |
|---|---|---|---|
| D-09 | 竞争支“进入 0.50 / 退出 0.55”阈值重叠 | 深度 0.52 mm 同时 `captured=True` 与 `clear=True`（离线 R19） | M1：exit=0.40，且 3 帧清空 |
| D-10a | `approach`/`enter` 不使用竞争支清空门控 | 竞争支深度 2.0 mm 时仍下发 +0.7/+0.55 mm/s（R22） | M1：捕获即 release |
| D-10b | `release` 单帧即可 `j2_success` | 离线 R21；真实 b131/b49 恢复循环无多帧确认 | M1：统一连续 3 帧确认 |
| D-12 | 分岔口部受阻盲区 | b131 J3：深度 0.375 < `jam_min_depth=0.45`，竞争支深度 0，空推 35 步（F-A16） | M1：口部偏心卡滞判据 |
| D-08 | 恢复脚本动作未计入统一预算 | `recover_L1:micro_retract` −2.5 mm/s 时 `_rec_cum.retract_mm` 仍为 0（R23） | M1：script/jr/ego 统一记账 |
| D-11 | 无进展统计无相位语义 | 竞争支退出与纯空推都记 `no_net_progress`（R24） | M1：push/exit/reestablish 分相 |
| D-15 | 快速穿越被 3 帧滞回漏判 | b75 J1/J3 只到 2 帧，但深度增至 2.60/2.52 mm、越过分叉 2.46/2.70 mm（F-A21） | M1：累计深度 ≥1.0 mm 通道 |
| E1 | 离线认证用首次 `entered_target` 帧作时间戳 | `entry_eval` 取 `min(ds2)`，不是第 3 帧 | 研究版取连续 3 帧的第 3 帧 |
| E2 | 重进入用整条轨迹首次认证 | `reenter = certified_at > base`，首次认证可能在最后一次竞争支之前 | 研究版只认最后一次竞争支之后的确认 |
| E3 | 恢复窗口只看净和 | 含负进给步的窗口仍可通过（净和为正） | 研究版要求逐步 `v>0.05, feed>0.05, ds>0` |
| E4 | 竞争支观测不完整被当作清空 | 缺失竞争支键时 `max()` 只取已存在的项 | 研究版要求全部竞争支存在且深度有限 |

## 5. 成熟方法复用情况（不重复造轮子）

| 现有能力 | 研究版处理 |
|---|---|
| 分叉前 8 mm settle/probe/measure/align/creep | 原样复用；M2 只追加有限方向反馈 |
| 滚转增益标定 `g` | 复用；M2 增加在线 `Δerr/Δroll` 响应记忆 |
| `roll/release/deep_retract/push/eval/approach2/enter` | 原样复用；M1 只收紧门控，M2 在候选搜索时复用这些相位 |
| 导管跟随 `_cath_follow` | 原样复用；M3 才有限调整支撑位置 |
| `JunctionEntryMonitor` + `RetryBudget` | 复用；研究版包装监测器增加累计深度与完整性证据 |
| 资源守护 / 单步超时 / 安全锁存 | 原样复用 runner 的实现，不改阈值 |

**没有**新增与既有控制器抢占动作权限的第二套控制器：研究版是
`UnifiedController` 的子类，所有动作仍由同一条 `step()` 链产生。

## 6. 未修改项（冻结声明）

- 血管碰撞网格、视觉网格、解剖拓扑；
- 导丝/导管构型、直径、材料、自然预弯；
- `simplified_research_v1 + wire_tip_b_v1`、`simplified_sphere_line_v1`；
- `VesselSafetyV4` 及容差；
- SOFA 求解器、碰撞参数、仿真步长；
- 四维动作接口与 `validate_action()`；
- 历史 v9 运行产物与 `unified_long_range_navigation_v1` 源文件。

研究版源码指纹写入每个运行目录的 `research_manifest.json` 与
`research_versions.json`（含 `research_policy_hash`）。
