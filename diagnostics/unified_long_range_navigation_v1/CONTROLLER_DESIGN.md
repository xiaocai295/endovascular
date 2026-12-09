# 统一基础导航控制器设计（UnifiedController）

## 1. 复用关系

```
LongRangeController (controller_v4)
  └─ MPController (controller_mp，分叉进入监控 + 重试预算)
       └─ PracticalController (controller_practical，分叉前准备/导管先行)
            └─ V3Controller (controller_v3，几何分叉穿越状态机)
                 └─ UnifiedController（本目录）
```

- 物理、安全、速度调制、滚转对准、导管跟随、到达判据全部继承，不改一行；
- 未覆盖历史控制器/运行入口；
- 统一入口只新增“所有分叉共享同一穿越策略”的配置与状态标签。

## 2. 状态机

| 状态 | 触发 | 动作 |
|---|---|---|
| **NORMAL** | 远离分叉、无受阻 | 按曲率/横向偏差调速推进，导管跟随 |
| **APPROACH** | `0 <= junction_arc - s_w <= 6 mm` | 降速、按目标出口方向预对准、有限纯滚转 |
| **CROSSING** | 几何窗口内 + `prac`/`j2` 接管 | 低伸出、低速推进、真实尖端响应评估 |
| **RELEASE** | 推进受阻/误入竞争支 | 有限回撤卸载（导丝/必要时导管） |
| **REALIGN** | 回撤后朝向误差 | 按目标支几何方向滚转重对齐 |

`UnifiedController.step()` 在日志中写入 `state`，便于统一统计每状态步数。

## 3. 几何触发（不再使用绝对弧长）

- `j2["names"]` 由任务的 `junctions` 动态生成（branch_137: J1/J2/J3；
  branch_75: J1–J5；branch_131: J1–J3）；
- 接管条件为 `(arc - pad) <= s_w <= (arc + fwd)` 且真实受阻（`jam`），
  或 `prac` 结束后仍在分叉窗口内；
- `handover="jam"`，历史 `act_s`（如 J2=77.4 mm）**不参与**接管；
- 不按目标 branch ID 选择动作序列；target/sibling 只用于观测与到达判据。

## 4. 统一通用参数（冻结）

| 参数 | 值 |
|---|---|
| `v_open` / `v_open_max_s` / `v_open_kappa` | 7.0 / 57.0 / 0.85 |
| `v_creep_junction` | 1.2 |
| `carina_roll_max_steps` / `carina_v` | 0 / 1.5 |
| `endgame_from_s` | `max(0, L - 8.0)` mm |
| `endgame_exposure_min_mm` / `endgame_cath_max_v` | 10.0 / 3.0 |
| `ego_push_v` / `ego_push_v_hi` / `ego_max_cycles` | 2.6 / 2.8 / 16 |

`ct = UNIFIED_CONTROLLER_DEFAULTS`，不读取任务里的 `controller` 字段，
避免路径专用参数混入。

### 4.1 恢复参数（`RECOVERY_DEFAULTS`，所有路径同一取值）

| 参数 | 值 | 作用 |
|---|---|---|
| `sib_enter_depth_mm` / `sib_exit_depth_mm` | 0.50 / 0.55 | 竞争支“已进入/已退出”局部深度 |
| `release_steps` / `deep_retract_steps` | 8 / 40 | 第一层协同回撤、第二层持续回撤步数 |
| `release_retreat_mm` | 0.55 | 单层回撤最小有效量 |
| `max_cum_retract_mm` / `max_cum_roll_rad` | 45.0 / 32.0 | 控制器级累计回撤/滚转预算 |
| `max_cum_recovery_steps` | 260 | 控制器级累计恢复步数预算 |
| `enter_v` / `enter_depth` / `enter_steps` | 0.55 / 2.0 / 3 | 分叉进入认证速度、深度、连续步数 |
| `deep_enter_depth` / `deep_enter_lead_mm` | 2.0 / 0.30 | 贴壁时的深度认证（深度 + 领先竞争支） |
| `jam_win` / `jam_feed_mm` / `jam_gain_mm` | 4 / 0.22 / 0.10 | 受阻判据窗口、材料进给、弧长增益阈值 |
| `approach2_v` / `approach2_v_near` | 2.0 / 0.7 | 重推速度（近分叉降速） |

## 5. 回撤与重对齐

- 普通受阻：`jr` 状态机 `backout → roll → push → eval`，最多
  `jr_max_attempts=4`；累计尝试/步数受 `RetryBudget` 限制；
- 深层受阻：`j2` 状态机的 `release → deep_retract → roll → approach2` 分支；
- 回撤后必须重新推进并从真实尖端响应评估，不写节点状态；
- 连续无净推进/重复失败状态触发 runner 停止，不无限重试。

判据口径（v8 起，逐条对应 `DEFECT_FIX_MAP.md` C12–C17）：

| 判据 | 规则 | 原因 |
|---|---|---|
| `_competitors_clear` | **只有竞争支**深度必须已知且 <0.55；目标支不参与推进门控 | 历史成功 D2 在 release 结束时尖端已在目标支内，把目标支当出口会把成功判成失败 |
| `_outlets_clear` | 目标支与竞争支**全部**深度已知且 <0.55 | `release` 完成、“出口全清”的严格语义 |
| `_competitor_captured` | 竞争支深度 ≥0.50 **且** `dS < dT − 0.05` | 仅看深度或 `inside` 会在分岔口走廊重叠时虚报 |
| `_deep_entry_ok` | 目标支深度 ≥2.0 **且** `dS − dT ≥0.30` | 贴壁（`inside=False`）时也能认证真实进入，避免反复重对齐空转 |
| `_after_release` | 目标支深度 >0.25 时不再滚转，直接 `approach2` | 滚转会把已进入目标支的尖端带回竞争支 |
| `_next_attempt`/`_account_progress` | 连续 2 次无进展强制深回撤；≥4 次重试或 2 次深回撤 → `j2_no_progress:<name>` | 避免在同一失败构型内耗尽全部预算仍无判定 |

恢复动作全部计入控制器级 `_rec_cum`（步数/回撤/滚转），跨分叉累计，不在
`_j2_start` 重置；分岔历史 `_hist_by[name]` 独立维护。

## 6. 与历史控制器的区别

| 历史运行 | 控制器 | 路径专用参数 |
|---|---|---|
| branch_131 | `LongRangeController` + endgame 80 mm | 是 |
| branch_75 | `MPController` | 是（task controller） |
| branch_137 D2 | `V3Controller` + J2/J3 专用配置 | 是（J2_ACT_S 等） |
| 本轮统一 | `UnifiedController` | 否（统一 defaults + 几何触发） |

## 7. 安全纪律

- 只下发基端动作；
- 每步动作先过 `validate_action()`；
- `safety_stopped`/`simulation_error` 立即停止，不再下发动作；
- 安全容差、采样步长、VesselSafetyV4、LCP/摩擦/contact/alarm 全部冻结。

## 9. 2026-12-09 审查与唯一控制层改动（D-03）

### 9.1 唯一改动：非有限观测门控

`_competitors_clear` / `_outlets_clear` / `_competitor_captured` / `_j2_state`
原先直接 `float(x) >= lim` 比较。NaN 参与该比较恒为 False，于是
**非有限竞争支深度会被判为“已清空”**，直接违反本文件“缺失观测不得认证退出”。
现统一经 `_finite_or_none()`：非有限值等价于缺失，拒绝认证。
未改阈值、相位、动作序列、恢复层级。

影响面：3 个归档运行共 832 条分岔观测中非有限值 0 条 → 对 v9 决策无影响；
R20 覆盖 NaN / Inf / 目标深度 NaN 三种输入。

### 9.2 已复现但本轮**不修**的四处不一致（保留 v9 冻结基线）

| 缺陷 | 现象（离线复现） | 影响 |
|---|---|---|
| D-09 阈值重叠 | 深度 0.52 mm 同时 `captured=True` 与 `clear=True`（0.50 进入 vs 0.55 清空） | 0.50–0.55 mm 区间可被放行；滞回方向相反 |
| D-10 相位门控不一致 | `approach`/`enter` 在竞争支深度 2.0 mm（clear=False）时仍下发 +0.7/+0.55 mm/s；`release` 单帧即可 `j2_success`，`enter` 需 3 帧 | 存在“未清空仍推进”“单帧认证成功”路径 |
| D-08 预算范围不一致 | `recover_L1:micro_retract` 的 −2.5 mm/s 不计入 `_rec_cum` | 累计回撤/滚转/步数低估真实恢复强度 |
| D-11 无进展无语义 | 竞争支退出（先退后回，净 0）与空推（弧长恒定）给出同一个 `no_net_progress` | 正常退出会消耗“无进展”预算 |

以上任一修复都会改变动作序列，按冻结原则**必须作为新策略版本**（v10）实施，
并保留 v9 作为独立回归基线。

### 9.3 分岔进入的权威判据

`entry_eval.py` 把进入分为 `sustained_target / competitor_only /
shallow_target / transition_only / no_observation`；runner 的
`sustained_entry`（投影领先 0.15 mm ×3）改名为语义明确的
`projection_lead_entry`，只作描述，进入认证只认监测器的 `entered_target`。
