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

## 5. 回撤与重对齐

- 普通受阻：`jr` 状态机 `backout → roll → push → eval`，最多
  `jr_max_attempts=4`；累计尝试/步数受 `RetryBudget` 限制；
- 深层受阻：`j2` 状态机的 `release/deep_retry` 分支；
- 回撤后必须重新推进并从真实尖端响应评估，不写节点状态；
- 连续无净推进/重复失败状态触发 runner 停止，不无限重试。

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
