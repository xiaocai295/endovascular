# OFFLINE_REGRESSION_REPORT — v2 离线回归（启动物理实验的硬门槛）

- 测试文件：`tests/test_v2_regression.py`
- 结果：**18/18 PASS**（`analysis/offline_regression_v2.json`）
- 原则：每个断言都必须**实际触发事件**或到达明确终态；缺失必需轨迹/观测一律 FAIL

---

## 1. 结果总表

| # | 用例 | 结果 | 关键实测 |
|---|---|---|---|
| T1 | 真实 runner 工厂构造后历史 J2/J3 关闭 | PASS | `j2_names=() plan=off jx_names={'J2': []}` |
| T1b | 历史 `_j2_start` 被调用必须抛错 | PASS | 抛错=True，`legacy_calls={'j2_start': 1}` |
| T2 | J1 历史正常通过轨迹不得误触发 | PASS | J1 触发次数 = 0 |
| T3 | J2 必须识别异常 | PASS | 首次 `(171, direction_divergence)` |
| T3b | 屏蔽 divergence 后必须触发 jam | PASS | `(187, jam)`，与历史受阻步一致 |
| T4 | 触发步必须落在合理窗口 | PASS | 171 ∈ [165,195]（比历史 jam 早 16 步） |
| T5 | 方向偏离使用真实尖端运动历史 | PASS | 3 帧 `c_θ<0` + 材料进给 → `direction_divergence` |
| T6 | 共享交汇区不得误判竞争支 | PASS | FSM_b137 step153：`state=TARGET, d_T=0.800, d_C=5.265, depth_C=1.010` |
| T7 | 竞争支信息缺失不得确认退出/进入 | PASS | 缺失几何 → `OUTSIDE_LOCAL_REGION`；空窗口确认 `ok=False` |
| T8 | 单帧满足但历史不足不得确认 | PASS | 1 帧窗口 → `window_too_short` |
| T9 | 前序分叉未通过不得认证后续 | PASS | `prior_junction_not_passed:J1` |
| T10 | 窗口不得跨分叉污染 | PASS | J1 历史长度 1，J2 帧未混入 |
| T11 | 已恢复分叉再次偏离仍可检测 | PASS | 冷却期后 `near=J2` |
| T12 | 恢复次数硬上限 | PASS | `trial=3` 再失败 → `tal_failed:J2:phase_budget`（无第 4 次滚转） |
| T13 | 事件终态必须存在 | PASS | `tal_events` 记录数 1 |
| T14 | 缺失必需轨迹 → FAIL | PASS | D2_goal 405 步可用 |
| T15 | mark/seg_end/零动作步数按真实环境步 | PASS | roll=8 push=24 seg_end=9 mark=5 |
| T16 | 动作受安全层约束 | PASS | `safety_ok=False` → `tal_failed:J2:safety_blocked` |

---

## 2. 两个"比 v1 更好"的实测点

### 2.1 触发更早（不是误触发）

`D2_goal` 上首次异常出现在 **step 171**（`direction_divergence`），比历史 jam 判据
（step 187）**早 16 步**。该帧状态：

```text
s_w=77.563（J2 前 0.97 mm）, state=JUNCTION_UNKNOWN,
d_T=1.280, d_C=1.383（差 0.10 < lead 0.15 → 共享交汇区）, l_T=0.524,
c_θ 三帧 = [-0.20, -0.30, -0.26]
```

物理含义：导丝已到开口、方向持续背离目标支、尚未进入任何支——正是计划书 §5.2
"情况 B：方向偏离但未真实进入错误分支"。若屏蔽该触发，`jam` 仍在 **187** 独立成立
（T3b），说明两条判据互相独立且都对准同一物理事件。

### 2.2 共享交汇点不再死锁

v1 在 `FSM_b137` step 153 用"竞争支投影深度 1.01 mm ≥ 0.55"否决目标支确认。
v2 在同一帧给出：

```text
state=TARGET, d_T=0.800, d_C=5.265, depth_C=1.010（投影深度大但距离远 5.3 mm）
```

→ 新判据（走廊内 + 深度 + **距离更近** + 半径归一化优势）正确判为目标支。

---

## 3. 已知的测试边界（不掩盖）

1. T2/T3/T6 使用 `D2_goal` / `FSM_b137` 的**历史记录回放**，属于"同一状态序列 → 同一判定"
   的逻辑验证，**不是物理实验**。
2. T7 的"竞争支缺失"用远离邻域的合成点构造，未覆盖"邻域内但投影器缺失"的极端情形
   （该情形在真实 runner 中由 `build_junction_geoms` 保证不会发生）。
3. T12 只验证 `trial` 上限，不验证物理时间上限（后者由 runner 的 `max_wall_min` 保证）。
4. 全部测试在 `activate.sh` 环境下运行，但**不启动 SOFA**；真实物理验证见
   `FSM_PHYSICAL_VALIDATION.md`。

## 4. 门槛判定

- 关键项 T1/T1b/T2/T3b/T6/T7/T8/T9/T12/T16 全部 PASS；
- 允许进入第二阶段（B/D 消融）与第四阶段（修复版 FSM 真实物理实验）。
