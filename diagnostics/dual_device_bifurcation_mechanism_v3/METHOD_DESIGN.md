# METHOD_DESIGN — TAL v3 统一目标支引导与偏离恢复方法

- 版本：`tal-v3`（`controllers/tal_controller_v3.py` + `controllers/branch_state_v3.py`）
- 适用：双器械（导丝 + 支撑导管）在冻结 SOFA/BeamAdapter 物理中的脑血管分叉导航
- 不改变：物理、器械、碰撞、摩擦、时间步、LCP、安全层、参考路径、目标判据

---

## 1. 方法框架（保持 S0/S1/S2，不新增状态爆炸）

```text
S0  目标支引导 + 异常识别（正常导航；继承已验证的 v4/v3/practical 基础控制）
S1  有限回撤与构型调整
      S1_UNLOAD  普通受阻的局部构型预调节（≤2.5 mm 材料 / ≤8 步）
      S1_EXIT    真实错误支的有限分段退出（≤4 段 × 2.5 mm，累计 ≤10 mm）
S2  局部旋转重对齐 + 试探推进
      s2_roll → s2_push → s2_eval（唯一决策点）
      必要时 s2_cpush（确认推进）或 confirm_observe（窗口观察）
```

入口策略：

```text
普通方向偏离 / 推进受阻： S0 → S1_UNLOAD → S2
真实错误分支进入：         S0 → S1_EXIT  → S2
```

---

## 2. 观测与归属（在线/离线同一实现）

- 目标支与每个已声明竞争支：连续线段投影 → `d_mm / depth_mm / radius_mm / inside`
- 绝对证据：`adv_abs = d_C − d_T`（<0 竞争支更近）
- 归一化证据：`adv_norm = d_C/R_C − d_T/R_T`（<0 竞争支相对更近）
- 竞争支成立：`inside_C ∧ depth_C ≥ 0.55 ∧ adv_abs ≤ −0.15 ∧ adv_norm ≤ −0.15`
- 目标支成立：`inside_T ∧ depth_T ≥ 0.50 ∧ ∀c(adv_abs ≥ +0.15 ∧ adv_norm ≥ +0.15) ∧ safety`
- 冲突 / 共享交汇区 / 证据不足 → `JUNCTION_UNKNOWN`；几何缺失/非有限/安全未知 → `OBSERVATION_INVALID`

## 3. 触发（S0 → S1）

| 触发 | 条件（全部在分叉邻域内） | 目的 |
|---|---|---|
| `competitor_entry` | 连续 `comp_frames` 帧 COMPETITOR，且深度 ≥ `err_enter_depth_mm` | 真实错误支（优先于其余触发） |
| `jam` | 4 步窗口：材料进给 ≥0.22 mm、弧长增益 ≤0.10 mm、深度增益 ≤0.15 mm | 推进受阻 |
| `direction_divergence` | 3 步窗口：`c_θ ≤ 0`、进给 ≥0.15 mm、目标深度 <0.60 mm | 方向偏离（早于完全卡死） |
| `stall`（非分叉） | 3 步推进窗口弧长增益 <0.055 mm | 通用受阻（替代 legacy L1） |

`jam`/`direction_divergence` 在分叉已完成或冷却窗口内被抑制；
`competitor_entry` **不受**冷却抑制（恢复后再次误入必须重新进入恢复）。

## 4. 恢复动作

### 4.1 S1_UNLOAD（普通受阻）

- 8 步 × −2.5 mm/s，材料上限 2.5 mm；露出量 ≤3.2 mm 时导管协同回撤（禁止导丝缩进导管）。
- 结束后进入 S2，不再要求"退出分叉"。

### 4.2 S1_EXIT（真实错误支）

- 锁定 `C*`（进入时的 competitor_id）及其 `c_lock`（深度/距离/半径/inside/弧长/步号）。
- 分段：每段 ≤2.5 mm 材料（≤12 步），段末**零动作**评价：
  - `Δdepth_C* ≥ 0.15 mm` → 继续下一段；
  - 否则（材料退、尖端/深度无响应）→ 有限构型调整（±1.32 rad 滚转，最多 2 次）后继续；
  - 累计材料 ≥10 mm / 段数 ≥4 / 步数 ≥48 → `competitor_exit_timeout`。
- 末步按剩余预算裁剪速度，累计负向进给为硬约束（不是起点-当前材料差）。
- 退出认证（唯一）：连续 3 帧同时满足
  1. `depth_C* < 0.55`
  2. `C*` 走廊归属消失（`d_C* > R_C* + 0.10` 或 `inside=False`）
  3. 父支归属成立，或仍在分叉交汇邻域内
  4. 无其他竞争支进入
  5. 窗口内安全、状态不是 INVALID/OUTSIDE、step 连续

### 4.2b v3.1：退出无响应时的构型调整（单因素对照，仅 `exit_adjust_mode="cath_support"`）

v3 在无响应时只做 ±1.32 rad 滚转（A2/B2 两个独立案例均无效）。v3.1 改为：

```text
无响应段（Δdepth < 0.15 mm）
  → 3 步短促导管前进：v_c = +4.0 mm/s（v_w=0），全程累计 ≤1.8 mm
  → 之后各段回撤改为导管+导丝协同：v_c = v_w（不再受 expo/keep_expo 约束）
判据、阈值、预算、物理、安全容差、四事件链、拓扑顺序：与 v3 完全一致
```

根因假设（A2/B2 实证）：`expo≈3.5–3.9 mm > keep_expo 3.2 mm` 时纯导丝回撤被自由段
折叠吸收，竞争支投影深度反增。导管前进缩短自由段，使回撤行程传递到尖端。
离线验证：`tests/test_v31_exit_adjust.py` 7/7 PASS（含 roll 模式与 v3 动作逐位一致、
1.8 mm 全程硬上限与末步裁剪、协同回撤、判据不放宽），既有 23 项回归 23/23 PASS。

### 4.2c v3.2：S1_EXIT 记账与调用顺序（仅工程修复）

| 项 | v3.1 | v3.2 |
|---|---|---|
| 段计数 | `seg` 兼作段号与预算；`adjust_end` 后 `rel_steps` 不重置 | `seg_done` 独立；`rel_steps`/`seg_x0` 每段起始统一重置；`rel_steps_total` 只计回撤步 |
| 材料预算 | 指令积分 `cum_retract_mm` | 实际材料位移 `cum_material_mm = xtip_w0 − xtip_w`，指令积分作 `cum_cmd_mm` 并列 |
| 段材料/末步裁剪 | 指令累计 | 实际位移；末步按实际剩余量裁剪 |
| 认证顺序 | 回撤步才认证；段末评价步先调整/失败 | 每步**先认证**（窗口仅含 `step > t_enter_comp` 的连续帧），再评价/调整/预算/回撤 |

动作策略、阈值、判据、物理、安全容差不变。验证：`tests/test_v32_accounting.py`
7/7（含 v3.1 对照：三段回撤 4→6 步、材料未动不耗预算、同场景 v3.1 失败而 v3.2 认证）。

### 4.2d v3.3：目标分支接近段的早期偏离/过冲识别（纯观测）

在未完成分叉的 `[arc−4, arc−0.2]` 窗口内：

```text
lateral < 0.55 连续 3 帧            → approach_deviation（每分叉一次）
Δlateral/步 > 0.08                 → approach_overshoot（每分叉一次）
首次 lateral ≥ 0.55                → approach_ok（每分叉一次）
guide_pause_guard=True（默认关闭）  → d_j ≤ 1.5 mm 时临时抑制 pause_realign（v=0 纯滚转）
```

依据：J3 前 B2 lateral 0.461（s=94.45，提前 3.41 mm）→ 0.647（s=97.51，rate 0.11/步）
→ 0.93（s=97.91）冲入 b85；D2_goal 稳定 0.673→0.71 并通过。`pause_realign` 是
B2 侧移过冲的直接来源（`controller_practical.py:440`）。验证：
`tests/test_v33_guide.py` 7/7；`guide_enable=False` 与 v3.2 等价。

### 4.3 S2（重对齐与试探）
- 滚转量子 1.32 rad @ 2.5 rad/s（4 步），随后 5 步 0.9 mm/s 试探推进。
- 决策点（`s2_eval`）顺序：
  1. 若再次 COMPETITOR（同一 C*）→ 回 S1_EXIT（最多 1 次重入）；
  2. 严格确认成立 → 成功；
  3. 窗口不完整 → `confirm_observe`（≤6 步，不消耗相位）；
  4. `TARGET` 但推进略不足 → `confirm_push`（3 步 × 0.55 mm/s，≤2 次）；
  5. 否则下一量子；`trial > phase_max(3)` → `phase_budget`。

### 4.4 通用受阻（非分叉）

- S1_UNLOAD（4 步，仅导丝）+ 1 步保持 + 6 步误差反馈滚转 + 4 步 2.5 mm/s 推进 + 评价。
- 评价失败：回到正常导航（不做 L2–L4 无限升级）；同一区域（±2 mm）再次无响应 →
  `repeated_stall_no_response` 停止；总次数 > 4 → `stall_episodes_exhausted`。

---

## 5. 成功认证（唯一接口）

```text
local_recovery_success:
    t_enter_target ≤ t_recovery_confirmed
    且连续 4 帧 TARGET + 窗口净推进 ≥0.20 mm + 深度 ≥1.0 mm + 安全
    且前序分叉全部 COMPLETED
wrong_branch_recovery_success:
    t_enter_competitor < t_exit_competitor < t_enter_target ≤ t_recovery_confirmed
    且退出由锁定 C* 的独立几何证据认证
```

任一缺失/乱序 → `tal_failed:four_event_chain_not_ordered`，**不写 ok=True**。

区分三个事件（不合并）：

```text
topological_entry_confirmed   首次 state==TARGET 的 step
stable_motion_confirmed       3 帧窗口深度净推进 ≥0.15 mm 的 step（离线统计）
recovery_confirmed            严格 4 帧/0.20 mm 确认的 step
```

## 6. 拓扑顺序与冷却

- 每个分叉维护 `junction_progress`（NOT_VISITED / APPROACHING / TARGET_CONFIRMED /
  COMPETITOR_CONFIRMED / RECOVERING / EXITED / COMPLETED），正常导航与恢复共用。
- 前序分叉未 COMPLETED → 禁止认证当前分叉。
- 恢复成功后只设 `cooldown_steps=40`；真实再次误入仍会触发（不受冷却抑制）。

## 7. 控制权与历史隔离

- 构造即 `jx={"J2":{"names":(),"plan":"off"}}` + `j2={}` + 三重断言。
- `_j2_start` 调用即抛错；`_j2_step/_wrong_branch/_start_jr/_jr_step` 全部禁用并计数；
  `_on_stall` 不再调用 legacy L1–L4 脚本。
- 每个环境步记录：`owner/controller_class/active_junction/fsm_state/fsm_substate/
  trigger_reason/action_reason/legacy_recovery_active/c_star/cum_retract_mm`。
- 运行结束写 `versions_final_v3.json` 与 `control_ownership_final.json`
  （`legacy_effective_total` 才是"是否真的被 legacy 接管"的判据；
  `legacy_calls.wrong_branch` 只表示父类询问被拒）。

## 8. 预算（硬上限，末步裁剪）

| 项 | 值 |
|---|---|
| 单次 S1_UNLOAD 材料 | 2.5 mm / 8 步 |
| 单次 S1_EXIT 材料 | 10 mm / 4 段 × 2.5 mm / 48 步 |
| 滚转量子 | 1.32 rad，`phase_max=3` → 累计 ≤3.96 rad |
| 单次恢复环境步 | 140（错误支 160） |
| 分叉冷却 | 40 步 |

## 9. 明确未验证项（不得在论文中当作已建立规律）

- 导管支撑启发式 `l_e* = clip(R_T + 3.0θ, 2.5, 8.0)`：**未验证**，默认关闭。
- 确认阈值 0.20 mm/4 帧：沿用历史值，未做全局调参。
- 单实例机制结论（小回撤改善滚转）仍是单实例。
