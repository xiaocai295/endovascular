# WRONG_BRANCH_RECOVERY_REPORT — 真实错误分支恢复（任务 A）

> 状态：`IN_PROGRESS`（运行中）；结果段在 run 结束后填定。

## 1. 错误状态来源（历史真实正样本）

见 `OFFLINE_REEVALUATION.md` §2.1。`A_phase` 在 J2 的真实误入：

| 指标 | 值 |
|---|---|
| 竞争支 | `b48` |
| 首次走廊内进入 | step 194 |
| 走廊内最大深度 | 3.164 mm |
| 投影最大深度（任意） | 4.428 mm |
| 连续满足 COMPETITOR | 11 帧（194–204） |
| 该段目标支深度 | 0.00 mm（`d_T` 1.46–3.30 mm） |
| 安全 | 逐帧 `safety.ok=True`；全程 0 子步低于 −0.02 mm |

## 2. 错误状态生成方式（方案 A：历史实际动作确定性回放）

- 回放对象：`practical_long_range_navigation_v2/runs/A_phase/run_nav.json` 的
  **实际下发动作** `[v_w, w_w, v_c, w_c]`（219 个动作，已含 runner 的裁剪/门控结果）。
- 冷启动：同 `seed=0`、同 device/physics profile、同任务文件、同初始相位
  （`initial_rotations=[4.002148315014479, 1.6951199159934145]` 与 D2_goal 逐位相同）。
- 逐步校验：每个环境步比较回放后的 `tip_pos_mm` 与历史记录，阈值 0.05 mm；
  首次超差立即停止（`replay_divergence`）。
- 交接判定：由 **v3 评价器**在回放过程中自动判定——连续 `comp_frames=3` 帧
  `COMPETITOR(b48)` 且 `depth ≥ err_enter_depth_mm=2.0`；
  不是固定 step、不是预设坐标。

## 3. 同进程交接

```text
historical_prefix_begin → competitor_entered → historical_prefix_verified
→ controller_handoff → tal_recovery_begin
```

- 交接保留：全部器械物理状态、接触构型、材料/旋转状态、参考路径、安全层、
  全局物理时间轴（同一 SOFA Environment，不重新初始化）。
- 重新初始化仅为 TAL 的观测历史与恢复内部状态。
- 交接后所有动作 `owner ∈ {TAL_RELEASE, TAL_ROLL, TAL_PROBE, TAL_CONFIRM}`，
  `legacy_recovery_active=False`；`HISTORICAL_PREFIX_REPLAY` 只出现在回放段。

## 4. 退出与恢复策略

- `C* = b48` 锁定；`S1_EXIT` 分段回撤（≤2.5 mm/段，≤4 段，累计 ≤10 mm，
  ≤48 步），段末重新评价；无响应时最多 2 次 ±1.32 rad 构型调整。
- 退出认证：连续 3 帧 `depth_C* < 0.55` ∧ 走廊归属消失 ∧ 父支/交汇邻域 ∧
  无其他竞争支 ∧ 安全（`window_exit`）。
- `S2`：1.32 rad 量子 → 5 步 0.9 mm/s 试探 → 唯一决策点（确认/确认推进/观察/下一量子，
  ≤3 量子）；退出后再次进入 `C*` → 回 S1_EXIT（≤1 次）。
- 成功：四事件链严格有序 + 前序 J1 COMPLETED + 4 帧 TARGET + 净推进 ≥0.20 mm。

## 5. 结果（A2：v3 统一控制器）

| 项 | 值 |
|---|---|
| run_id | `A_wrong_exit_b137_r2`（tal SHA `8b1458e2`） |
| 回放步数 / 最大偏差 | 201 步 / **0.0000 mm**（`historical_prefix_verified`） |
| 交接 step / t_enter_comp / 深度 | **201** / **199**（窗口 199–201）/ b48 **2.511 mm**（d_c 0.385，R_c 0.806，inside=true） |
| 退出 step / 材料累计 / 证据 | **未认证**；`t_exit_comp=null`；两段回撤 2.64→3.96 mm（`cum=4.29` 触发预算） |
| 目标支重入 step / 恢复确认 step | 无 / 无 |
| 四事件链 | `{enter:199, exit:null, target:null, confirmed:null}` → 未成立 |
| 恢复后正常推进 | 无（`final_arc=78.621`，`J2=RECOVERING`） |
| legacy_effective_total | **0**（`runner_mech_v3` 全程统计，非启动快照） |
| 安全（最低间隙 / <−0.02 子步） | **−0.0049 mm** / **0** 子步 |
| stop_reason | `tal_failed:J2:competitor_exit_no_response` |
| 等级 | **FAILED（目标动作）** / **VERIFIED（交接、审计、无旁路）** |

### 5.1 失败机理（不做修饰）

两段材料回撤均未产生深度响应，深度反向增加：

| 段 | 材料回撤 | b48 深度 | Δ深度 | d_c | R_c | inside |
|---|---|---|---|---|---|---|
| seg0 | 2.64 mm | 3.557 | **+1.046** | 0.885 | 0.701 | false |
| seg1 | 3.96 mm | 4.492 | **+0.485** | 0.586 | 0.694 | true |

- 直接原因：`expo≈3.9 mm > keep_expo 3.2 mm` ⇒ 回撤只作用于导丝，导管不动；
  行程被自由段折叠吸收，尖端沿 b48 继续滑入。
- 两次 ±1.32 rad 滚转调整（`exit_adjust_max=2`）均无响应。
- `window_exit` 拒绝认证是**正确的**：seg0 虽 `inside=false`，但 depth 3.56 ≫ 0.55，
  按 R3 不得用"几何离开"替代"深度退出"。
- 没有把 `local_recovery` 冒充错误支恢复，也没有写入 `EXITED`/`COMPLETED`。

## 6. 结果（A3：v3.1 单因素对照，`exit_adjust_mode=cath_support`）

| 项 | 值 |
|---|---|
| run_id | `A_wrong_exit_b137_v31`（tal SHA `59be35a2`） |
| 回放与 A2 一致性 | **逐位一致**（`max_dev=0.000000000 mm`，201 步，`historical_prefix_verified`） |
| 交接 | 同 A2：评价器判定 step 201 / b48 depth 2.511 / 窗口 199–201 / 同进程 |
| 唯一变量 | 无响应调整：3 步导管前进（v_c=+4.0，1.584 mm）→ 后续回撤 `v_c=v_w` |
| 离线预验证 | `tests/test_v31_exit_adjust.py` **7/7 PASS**；既有 23 项回归 **23/23 PASS** |
| 结果 | `tal_failed:J2:competitor_exit_no_response`（223 步，`recovered=false`） |
| legacy_effective_total | **0** |
| 安全 | 最低间隙 −0.0049 mm（> −0.02），0 子步越界 |
| 等级 | **FAILED（未退出）** / **PARTIALLY_VERIFIED（机制对照阳性）** |

### 6.1 A2 与 A3 的逐段对照（同一回放、同一交接点）

| 段 | 指标 | A2（v3 纯滚转） | A3（v3.1 cath_support） |
|---|---|---|---|
| seg0 | b48 深度 / Δ | 3.557 / **+1.046** | 3.557 / **+1.046**（回撤段相同） |
| seg1 | b48 深度 / Δ | 4.492 / **+0.935** | 3.608 / **+0.051** |
| seg2 | b48 深度 / Δ | 4.864 / **+0.372** | 3.535 / **+0.070** |
| 结束 | d_c / R_c / inside | 0.337 / 0.694 / true | **0.938 / 0.705 / false** |
| 结束 | expo / 导管弧长 | 2.916 / 78.62（不变） | **1.116 / 78.71**（导管前进 1.58 mm 后协同回撤） |
| 结束 | 尖端位移（3D） | +0.95/+0.39/−0.28 mm | **+0.24/+0.02/+0.16 mm** |

**机制对照结论（阳性）**：`cath_support` 确实把自由段从 2.916 mm 缩短到 1.116 mm，
并使 b48 深度停止恶化（+0.935 → +0.051）。这是真实、可复现的物理改善。

**但退出仍未实现（阴性）**：材料/导管实际移动 1.32–1.58 mm，而尖端 3D 位移 <0.25 mm
——尖端被 b48 内的几何/摩擦**物理锁定**。按当前退出速率（−0.073 mm/2.5 mm 材料），
即使跑满 10 mm 预算也只能到 depth≈3.35 mm，远高于 0.55 mm 判据。

## 7. 浅层真实错误状态（A4，v3.2 最简动作）

| 项 | 值 |
|---|---|
| run_id | `A_shallow_exit_b137_v32`（tal `6eb6892a`） |
| 交接 | step 196（回放 196 步，`max_dev=0.0000 mm`），b48 depth **1.628**，`d_c=0.525`，inside=true |
| 动作 | 分段回撤 2.5 mm/段 + 1 次 ±1.32 rad 滚转（最简，无导管前进） |
| seg0 | 材料 2.970 mm，depth → **3.267（+1.639）**，inside=true |
| seg1 | 累计 5.940 mm，depth → **4.056（+0.320）**，`d_c=0.892 > R 0.694`，inside=false |
| 结果 | `competitor_exit_no_response`（220 步），链 `{194, null, null, null}` |
| 安全 | 最低间隙 −0.0016 mm，0 子步越界 |
| 等级 | **FAILED** |

结论：**浅层进入（1.63 mm）也不能靠"回撤 + 滚转"退出**；回撤仍被自由段折叠吸收。
与 A3 的对照说明：导管前进 + 协同回撤能把深度增长压到 +0.05（A3），
但尚未达到 `depth<0.55`；需要一次"浅层 + 导管前进/协同回撤"的验证（下一轮建议 2）。

### 6.2 为什么没有继续追加实验

三种机制已在两个独立案例中被检验：

1. 纯导丝回撤（A2/A3 的 seg0、B2 的 J3）→ 深度反增；
2. 滚转构型调整（A2 两次 ±1.32 rad）→ 无响应；
3. 导管前进 + 协同回撤（A3）→ 深度停止恶化但尖端锁定。

继续更换参数属于**无限参数搜索**，且缺乏新的离线依据；按纪律停止，如实记录为
`FAILED`。若后续继续，需要改变的是**动作空间或器械构型**（例如可独立操控的
支撑/球囊、更大的安全行程、或从导管侧施加扭矩），而不是继续调 `exit_*` 阈值。
