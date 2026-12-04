# METHOD_DESIGN — TAL 统一分叉引导与偏离恢复（v2）

- 实现：`controllers/tal_controller.py`（`TALController`）+ `controllers/branch_state.py`
  （`JunctionStateEvaluator`，在线与离线共用）
- 入口：`runner_mech_v2.py` + `launch_v2.sh`（`MECH_MODE=tal`）
- 隔离审计：`CONTROL_OWNERSHIP_AUDIT.md`；离线回归：`OFFLINE_REGRESSION_REPORT.md`

---

## 1. 结构

```text
S0 正常导航（PRAC + 基础双器械协调，保持历史前缀逐位一致）
  │  每步：评估归属 → 触发判定（competitor_entry / jam / direction_divergence）
  ▼
S1 有限回撤（材料 ≤2.5 mm 且 ≤8 步，双上限；保持露出量 ≥3.2 mm）
  ├─ 错误分支：需要"竞争支连续 3 帧非 COMPETITOR + 深度 <0.55 + 距离回到走廊外"→ competitor_exited
  ├─ 普通受阻：不要求退出分叉，只要求构型解载
  └─ 未退出/超预算 → competitor_exit_timeout（禁止认证恢复成功）
  ▼
S2 相位量子滚转 1.32 rad → 低速试探推进 0.9 mm/s ×5 → 评价
  ├─ confirm() 通过 → 成功，回 S0（冷却 20 步）
  ├─ 未通过且 trial < 3 → 下一相位（硬上限，不执行第 4 次）
  └─ trial = 3 仍失败 → tal_failed:phase_budget
```

## 2. 归属接口（六状态，在线/离线共用）

| 状态 | 判定 | 说明 |
|---|---|---|
| `OBSERVATION_INVALID` | 尖端/弧长/安全/几何任一缺失或非有限 | **fail-safe**：不当作任何一支 |
| `OUTSIDE_LOCAL_REGION` | `|s_w−arc| > 12 mm` | 不评价 |
| `COMPETITOR` | 走廊内 ∧ 深度 ≥0.55 ∧ `d_C < d_T−0.15` ∧ 半径归一化优势 ≥0.15 | 三条件同时成立 |
| `TARGET` | 走廊内 ∧ 深度 ≥0.50 ∧ 领先 ≥0.15 ∧ 安全 | — |
| `JUNCTION_UNKNOWN` | 两支都像（`|d_T−d_C| < 0.15` 且都 inside）或证据不足 | **共享交汇区专用** |
| `APPROACH` | 分叉前 >1 mm 且深度 <0.50 | — |

关键：**不用投影深度单独判归属**（v1 在 J1 step153 因 `depth_C=1.01 mm` 而 `d_C=5.27 mm`
误判竞争支并死锁）。

## 3. 唯一确认接口（所有成功出口）

必须同时满足：
1. 连续 **4 个环境步**（step 号严格 +1）窗口内**每一帧**都是 `TARGET`；
2. 该窗口内每一帧 `safety.ok = True`；
3. 窗口内目标支深度增量 ≥ 0.20 mm；
4. 当前目标支深度 ≥ 1.0 mm；
5. 前序分叉**已在该 step 之前**通过（否则 `prior_junction_not_passed`）；
6. 竞争支未处于进入状态（由 §2 的 COMPETITOR 判定保证）。

错误分支恢复**额外**要求四事件链严格有序：

```text
t_enter_competitor < t_exit_competitor < t_enter_target ≤ t_recovery_confirmed
```

任一事件缺失 → `wrong_branch_chain_incomplete`，不得认证。

## 4. 动作预算（硬上限，不允许多执行一次）

| 动作 | 上限 | 实现 |
|---|---|---|
| 回撤 | 材料 ≤2.5 mm **且** ≤8 环境步 | 双重上限同时生效 |
| 相位量子 | 3 次（`trial` 从 1 起，`>=` 判定） | 第 4 次不会发生（T12 验证） |
| 单分叉总步数 | 100 | `_act` 内检查 |
| 全局 | `max_nav_steps` / `max_wall_min` | runner |

## 5. 导管支撑（候选启发式，未验证）

```text
l_e* = clip(R_T + 3.0 × θ_branch, 2.5, 8.0)
```

- 本轮 `support_enable=False`（**不作为恢复步骤**）：v1 的 R1 实验已证明"受阻后单纯后置
  导管"6 档全部 `Δl_T≤0`；
- 该公式保留为**候选**，仅在后续"接近分叉前预条件"实验中检验（`SUPPORT_PRECONDITION_REPORT.md`）；
- 不在本轮的恢复阶梯中启用，避免引入未验证规则。

## 6. 错误状态生成（与恢复严格分离）

`tal_cfg["perturb"]`：在 `from_s` 之后执行**预先声明**的固定基端动作
（仅导丝反向滚转 0.66 rad + 0.7 mm/s 推进 8 步，导管不滚），
`owner=PERTURBATION`，**不读归属、不做任何恢复决策**。
扰动结束后交回 S0 监测，由 TAL 自行识别 `competitor_entry` 并恢复。
控制器不得依据固定 step、分叉名或历史成功序列触发恢复。

## 7. 与历史控制器的关系

| 历史能力 | v2 处置 |
|---|---|
| J2/J3 逐分叉专用恢复（`V3Controller`） | **强制关闭**（`jx["J2"]={"names":(),"plan":"off"}`）+ 运行期断言 |
| 错误分支 `jr` 状态机（`MPController`） | **禁用**（`_wrong_branch/_start_jr/_jr_step` 覆盖） |
| 分叉前准备协议 PRAC | 保留为 S0（对所有分叉同参数，无身份特化） |
| 基础推进/导管跟随/stall 恢复 | 保留（正常导航） |

任何历史模块被调用都会写入 `legacy_blocked` 事件并使该 run 失去"纯 TAL"资格。
