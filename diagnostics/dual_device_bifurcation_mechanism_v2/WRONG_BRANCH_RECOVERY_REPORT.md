# WRONG_BRANCH_RECOVERY_REPORT — 真实错误分支退出与目标支恢复

- run：`V2_WRONG2`（`MECH_MODE=tal`，`configs/tal_wrongbranch.json`，seed 0，
  `--max-nav-steps 280 --max-wall-min 250`）
- 错误状态生成：`perturb` 段（`s_w ≥ 77.0` 后执行 `roll(−0.66 rad)` + `push(0.7 mm/s, 8 步)`，
  仅导丝滚转、导管不滚）——与 TAL 恢复阶段严格分离，`owner=PERTURBATION`，
  该阶段不读归属、不做任何恢复决策
- 首次尝试 `V2_WRONG` 启动即静默死亡（日志 0 字节，与本轮已知的"第三个并发进程启动失败"一致），
  已用 `V2_WRONG2` 单独重启

---

## 1. 判定口径（严格，不降标准）

必须同时具备四个事件且严格有序：

```text
competitor_entered < competitor_exited < target_reentered ≤ recovery_confirmed
```

| 事件 | 判定 |
|---|---|
| `competitor_entered` | 连续 2 帧 `state=COMPETITOR`（走廊内 ∧ 深度≥0.55 ∧ `d_C<d_T−0.15` ∧ 半径归一化优势） |
| `competitor_exited` | 连续 3 帧非 COMPETITOR ∧ 该支深度 <0.55 ∧ 距离回到 `R+0.10` 之外 |
| `target_reentered` | 窗口全检 4 帧 `TARGET`（含安全）且深度增量 ≥0.20 |
| `recovery_confirmed` | 唯一 `confirm()` 通过 |

任一缺失 → `wrong_branch_chain_incomplete`，**不得**认证为错误分支恢复成功。

## 2. 结果：**NOT_RUN（错误状态未生成）**

扰动段完整执行，但**未能产生竞争支进入**：

| 步 | 阶段 | `s_w` | `lateral` | 状态变化 |
|---|---|---|---|---|
| 167 | `perturb_begin`（`s_w=77.096`） | 77.10 | 0.63 | — |
| 169–170 | `perturb:roll`（`w=−2.5`，共 0.66 rad） | 77.30→77.46 | 0.64→0.59 | — |
| 171 | `perturb:seg_end` | 77.59 | 0.56 | — |
| 172–179 | `perturb:push`（0.7 mm/s × 8） | 77.72→**78.74** | 0.53→**0.21** | **始终不是 COMPETITOR** |
| 180 | `perturb_end` | 78.74 | 0.17 | — |
| 181 | `tal_begin` | 78.82 | 0.21 | `JUNCTION_UNKNOWN`，`depth_T=0.472`，`d_T=0.207` |
| 183–190 | `tal S1` 回撤 8 步 | 78.88→79.64 | 0.30→0.87 | — |
| 191–194 | `tal S2` roll | 79.64→79.72 | 0.87 | 滚转几乎无效（+0.03 mm） |

关键判定：整条轨迹中 `state=COMPETITOR` 的帧数为 **0**，因此：

```text
t_enter_competitor = None  →  四事件链不成立  →  本实验并非"错误分支恢复"
```

按计划书 §7.2/§7.3，该阶段结果记为 **NOT_RUN**，**不得**把随后的
`direction_divergence` 恢复冒认为错误分支恢复。

## 3. 失败归因（为什么没生成错误状态）

| 可能原因 | 本轮观测 | 判定 |
|---|---|---|
| 反向相位幅度不足 | 0.66 rad 仅使 `lateral` 从 0.63 降到 0.21（贴回参考路径），未偏向 b48 | **主因**（b48 与目标支夹角 128°，需更大相位改变） |
| 推进量不足 | 8 步 × 0.7 mm/s = 0.74 mm 材料，`s_w` 前进 1.5 mm（沿参考路径而非支内） | 次因 |
| 导管支撑位置偏远 | `carc=74.9`，距分叉 3.6 mm（露出量 ~3.7 mm） | 可能限制楔入 |
| 扰动起点偏早 | 从 `s_w=77.0` 开始，距支口 1.5 mm；此时 J 头尚未与嵴接触 | 可能 |

### 下一步（可直接执行）

1. 相位改为 **−1.32 rad**（与恢复量子同量级但反向），或在 `s_w=78.3`（支口）处执行；
2. 扰动 push 延长到 **12–16 步**、速度 0.9 mm/s（更接近历史 `A_phase` 的诱发条件）；
3. 或用历史 `A_phase` 的 as-run 配置（`PRAC_ACTUATOR=wire` + 8 步 align）复现其 b48 进入
   （历史实测 4.43 mm），再在同一进程内切换到 TAL——这需要在 v2 增加"配置切换"入口。

## 4. 本轮实际获得的次级结果

- 扰动后的构型下，TAL 仍然按 `direction_divergence` 触发并进入 S1/S2（机制泛化到
  "相位被扰动后的开口处"）；
- 但该构型下 1.32 rad 滚转几乎无效（+0.03 mm vs 未扰动时的 +0.59 mm），
  说明**滚转的有效方向依赖当前相位**——与计划书 §5.4"不得假定反向滚转可精确恢复"一致；
- 该 run 的最终 stop 与安全统计见 `REPORT.md` §3。

## 5. 最终状态与次级结果

| 项 | 值 |
|---|---|
| stop | `wall_budget`（`max_wall_min=250`） |
| 步 / 子步 / 墙钟 | 228 / 10 032 / 4.17 h |
| 最大安全弧长 | 89.69 mm |
| 最低间隙 / <−0.02 | −0.00416 mm / **0** |
| J1 严格口径 | **PASS step 138**（depth 2.385）—— 与历史一致，扰动未破坏 J1 |
| J2 严格/控制口径 | **PASS step 186**（depth 0.797，adv 0.277） |
| 竞争支帧数（J2 段） | **0** |
| 恢复事件 | `tal_begin(divergence)` → `release_budget_end` → `tal_eval`×2 → `tal_success`(step 209) |

**次级结论（可写入论文）**：即使基端相位被**反向 0.66 rad** 扰动，
TAL 仍在 2 个相位量子内恢复（trial 1 `not_all_TARGET` → depth 2.55；
trial 2 确认 → depth 4.92），并在严格口径 step 186 入支。
说明"触发—回撤—量子—确认"的结构对初始相位扰动是鲁棒的；
但这**不能**替代错误分支恢复（`t_enter_competitor=None`）。

## 4. 失败归因清单（若未达成，按此逐项排查）

| 可能原因 | 检查量 |
|---|---|
| 回撤材料量与尖端位移传递不足 | `retract_material` 段 `Δx_w` vs 竞争支深度变化 |
| 导管约束阻止真实退出 | 退出窗口内 `depth_C` 与 `d_C` 是否同时下降 |
| 已退出但滚转方向错误 | 退出后 `c_θ` 与 `d_T` 的变化 |
| 目标支判据过严或错误归属 | 严格/控制双口径对照 |
| 局部支撑不足 | 自由段转角、露出量 |
| 恢复动作预算不足 | 是否触及 `phase_max=3` 或 `max_steps=90` |
| 安全层限制 | `safety_blocked` 事件 |
| 扰动未产生竞争支进入 | `perturb` 段结束时 `state` 是否曾为 COMPETITOR |
