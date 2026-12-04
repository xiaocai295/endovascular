# FSM_PHYSICAL_VALIDATION — 修复版统一 TAL 控制器的真实物理闭环

- run：`V2_TAL3`（`MECH_MODE=tal`，seed 0，`configs/tal_J2.json`，`--max-nav-steps 300 --max-wall-min 320`）
- 入口：`runner_mech_v2.py` + `launch_v2.sh`
- 控制权：`versions_v2.json` 记录 `j2_names=[]`、`j2_plan=off`、`jx_names={'J2': []}`、
  **`legacy_calls` 六项全部为 0**（历史 J2/J3/jr 从未被调用）

---

## 1. 前缀保真（S0 未被破坏）

`scripts/prefix_fullcheck.py`（42 字段全量比较）对 `D2_goal` 与 `V2_TAL3`：

```text
common_steps = 202, fields_compared = 7605
identical_until = 171
first_divergence = step 172  {action[0]: 3.2（TAL 回撤）, material_mm: +0.4224, ...}
max_abs_diff_all = 5.99e+01（分歧后正常，因为动作不同）
```

即：**TAL 首次介入之前（0–171 步）与历史成功基线逐位一致**，
首个分歧点就是 TAL 接管的那一步（step 172）。这满足计划书 §6.3 的要求。

## 2. 触发

| 项 | 值 |
|---|---|
| 触发步（记录） | **171**（`s_w=77.563 mm`，J2 弧长 78.528，即支口前 0.97 mm） |
| 触发原因 | **`direction_divergence`**（非 jam） |
| 当时状态 | `JUNCTION_UNKNOWN`（`d_T=1.280`、`d_C=1.383`，差 0.10 < lead 0.15） |
| 深度/方向 | `l_T=0.524 mm`、`c_θ` 三帧 = −0.20 / −0.30 / −0.26，材料仍在进给 |
| 与历史对比 | 历史 jam 判据在 step 187 才识别，**提前 16 步** |

符合计划书 §5.2 情况 B（方向偏离、未进入错误分支）。

## 3. S1 有限回撤（双上限）

| 项 | 值 |
|---|---|
| 步数 / 材料回撤 | **8 步 / 2.64 mm**（上限 2.5 mm + 一步执行粒度；未出现 v1 的 14.3 mm 无界回撤） |
| `Δs_w` | 77.563 → **79.111**（+1.55 mm，尖端沿路径前进而非后退） |
| 状态变化 | `JUNCTION_UNKNOWN` → **`TARGET`** |
| 结束事件 | `release_budget_end`（`exited=false`，对 divergence 不要求退出分叉） |
| 露出量 | 3.32 → 3.68（保持 ≥3.2，未出现导丝缩进导管） |

## 4. S2 相位量子与唯一确认

| trial | 动作 | 评估步 | `state` | `l_T` | `d_T` | 窗口 adv | 结论 |
|---|---|---|---|---|---|---|---|
| 1 | roll 1.32 rad + push×5 | 188 | TARGET | **1.810** | 0.590 | **0.189** | `insufficient_advance`（差 0.011 mm 未达 0.20） |
| 2 | roll 1.32 rad（累计 2.64）+ push×5 | 198 | TARGET | **4.027** | 0.590 | **0.878** | **确认通过** |

```text
tal_success: step=198, depth=4.027, d_target=0.590, trials=1(第二次量子), roll_cmd=2.64
t_recovery_confirmed = 198
chain: t_enter_competitor=None, t_exit_competitor=None, t_enter_target=None
       → 非错误分支恢复，ordered=True（不适用四事件链）
```

随后 `tal_restore`（step 200）→ 回 S0，step 201 起恢复常规推进（`v=4.0`，`arc` 82.96→84.58）。

## 5. 安全

| 项 | 值（全程 279 步） |
|---|---|
| 物理子步 | 12 276 |
| 最低表面间隙 | **−0.00397 mm**（> −0.02） |
| 低于容差子步 | **0** |
| 局部精化失败 | 0 |
| 安全锁存 | 无 |
| `SAFETY_GUARD` 接管 | 未发生 |

## 6. 逐项对照计划书 §6.1 的十条

| # | 要求 | 结果 | 证据 |
|---|---|---|---|
| 1 | J1 不再误触发 | **PASS** | `tal_events` 中无 J1 记录；只在 step 171 触发 J2 |
| 2 | J1 按严格分支证据真实通过 | **PASS（沿用 S0）** | 0–171 步与 `D2_goal` 逐位一致（`D2_goal` 的 J1 在严格口径 step 138 成立） |
| 3 | J2 能识别真实异常 | **PASS** | step 171 `direction_divergence` |
| 4 | J2 恢复动作完全由新 FSM 执行 | **PASS** | 每步 `owner ∈ {TAL_RELEASE, TAL_ROLL, TAL_PROBE}`；`legacy_calls` 全 0 |
| 5 | 无历史 J2/J3 专用旁路 | **PASS** | `j2_names=[]`、`plan=off`、`_j2_start` 抛错未触发（计数 0） |
| 6 | 恢复后真实进入目标支 b153 | **PASS** | `l_T=4.027 mm`、`d_T=0.590`（b153 半径 0.66）、`d_C=1.99` |
| 7 | 严格与容差口径分别成立 | **PASS** | 独立离线判定（4 帧 + adv≥0.20）：严格 `d≤R` **step 181**（depth 0.950）、控制 `d≤R+0.10` step 180（depth 0.902） |
| 8 | 成功后返回正常导航 | **PASS** | step 200 `tal_restore` → step 201 起 `push` |
| 9 | 后续不出现新异常振荡 | **PASS** | J2 之后 TARGET 72 帧、COMPETITOR **0 帧**；J3 段 TAL 未触发（`tal_events` 仅 J2） |
| 10 | 全程满足安全认证 | **PASS（截至 step 204）** | 0 子步超限、0 精化失败、无锁存 |

## 7. 严格 / 控制双口径

| 口径 | 判据 | 本 run 结果（`analysis/tal_V2_TAL3.json`） |
|---|---|---|
| 严格 | `d_T ≤ R`（无容差），4 帧 + 深度增量 ≥0.20 | **PASS step 181**，depth 0.950，adv 0.279 |
| 控制 | `d_T ≤ R + 0.10` 且 `safety.ok` | **PASS step 180**，depth 0.902，adv 0.265 |

两口径几乎同时成立（相差 1 步）。对照历史：
- v1 `D2_goal` 严格口径要到 **step 262**，容差口径 step 208；
- v1 `V2_TAL`（旧）在 J1 误触发并死锁；
本项目前在 **J2 严格口径下提前 81 步**成立，且进入过程 `COMPETITOR` 帧数 = **0**。

J1 独立复核：严格/控制均在 **step 138**（depth 2.385，adv 1.664），与 `D2_goal` 完全一致
→ 说明 S0 未被破坏。

## 8. 方法待改项（不事后修改已跑轨迹）

1. **确认阈值 0.20 mm/4 帧偏严**：trial 1 的窗口增量 0.189 mm 被拒，多消耗一个相位量子。
   建议改为**相对阈值**：`窗口 Δl_T ≥ 0.5 × 窗口 Δx_w × η_min`（`η_min=0.25`），
   或按 0.119 mm/步材料 × 3 间隔 × 0.5 = 0.18 mm 设定。
   本轮**不修改**，以免对已运行轨迹做事后适配；修改后需重新验证。
2. **`direction_divergence` 触发的位置在支口前 0.97 mm**（`l_T=0.52`），
   此时 S1 回撤的价值主要来自"卸载"而非"退出"——与 B/D 消融结论一致。
3. **S2 的两次相位量子共 2.64 rad**（>180°），说明 1.32 rad 不是通用最优幅度；
   应保留"量子 + 响应评价"，不要固定单次角度（与计划书 §5.4 一致）。

## 9. 结论

- **一级验收（局部分叉恢复）达成**：J1 不误触发、J2 由 TAL 独立恢复并在**严格口径 step 181**
  通过、恢复后回 S0 继续导航、无历史旁路、无安全超限、竞争支 0 帧。
- **二级验收（完整长程到达）未达成，原因是预算而非物理失败**：
  `stop_reason=wall_budget`（`max_wall_min=320`），终止于 **arc 95.62 / 119.084 mm（80.3 %）**、
  目标距离 **20.24 mm**，J3（97.86）前 **2.24 mm**。
  历史 `D2_goal` 用 405 步 / 8.56 h 才到达；本 run 只有 279 步 / 5.36 h。
  按计划书 §6.2，这应报告为"局部分叉恢复成功"，不得称为物理失败。
