# OFFLINE_REEVALUATION — 同一评价器对全部可比历史轨迹的重新评价（v3 P0-3）

- 脚本：`analysis/reeval_v3.py`（`JunctionStateEvaluatorV3`，参数 `DEFAULTS_V3`）
- 输出：`analysis/offline_reevaluation_v3.json`（逐帧序列）、`analysis/offline_reevaluation_v3.md`（汇总表）
- 覆盖：`D2_goal`、`D_p2exact`、`E_tol`、`A_phase`、`C_ratchet`、`B_long`、
  `FSM_b137`、`V2_TAL3`、`V2_WRONG2`（9 条）
- **同一版本、同一组参数**处理全部记录；不再把旧评价器的 step 与新评价器的 step 直接相减。

---

## 1. 汇总

| run | stop | 最大安全弧长 | J1 严格确认 | J2 竞争支（首帧/最大深度） | J2 竞争支退出 | J2 严格确认 | J3 严格确认 |
|---|---|---|---|---|---|---|---|
| `D2_goal` | goal_reached | 117.22 | 139 | — | — | 209 | 384 |
| `D_p2exact` | wall_budget | 96.13 | 139 | — | — | 209 | — |
| `E_tol` | wall_budget | 90.61 | 136 | — | — | 192 | — |
| `A_phase` | interrupted | 78.71 | 136 | **194 / 3.164 mm** | 无（run 在支内被人工停止） | — | — |
| `C_ratchet` | interrupted | 78.71 | 136 | **194 / 3.230 mm** | 无 | — | — |
| `B_long` | j2_search_exhausted | 86.26 | 136 | — | — | 192 | — |
| `FSM_b137` | stopped | 74.01 | 139 | — | — | — | — |
| `V2_TAL3` | wall_budget | 95.62 | 139 | — | — | 183 | — |
| `V2_WRONG2` | wall_budget | 89.69 | 139 | — | — | 207 | — |

（"严格确认"= 连续 4 帧 TARGET + 窗口净推进 ≥0.20 mm + 深度 ≥1.0 mm + 安全 + 前序分叉已完成）

---

## 2. 关键结论

### 2.1 历史确实存在真实错误支进入（A_phase / C_ratchet）

- 首帧 `step 194`，锁定竞争支 `b48`，深度 `1.458 mm`；
- 最大走廊内深度 `3.164 mm`（A）/ `3.230 mm`（C）；
- 连续 11 帧（194–204）满足"走廊内 + 深度 ≥0.55 + 绝对/归一化双优势"；
- 该段 `depth_target(b153)=0.00`，`d_C≈0.36–0.74 < R_C≈0.80`，`adv_norm≈−0.92…−3.25`；
- **v2 评价器在这些帧全部输出 JUNCTION_UNKNOWN**（符号错误，见 `BRANCH_STATE_AUDIT.md`）。

历史 4.43/4.44 mm 的读法修正：

- `A_phase` 的 `max_depth_comp_any = 4.4283 mm`、`C_ratchet = 4.4439 mm`，
  对应"沿 b48 中心线投影的最大深度"（该帧 `inside=False`，尖端已贴壁）；
- 走廊内（`inside=True`）的最大深度是 `3.164 / 3.230 mm`。
- 两种读数都证明**真实进入了错误支**；论文中应分别标注"走廊内深度"与"投影深度"。

### 2.2 V2_WRONG2 仍然不是错误支正样本

- J2 最大走廊内竞争支深度 `0.152 mm`（< 0.55），`COMPETITOR` 帧数 0；
- 与 v2 结论一致：反向 0.66 rad + 8 步推进未生成错误状态；
- 其"TAL 恢复成功"只能算**局部恢复/泛化**，不能算错误分支恢复。

### 2.3 正常通过的 run 不产生误判

- `D2_goal`/`D_p2exact`/`E_tol`/`B_long`/`V2_TAL3`/`V2_WRONG2` 的 J2 竞争支帧数为 0；
- J1 的竞争支（b155）在 v3 下也从未达到"走廊内 + 深度 ≥0.55 + 双优势"
  （最大走廊内深度 0.606 mm，仅 1 帧，`comp_frames=2` 不会触发）；
- 说明修复后的判据**没有**把正常通过变成误报。

### 2.4 口径差异说明（必须写进论文）

- `V2_TAL3` 的 J2 严格确认：v2 报 `181`，v3 重评 `183`。
  原因：v3 的 TARGET 需要绝对+归一化双证据，且确认要求 4 帧 + 0.20 mm；
  v2 的窗口在同一物理段早 2 帧成立。
- `D2_goal` 的 J2 严格确认 `209`，与历史 `D2_goal` 报告的"控制口径 step 208 / 严格 209"一致。
- 因此本轮所有"改善幅度"都以 v3 统一口径计算，不与旧口径混用。

---

## 3. 逐帧证据（节选：A_phase J2，v3 状态）

| step | s_w | 状态 | depth_t | d_t | d_c | adv_abs | adv_norm | 父支 inside |
|---|---|---|---|---|---|---|---|---|
| 188 | 78.528 | JUNCTION_UNKNOWN | 0.000 | 0.860 | 0.811 | −0.049 | −0.084 | False |
| 192 | 78.597 | JUNCTION_UNKNOWN | 0.000 | 1.171 | 0.829 | −0.342 | −0.464 | False |
| **194** | 78.581 | **COMPETITOR(b48)** | 0.000 | 1.459 | 0.744 | −0.715 | −0.920 | False |
| **198** | 78.714 | **COMPETITOR** | 0.000 | 1.796 | 0.426 | −1.370 | −1.739 | False |
| **203** | 78.714 | **COMPETITOR** | 0.000 | 3.029 | 0.562 | −2.467 | −3.128 | False |
| 205 | 78.714 | JUNCTION_UNKNOWN | 0.000 | 3.471 | 0.858 | −2.613 | −3.249 | False |

（205 起 `d_C > R_C`，走廊归属消失但投影深度仍在增长 → UNKNOWN；
这正是"不得把 OUTSIDE/UNKNOWN 当作退出证据"的原因。）

完整逐帧序列见 `analysis/offline_reevaluation_v3.json` 的 `runs[*].junctions[*].series`。
