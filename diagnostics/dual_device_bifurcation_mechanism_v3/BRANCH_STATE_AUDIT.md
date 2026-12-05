# BRANCH_STATE_AUDIT — 统一分支归属评价审计与修复（v3 P0-2）

- 新实现：`controllers/branch_state_v3.py`（`JunctionStateEvaluatorV3`）
- 被替换对象：`dual_device_bifurcation_mechanism_v2/controllers/branch_state.py`（v2）
- 离线验证：`tests/test_v3_regression.py` T6–T11、T16；`analysis/reeval_v3.py`

---

## 1. v2 的三处系统性缺陷（均有真实数据复现）

### 1.1 归一化优势方向写反（决定性）

v2：

```python
rel_lead = min(v["d_mm"] / max(v["radius_mm"], rf) for v in known.values()) \
           - dT / max(RT, rf)              # = q_C - q_T
...
(v["d_mm"] / max(v["radius_mm"], rf) - dT / max(RT, rf)) >= cfg["rel_lead"]
```

`q = d / max(R, floor)`。竞争支更近时 `q_C < q_T`，即 `q_C - q_T < 0`；
v2 却要求 `>= +0.15`（竞争支更远）才判 COMPETITOR。**方向完全相反。**

真实后果（`A_phase`/`C_ratchet`，同一评价器离线重评）：

| step | b48 depth | d_C | R_C | d_T(b153) | v2 状态 | v3 状态 |
|---|---|---|---|---|---|---|
| 194 | 1.458 | 0.744 | 0.801 | 1.459 | JUNCTION_UNKNOWN | **COMPETITOR(b48)** |
| 197 | 1.735 | 0.435 | 0.793 | 1.711 | JUNCTION_UNKNOWN | **COMPETITOR** |
| 200 | 2.268 | 0.355 | 0.801 | 2.222 | JUNCTION_UNKNOWN | **COMPETITOR** |
| 203 | 2.947 | 0.562 | 0.790 | 3.029 | JUNCTION_UNKNOWN | **COMPETITOR** |

连续 11 帧（194–204）真实处于 b48 走廊内（深度 1.46→3.16 mm），v2 一帧也未识别。
v2 报告中"竞争支 0 帧"因此**不能作为未误入的证据**。

### 1.2 缺失观测被认证为 TARGET

```python
known = {n: v for n, v in comps.items() if not v.get("missing")}
lead = (dC - dT) if dC is not None else None
...
elif (insideT and dep_ok_T and (lead is None or lead >= lead_mm) and safety_ok):
    out["state"] = TARGET
```

任务声明的竞争支几何缺失 → `known` 为空 → `lead=None` → 条件放行 → **TARGET**。
v3：必需几何缺失（目标支或任一竞争支）→ `OBSERVATION_INVALID`（T9）。

### 1.3 安全失败被当作"已退出/无异常"

v2 的 `evaluate` 只在 TARGET 分支检查 `safety_ok`，COMPETITOR/UNKNOWN 不受约束；
退出判据也只比较深度/距离，不要求窗口内安全。v3：
- `safety_ok is None` → `OBSERVATION_INVALID(safety_unknown)`
- `safety_ok is False` → `OBSERVATION_INVALID(safety_fail)`（不能作为进入或退出证据）
- `window_exit` 要求连续窗口内每帧安全。

---

## 2. v3 判据（对每个已声明竞争支同时成立）

```
adv_abs[c]  = d_C - d_T          (<0 竞争支更近，>0 目标支更近)
adv_norm[c] = q_C - q_T          (<0 竞争支相对更近)

COMPETITOR[c] ⟺ inside_C ∧ depth_C ≥ 0.55 ∧ adv_abs ≤ -0.15 ∧ adv_norm ≤ -0.15
TARGET        ⟺ inside_T ∧ depth_T ≥ 0.50 ∧ ∀c(adv_abs ≥ +0.15 ∧ adv_norm ≥ +0.15)
                 ∧ safety_ok
```

判决优先级与模糊处理：

1. 观测无效 / 几何缺失 / 非有限 → `OBSERVATION_INVALID`（fail-safe）
2. 邻域外 → `OUTSIDE_LOCAL_REGION`（**不得**作为退出证据）
3. 安全失败 → `OBSERVATION_INVALID`
4. 竞争支成立且目标支不在走廊 → `COMPETITOR`（锁定 `competitor_id`）
5. 竞争支与目标支**同时**在走廊内 → `JUNCTION_UNKNOWN`（共享交汇区不硬判）
6. 绝对与归一化证据方向冲突 → `JUNCTION_UNKNOWN`
7. 目标支成立 → `TARGET`
8. 分叉前 → `APPROACH`；其余 → `JUNCTION_UNKNOWN`

### 2.1 半径差异的处理（结合实际血管几何）

- b153 半径 0.66–0.79 mm，b48 半径 0.70–0.81 mm，b85 0.6–0.7 mm：
  三条支的半径量级接近，**归一化只在半径明显不同时才改变判决**。
- 因此采用"绝对 + 归一化**双证据同向**"：任一单独成立都不够；
  两者冲突时输出 UNKNOWN（T8 用 `d_T=0.6/R_T=0.30` 对 `d_C=0.7/R_C=1.20` 构造冲突）。
- 半径缺失/非有限 → INVALID；`radius_floor=0.30 mm` 防止极小半径放大比值。

### 2.2 多竞争支与身份锁定

- 进入时 `competitor_id = argmax(depth, -d)`（最深且最近者），写入
  `tal["c_star"]` 与 `tal["c_lock"]`（深度/距离/半径/inside/弧长/步号）。
- 退出阶段只用 `c_star` 自己的投影；**不再用"最近竞争支"替代**。
- 其他竞争支若在退出窗口内进入（inside ∧ depth≥0.55）→ 拒绝退出认证（T10）。

---

## 3. 窗口判据

| 函数 | 语义 | 失败条件 |
|---|---|---|
| `window_all(hist, state, n)` | 连续 n 个环境步均为 state 且安全 | 窗口过短 / 非连续 step / 有非 state 帧 / 安全失败 / 禁止状态出现 |
| `window_exit(hist, c_star, n, 0.55)` | 锁定 C* 连续 n 帧真实退出 | 状态为 INVALID/OUTSIDE / 安全失败 / C* 深度未降到 0.55 以下 / C* 仍在走廊内（`d≤R+tol`）/ 未回到父支或交汇邻域 / 其他竞争支进入 / 非连续 step |
| `advance(hist, n, key)` | 窗口净推进 | 窗口不足或端点缺失 |

`OUTSIDE_LOCAL_REGION` 与 `JUNCTION_UNKNOWN` **都不能**单独充当退出证据：
前者只表示"不在该分叉邻域"，后者表示"证据不足"。

---

## 4. 离线验证结果（统一重评价，9 条历史 run）

| run | J1 strict | J2 竞争支（首帧/最大深度） | J2 strict | J3 strict | 结论 |
|---|---|---|---|---|---|
| `D2_goal`（真实到达） | 139 | — | 209 | 384 | 与历史成功一致 |
| `D_p2exact` | 139 | — | 209 | — | 一致 |
| `E_tol` | 136 | — | 192 | — | 一致 |
| `A_phase` | 136 | **194 / 3.164 mm** | — | — | 真实误入，v2 未识别 |
| `C_ratchet` | 136 | **194 / 3.230 mm** | — | — | 真实误入，v2 未识别 |
| `B_long` | 136 | — | 192 | — | 一致 |
| `FSM_b137` | 139 | — | — | — | 与 v1 失败点一致 |
| `V2_TAL3` | 139 | — | 183 | — | v2 报 181，差 2 步（v3 口径更严） |
| `V2_WRONG2` | 139 | — | 207 | — | 扰动未造成真实误入（与 v2 结论一致） |

`V2_TAL3` 的 181 vs 183 差异来源：v3 要求 4 帧 TARGET + 净推进 ≥0.20 mm + 深度 ≥1.0 mm，
且 TARGET 需绝对/归一化双证据；v2 的窗口在同一段给出 181。**这是口径差异，不是回归**。

---

## 5. 与"真实错误支退出"的接口

`window_exit` 是唯一退出认证入口，输入必须是**锁定 C\*** 的逐帧证据。
它同时被在线控制器（`tal_controller_v3._tal_step`）和离线分析器
（`analysis/reeval_v3.py`）调用，保证"控制器日志"与"原始轨迹独立复核"同一口径。
