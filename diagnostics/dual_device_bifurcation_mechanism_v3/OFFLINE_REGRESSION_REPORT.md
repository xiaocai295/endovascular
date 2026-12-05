# OFFLINE_REGRESSION_REPORT — v3 强断言离线回归（P0 硬门槛）

- 测试：`tests/test_v3_regression.py`（23 项，全部来自计划书 §5.4）
- 结果：**23 PASS / 0 FAIL**（`analysis/test_v3_regression_result.json`）
- 运行：`source activate.sh && python diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v3_regression.py`
- 原则：数据驱动用例使用**真实历史 run 的逐环境步轨迹**；
  状态机用例使用**真实 runner 工厂构造的控制器**，只替换逐帧评价输出（脚本化观测）。
  缺数据/缺前置 → 直接 FAIL，不允许静默跳过。

| # | 用例 | 断言要点 | 结果 |
|---|---|---|---|
| T1 | 真实 runner 工厂 + 实际配置 | `_factory` 构造 `TALControllerV3`；`j2_names=()`、`plan=off`、`jx["J2"].names=()`；`tal_cfg` 与 `configs/tal_b137_full.json` 一致；父支几何已注入 | PASS |
| T2 | 继承链方法名/签名冲突 + legacy 入口 | 无 `_begin` 覆盖冲突（v3 用 `_tal_begin`）；`_j2_start` 抛错；`_wrong_branch` 返回 None；`_jr_step` 零动作；`_on_stall` 不设 legacy script | PASS |
| T3 | S0/PRAC 完整入口 | 连续 `step()` 4 步均返回动作且带 `owner` | PASS |
| T4 | 历史 J1 正常通过不误触发 | `D2_goal` J1 邻域 41 帧 TARGET，0 次触发 | PASS |
| T5 | 历史 J2 方向偏离/jam | `V2_TAL3` 在 **step 171** 触发 `direction_divergence` | PASS |
| T6 | 真实竞争支正样本 | `A_phase`：首帧 194、`b48`、走廊内最大 3.164 mm；专用接管窗口在 **201 / 2.511 mm** 成立 | PASS |
| T7 | 竞争支归一化优势方向 | 合成 `q_C<q_T` 场景：v3 判 COMPETITOR(b48)；v2 的 `q_C−q_T≥0.15` 不成立 | PASS |
| T8 | 目标/竞争支半径差异 | 绝对 vs 归一化冲突 → UNKNOWN（不强行归属） | PASS |
| T9 | 缺失/非有限观测 fail-safe | NaN 尖端、safety=None、safety=False、竞争支几何缺失、目标支几何缺失 → 全部 INVALID | PASS |
| T10 | 多竞争支身份锁定 | 两支同时进入时锁最深 `b48`；退出窗口内 `b85` 进入 → 拒绝退出 | PASS |
| T11 | 退出正样本 + 四类反例 | 正样本通过；"仍在走廊内/OUTSIDE/无父支/非连续"全部拒绝 | PASS |
| T12 | 四事件链缺失/乱序 | 缺 `t_exit_comp` → 拒绝确认；乱序 → `ok=False` 且停止 | PASS |
| T13 | 前序分叉未通过 | J1=`TARGET_CONFIRMED` 时拒绝；=`COMPLETED` 时通过 | PASS |
| T14 | 退出后再次进入 | 第一次回 S1_EXIT 且 `reentries=1`；超限 → `competitor_reentry_loop` 停止 | PASS |
| T15 | 同一步不重复追加 | 同 step 连续 `_hist` 长度不变 | PASS |
| T16 | 非连续历史窗口 | 1,2,4,5 → `non_consecutive_env_steps` | PASS |
| T17 | 回撤材料硬上限 | 累计 ≤ 10 mm；`cap=4.0` 时末步被裁剪（出现 |v|<2.5） | PASS |
| T18 | 滚转次数/角度硬上限 | `phase_max×roll_steps` 与 `phase_max×psi` 均不超；`phase_budget` 停止 | PASS |
| T19 | 安全层最高优先级 | `safety_ok=False` → 动作 None + `safety_blocked` | PASS |
| T20 | 实际运行配置/版本记录 | `versions_v3.json` 含自有/继承模块 SHA、`tal_cfg`、`legacy_isolation`；`resolved_config.json` 记录 550 步/0.132 s | PASS |
| T21 | 回放→TAL 交接控制权 | `t_enter_comp=196` 保留；首步 `owner=TAL_RELEASE`、`legacy_recovery_active=False`；`tal_recovery_begin` 事件存在 | PASS |
| T22 | 超时/重复失败停止 | 步预算耗尽 → 停止；重复受阻无响应 → `repeated_stall_no_response` | PASS |
| T23 | 进入确认 vs 稳定运动确认 | 先 `confirm_observe`/`confirm_push`，再严格确认；`t_enter_target < t_recovery_confirmed` | PASS |

---

## 1. 本轮专门新增的回归（针对"曾消耗数小时才暴露"的问题）

1. **T2**：`_begin` 方法名冲突。v2 的 as-run 代码即使用 `_tal_begin`，提交态源码退回
   `_begin` 会在 J1 准备协议第一步 TypeError（见 `ASRUN_REPRODUCIBILITY_AUDIT.md` §2.2）。
2. **T7**：竞争支归一化优势方向。v2 的符号错误使 11 帧真实误入完全不可见。
3. **T9**：缺失观测被认证为 TARGET。任务声明竞争支几何缺失时必须 fail-safe。
4. **T12**：`ordered=False` 仍写 `ok=True` 的旁路。
5. **T15**：触发步 `_prac_step` 与 `_tal_step` 同时追加历史，导致连续窗口检查必然失败。
6. **T17**：回撤 2.5 mm 硬上限实际执行 2.64 mm（末步未裁剪）。
7. **T22**：重复受阻恢复无响应时不得无限重试。

## 2. 未覆盖/边界说明

- 真实 SOFA 物理闭环不在离线测试范围内（由 `V3_smoke`/`V3_smoke2` 冒烟与正式 run 覆盖）。
- `T3` 使用合成观测驱动真实控制器的 S0/PRAC 链，不包含 SOFA 状态量（`axis/bend` 为合成值）。
- 历史 `A/C` 组的机制数据未能同精度重算（`DATA_CORRECTION_REPORT.md` §1.3），未纳入断言。

## 3. v3.1 单因素变体的追加验证（2026-12-05）

v3.1 是 v3 的**独立文件**（`controllers/tal_controller_v31.py`），唯一差异是
`exit_adjust_mode="cath_support"`：无响应段用 3 步导管前进（v_c=+4.0，全程 ≤1.8 mm）
缩短自由段，随后回撤改为 `v_c=v_w`。判据、阈值、预算、物理、安全容差全部不变。

```text
source activate.sh && python diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v31_exit_adjust.py
# => 7 PASS / 0 FAIL
```

| 断言 | 内容 | 结果 |
|---|---|---|
| T31-A | `exit_adjust_mode=roll` 时与 v3 动作**逐位相同**（14 步），无响应语义一致 | PASS |
| T31-A2 | 无响应证据真实（`d_depth<0`，回撤反增深） | PASS |
| T31-B | cath_support 调整=纯导管前进（`v_c>0, v_w=w=0`），分两组各 3 步 | PASS |
| T31-B2 | **全程**累计 ≤1.8 mm；第二组末步被裁剪（0.528→0.216→0） | PASS |
| T31-C | 协同回撤（`v_c=v_w<0`）生效 | PASS |
| T31-C2 | 材料预算只计 `|v_w|`（导管前进不抵扣 10 mm） | PASS |
| T31-D | 退出判据未放宽（depth≥0.55 时即使 `d>R+tol` 且 `inside=False` 也不认证） | PASS |

另将既有 23 项回归**整体跑在 v3.1 实现上**（`/tmp/run_v31_regression.py`，
不覆盖 v3 的结果文件）：**23 PASS / 0 FAIL**（含 T6 真实正样本、T10 身份锁定、
T11 退出反例、T12 四事件链、T17 回撤上限、T20 版本记录、T21 交接、T22 停止路径）。

结论：v3.1 的改动是**单因素且可回归的**；它在真实物理中的效果见
`WRONG_BRANCH_RECOVERY_REPORT.md` §6（机制对照阳性，但未实现退出）。

## 4. v3.2 记账/顺序修复与 v3.3 引导观测（第二轮）

```text
tests/test_v32_accounting.py   7 PASS / 0 FAIL
tests/test_v33_guide.py        7 PASS / 0 FAIL
既有 23 项（v3.2 实现）        23 PASS / 0 FAIL
既有 23 项（v3.3 实现）        23 PASS / 0 FAIL
v3.1 7 项套件（v3.2/v3.3）      6 PASS / 1 FAIL（T31-A 的"与 v3 逐位一致"）
```

T31-A 的 1 项失败是**预期的正确行为变化**：F1 修复后每段回撤步数由 v3.1 的
"2+1+1" 变为 "2+2+2"（`T32-F1c` 已量化），因此不再可能与 v3 动作逐位相同。
其余 6 项（cath_support、1.8 mm 上限与裁剪、协同回撤、判据不放宽）保持通过。

新增断言摘要：

| 断言 | 内容 |
|---|---|
| T32-F1/F1b/F1c | `adjust_end` 后段内计数重置；`rel_steps_total` 仅计回撤步；三段回撤 4→6 步对照 |
| T32-F2/F2b | 材料未动时 `cum_material=0`、`cum_cmd>0`；预算不因指令积分提前耗尽 |
| T32-F3 | `cum_material` 精确等于 `xtip_w` 变化（2.31 mm），事件并列两列 |
| T32-F4 | 同一浅层场景：v3.2 认证成功、v3.1 报 `competitor_exit_no_response` |
| T33-A/B | B2 J3 发出 `approach_deviation`（lat 0.461，提前 3.41 mm）；D2_goal 发 `approach_ok`（0.673），零误报 |
| T33-C/D/E | 事件仅在 `[arc−4, arc−0.2]`；每分叉每类一次；`guide_enable=False` 零事件 |
| T33-F/G | `guide_pause_guard` 仅在 `d_j≤1.5 mm` 抑制 `pause_realign`；默认关闭不改行为 |
