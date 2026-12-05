# REPORT — SOFA 双器械 TAL v3：真实错误分支恢复与完整长程验证

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 本轮目录：`diagnostics/dual_device_bifurcation_mechanism_v3/`
- 起始 HEAD：`7e7e0467268cb4f61bd9039615823a55e40763d3`（main，工作区干净）
- 冻结物理：181 848 面碰撞网格、`simplified_sphere_line_v1`（contact 0.02 / alarm 0.5）、
  B 型 J-tip R1.0 mm/72°、dt=0.003 s × 44、LCP 1e-4/3000、`VesselSafetyV4`（−0.02 mm）、
  参考路径 `brain_branch_137_smoothed`（119.084 mm）、固定目标 `[79.9097, 72.1461, 51.301]`
- 未改动：物理、器械、碰撞、摩擦、时间步、LCP、安全容差、参考路径、到达判据

---

## 1. 结论摘要

**本轮未达成最高目标**：在冻结真实 SOFA 双器械环境中，**没有**完成一次真实错误分支的
自动退出与目标支恢复；**也没有**完成同一控制器版本的完整长程目标到达。

已达成且可审计的是：

1. 历史真实错误状态被**确定性生成**（A_phase 动作回放 201 步，`max_dev=0.0000 mm`），
   并由统一 v3 评价器在几何判据处**同进程自动交接**（step 201，b48 depth 2.511）；
2. 三个正式 run（A2/A3/B2）全程 `legacy_effective_total=0`，无历史专用恢复旁路；
3. B2 统一控制器完成 98.132/119.084 mm（82.4%）长程，J1/J2 真实通过（J2 `local_recovery`）；
4. 退出失败被完整归因：材料移动 1.3–1.6 mm 只产生 <0.25 mm 尖端位移，
   回撤被自由段折叠与支内几何锁定吸收（v3 与 v3.1 两种机制、两个独立案例一致）。

失败与未运行项在 §7 验收矩阵中逐项标注（`FAILED` / `NOT_RUN`），未做任何美化。

### 1.1 P0（离线）结论（已定）

| 项 | 结论 | 证据 |
|---|---|---|
| as-run 版本一致性 | v2 的 `tal_controller.py`/`runner_mech_v2.py` **与提交态不一致**（`ASRUN_SOURCE_UNAVAILABLE`）；`code_snapshot/` 不是 as-run 快照 | `ASRUN_REPRODUCIBILITY_AUDIT.md` |
| 竞争支判据 | v2 归一化优势**方向写反**，A_phase/C_ratchet 连续 11 帧真实误入（b48，深度 1.46→3.16 mm）被漏判 | `BRANCH_STATE_AUDIT.md` §1.1 |
| 缺失观测 | v2 在竞争支几何缺失时认证 TARGET；v3 改 INVALID | T9 |
| 退出判据 | v2 用目标支半径/深度替代原竞争支；v3 锁定 C* 并用其独立几何 + 父支归属 + 无其他竞争支 + 安全窗口 | T10/T11 |
| 四事件链 | v2 `ordered=False` 仍 `ok=True`；v3 乱序即失败 | T12 |
| 拓扑顺序 | v2 只遍历 `tal_done`；v3 独立 `junction_progress`，前序未 COMPLETED 禁止认证 | T13 |
| 历史恢复隔离 | v2 启动快照 `legacy_calls=0` 被当成全程为 0；实际 D2_goal/V2_TAL3/A_phase 都含 16 步 legacy `recover_L1` | `ASRUN_REPRODUCIBILITY_AUDIT.md` §3.1 |
| 数据口径 | B 组完整窗口应为 −0.1943 mm（含 baseline mark）/ −0.1847 mm（不含），不是报告中的 −0.226 | `DATA_CORRECTION_REPORT.md` |
| 离线回归 | **23/23 PASS** | `OFFLINE_REGRESSION_REPORT.md` |

### 1.2 真实物理

| 任务 | 结果 | 等级 |
|---|---|---|
| A2：真实错误支自动退出 + 目标支恢复（v3） | 交接 VERIFIED（回放 201 步偏差 0.0000 mm；评价器判定 step 201 / b48 depth 2.511 / 同进程）；退出 **FAILED**（两段回撤 2.64/3.96 mm 无深度响应，b48 depth +1.046/+0.485；两次滚转无效） | **FAILED（目标）/ VERIFIED（交接与审计）** |
| A3：同上，v3.1 单因素（`cath_support`） | 交接与回放 VERIFIED（201 步偏差 0）；`cath_support` 把自由段 2.916→1.116 mm、b48 深度停止恶化（+0.935→+0.051），但尖端位移 <0.25 mm（物理锁定）→ 仍 `competitor_exit_no_response` | **FAILED（未退出）/ PARTIALLY_VERIFIED（机制对照）** |
| B2：branch_137 完整长程（v3） | 98.132/119.084 mm（82.4%），gd 18.711 mm；J1/J2 COMPLETED（J2 `local_recovery`），**J3 真实进入 b85 后退出失败**（同 A2 机理） | **PARTIALLY_VERIFIED** |
| C：第三槽位跨路径 | 未启动（槽位用于 A3；时间不足以完成另一条完整长程，如实标注） | **NOT_RUN** |

**核心负面结论（不修饰）**：v3/v3.1 的 S1_EXIT 在真实错误支中未能实现退出。
三个独立证据（A_phase 回放的 b48、B2 长程自遇的 b85、v3.1 的协同回撤）显示：
回撤行程被自由段折叠吸收，尖端在错误支内被几何/摩擦锁定（材料移动 1.3–1.6 mm，
尖端 3D 位移 <0.25 mm）。这不是判据过严（`window_exit` 的 depth<0.55 是保守且正确的），
而是**当前动作空间下不可达**。因此本轮未达成"真实错误支自动退出 + 目标支恢复"，
也不以任何方式将 `local_recovery` 或部分恢复冒充该结果。

---

## 2. 本轮修复（相对 v2）

| # | 修复 | 文件 | 验证 |
|---|---|---|---|
| R1 | 竞争支归一化优势方向 `adv_norm = q_C − q_T ≤ −0.15` | `branch_state_v3.py` | T6/T7 |
| R2 | 缺失/非有限/安全未知 → `OBSERVATION_INVALID` | 同上 | T9 |
| R3 | 退出锁定 `C*`，禁止用最近竞争支/目标支半径替代 | `tal_controller_v3.py` | T10/T11 |
| R4 | 四事件链乱序 → 失败，成功带 `kind` | 同上 | T12/T14 |
| R5 | 独立 `junction_progress`（正常/恢复共用），冷却 40 步而非永久关闭 | 同上 | T13/T14 |
| R6 | `jx={"J2":{"names":(),"plan":"off"}}` + `j2={}` + 三重断言；`_on_stall` 不再走 legacy L1–L4 | 同上 | T1/T2 |
| R7 | 单步单次观测（同 step 覆盖） | 同上 | T15 |
| R8 | 两类 S1（UNLOAD/EXIT）+ 累计负向材料硬上限 + 末步裁剪 | 同上 | T17 |
| R9 | 滚转量子/累计角度/步数硬上限 | 同上 | T18 |
| R10 | `_begin` → `_tal_begin`（避开父类签名冲突） | 同上 | T2 |
| R11 | 运行结束重新归档 legacy 计数（`versions_final_v3.json`、`control_ownership_final.json`） | `runner_mech_v3.py` | T20 |
| R12 | 真实控制步心跳 `heartbeat.json`（不降安全采样） | `runner_mech_v3.py` | 冒烟/监控 |
| R13 | 监控分层：心跳自适应阈值、安全行、无新最大弧长（60 步） | `scripts/monitor_v3.py` | 冒烟 |

---

## 3. 方法

见 `METHOD_DESIGN.md`。要点：

```text
S0 引导/识别 → S1_UNLOAD（普通受阻）或 S1_EXIT（真实错误支）→ S2 滚转/试探/确认
成功认证：错误支四事件链严格有序；前序分叉 COMPLETED；连续 4 帧 TARGET + 净推进 ≥0.20 mm
```

---

## 4. 离线验收（P0）

### 4.1 统一重评价（9 条历史轨迹）

见 `OFFLINE_REEVALUATION.md`。关键：

- A_phase/C_ratchet 在 J2 的真实误入被 v3 正确识别（首帧 194，最大走廊内深度 3.164/3.230 mm）；
- D2_goal/D_p2exact/E_tol/B_long/V2_TAL3/V2_WRONG2 的 J2 竞争支帧数为 0（无误报）；
- 触发复算：J1/J3 在任何历史轨迹上都不触发；J2 在 171（divergence）或 196（jam）触发
  （`analysis/trigger_audit_v3.json`）。

### 4.2 强断言回归

`tests/test_v3_regression.py`：**23/23 PASS**（`OFFLINE_REGRESSION_REPORT.md`）。

### 4.3 冒烟

| run | 步 | 弧长 | 最低间隙 | <−0.02 | legacy_effective | stop |
|---|---|---|---|---|---|---|
| `V3_smoke` | 7 | 4.056 | +1.2656 | 0 | 0 | max_nav_steps |
| `V3_smoke2` | 4 | 1.414 | +1.4357 | 0 | 0 | max_nav_steps |

冒烟 step 1 arc=0.288898、goal=52.469，与 A_phase/D2_goal 的 step 1 **逐位一致**。

### 4.4 控制权与版本记录口径（重要）

- 控制器事件里的 `step` 是**控制器步**（`_step_idx`），与 `run_nav` 的**记录步**相差
  一个常数偏移：本任务为 **−2**（1 个初始 `switch_nav` + 1 个 runner 旁路的 `roll_probe`）。
  两种编号各自单调一致；报告中比较时按此偏移换算。
- `legacy_calls.wrong_branch` 只表示父类询问被拒（正常）；判断"是否被 legacy 接管"
  必须看 `legacy_effective_total`（j2_start/j2_step/jr_start/jr_step/script/ego 之和）。

---

## 5. 任务 A：真实错误分支恢复

详见 `WRONG_BRANCH_RECOVERY_REPORT.md`。结论：

| 项 | A2（v3） | A3（v3.1） |
|---|---|---|
| 回放 / 偏差 | 201 步 / **0.0000 mm** | 201 步 / **0.000000000 mm** |
| 交接（评价器判定） | step 201 / b48 / depth 2.511 / 窗口 199–201 | 完全一致 |
| 退出 | **失败**（seg0 +1.046、seg1 +0.935、seg2 +0.372） | **失败**（seg0 +1.046、seg1 +0.051、seg2 +0.070） |
| 目标支重入 / 确认 | 无 | 无 |
| 四事件链 | `{199, null, null, null}` | 同 |
| legacy_effective_total | 0 | 0 |
| 安全最低间隙 | −0.0049 mm（0 子步越界） | −0.0049 mm（0 子步越界） |

**结论：FAILED**。历史真实错误状态被成功生成、被自动交接、被完整审计，但**没有退出**。
`cath_support` 是机制对照的阳性结果（自由段 2.916→1.116 mm、深度停止恶化），
但尖端 3D 位移 <0.25 mm —— 当前动作空间下不可达。

## 6. 任务 B：branch_137 完整长程

详见 `FULL_RANGE_NAVIGATION_REPORT.md`。结论：

- 337 步 / 14 784 子步；最终弧长 **98.132 mm**（82.4%），最大 98.378；目标距离 18.711 mm；
- J1 `COMPLETED`、J2 `COMPLETED`（`kind=local_recovery`，trials=2，depth 5.181，链 179≤208）；
- J3 **真实进入竞争支 b85**（depth 0.780）后退出失败（与 A2 同型）；
- 与冻结基线 step 1–171 `max_dev=0.000000 mm`；`legacy_effective_total=0`；
- 安全最低间隙 −0.0114 mm，0 子步越界，0 精化失败；
- **结论：PARTIALLY_VERIFIED**（未到达目标）。

---

## 7. 验收矩阵

> 评级口径：`VERIFIED` / `PARTIALLY_VERIFIED` / `UNVERIFIED` / `FAILED` / `NOT_RUN`

| 项目 | 验收证据 | 等级 |
|---|---|---|
| 实际运行版本一致性 | `versions_v3.json` / `versions_final_v3.json`；A2/B2 同 `tal=8b1458e2`，A3 `v31=59be35a2`；`code_snapshot/asrun_*` | **VERIFIED** |
| 底层物理保持冻结 | `analysis/frozen_check_v3.json`：网格/branches 哈希匹配、6 run 初始状态与 D2_goal 逐位相同、contact 0.02/alarm 0.5/dt 0.003×44/LCP 3000/tol −0.02 | **VERIFIED** |
| 竞争支正确识别 | A_phase 真实正样本（194–204，3.164 mm）+ T7/T8/T10 | **VERIFIED** |
| 目标支正确识别 | 9 条历史统一重评价 + T4/T23 | **VERIFIED** |
| 共享交汇区不误判 | T8/T10；`JUNCTION_UNKNOWN` 分支（B2 J2 首次确认被保守拒绝） | **VERIFIED** |
| 缺失观测正确处理 | T9（5 类 fail-safe） | **VERIFIED** |
| 历史恢复彻底隔离 | A2/A3/B2 的 `legacy_effective_total=0`（运行结束统计）；`j2_names=()`、`plan=off` 三重断言 | **VERIFIED** |
| 真实错误状态成功生成 | A2/A3 回放 201 步 `max_dev=0.0000 mm`；交接 step 201、b48 depth 2.511 | **VERIFIED** |
| 真实退出竞争支 | A2/A3/B2 均 `competitor_exit_no_response`；b48 深度反增或被锁定 | **FAILED** |
| 目标支重新进入（错误支后） | 无 `competitor_exited` → 无 `target_reentered` | **FAILED** |
| 完整错误恢复事件链 | `chain.exit=null`（四事件链未成立） | **FAILED** |
| 恢复后正常导航 | B2 J2 `local_recovery` 后从 80.0 → 98.1 mm 连续推进 | **PARTIALLY_VERIFIED** |
| 完整 branch_137 到达 | B2 `arrived=false`，98.132/119.084 mm | **FAILED** |
| 同构型重复性 | A2/A3 两次独立运行的回放、交接、退出机理完全一致 | **VERIFIED** |
| 跨构型 / 跨路径验证 | 第三槽位用于 A3；`branch_75` 未启动 | **NOT_RUN** |
| 安全与资源健康 | 三个正式 run `n_substeps_below_minus_tol=0`；RSS <1 GB、单核、无 OOM | **VERIFIED** |
| 无遗留进程 | 最终进程检查（见下） | **VERIFIED** |
| 论文研究结论 | 严格限定证据范围（见 §11） | **DELIVERED** |

## 8. 资源

见 `RESOURCE_REPORT.md` §7：累计 **≈18.8 进程小时 < 36**，墙钟 **≈11.9 h < 18**，
峰值并发 2（未超 3）。

## 9. 第三槽位

见 `GENERALIZATION_REPORT.md` §4：**跨路径 NOT_RUN**。槽位按预案用于 v3.1 单因素对照
（A3），因为前置条件"A 成功"不成立且剩余墙钟不足以完成另一条完整长程。

## 10. 产物清单

见 `SHA256SUMS.txt`。每个正式 run 目录含：
`versions_v3.json`、`versions_final_v3.json`、`resolved_config.json`、`run_meta.json`、
`preflight.json`、`run_nav.json`、`progress.json`、`progress.npz`、`safety_trace.csv`、
`health.jsonl`、`heartbeat.json`、`tal_events.json`、`tal_episodes.json`、
`tal_trace.jsonl`、`control_ownership_final.json`、`controller_events.jsonl`、
`branch_state_trace.jsonl`、`recovery_events.json`、`resource_usage.csv`、`summary_v3.json`、
`stop_reason.json`、`handoff_state.json`（handoff run）。

---

## 11. 可发表的结论（严格限定）

### 11.1 已建立（VERIFIED）

1. **历史 as-run 不可复现的实证**：v2 的控制器/runner 与提交态不一致；`code_snapshot/`
   不是 as-run 快照；历史"成功"run 含 16 步 legacy `recover_L1` 且启动快照掩盖了它。
2. **v2 竞争支判据的符号错误**：A_phase/C_ratchet 在 J2 连续 11 帧真实误入 b48
   （最大走廊内深度 3.164/3.230 mm）被漏判；v3 修正后 9 条历史轨迹零误报、真实正样本全检出。
3. **统一控制器在冻结真实 SOFA 中可无旁路长程运行**：B2 337 步、98.132 mm、
   J1/J2 通过、`legacy_effective_total=0`、安全 0 越界。
4. **真实错误状态的确定性生成与同进程交接**：A_phase 动作回放 201 步逐位一致
   （`max_dev=0.0000 mm`），评价器在几何判据处自动交接，物理状态不重置。
5. **退出失效的物理机理**：三个独立证据表明，在本动作空间与 −0.02 mm 安全容差下，
   导丝/导管材料移动 1.3–1.6 mm 只产生 <0.25 mm 的尖端位移；回撤行程被自由段折叠
   与支内几何锁定吸收，竞争支投影深度不降甚至反增。

### 11.2 未建立（不得声称）

- 未完成一次真实错误分支的自动退出与目标支恢复；
- 未完成同一控制器版本的完整长程目标到达（B2 82.4%，J3 退出失败）；
- 无跨路径/跨构型的泛化证据（NOT_RUN）；
- `local_recovery` 不能当作"错误分支恢复"统计。

### 11.3 下一步的最小充分条件（基于本轮证据）

1. 改变**动作空间**而非阈值：需要能对导管近端施加独立轴向/扭转控制
   （本轮 `v_c` 与 `v_w` 的耦合仍不足以解开自由段折叠）；
2. 或改变器械构型（更短的自由段 / 可调弯尖端），使回撤行程直接作用于尖端；
3. 若保持现有动作空间，则应把研究问题改为"错误支内的安全停靠与可解释失败"，
   而不是"自动退出"——本轮已证明后者在当前设定下不可达。
