# M2-R 最小修复与并行物理验证报告

日期：2026-12-11；基线：冻结 v9 `926936d4`（物理指纹 `f86a9af3…`）；
上一轮 `branch_recovery_research_v1`（`b574b8a`）。
本报告只使用真实 SOFA 运行与离线可复算证据。

## 0. 结论摘要

- 8 组真实物理实验全部结束（b116_B / b22_B × M2-R / flip / geometry / support），
  统一 160 步实验段预算；无安全锁存、无低于容差子步、无异常。
- **b116 J2：四个变体都实现了竞争支退出与目标支重进入**。
  M2R / FLIP / SUPPORT 完全一致：退出 239、恢复推进 253、重进入 278
  （`sustained_target`，3 帧），实验段弧长 +5.989 mm，重进入后 20 步
  +1.354 mm。GEOMETRY 重进入较晚（283），弧长 +1.260 mm、20 步 +0.624 mm，
  并在 324 步 `m2r_roll_budget_exhausted:J2`。
- **b22 J3：M2R / FLIP / SUPPORT 出现重进入（383），但没有持续目标支推进**：
  重进入后 20 步弧长 **−2.261 mm**，最终弧长 82.112，仍在 J3 口部附近；
  GEOMETRY **没有重进入**。不能把 383 的重进入单独当作恢复成功。
- 关键机制：**释放后的 0° 纯推进候选（3 步 0.7 mm/s）**在两个 B 状态都
  给出了 `approach` 接受（b116 Δdepth +0.232 / Δs +0.257；
  b22 Δdepth +0.237 / Δs +0.213）。b116 只执行了 1 个候选就进入；
  额外滚转候选并非 b116 成功所必需。
- **M2-R-support 未被真正触发**：由于 0° 候选已成功，`support_begin=0`。
  因此本轮**没有** M3 支撑有效性的真实证据，不能宣称支撑调整有效或无效。
- F01–F08 修复均有离线负向测试；13/13 PASS。所有运行 `consistency.pass=true`。

## 1. F01–F08 实际修复

| ID | 修复 | 离线验证 |
|---|---|---|
| F01 | 关闭候选记忆；候选只真实执行或因相位零变化/预算显式记录 | T01 |
| F02 | 绝对相位 0/±30/±60/±90°；最后一步执行剩余角度；记录指令与实际基端旋转 | T02 |
| F03 | 3 步试探真实执行 3 步（候选 CSV 实测 feed=0.2772=0.7×0.132×3） | T03 |
| F04 | 支撑 8/6 步真实执行；按 `expo` 反馈验证位置达成量 | T04 |
| F05 | 只用本次纯滚转前后误差计算 `g_local`，不混历史累计/推进误差 | T05 |
| F06 | 先查 safety/完整性/竞争支；区分 enter/approach/transport_only/competitor/reject | T06 |
| F07 | 统一预算；同一观测只计一次确认帧；滚转/回撤/步数动作前裁剪 | T07/T08 |
| F08 | 重进入必须有完整退出；快速穿越只用深度前沿；前缀只观测不决策；
flip/variant 入指纹；事件带真实步号与观测编号；双器械一致性检查 | T09–T13、`check_consistency.py` |

## 2. 实验配置

| 组 | 前缀 | 接管 | 实验段 | 总步 |
|---|---|---|---:|---:|
| b116-B × 4 | b116_B_s208 | 209 | 160 | 368 |
| b22-B × 4 | b22_B_s280 | 281 | 160 | 440 |

8 个独立 SOFA 进程，同一 seed=0 冷启动与真实动作前缀，初始状态逐位一致
（`init_arc_delta=0.0`、`init_tip_delta=0.0`）。

## 3. 结果

### 3.1 b116 J2

| 变体 | 停止 | 竞争支最后 | 退出 | 恢复 | 重进入 | 弧长增量 | 重进入后 20 步 | 滚转成本 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| M2R | max_nav_steps | 207 | 239 | 253 | **278** | **+5.989** | **+1.354** | 4.963 rad |
| FLIP | max_nav_steps | 207 | 239 | 253 | **278** | **+5.989** | **+1.354** | 4.963 rad |
| GEOMETRY | m2r_roll_budget_exhausted | 207 | 239 | 253 | **283** | +1.260 | +0.624 | 9.320 rad |
| SUPPORT | max_nav_steps | 207 | 239 | 253 | **278** | **+5.989** | **+1.354** | 4.963 rad |

- 目标支进入均为 `sustained_target`（连续 3 帧）。
- 候选动作：0° 纯推进 3 步，`Δdepth=+0.232 mm`、`Δs=+0.257 mm`，
  判定 `approach`；随后原 `approach2` 完成进入。
- FLIP 与 SUPPORT 结果与 M2R 完全一致，因为 0° 候选位于首位且已成功；
  本轮无法用 FLIP 区分“后续候选顺序敏感性”。
- GEOMETRY 的 0° 候选 `Δdepth=+0.744 mm`，但因几何前瞻/距离优势条件
  只判 `transport_only`，未接受；随后 5 个滚转候选均 `transport_only`，
  最终滚转预算耗尽。之后由基础 `approach2` 在 283 步进入，
  但推进收益明显低于 M2R。

### 3.2 b22 J3

| 变体 | 停止 | 竞争支最后 | 退出 | 恢复 | 重进入 | 弧长增量 | 重进入后 20 步 |
|---|---|---:|---:|---:|---:|---:|---:|
| M2R | j2_search_exhausted:J3 | 306 | 311 | 325 | 383 | −2.344 | **−2.261** |
| FLIP | j2_search_exhausted:J3 | 306 | 311 | 325 | 383 | −2.344 | **−2.261** |
| GEOMETRY | j2_search_exhausted:J3 | 306 | 311 | 325 | — | −2.295 | — |
| SUPPORT | j2_search_exhausted:J3 | 306 | 311 | 325 | 383 | −2.344 | **−2.261** |

- M2R / FLIP / SUPPORT 的 0° 候选同样 `Δdepth=+0.237`、`Δs=+0.213`，
  判 `approach`；但后续目标支进入发生在 383，且之后 20 步弧长净减少
  2.261 mm，最终仍停在口部附近。这是**瞬时重进入，不是持续推进**。
- GEOMETRY 的 0° 候选被判 `transport_only`，后续滚转候选出现
  `d_depth` 为负/零，最终无重进入。
- 因此 b22 的剩余阻塞仍是口部入口与横向重定位，M2-R 的绝对相位滚转
  没有提供有效增益。

## 4. 候选执行与指纹

- 16 条候选记录：`summary/candidate_actions.csv`；
- 每运行计划/开始/完成统计：`summary/candidate_summary.json`；
- 0° 纯推进候选的实测材料进给 0.2772 mm = 0.7×0.132×3，F03 成立；
- 实际基端旋转与指令一致（例：−30° 候选 rot=−0.5235987755983018 rad）；
- 8 个运行 `consistency.pass=true`，`n_bad_substeps=0`、`n_nonfinite=0`、
  `n_direction_mismatch=0`、`n_exposure_negative=0`；
- variant/flip 均进入 `research_manifest.json` 与 `research_versions.json`
  的 `research_policy_hash`。

## 5. 安全与资源

| 运行 | 低于容差子步 | 最小离散间隙 (mm) | 锁存/异常 |
|---|---:|---:|---|
| b116 四变体 | 0 | −0.00894 / −0.00567 | 无 |
| b22 四变体 | 0 | −0.01252 / −0.01162 | 无 |

- 8 进程并发，每进程 1 线程；峰值 RSS 约 0.63–0.70 GB；
- 单步约 64–72 s；累计约 8×6 h 量级（以 `timing.json` 为准）；
- 资源采样：`results/resource_samples_v2.csv`。

## 6. 推荐

1. **M2-R 的有效最小机制**：竞争支退出后，先执行 3 步 0.7 mm/s 纯推进，
   严格检查安全/完整性/竞争支/目标深度。b116 与 b22 都给出 `approach`；
   b116 可继续进入并推进，b22 只能瞬时进入、不能持续推进。
2. **不增加滚转候选数量**：b116 的 0° 候选已足够；b22 的 ±30/±60/±90
   没有产生有效接受。GEOMETRY 的严格前瞻条件反而延迟/阻断进入。
3. **M3 支撑未获验证**：SUPPORT 运行未触发支撑（0° 先成功），
   不能据此判断支撑有效/无效。若要验证，只能强制先耗尽 0° 候选或
   在 b22 这类 0° 只产生瞬时进入的状态上单独测试支撑。
4. **剩余阻塞**：b22 的“重进入后不能持续推进”说明入口几何/横向位置
   仍是硬限制；在四维基端动作内，继续增加滚转搜索没有证据支持。
   下一步最小实验应聚焦：
   - 重进入后的 20 步持续推进判据（把瞬时进入与真实恢复分开）；
   - b22 口部入口的支撑位置强制配对实验（先禁用 0° 快捷成功）；
   - b116-A / b22-A 的引导验证与 b137/b75 回归。
5. 本轮不启动 SAC/PPO、不改碰撞模型、不增加机械自由度。

## 7. 产物索引

- 小型可审查文件：`summary/`
  - `analysis_v2_*.json`（8 组七项指标）
  - `compare_variants.json`、`variant_summary.csv`
  - `candidate_actions.csv`、`candidate_summary.json`
  - `consistency_v2_*.json`
  - `offline_v2_tests.json`（13/13）
  - `fingerprints.json`（源码/前缀/冻结物理指纹）
- 原始运行：`results/v2_*`（含 `run_nav.json`、`actions.csv`、
  `safety_trace.csv`、`entry_states.jsonl`、`entry_eval.json`、
  `research_events.jsonl`、`research_manifest.json`、
  `research_versions.json`、`code_snapshot.tar.gz`）
- 中止的早期批次：`results/_aborted_v2_prelaunch/`（因源码指纹修正主动停止，
  未删除）
- 短程冒烟：`results/smoke_m2r_s6`
