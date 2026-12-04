# REPORT — 通用分叉恢复控制器收口、机制消融与真实偏离恢复验证（v2）

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 起始 Git HEAD：`97ffd47d`（`main`，工作区起始干净）
- 本轮目录：`diagnostics/dual_device_bifurcation_mechanism_v2/`（v1 及更早目录**只读**）
- 冻结基线：沿用 `frozen_baseline.json`，并新增 `versions_v2.json`（每 run 记录
  4 个自有模块 + 13 个继承模块 + 资产 + 全部生效参数 + Git 状态 + legacy 隔离状态）
- 物理：181 848 面网格、`simplified_sphere_line_v1`（contact 0.02 / alarm 0.5）、
  B 型 R1.0/72°、dt=0.003×44、LCP 1e-4/3000、`VesselSafetyV4`（−0.02 mm）**全部未改动**

---

## 1. 结论摘要

### 1.1 离线（第一阶段，硬门槛）

| 项 | 结果 |
|---|---|
| 历史 J2/J3 专用恢复 | **v1 从未真正关闭**（`j2_names=('J2','J3')`），根因是 `V3Controller.__init__` 的 `j2` 形参**完全未被使用**；v2 改用 `jx["J2"]={"names":(),"plan":"off"}` + 三重断言，实测关闭 |
| 统一分支归属 | 新增六状态接口（TARGET/COMPETITOR/JUNCTION_UNKNOWN/APPROACH/OUTSIDE/OBSERVATION_INVALID），竞争支必须"走廊内 ∧ 深度 ∧ 距离更近 ∧ 半径归一化优势"四条件 |
| 数据修正 | 标签错位、横坐标误用段末露出量、滚转增量差 0.298 mm（实为零动作步 0.4966 mm）、效率口径混用、步数/安全窗口——全部修正，闭合残差 ≤1e−5 |
| 离线回归 | **19/19 PASS**，含"屏蔽 divergence 后 jam 仍在 step 187 成立"、"共享交汇区判 TARGET"、"前序未通过不认证"等 |

### 1.2 机制消融（第二阶段，真实物理）

2×2 干净对照（B/D 各为独立 run 的第一干预组，起点逐位一致）：

| 组 | 小回撤 | 滚转 | 窗口 Δl_T |
|---|---|---|---|
| A | 无 | 无 | **−0.185** |
| B | 有 | 无 | **−0.226** |
| C | 无 | 有 | **+3.14** |
| D | 有 | 有 | **+3.58** |

**结论**：小回撤单独无效（B≈A）；滚转决定性；**小回撤把构型预卸载 8°，使随后同样 1.32 rad
滚转的增量提高 3.34 倍**（0.311 → 1.039 mm），整窗增益 +14%。

### 1.3 修复版 TAL 真实闭环（第四阶段）

`V2_TAL3`：**J1 不误触发 → J2 由 TAL 独立恢复 → 严格口径 step 181 进入 → 回 S0 继续导航**

- 前缀 0–171 步与 `D2_goal` **逐位一致**，首个分歧就是 TAL 接管步（172）
- 触发：`direction_divergence`（step 171，比历史 jam 判据早 16 步）
- S1：8 步 / 2.64 mm 材料（双上限），`JUNCTION_UNKNOWN → TARGET`
- S2：2 次 1.32 rad 量子 → 严格口径 **step 181** 通过（depth 0.950）、
  控制口径 step 180；竞争支帧数 **0**
- 对比历史：v1 严格口径需 step 262（本 run 提前 **81 步**），v1 旧 FSM 在 J1 直接死锁
- 安全：279 步 / 12 276 子步，最低间隙 −0.00397 mm，**0 子步超限**，0 精化失败，无锁存
- `stop_reason=wall_budget`，终止于 **95.62 / 119.084 mm（80.3 %）**，J3 前 2.24 mm
  → **一级（局部）验收达成，二级（完整到达）未达成，原因是预算不是物理失败**

### 1.4 错误分支恢复（第五阶段）—— **NOT_RUN（错误状态未生成）**

`V2_WRONG2`：扰动段（反向 0.66 rad + 0.7 mm/s × 8）执行完整，但导丝**未进入竞争支**
（`state=COMPETITOR` 帧数 **0**，`lateral` 由 0.63 降至 0.21，仍沿参考路径推进 1.5 mm）。

- 因此 `t_enter_competitor=None`，四事件链不成立 → **不得**认证为错误分支恢复；
- TAL 随后仍按 `direction_divergence` 触发并在 **2 个量子**内恢复
  （严格口径 **step 186**，depth 0.797；最终 depth 4.92）——这是**泛化证据**，不是错误分支证据；
- 失败归因与下一步（相位 −1.32 rad / 支口处施加 / 延长 push / 复现历史 A_phase 配置）
  见 `WRONG_BRANCH_RECOVERY_REPORT.md` §3。

---

## 2. 关键方法与实现

- `controllers/branch_state.py`：六状态归属 + 窗口全检（在线/离线共用）
- `controllers/tal_controller.py`：S0/S1/S2 + 唯一确认 + 错误分支四事件链 + 每步 8 字段控制权记录
- `runner_mech_v2.py`：版本记录失败即拒绝启动；`versions_v2.json` 覆盖全部继承模块
- `scripts/monitor_v2.py`：进程身份（PID+starttime+cmdline+outdir）、心跳用 progress mtime、
  STOP 只创建一次、全局墙钟/进程小时预算、重复动作签名 `(mode, step, arc)`

## 3. 资源与安全

| run | 用途 | 步 | 子步 | 墙钟 | 最低间隙 | <−0.02 | 精化失败 | stop |
|---|---|---|---|---|---|---|---|---|
| `V2_smoke` | 入口冒烟 | 6 | 264 | 0.1 h | +1.27 | 0 | 0 | max_nav_steps |
| `V2_B` | 失败样本（监控误杀） | 123 | 5 412 | 2.2 h | — | 0 | 0 | interrupted |
| `V2_D` | 失败样本（监控误杀） | 123 | 5 412 | 2.2 h | — | 0 | 0 | interrupted |
| `V2_TAL` | 失败样本（`_begin` 冲突） | 106 | 4 620 | 1.9 h | +0.0012 | 0 | 0 | exception |
| `V2_B2` | **B 组** | 207 | 9 108 | 3.6 h | −0.00443 | **0** | 0 | plan_done |
| `V2_D2` | **D 组** | 212 | 9 328 | 3.7 h | −0.00443 | **0** | 0 | plan_done |
| `V2_TAL3` | **TAL 验证** | 279 | 12 276 | 5.36 h | −0.00397 | **0** | 0 | wall_budget |
| `V2_WRONG2` | 错误分支（扰动未生成错误状态） | 228 | 10 032 | 4.17 h | −0.00416 | **0** | 0 | wall_budget | — |

- 并发峰值 3；每进程 1 线程、RSS 0.6–0.7 GB；未使用 GPU；未触碰其他用户任务
- 累计进程小时见 `REPORT.md` 末尾核算（预算 24 h）

## 4. 十五项验收（逐项等级）

| # | 验收项 | 等级 | 证据 |
|---|---|---|---|
| 1 | 底层物理是否保持冻结 | **VERIFIED** | `frozen_baseline.json` + 每 run `versions_v2.json`（13 个继承模块 SHA256）+ `preflight` 一致 |
| 2 | 历史专用恢复是否彻底隔离 | **VERIFIED** | T1/T1b；`legacy_calls` 全 0；`_j2_start` 抛错 |
| 3 | 分支归属是否可靠 | **VERIFIED（逻辑）+ PARTIALLY（物理）** | 19 项回归含共享交汇区；真实 run 竞争支 0 帧 |
| 4 | 真实退出判据是否成立 | **PARTIALLY** | 判据已实现（连续 3 帧非 COMPETITOR + 深度 <0.55 + 距离出走廊）；取决于第五阶段是否产生真实退出事件 |
| 5 | 小回撤是否独立有效 | **VERIFIED（否定）** | B 组 −0.226 vs A 组 −0.185 |
| 6 | 小回撤是否改善滚转效果 | **PARTIALLY** | D 的滚转段 +1.039 vs C 的 +0.311（3.34×），单实例 |
| 7 | 原位滚转是否适合作为优先恢复动作 | **VERIFIED（本构型）** | C/D 均有效；TAL 用它完成 J2 恢复 |
| 8 | 修复 FSM 是否真实通过 J2 | **VERIFIED** | 严格 step 181，控制 step 180；无 legacy |
| 9 | 是否完成错误分支恢复 | **NOT_RUN + PARTIALLY（泛化）** | 扰动未生成 `COMPETITOR`（0 帧）→ 四事件链不成立；但同 run 内 TAL 在相位被扰动后仍恢复成功（严格口径 step 186） |
| 10 | 是否完成完整长程导航 | **FAILED（预算）** | 95.62/119.084（80.3%），`wall_budget` |
| 11 | 是否具备跨分叉迁移能力 | **NOT_RUN** | 见 `GENERALIZATION_REPORT.md` |
| 12 | 支撑预条件是否有效 | **NOT_RUN** | 见 `SUPPORT_PRECONDITION_REPORT.md` |
| 13 | 是否存在安全超限 | **VERIFIED（无）** | 全部 run `n_substeps_below_minus_tol = 0` |
| 14 | 是否存在遗留进程 | 见 §6 | — |
| 15 | 当前方法是否足以支撑第三研究方向 | **PARTIALLY** | 受阻/偏离恢复 + 机制消融 + 隔离审计已实证；缺错误分支闭环、独立路径验证、支撑预条件 |

## 5. 与 v1 的差异（必须写进论文）

| 项 | v1 | v2 |
|---|---|---|
| 历史恢复隔离 | 声称关闭，实际未关 | 实测关闭（`j2_names=[]`） |
| J2 进入（严格口径） | step 262 | **step 181** |
| J2 进入（控制口径） | step 208 | **step 180** |
| 触发时机 | jam（step 187） | divergence（step 171，早 16 步） |
| 竞争支帧数（J2 段） | — | **0** |
| 增量分解 | 差 0.298 mm 未解释 | 闭合（零动作 0.4966 mm） |
| 数据标签 | 错位一组 | 按 mode 序列重建 |

## 6. 遗留进程与资源

- 全部实验进程结束；monitor 在全部 run 结束后自动退出（`logs/monitor_v2.log`）
- 未按进程名 kill；未触碰其他用户任务

## 7. 产物

```text
dual_device_bifurcation_mechanism_v2/
├── REPORT.md                         本文件
├── CONTROL_OWNERSHIP_AUDIT.md        控制权审计与隔离
├── OFFLINE_REGRESSION_REPORT.md      19 项回归
├── DATA_CORRECTION_REPORT.md         数据口径修正
├── MECHANISM_ABLATION_REPORT.md      2×2 消融
├── METHOD_DESIGN.md                  方法设计
├── FSM_PHYSICAL_VALIDATION.md        TAL 真实闭环
├── WRONG_BRANCH_RECOVERY_REPORT.md   错误分支恢复
├── SUPPORT_PRECONDITION_REPORT.md    NOT_RUN
├── GENERALIZATION_REPORT.md          NOT_RUN
├── FAILURE_ANALYSIS.md               失败与根因（F-1..F-5）
├── DECISION_LOG.md                   决策记录
├── frozen_baseline.json / SHA256SUMS.txt
├── controllers/{branch_state,tal_controller,ablation_controller}.py
├── runner_mech_v2.py / launch_v2.sh / scripts/monitor_v2.py
├── configs/  tasks/  tests/  analysis/  runs/  logs/  code_snapshot/
```

## 8. 下一步（按优先级）

1. **错误分支恢复闭环**（若本轮未达成）：按 `WRONG_BRANCH_RECOVERY_REPORT.md` 的失败归因续跑；
2. **确认阈值改为相对量**（0.20 mm 绝对阈值在同日 run 中差 0.011 mm 卡边，多耗一个量子）；
3. **完整长程到达**：405–420 步、墙钟 ≥ 9 h；
4. **支撑预条件**（P0/P1/P2）与**跨分叉迁移**（branch_75/37，先做 `L−8` 参数替换与回归）。
