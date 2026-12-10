# 统一长程闭环导航实验协议

## 1. 冻结前置条件

正式运行前必须确认：

- `FROZEN_BASELINE.json` 中的 `physical_config_hash=f86a9af...`、
  181848 面碰撞网格、器械/物理/安全参数未变；
- `runner_unified.py` 场景由 `resolve_research_config() +
  build_research_scene()` 构建；
- `tests/test_unified_offline.py` 7/7 PASS；
- 三次运行环境：`source activate.sh`、`DISPLAY=:99`、每进程单线程
  （OMP/OPENBLAS/MKL/NUMEXPR=1）。

## 2. 阶段

### 阶段 0：动作能力与接口

1. `tools/action_capability.py`：入口低约束下零动作、推进、回撤、正反滚转、
   导管推进、双器械推进/回撤、卸载后重推（约 20 控制步）。
2. `physical_prefix_regression.py --steps 20`：D2 历史动作前 20 步连续回放，
   覆盖导管主动推进；严格核对 20×44 子步与历史记录。
3. 非法动作/限速/NaN/形状由 `interface.validate_action()` 离线覆盖。

### 阶段 1：branch_137 开发

- 任务：`tasks/task_branch_137.json`（L=119.084 mm）；
- 控制器：`UnifiedController`，统一参数；
- 先用 20 步开发运行确认无早期失败，再进行完整长程；
- 完整运行预算：任务文件 `budget.max_nav_steps=457`、`max_wall_min=470`
  （规则 `ceil(L/0.30)+60`）。允许用 CLI 覆盖，但**只允许调整运行预算**，
  不得改动物理、判据与控制器参数，且必须写入 `run_meta.argv` 留痕；
- 记录：v8 批次证明 457/470 会在到达前截断（`final_b137_b3_v8` 在 385 步、
  距目标 16.55 mm 处 `wall_budget`）；v9 仅把预算放宽为
  `max_nav_steps=620`、`max_wall_min=700`，任务文件未改（`task_sha256` 相同），
  结果 PASS；
- 外部硬超时：`timeout -k 120 45000`，单步监控 health。

### 阶段 2：冻结与三路径正式评估

- 以 branch_137 首次完整到达为行为基准，**冻结**
  `controller_unified.py`、`runner_unified.py`、`UNIFIED_CONTROLLER_DEFAULTS`；
- 冻结后并行运行 branch_131（L=99.704 mm）与 branch_49（L=92.615 mm），
  使用相同 seed=0、相同初始相位、相同参数；
- 本轮实际执行：v8 批次三条并行（b137_b3 / b131 / b49），v9 只重跑
  b137_b3（b131、b49 已结束）；branch_75 / branch_22 未运行；
- 并行度按资源：每进程 1 线程，最多 3 个 SOFA 进程；总内存/磁盘监控。

### 阶段 3：新路径

- branch_49、branch_22：运行前用 CA-DFR manifest / `select_paths.py`
  生成并冻结任务 JSON（参考路径、分岔、目标支、竞争支、预算、判据）；
- 任务与参数在运行前固定，失败后不得单独调参；
- 视资源扩展 branch_51、branch_116、branch_37。

## 3. 成功判据（保持原体系，2026-12-09 严格化）

一次运行判定 PASS 必须同时满足：

1. 目标欧氏距离 ≤ 2.0 mm；
2. 参考路径进度 ≥ L − 2.0 mm；
3. 横向偏差 ≤ 1.0 mm；
4. 目标分支归属正确（当步最近分支 = 目标支，且比其他分支近 ≥0.20 mm）；
5. 必要分岔**进入认证**（两种证据之一，认证结果必须显式标注用了哪种）：
   - `sustained_target`：`JunctionEntryMonitor` 确认 `entered_target`
     （走廊内 + 目标支深度 ≥0.50 mm + 连续 3 帧）；
   - `traversed_target`（快速穿越）：目标支深度 ≥ `deep_enter_depth`（2.0 mm，
     冻结的恢复参数）+ 同帧离目标支比任何竞争支近 ≥0.05 mm +
     越过分岔弧长 ≥1.0 mm + 当步拓扑归属为目标支。
     b75 的 J1/J3 即此情形（F-A21）。
   **投影领先（lead ≥0.15 mm ×3）只作描述，不再作为进入证据**（b131_v8
   的 J3 即该判据的假阳性反例）；b131 的 J3（最大深度 0.9985 mm）与
   b49 的 J1（0.223 mm）在两种口径下都不成立；
6. 全部真实子步安全：`ok=true`、`n_below_tol=0`、离散间隙 ≥ −0.020 mm；
   胶囊**粗略**下界低于容差时，必须由 `refined_pass=true` 且
   `refined_bound_mm ≥ −0.020 mm` 认证（粗略界不得解释为穿壁）；
7. 无 `simulation_error`、无非有限观测（`nonfinite` 字段必须存在且为 false）、
   无安全锁存；
8. `tools/verify_run.py` 独立认证退出码 0（V00–V14 共 17 项全 PASS），
   其中 `policy_hash` 必须可复算、controller 链必须与工作区或可检出提交一致；
   自评字段、短程接触、历史回放单独计算，不能替代第 8 条。

短程通过、历史回放、Mock、目标接近、局部恢复均不计为长程闭环 PASS。

## 3.1 阶段 4：冻结 v9 策略下的 branch_75 正式运行（本轮）

- 任务：`tasks/task_branch_75.json`（L=101.457 mm，5 个分岔
  J1 b155 / J2 b96 / J3 b24 / J4 b22 / J5 b75）；历史成功 361 步。
- 策略：与 branch_137 **同一** `UnifiedController`、同一 `both/2.5 mm`
  执行器与露出量、同一 seed=0；唯一差异是 D-03 非有限值门控
  （对有限观测序列无影响，见 `ACTIVE_SOURCE_MANIFEST.md` §4 的
  `config_digest` 与 `DEFECT_FIX_MAP.md` D-03）。
- 预算（运行前固定，不因中途失败改变）：`--max-nav-steps 620`
  `--max-wall-min 700`，与 v9 相同；不使用任务文件默认的 399/470
  （该默认值在 361 步历史成功下只剩 ~7 分钟余量，属已知陷阱）。
- 守护：runner 每步资源自检（RSS 4,096 MB / 线程 32 / 可用内存 2,048 MB /
  磁盘 5 GB / 单步 600 s）+ 独立 `watch_run.py`（60 s 轮询，
  900 s stall，身份三重校验）。
- 并行：与其他离线工具作业并行；每进程 1 线程，SOFA 进程数 ≤2。
- 认证：结束后 `verify_run.py --write`，只有 V00–V14 全 PASS 才记 PASS。

## 4. 资源守护

每个正式运行：

- 外部总墙钟 `timeout` + runner `max_wall_min`；
- `max_nav_steps`；
- 单分叉累计重试上限（`RetryBudget`）；
- 连续无净推进窗口（80 步 / 0.5 mm）；
- 重复失败状态监测；
- `health.jsonl` 记录 RSS/线程数；
- `STOP` 文件 / SIGINT 干净停止；
- 锁存或无效状态后立即停止，不自动重启同一失败任务。

## 5. 运行命令

```bash
source activate.sh

# 动作能力
python diagnostics/unified_long_range_navigation_v1/tools/action_capability.py \
  --outdir diagnostics/unified_long_range_navigation_v1/results/action_capability_entry

# D2 20 步前缀
python diagnostics/interface_residual_closure_v1/tools/physical_prefix_regression.py \
  --mode physical --steps 20 \
  --run-dir diagnostics/interface_residual_closure_v1/archive/branch_137_D2_goal \
  --out diagnostics/unified_long_range_navigation_v1/results/d2_prefix20.json

# 统一长程（正式运行，必须先 source activate.sh）
timeout -k 120 45000 python diagnostics/unified_long_range_navigation_v1/runner_unified.py \
  --task diagnostics/unified_long_range_navigation_v1/tasks/task_branch_137.json \
  --outdir diagnostics/unified_long_range_navigation_v1/results/final_b137_b3_v9 \
  --seed 0 --max-nav-steps 620 --max-wall-min 700

# 独立认证（退出码 0=PASS / 20=FAIL / 21=INCOMPLETE）
python diagnostics/unified_long_range_navigation_v1/tools/verify_run.py \
  --run-dir diagnostics/unified_long_range_navigation_v1/results/final_b137_b3_v9 --write
```

## 6. 归档

每次运行独立目录，禁止覆盖历史运行。统一保存：

- 任务、preflight、run_meta、versions、run_nav、actions.csv、
  safety_trace.csv、health、progress、checkpoints；
- `REGRESSION_RESULTS.json`、`MULTI_PATH_RESULTS.csv`、`REPORT.md`、
  `FAILURE_ANALYSIS.md`。

## 7. 判定标签（2026-12-09 六级）

- **PASS**：满足第 3 节全部判据，且独立认证 V00–V14 全 PASS；
- **FAIL**：控制决策明确失败（`j2_*` 搜索/预算耗尽、安全锁存、控制器停止），
  证据充分且安全指标本身无违规；
- **INCOMPLETE**：预算或外部原因截断（`wall_budget`、`max_nav_steps`、
  `interrupted`、`step_timeout`、`exception`、`partial`）——证据不足，
  不等同于能力失败；
- **UNVERIFIED**：产物存在但缺少认证所需关键字段（历史归档）；
- **NOT_RUN**：未执行；
- **VERSION_MISMATCH**：归档源码与工作区/可检出提交不一致，认证不可比。

任何标签下都不得用“自评字段通过”替代独立认证。

## 8. 局部区分实验设计（本轮只设计，不执行）

原则：每个失败最多 1–2 个实验，必须能**区分两个互斥假设**，且不重复完整失败任务。
两条失败路径的根因已可由现有轨迹区分（见 `FAILURE_ANALYSIS.md` F-A16/F-A17），
因此本轮不启动新的物理运行；下列设计留作后续验证手段。

### E1 branch_131 J3：机械顶壁 vs 走廊半径模型过窄

- 起点：`final_b131_v8` 第 232 步的 checkpoint 帧（弧长 78.72 mm，
  目标深度 0.814 mm，`d_target=0.840`，半径 0.764）。
- 动作：恢复该帧后只做**纯轴向**动作序列 `v_w=+0.5 mm/s × 12 步`（不滚转、不回撤），
  记录每步 `xtip_w / s_w / d_target / 深度`。
- 判别：
  - 若 `xtip` 增加而 `s_w` 不增、`d_target` 不降 → **机械顶壁**成立；
  - 若 `s_w` 与深度正常增长、只是 `d_target > R` → 走廊半径模型过窄
    （状态识别问题），应修 `BranchGeom` 半径而不是控制决策；
  - 若两者都发生 → 混合，需分开量化。
- 终止：12 步或出现 `safety_ok=false`，不进入分支穿越。

### E2 branch_49 J1：口部几何阻挡 vs 滚转相位未对准

- 起点：`final_b49_v8` 第 168 步（竞争支深度刚清零、`s_w=66.33`）。
- 动作 A：`roll −2.5 rad/s × 4 步`（把钩头从 b155 侧转向 b156 侧）后
  `v_w=+0.5 mm/s × 10 步`；
  动作 B：同起点直接 `v_w=+0.5 mm/s × 10 步`（不滚转）。
- 判别：
  - A 能跨过口部而 B 不能 → **滚转相位**是主因（决策层）；
  - A、B 都不能、且 `xtip` 增长而 `s_w` 不动 → **口部几何阻挡**（机械）；
  - A、B 都不能且 `xtip` 也不增长 → 基座/摩擦楔死，需检查驱动链。
- 终止：14 步；两组实验互不共享状态（各自从同一 checkpoint 恢复）。

### 执行前置（若后续执行）

- 不改冻结物理/安全参数；只下发基端动作；
- 每个实验独立输出目录，禁止覆盖；
- 结果需同时给出 `xtip/s_w/深度/d_target` 四列，避免只用弧长判断。

## 9. 统计口径（唯一口径，2026-12-10 统一）

所有报告、汇总与认证必须使用下列定义；字段名以归档 JSON 为准。

| 口径 | 定义 | 权威字段 |
|---|---|---|
| 控制步 | 真实下发并执行动作的控制周期数。记录步号 `step` 从 1 开始；`step=0` 为接管记录，`step=-1` 为初始状态，两者都不计控制步 | `n_control_steps`（`n_env_steps` 为同值兼容字段） |
| 物理子步 | `safety_trace.csv` 行数；每个控制步应为 44（44×0.003 s） | `n_substeps` / `executed_substeps` / `step_substeps_summary` |
| 分岔观测步号 | 控制器的内部计数与 runner 控制步不同：历史运行相差 1（滚转标定步再多差 1）。统一按物理状态对齐到控制步，并记录对齐方法与偏移 | `entry_states.jsonl[*].control_step`（新运行）、`entry_eval.json.alignment` |
| 离散安全间隙 | 器械采样点到碰撞网格的最小有符号距离（mm），判据 `>= -tol` | `min_surface_gap` |
| 胶囊粗略界 | 沿胶囊轴离散采样 + slack 的**保守下界**，只用于触发精化，**不得**解释为穿壁 | `capsule_min_gap` |
| 胶囊精化界 | 局部连续精化的有符号界；安全认证以它为准（`>= -tol` 且 `refined_pass=true`） | `capsule_refined_bound_mm` / `refined_bound_mm` |
| 低于容差计数 | 子步内低于容差的采样点数，必须为 0；胶囊粗略界越界的子步数单列 | `n_below_tol`、`n_capsule_below_minus_tol` |
| 累计回撤 | 按器械分别计算 `sum(max(0, -Δxtip))`（mm）；命令为负的周期数单列为“回撤周期” | `actions.csv` 的 `d_xtip_w` / `d_xtip_c` |
| 分岔认证 | `sustained_target`（监测器 `entered_target`）或 `traversed_target`（深度 ≥2.0 mm + 距离优势 ≥0.05 mm + 越过分岔 ≥1.0 mm + 拓扑一致）；必须记录认证步、顺序递增、前一分岔目标支先行；竞争支进入必须最终恢复认证 | `entry_eval_strict.json` / `verification.json.evidence.entry_*` |
| 版本配置 | `policy_hash` 绑定源码链+全量配置+任务声明；`policy_hash_legacy` 为 v9 口径；`policy_config_hash` 为同任务配置；`config_digest` 排除路径派生项与分岔数量，**跨路径可比**；`physical_config_hash` 为物理环境指纹 | `versions.json` / `verification.json.evidence.config_digest` |

## 10. 测试分类（不与“缺陷已修复”混用）

- `contract`：接口契约（动作校验、终止语义、任务加载）；
- `regression`：正常回归（成功/失败轨迹、进入评价、静态检查）；
- `known_defect`：**已知缺陷复现**。PASS 表示缺陷仍然存在且被稳定复现，
  **不代表已修复**；缺陷修复后该测试应转为 FAIL 并改写为回归测试。
  当前 known_defect 项：R19（阈值重叠）、R21（release 单帧认证）、
  R22（approach/enter 无清空门控）、R23（预算范围）、R24（无进展语义）。

## 11. 严格事件与传递率定义（2026-12-10）

- **角度**：`turn_to_target_deg` 原值是父/子分支**向外射线**夹角；
  导航转向角 = 180° − 原值（仅父分支侧翻号）。子分支之间的夹角不翻转。
  静态解剖角不可由滚转改变，不得作为控制可调量。
- **推进传递率**：仅对正向进给步累计 `ΣΔs/ΣΔxtip`；3/5 步因果窗，
  累计进给 <0.15 mm、零动作、回撤、非有限值一律返回**不可评价**。
  禁止用失败后的回撤数据预测已发生的错误选支。
- **事件**：深度清空候选 → 3 帧且拓扑一致的退出 → 松弛（回撤/零动作下的
  弧长回升）→ 正向试探 → 有效推进恢复（3 步窗、累计进给 ≥0.15 mm、
  弧长 ≥0.20 mm、传递率 ≥0.30）→ 目标支重进入。
  零动作与回撤不得认证恢复；重进入必须晚于退出确认。
