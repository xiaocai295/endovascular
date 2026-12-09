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

## 3. 成功判据（保持原体系）

一次运行判定 PASS 必须同时满足：

1. 目标欧氏距离 ≤ 2.0 mm；
2. 参考路径进度 ≥ L − 2.0 mm；
3. 横向偏差 ≤ 1.0 mm；
4. 目标分支归属正确（当步最近分支 = 目标支）；
5. 必要分岔通过证据成立（持续进入目标支 ≥3 步，领先竞争支 ≥0.15 mm）；
6. 全程无安全子步低于 −0.020 mm；
7. 无 `simulation_error`、无非有限观测、无安全锁存；
8. `tools/verify_run.py` 独立认证退出码 0（V00–V13 全 PASS）；
   自评字段、短程接触、历史回放单独计算，不能替代第 8 条。

短程通过、历史回放、Mock、目标接近、局部恢复均不计为长程闭环 PASS。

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

## 7. 判定标签

- **PASS**：满足第 3 节全部判据；
- **FAIL**：真实运行结束但未满足判据（保留失败证据与停止原因）；
- **NOT_RUN**：未执行；
- **UNVERIFIED**：只有历史/间接证据，不能证明当前实现。
