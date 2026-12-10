# SOFA 双器械基础长程导航平台 · 使用说明

冻结版本：`e08f3e7`（2026-12-09）+ 本轮证据层修订（不改变控制行为）。
物理指纹：`f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e`。

## 1. 平台边界

本平台是**统一控制策略 + 冻结物理环境**的基础长程导航能力：

- 统一控制器 `UnifiedController`，所有分岔共用同一套几何触发/穿越/释放/重对齐策略；
- 器械与物理：`simplified_research_v1` + `wire_tip_b_v1` + `simplified_sphere_line_v1`
  + `VesselSafetyV4`，44 子步 × 0.003 s，执行器 `both`、导管露出 2.5 mm；
- 已验证：branch_137（3 分岔，423 步）、branch_75（5 分岔，444 步）、
  branch_116（5 分岔）、branch_22（4 分岔）——结果见 `MULTI_PATH_RESULTS.csv`；
- **不包含**：新物理碰撞算法、强化学习、跨路径专用参数、复杂双器械协调控制。

## 2. 运行前检查

```bash
cd /data1/wangtao/lerobot_training/endovascular
git rev-parse HEAD                  # 记录提交号
source activate.sh                  # 必须；否则 eve_bench / SOFA 导入失败
python -c "import sofa" 2>/dev/null || echo "env not ready"

# 冻结指纹自检（离线，7 项契约）
python diagnostics/unified_long_range_navigation_v1/tests/test_unified_offline.py
```

要求：`DISPLAY=:99` 可用、每进程单线程（runner 内已设 OMP/OPENBLAS/MKL=1）、
磁盘剩余 ≥5 GB、无同名输出目录（runner 拒绝覆盖非空目录）。

## 3. 启动一次正式长程

```bash
cd diagnostics/unified_long_range_navigation_v1
setsid nohup bash -c 'source ../../activate.sh >/dev/null 2>&1 && exec python runner_unified.py \
  --task tasks/task_branch_116.json \
  --outdir results/final_b116_v9 \
  --max-nav-steps 620 --max-wall-min 700' \
  > logs/final_b116_v9.log 2>&1 < /dev/null &

# 守护（60 s 轮询；身份三重校验，正常退出不写 stop 文件）
setsid nohup /data1/wangtao/lerobot_training/endovascular/.venv/bin/python tools/watch_run.py \
  --run-dir results/final_b116_v9 --interval-s 60 --max-stall-s 900 --grace-s 900 \
  > logs/final_b116_v9_watch.log 2>&1 < /dev/null &
```

预算规则：`max_nav_steps=620`、`max_wall_min=700`（约 0.30 mm/步 + 60 步余量，
并按 77 s/步的最坏观测留出墙钟）；**预算在运行前固定，不因中途失败调整**。
并行度：每进程 1 线程，建议 ≤2 个 SOFA 进程。

## 4. 运行后认证（必须）

```bash
python tools/verify_run.py --run-dir results/final_b116_v9 --write   # 0=PASS
python tools/analyze_run.py --run-dir results/final_b116_v9 --force  # 生成 verdict.json
python tools/analyze_run.py --rebuild                                # 重建总表
python tools/make_regression_results.py                              # 重建汇总
```

`verify_run.py` 退出码：`0` PASS / `20` FAIL / `21` INCOMPLETE /
`22` VERSION_MISMATCH。**自评字段不能替代认证**；缺失证据一律 INCOMPLETE。

判据（详见 `EXPERIMENT_PROTOCOL.md` §3）：

1. 目标距离 ≤2.0 mm；2. 弧长 ≥L−2.0 mm；3. 横向 ≤1.0 mm；
4. 拓扑归属为目标支且领先其他分支 ≥0.20 mm；
5. 每个必要分岔认证进入（`sustained_target` 或 `traversed_target`），
   顺序递增、前一分岔目标支先行、竞争支进入后必须恢复认证；
6. 子步安全（`ok=true`、`n_below_tol=0`、离散间隙 ≥−0.020 mm、
   胶囊越界必须精化通过）；7. 无仿真错误/非有限观测/安全锁存；
8. `verify_run` 全项 PASS，且 `policy_hash` 可复算、源码快照自洽。

## 5. 产物与口径

每次运行独立目录，禁止覆盖。关键文件：

| 文件 | 用途 |
|---|---|
| `run_nav.json` / `run_nav.npz` | 全量记录与数组 |
| `actions.csv` | 逐步命令、材料/弧长增量、效率 |
| `safety_trace.csv` | 逐子步安全（离散间隙/胶囊粗略界/精化界） |
| `entry_states.jsonl` | 分岔监测观测（含 `control_step`） |
| `entry_eval.json` | 分岔进入评价（运行时刻版本） |
| `versions.json` | 源码链、`policy_hash`、`policy_config`、`code_snapshot` |
| `code_snapshot.tar.gz` | 运行时刻 9 个源码文件（确定性归档） |
| `heartbeat.jsonl` / `health.jsonl` / `watchdog.log` | 心跳与资源守护 |
| `verification.json` / `verdict.json` | 独立认证与状态判定 |

统计口径（控制步、间隙、回撤、分岔认证、版本配置）见
`EXPERIMENT_PROTOCOL.md` §9；测试分类（contract / regression / known_defect）
见 §10，**known_defect 的 PASS 表示缺陷仍存在，不代表已修复**。

## 6. 扩展新路径

1. 用 `diagnostics/multi_path_long_range_validation_v1/select_paths.py` 的
   `build_task()` 生成任务（路径 SHA、拓扑分岔、竞争支、预算、到达判据）；
2. 只允许改 `--max-nav-steps/--max-wall-min` 与输出目录；
3. 不得按路径调参；新路径失败时不修改控制器，先按 `entry_eval` +
   `actions.csv`（进给/推进比、`d_target` 与走廊半径、`roll_error`）定位层次；
4. 已知困难案例（branch_131 的 J3、branch_49 的 J1）保留为研究案例，
   不作为物理环境冻结的门禁。

## 7. 资源与安全

- runner 内建：单步 600 s 超时、RSS ≤4096 MB、线程 ≤32、可用内存 ≥2048 MB、
  磁盘 ≥5 GB；`STOP` 文件 / SIGINT/SIGTERM 干净停止；
- watchdog：每轮与信号前复核 PID/启动 ticks/cmdline/pgid，僵尸按退出处理，
  正常结束写 `finalized` 且不发信号；
- 安全层只读：不修改容差、采样步长、胶囊精化逻辑。
