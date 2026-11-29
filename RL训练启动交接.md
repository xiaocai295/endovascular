# RL 训练启动交接（脑血管双器械导航）

> 生成时间：2026-11-12。新会话先读本文件，可完整接上上下文。

## 0. 现状一句话

110-worker SAC 训练已后台运行（run 名 `rl_stitch_v1`，trainer pid 794810，独立进程组），heatup（20 万步，≈12h）进行中，监控每 60s 巡检。所有数据/代码改动已落盘。

## 1. 本次会话做了什么（训练前准备全部完成）

### 1.1 数据（最大修复）
- 生成 **44 条拼接参考路径** → `endovascular/data/ica_paths/brain_stitched/`（`brain_branch_N.npy` + `_smoothed.npy` + `manifest.json`）。
- 算法：Dijkstra 最短路——跨分支点对 ≤0.3mm 视为精确连接（含父支内部点，如 123[69]↔99[-1]），分支端点 ≤1.5mm 补分割间隙（每端点只取最近点防平行血管误连）；157/157 分支连通，路径长 67~294mm，起点=ICA 插入点，终点=目标分支远端。
- 每条 manifest 条目带 `exit_arc_mm`（路径离开主支 brain_branch_1 时的弧长，全部 67.2mm）。
- **为什么重要**：旧 `data/ica_paths/brain/` 的 npy 全是 `(0.1,0.1,0.1)` 占位假数据，PathTrackingObs/PathProgress/PathDeviation 全建在垃圾上——这是历史训练学不动的最大根因。

### 1.2 随机插入点 + 起终点可达性保证
- [cerebrovascular.py]：reset 时沿主支前段 [0, 62.2]mm 随机采样插入点（位置+切向）；把"插入弧长+5mm"下界传给目标采样器。
- [pathfinder.py]：`ReferencePathSet` 只采样 `exit_arc_mm ≥ 下界` 的路径 ⇒ **插入点必然落在所选路径上，起终点对构造性可达**（不存在不可达配对）。
- 无 manifest 时（CenterlineRandom/单路径）保持历史固定插入点行为。

### 1.3 物理基线固化（零穿壁已验证）
[cerebrovascular.py] 默认：`SofaBeamAdapter(friction=0.1, dt_simulation=0.003, adaptive_dt=False, lmd_contact=0.15, lmd_alarm=0.5, lcp_build=False, lcp_max_iterations=3000)`。

### 1.4 训练框架修复
- `util/env.py`：MP 步超时 **30s→120s**（新物理深插态步耗时 40-60s，30s 会反复杀 SOFA 重启、SimError 污染数据；冒烟实测 kill 循环 27-30 次，120s 后为 0）。
- `sofabeamadapter.py`：新增 `lcp_max_iterations` 参数（默认 3000，仅作测试钩子，**不要改默认值**）。

### 1.5 实验结论（本次会话的证据）
- **maxIt 1000 vs 3000 A/B**：1000 提速 1.7×（深插步 45s→20s），但 200 步长程验证 **step 48-49 穿壁 1.4mm**；3000 对照组零穿壁（壁距恒 ≥+0.148mm=接触距离）。→ **maxIt 永远锁定 3000**。
- 实测步耗时：浅插 ~10s、深插贴壁 40-60s（随插入深度线性增长）；110 worker ≈ 2 步/s。
- 对照组 step 26 出现过一次尖端 NaN（beam 求解发散→SimError 截断），非穿壁，训练框架能兜底，但值得后续留意。

## 2. 穿壁四层平衡（改动红线，永不违反）

| 层次 | 参数 | 为什么不能动 | 历史证据 |
|---|---|---|---|
| 几何 | 血管网格 | 两套网格几何近似差异导致"该挡没挡" | project_memory |
| 时间离散 | 固定 dt=0.003 | 大步长单步隧穿；**自适应 dt 与 LCP tol 1e-4 不兼容**（fix-final-250：step 90 尖端校正爆炸 55.8mm、穿出 -29.9mm） | debug-sofa-tip-penetration.md |
| 接触参数 | LMD 0.15/0.5、接触密度 2/mm | alarmDistance 0.8→约束规模膨胀→LCP 病态→穿壁（已淘汰）；接触密度 2/mm 防细血管中段穿壁 | project_memory |
| 求解收敛 | tol 1e-4 + maxIt 3000 | maxIt=1000 提前接受错误 LCP 解→step 48 穿壁 1.4mm | 本次实验 |

- **唯一合法提速杠杆**：`build_lcp=False`（官方性能开关，6-14× 且不影响穿壁稳定性）+ 并行 worker 数 + 训练预算。
- NPI（MeshNewProximityIntersection）方案全部失败已回退 LMD，不要再试。
- 动任何 LCP/接触/dt 参数前，先读 `debug-sofa-tip-penetration.md` 和 `穿壁问题完整梳理与交接.md`。

## 3. 当前训练运行

- 名称 `rl_stitch_v1`；run dir：`results/mt_cerebral/2026-11-12_124152_rl_stitch_v1/`；CSV：同目录 `.csv`。
- 进程：trainer pid 794810（setsid 独立会话/进程组；**pid 文件** `results/mt_cerebral/_launch/rl_stitch_v1.pid`）。注意：启动脚本曾记错 pid（setsid 在作业控制下会 fork），已修。
- 配置：nw=110、物理 GPU 1（`CUDA_VISIBLE_DEVICES=1`→cuda:0）、SAC 原超参（MLP 900×4、LSTM 500、lr 2.2e-4、batch 32、buffer 5e4）、奖励栈=BenchEnv 内置（TargetReached 1.0 + PathProgress 0.017 + PathDeviation −0.001 + DeviceSeparation −0.0001@60mm + BendEnergyShaping 0.005/0.002 + Step −0.005）。
- 预算：heatup 200000（≈12h）→ 训练 500000 步（≈2.5-3 天）→ 每 100000 探索步 eval（10 seeds，每轮 ~3h）→ patience 10 自动早停；支持 `--resume` 续训。
- 监控：`monitor_rl_train.sh`（每 60s 记录 spawn 数/RSS/内存/load/进度/eval；**总RSS>500GB、可用内存<30GB、spawn<120 连续 3 次、训练日志 1h 无更新 → 自动整组停止**）。日志：`results/mt_cerebral/_launch/rl_stitch_v1.monitor.log`；训练输出：`_launch/rl_stitch_v1.out`。

## 4. 常用命令

```bash
cd /data1/wangtao/lerobot_training/endovascular && source activate.sh
# 状态
tail -f results/mt_cerebral/_launch/rl_stitch_v1.monitor.log
ps -eo pid,cmd | grep -c "[s]pawn_main"          # 预期 ~222（≈2.05×110）
# 停训（按 pid 文件）
kill -TERM -$(cat results/mt_cerebral/_launch/rl_stitch_v1.pid)
# 重启/新开训练
bash launch_rl_train.sh <name> <n_worker> <cuda_visible_dev>
# 验证工具
python smoke_pathset.py                          # env+路径+随机插入点冒烟
python _jam_probe.py --max-it 3000 --steps 200   # 穿壁长程验证（判据：壁距≤0/包络≤0/尖端跳变>10mm）
python gen_stitched_paths.py                     # 重新生成 44 条拼接路径
```

## 5. 下一步 / 验收标准

1. heatup 完成后看第一轮 eval（探索步≈100k 时，约 14h 后）：看 CSV 里 `success / path_ratio / path_arc_progress / path_dev_mean / path_dev_max / reward`。
2. 历史参照（旧假数据+旧物理下的 checkpoint714288，仅作量级参照）：success 35.7%、path_ratio 0.581、arc 0.675、dev_mean 4.14mm、reward +1.453。新数据下合理期望：**path_arc_progress 随训练单调上升、path_dev_mean 下降、success 上升**。
3. 若 eval 大量 SimError 截断（尖端 NaN），需要调查 beam 求解发散（对照组 step 26 现象）。
4. 观察点：110 worker 下 load≈107+/128，若步耗时被 CPU 竞争恶化（监控里 steps 进度可判），考虑降 worker 数。
5. 性能如需再提速：只动 worker 数/预算；**dt/LMD/maxIt/接触密度一律不动**。

## 6. 关键文件索引

- 改动代码：`repositories/stEVE_bench/eve_bench/cerebrovascular.py`、`repositories/stEVE_bench/eve_bench/pathfinder.py`、`repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py`、`repositories/stEVE_training/training_scripts/util/env.py`
- 新脚本：`gen_stitched_paths.py`、`launch_rl_train.sh`、`monitor_rl_train.sh`（根目录）；探针 `_jam_probe.py`、`_timing_probe.py`；冒烟 `smoke_pathset.py`
- 数据：`data/ica_paths/brain_stitched/`（新，训练在用）；`data/ica_paths/brain/`（旧假数据，勿用）
- 历史证据文档：`debug-sofa-tip-penetration.md`、`穿壁问题完整梳理与交接.md`、`debug-worker-timeout.md`、`debug-path-stall.md`、`器械选型与根因修复_handoff.md`
- 训练入口：`repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py`（SAC、eval-seeds、--resume 等参数见 --help）
