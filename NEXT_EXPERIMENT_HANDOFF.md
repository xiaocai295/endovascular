# 脑血管 path-following 下一轮实验交接

> 更新时间：2026-11-02  
> 工作目录：`/data1/wangtao/lerobot_training/endovascular`  
> 目标：在不重复历史实验的前提下，先修复采样数据偏差，再验证奖励与成功率的对齐，逐步提升导航成功率。

## 1. 当前状态

- 当前无运行中的 trainer，孤儿 SOFA worker 为 0，系统可用内存约 975 GiB。
- A、B、C 三组均已完成三轮 98-seed eval 并退出。
- 下一轮尚未修改采样超时或奖励代码；以下命令需在对应 CLI 实现后使用。
- 必须使用**物理 GPU 5**，不得使用物理 GPU 0。
- 训练应在正常终端启动。此前 agent 沙箱内出现 CUDA Error 304，SOFA 可采样但 trainer 无法初始化 CUDA。

激活环境：

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
```

`CUDA_VISIBLE_DEVICES=5` 选择物理 GPU 5；命令中的 `-d cuda:0` 是映射后的逻辑设备，不是物理卡 0。

## 2. 已有结果，避免重复

| 实验 | 配置 | 三轮 success | 可复用结论 |
|---|---|---|---|
| 历史最佳 | path_v1，714288 | **35.7%** | 原始参照 |
| A | 5mm/current、无门控、80 workers | **23.5% → 27.6% → 34.7%** | 能恢复但未超过历史；保留 checkpoint869264 |
| B | 12.5mm + future + 门控、24 workers | **0% → 0% → 1%** | 组合配置失败，不重复 |
| C | 5mm + future、无门控、80 workers | **1.0% → 13.3% → 25.5%** | future 单独也未超过 A，不重复 |
| 投影修复续训 | ±6mm连续投影 | 19.4% → 32.7% → 11.2% | 修复正确，但不能单独恢复成功率 |
| batch256/buffer10万 | 四轮 eval | **0%** | 不再尝试该配置 |
| 无路径基线 | 最佳约7.1% | 明显弱于路径引导 | 不退回无路径方案 |

其他可直接保留的正确性修复：

- BeamAdapter Case 1：插值/尖端外推，避免节点未赋值和 LCP 发散。
- ConfigHandler：修复自定义类序列化和基类遍历。
- SimulationMP close：未初始化/重复关闭判空保护。
- 局部连续投影：约53mm非物理跳变降至≤5.919mm，虚假 PathProgress 尖峰消失。

详细证据：

- `debug-path-stall.md`
- `debug-worker-timeout.md`
- `patches/README.md`

注意：B 是多因素混杂实验，不能据此断言某一个 feature 单独无效；C 与 A 才是 future-only 对照。低 arc/deviation/reward 均不能替代 success 判读。

## 3. 当前最佳起点

优先使用 A 的最终 checkpoint：

```text
results/mt_cerebral/2026-10-30_101924_mt_cerebral_path_v1_dirA_base/checkpoints/checkpoint869264.everl
```

A 最终 success=34.7%，path_dev_mean=3.133mm，speed=21.098，接近但未超过历史714288的35.7%。C 最终只有25.5%，因此当前不把 C 作为首选微调起点。

恢复训练必须保留：

```bash
--refill-steps 5e4
```

checkpoint 不保存 replay buffer。`--train-steps` 是**绝对探索步数**，从869264恢复时应设为 `869264 + 新增预算`，不能继续写864288。

备份时同时保留并记录 SHA256：

- checkpoint869264 与 best_checkpoint；
- env_train.yml、env_eval.yml、runner.yml；
- A 结果 CSV、路径 manifest；
- 当前源码 diff 和 BeamAdapter 补丁版本。

## 4. 第一步：实现可配置采样收尾超时

### 已确认的根因

`SynchronEvalOnly._get_worker_results()` 在全局 step/episode 上限到达后启动统一180秒倒计时；截止时所有 pending worker 被重启，未完成 episode 不会 push 到 replay。健康但较慢的长 episode 因此被丢弃，造成采样偏差和集中重启。

代码位置：

- `repositories/stEVE_rl/eve_rl/agent/synchron.py` 的 `_get_worker_results` 和 `_worker_result_loop`。
- `repositories/stEVE_training/training_scripts/util/agent.py` 中 `BenchAgentSynchron` 当前硬编码 `timeout_worker_after_reaching_limit=180`。
- `repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py` 负责 CLI 和 runner 参数记录。

### 最小实现

1. 给 `BenchAgentSynchron.__init__` 增加 `worker_finish_timeout=180` 参数。
2. 调用 `super().__init__` 时传入：
   ```python
   timeout_worker_after_reaching_limit=worker_finish_timeout
   ```
3. 训练 CLI 增加：
   ```text
   --worker-finish-timeout <seconds>
   ```
   默认180，保证旧实验默认行为不变。
4. 将该参数加入 `custom_parameters`，确保写入 runner.yml。
5. 第一轮只让超时上限可配置，不重写动态调度、不改奖励或观测。

### 验证

- `python3 -m py_compile` 检查修改文件。
- 训练脚本 `--help` 能显示新参数。
- S0 配置仍为180，S1 为2400，其他配置完全一致。

## 5. S0/S1 采样偏差对照

两组均从 A869264 恢复，当前 path reward、5mm/current alignment、无 future、无门控、80 workers。新增预算150k，绝对终点1019264。顺序使用物理 GPU5，不并发。

2400秒可覆盖约 `200步 / 0.1 steps/s` 的慢 episode 并留余量，同时保留有界等待。

### S0：180秒对照

```bash
source activate.sh && CUDA_VISIBLE_DEVICES=5 DISPLAY=:99 python \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  -d cuda:0 -nw 80 \
  --name mt_cerebral_path_v1_timeout180 \
  --path-manifest data/ica_paths/brain/manifest.json \
  --lookahead-mm 5.0 \
  --worker-finish-timeout 180 \
  --eval-every 5e4 --eval-seeds 98 \
  --train-steps 1019264 --patience 0 \
  --resume results/mt_cerebral/2026-10-30_101924_mt_cerebral_path_v1_dirA_base/checkpoints/checkpoint869264.everl \
  --refill-steps 5e4
```

### S1：2400秒处理组

```bash
source activate.sh && CUDA_VISIBLE_DEVICES=5 DISPLAY=:99 python \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  -d cuda:0 -nw 80 \
  --name mt_cerebral_path_v1_timeout2400 \
  --path-manifest data/ica_paths/brain/manifest.json \
  --lookahead-mm 5.0 \
  --worker-finish-timeout 2400 \
  --eval-every 5e4 --eval-seeds 98 \
  --train-steps 1019264 --patience 0 \
  --resume results/mt_cerebral/2026-10-30_101924_mt_cerebral_path_v1_dirA_base/checkpoints/checkpoint869264.everl \
  --refill-steps 5e4
```

### 判读顺序

先判断采样是否改善，再判断策略指标：

1. 每100 episode 强制重启数、pending worker数；
2. 长 episode 完成率、replay 样本结构；
3. 探索步数/小时和批次收尾耗时；
4. 按路径长度分层的 success、arc 和 speed；
5. 总体98-seed success。

若2400秒仍集中重启，检查真实 SOFA 挂起，再考虑基于 episode 墙钟或 worker 心跳的动态 deadline；不要第一轮直接改成无限等待。

## 6. 第二步：论文 R1 奖励对照

### 论文公式

```text
R1 = -0.005 - 0.001 × Δpathlength + 1.0（到达目标）
```

其中 pathlength 是导丝 tip 到目标的欧氏距离。等价写法：

```text
R1 = -0.005 + 0.001 × (d_(t-1) - d_t) + 1.0（到达目标）
```

当前 PathProgress 为：

```text
0.017 × 双器械平均弧长增量 × 双器械平均alignment
```

R1 的累计距离增量可直接对应最终目标距离；PathProgress 不能，且双器械平均及 `负progress × 负alignment` 可能产生与成功无关的正奖励。

### 实现建议

在 `repositories/stEVE_training/training_scripts/util/env.py` 增加 `reward_mode`，默认 `path` 保持现有行为；`target_delta` 模式只使用：

```python
target_reward = eve.reward.TargetReached(...)
target_delta = eve.reward.TipToTargetDistDelta(
    factor=0.001,
    intervention=intervention,
    interim_target=eve.interimtarget.InterimTargetDummy(),
)
step_reward = eve.reward.Step(factor=-0.005)
```

`target_delta` 模式不再加入 PathProgress、PathDeviation、DeviceSeparation、BendEnergyShaping。path 观测保持不变，避免改变网络输入。

训练 CLI 增加：

```text
--reward-mode path|target_delta
```

### 避免重复对照

S0/S1 已使用当前 path reward。确定较好的采样超时后，**该组可直接作为 R0（当前奖励）对照**，只需追加纯 R1 处理组，不要再次重复 R0。

R1 启动模板：

```bash
source activate.sh && CUDA_VISIBLE_DEVICES=5 DISPLAY=:99 python \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  -d cuda:0 -nw 80 \
  --name mt_cerebral_path_v1_r1_target_delta \
  --path-manifest data/ica_paths/brain/manifest.json \
  --lookahead-mm 5.0 \
  --reward-mode target_delta \
  --worker-finish-timeout <S阶段选出的值> \
  --eval-every 5e4 --eval-seeds 98 \
  --train-steps 1019264 --patience 0 \
  --resume results/mt_cerebral/2026-10-30_101924_mt_cerebral_path_v1_dirA_base/checkpoints/checkpoint869264.everl \
  --refill-steps 5e4
```

R1 的风险：急弯处正确的路径绕行可能暂时增加欧氏距离，纯 R1 可能诱导抄近路、错误分支或穿壁。只有出现这些问题时，才测试混合奖励：

```text
R = -0.005
  + 0.001 × (d_(t-1) - d_t)
  + 0.001 × Δs_wire × max(0, alignment_wire)
  + 1.0（到达目标）
```

混合实验尚未跑过，不应提前假设优于纯 R1 或当前 path reward。

## 7. 评价与验收

主要指标优先级：

1. **success（98-seed）**；
2. 最终 tip→目标距离、按路径长度分层成功率；
3. arc/path_ratio、错误分支和开放末端进入情况；
4. speed、episode steps、trajectory length；
5. path deviation 和总 reward（只能辅助，不能单独判断策略更好）。

若出现“成功率回升但速度下降”，同时检查策略保守化、样本构成、timeout 变化和 eval 吞吐，不要直接归因于环境变慢。

## 8. 工程与监控注意事项

- 启动前：`nvidia-smi -i 5`，确认 GPU5 健康且无旧 trainer。
- 检查 `ppid=1 && user=wangtao && spawn_main` 的孤儿 SOFA worker；不要在训练高峰期误杀正常子进程。
- 每轮记录 GPU 显存、SOFA 数、总线程、系统可用内存和 orphan 数。
- 新 worker 若再出现关闭异常，保留完整 traceback 及 train/eval process/event 状态。
- `debug-worker-timeout.md` 仍为 OPEN；不要在未确认前清理全部调试插桩或删除调试文件。
- 不使用 B checkpoint，不使用两次无效 C 启动的数据。
- 不执行 `git reset --hard`、`git clean -f` 等破坏性命令；项目有大量新增/未跟踪文件。
- 不并发启动 S0/S1 或 R0/R1，以免混淆对照并造成 CPU 超额订阅。

## 9. 新窗口建议执行顺序

1. 阅读本文件、`debug-path-stall.md` 和 `debug-worker-timeout.md`。
2. 检查 A 备份和当前进程/GPU5 状态。
3. 实现并测试 `--worker-finish-timeout`。
4. 顺序运行 S0/S1，先比较采样指标，再比较 success。
5. 用较好的 S 组作为 R0，仅追加纯 R1。
6. 仅在 R1 出现明确几何/分支问题时，再设计混合奖励实验。
7. 每轮把配置、结果和结论追加到 `debug-path-stall.md`，避免后续重复。
