# Wire-Only 脑血管导航 Benchmark v1

> 版本：2026-11-15
> 适用范围：硕士论文第 4 章（纯导丝物理仿真导航）
> 状态：环境接口与数据划分已冻结；2D 策略训练尚未开始

---

## 0. 一句话定位

**固定近端支撑平台 + 纯导丝 2D 策略**：导丝是唯一被控、也是唯一被评价的器械；微导管作为"已到位、保持不动"的环境假设存在。本文不研究导丝-导管协同。

---

## 1. 研究范围

### 1.1 在范围内

1. **分叉目标引导**：在分叉前选择正确的下一段路径，而不是靠碰撞反馈试错。
2. **沿预规划路径跟踪**：弧长进度、切线对齐、法向/副法向偏差。
3. **偏离检测与恢复**：偏离参考路径后回撤/重对齐，并量化恢复时间。

### 1.2 不在范围内

- 双器械自适应协同推进（原"方法二"，已从论文结构中删除）。
- 导管跟进/回撤策略、导管支撑力与屈曲建模。
- 以导管尖端为成功口径的任何指标（`cath_success` / `cath_dist` / `distal_dist` 不再出现在本 benchmark 的 CSV 中）。

### 1.3 "固定近端平台"的论文定位

这是**环境假设，不是贡献点**。论文中必须写明：

- 微导管被视为已到位并锁定，不参与动作、观测与评价。
- 因此本文结论不覆盖"必须改变导管支撑才能通过"的分支；`brain_branch_23` / `brain_branch_123` 已从 benchmark 排除。
- 纯导丝在近端 MT 有文献支持（Robertshaw 2024，single-device 95% vs dual 96%），但远端 MCA 的公开 SOTA 仍是双器械（Robertshaw 2025，96%）。本文定位是**规划/引导方法的物理验证**，不是"纯导丝优于双器械"。

---

## 2. 环境接口（代码事实）

启动开关：`--wire-only` + `--fixed-insertion`。

| 项目 | 取值 | 说明 |
|---|---|---|
| 器械 | Medtronic Mirage 0.008" 微导丝 | 远端 0.203 mm / 近端 0.305 mm，实心，长度 300 mm |
| 导管 | 不加入 `devices` | `wire_only=True` 时只把导丝传给 `Intervention` |
| 动作空间 | `(1, 2)` | v1 平移 `[-40, 40] mm/s`；v1.1 A/B 用 `--wire-vmax 15` 限到 `[-15, 15] mm/s`；旋转 `[-3.14, 3.14] rad/s` |
| 观测 `tracking` | `(2, 3, 2)` = 12 | Memory(2) × Tracking2D(n_points=3, resolution=2) |
| 观测 `target` | `(2,)` = 2 | 目标点 2D 归一化坐标 |
| 观测 `last_action` | `(1, 2)` = 2 | 上一步导丝动作 |
| 观测 `path` | `(8,)` = 8 | 近端半径/曲率、future 半径/曲率、切线对齐、偏差、法向/副法向偏差 |
| **观测合计** | **24 维** | 旧双器械为 31 维（tracking 12 + target 2 + last_action 4 + path 13） |
| 成功口径 | `Target.use_wire_tip=True`，阈值 5 mm | `device_trackings3d[0][0]`，即导丝尖端 |
| 回合长度 | 200 步 | train 与 eval 一致（≈26.7 s @ 7.5 Hz） |
| 终止 | 导丝到目标 或 `SimError` | 截断只按 `max_steps` + `SimError` |

### 2.1 奖励

| 项 | 取值 | 说明 |
|---|---|---|
| `TargetReached` | `+1.0` | 导丝尖端进入 5 mm |
| `PathProgress` | `+0.017 / mm` | 导丝沿参考路径的净弧长增量，无对齐门控 |
| `PathDeviation` | `-0.001 / mm` | 仅超过局部管腔半径的"超额偏差"计罚 |
| `BendEnergyShaping` | `-0.005 · E_wire / L_wire` | 导管项在 wire-only 下不参与；E 按插入长度归一化 |
| `BlockedPushPenalty` | `-0.01 / 步`（可选，v1.1） | `|v| > 5 mm/s` 且参考路径弧长增量 `< 0.05 mm` 时触发；`--blocked-push-penalty` |
| `Step` | `-0.005 / 步` | 时间惩罚 |

`push_biased` 与 `wire_only` 互斥（`BenchEnv` 会直接报错）；本 benchmark 使用原始 SAC 动作空间，不做非对称前推层。

---

## 3. 物理基线（已冻结，不得静默改动）

改动以下任一参数都必须作为独立消融重新跑，不能混进方法对比。

| 参数 | 取值 |
|---|---|
| 血管碰撞网格 | 原网格 `cerebral_collision.obj`（181,848 面） |
| 仿真步长 | `dt_simulation=0.003` s |
| 自适应步长 | `adaptive_dt=False` |
| LMD | contact `0.15` / alarm `0.5` |
| LCP | `build_lcp=False`，`max_iterations=3000`，`tol=1e-4` |
| 摩擦 | `friction=0.1` |
| 血管双侧碰撞 | `False` |
| 碰撞点密度 | `collis_edges_per_mm=2.0`（tip 与 straight） |
| 导丝 tip 几何 | 半径 2.0 mm / 72°（工程假设，非厂商实测） |
| 导丝等效模量 | tip `423600`，straight `83700`（由 Synchro 14 按 E·d⁴ 推算） |
| 插入点 | `[57.28, 86.30, 5.91]`，方向 `[-0.33, 0.41, 0.85]`；`randomize_insertion=False` |
| 透视 | `TrackingOnly`，7.5 Hz，`image_rot_zx=[20, 5]` |

已确认不可用的提速/稳定化路线（历史证据，禁止重试）：10k/50k 粗网格、LMD 0.3/0.8、`dt=0.006`、自适应 dt、LCP `maxIt=1000`、NPI。

---

## 4. 数据划分

### 4.1 Manifest

| 用途 | 路径 | split |
|---|---|---|
| train | `data/ica_paths/brain_wire_only_train/manifest.json` | `all` |
| val | `data/ica_paths/brain_wire_only_val/manifest.json` | `all` |

配合 `--eval-path-manifest` 使用：train 与 eval 各自加载显式 manifest 并取 `split="all"`，不再走旧的 80/20 随机切分。

### 4.2 入选标准

- `status == "ok"`
- `wire_only_rmin20_mm >= 0.55`
- `wire_only_rmin_mm >= 0.40`

### 4.3 train：16 条

| 分支 | 长度 mm | rmin20 mm | rmin mm |
|---|---:|---:|---:|
| brain_branch_0 | 180.8 | 0.644 | 0.587 |
| brain_branch_1 | 67.2 | 1.159 | 0.809 |
| brain_branch_4 | 142.8 | 0.825 | 0.420 |
| brain_branch_17 | 133.9 | 0.748 | 0.555 |
| brain_branch_22 | 94.5 | 0.802 | 0.779 |
| brain_branch_24 | 89.4 | 0.802 | 0.789 |
| brain_branch_33 | 138.5 | 0.630 | 0.555 |
| brain_branch_48 | 86.8 | 0.789 | 0.649 |
| brain_branch_51 | 104.3 | 0.553 | 0.509 |
| brain_branch_65 | 114.7 | 0.555 | 0.555 |
| brain_branch_96 | 83.7 | 0.705 | 0.694 |
| brain_branch_106 | 119.3 | 0.791 | 0.514 |
| brain_branch_116 | 110.2 | 0.694 | 0.528 |
| brain_branch_149 | 187.0 | 0.550 | 0.490 |
| brain_branch_154 | 79.1 | 0.694 | 0.694 |
| brain_branch_156 | 79.1 | 0.812 | 0.789 |

### 4.4 val：5 条

| 分支 | 长度 mm | rmin20 mm | rmin mm |
|---|---:|---:|---:|
| brain_branch_37 | 129.0 | 0.555 | 0.555 |
| brain_branch_47 | 111.4 | 0.833 | 0.785 |
| brain_branch_49 | 93.4 | 0.785 | 0.678 |
| brain_branch_75 | 100.6 | 0.779 | 0.674 |
| brain_branch_155 | 72.7 | 0.801 | 0.694 |

### 4.5 排除分支及理由

- **brain_branch_23 / brain_branch_123**：未通过同一几何门槛（未出现在两个 manifest 中）。二者同时是 20-seed 双器械基线中的边界分支：branch_23 表现为支撑/屈曲主导（slack 117 mm、导管差 60 mm），branch_123 为混合失败。排除它们是为了让 wire-only 基准聚焦"导丝可达"分支，而不是把物理边界案例混进方法对比。
- 其余 23 条候选分支未通过 `rmin20` / `rmin` 门槛。
- 结论只适用于入选的 21 条分支，不外推到 <0.40 mm 的远端微细分支。

---

## 5. 评价指标

### 5.1 主指标

| CSV 列 | 定义 | 状态 |
|---|---|---|
| `success` | 导丝尖端距目标 ≤5 mm 的 episode 比例 | 已实现 |
| `quality` | Runner 的 `quality_info="success"`，与 `success` 同值（仅用于选 checkpoint） | 已实现 |

### 5.2 过程指标

| CSV 列 | 定义 | 状态 |
|---|---|---|
| `path_arc_progress` | 导丝在参考路径上的弧长进度（0~1） | 已实现 |
| `path_dev_mean` / `path_dev_max` | 导丝到参考路径的偏差均值 / 最大值（mm） | 已实现 |
| `wire_dist` | 导丝尖端到目标的 3D 距离（mm） | 已实现 |
| `steps` | episode 实际步数 | 已实现 |
| `average translation speed` | 平均平移速度 | 已实现 |
| `trajectory length` | 轨迹长度 | 已实现 |
| `translation_sign_flips` | 平移方向翻转次数 | 已实现 |
| `rotation_sat_rate` | 旋转饱和比例 | 已实现 |
| `mean_abs_rotation` | 平均旋转幅值 | 已实现 |
| `mean_abs_action_delta` | 平均动作变化量 | 已实现 |
| `reward` | episode 累计奖励 | 已实现 |

### 5.3 方法三专用指标（待实现）

| 指标 | 定义 | 状态 |
|---|---|---|
| `branch_entry_accuracy` | 在每个期望分叉弧长处，导丝尖端是否进入正确子分支（按 arc ± 窗口匹配期望分支序列） | 未实现 |
| `recovery_time` | 偏差超过阈值（建议 `max(局部半径, 2 mm)`）后，回到阈值内的步数；episode 结束未恢复按 200 步截尾 | 未实现 |
| `recovery_success_rate` | 发生偏离的 episode 中，最终恢复到阈值内的比例 | 未实现 |

### 5.4 已删除指标

`cath_success`、`cath_dist`、`distal_dist` 仅属于旧双器械口径，不再产出、不再报告、不得与本文结果混表。

---

## 6. 实验协议

### 6.1 P0：smoke（已完成）

1 次 heatup + 1 次 explore + 1 次 eval，仅验证接口、CSV 列与 reset/step 不报错。结果：`2026-11-15_150320_wire_only_smoke_train`，`wire_dist=30.696`，无 cath 列。

### 6.2 P1：pilot（下一步）

- 目标：确认 2D 策略在 5 个 val 分支上不是"动作塌缩"。
- 预算：从零训练（旧 4D checkpoint 不可复用），gentle heatup 500 步 + 训练 5k~10k 步。
- 评估：5 个 val 分支，至少 25 个 eval episode（5 分支 × 5 seeds），200 步/回合。
- 通过标准：动作未塌缩（平移速度 > 0、旋转非恒定）、`path_arc_progress` 随训练上升；不要求 pilot 阶段成功率高。

### 6.3 P2：正式对比

四组，同一物理基线、同一 train/val、同一 eval seeds：

| 组 | 路径观测 | 分叉引导 | 恢复策略 |
|---|---|---|---|
| A 纯导丝基线 | 无 `path` 组 | 无 | 无 |
| B 路径跟踪 | 8D `path` | 无 | 无 |
| C + 分叉引导 | 8D `path` | 有 | 无 |
| D + 偏离恢复 | 8D `path` | 有 | 有 |

报告：`success`、`path_arc_progress`、`path_dev_mean/max`、`wire_dist`、`branch_entry_accuracy`、`recovery_time`，每项给均值 ± 标准差与逐分支表。

### 6.4 v1.1 A/B：限速 + blocked-push 惩罚

**背景证据**（2 checkpoints × 10 seeds 逐 step 诊断）：
- 35,791（慢）：指令 10.62 mm/s，实际/指令 **0.542**，旋转 0.203，平均第 60.5 步停，success 1/10。
- 46,191（快）：指令 30.7 mm/s，实际/指令 **0.158**，旋转 **0.059**，平均第 **21.2** 步停，success 0/10。
- 快策略不是"走得更快"，而是"更早顶死"；branch_47 在 3 个 seed 上都停在 arc=0.507。

**两组对照**（同时启动，避免机器状态漂移）：

| 组 | 命令 | 目的 |
|---|---|---|
| A | `--wire-vmax 15` | 只去掉高速顶住的动作上限 |
| B | `--wire-vmax 15 --blocked-push-penalty` | 再显式惩罚"有指令、无弧长"的顶住步 |

统一条件：48 workers/组、GPU trainer、`heatup 5k`、`train 50k`、`eval every 10k`、`eval seeds 20`、`eval 200 步`、同一 train/val manifest、同一物理基线。

**v1.1 第一版 A/B 结果（已废弃，作为诊断证据）**：
- 第二轮 eval（37.4k/36.0k）：两组都锁在 **2.9 mm/s**（heatup 均值附近），arc 0.68/0.66，success 0。
- A 组在 47.7k 达到 10% success、arc 0.80，但 `path_dev_mean/max = 6.7/15.1 mm`，说明是远离路径的投影捷径；63.7k 又塌缩成 13.7 mm/s、sign flips 167 的振荡，success 0。
- B 组保持慢速稳定（4.0 mm/s、arc 0.617、success 0），惩罚压住了振荡但没有形成有效推进。
- **根因**：动作空间从 ±40 缩到 ±15 后，`exploration_action_noise=0.25` 覆盖的绝对速度从 ±10 mm/s 缩到 ±3.75 mm/s，heatup 仍只有 [-5,10] mm/s，策略被锁在 heatup 均值附近，根本没探索到 10~15 mm/s 的工作区。
- **v1.2 修正**：wire-only gentle heatup 改为 **-5~15 mm/s**，A/B 统一 `--explore-noise 0.67`（±15 动作空间下约 ±10 mm/s 探索），其余条件不变。

报告：success、path_arc_progress、path_dev_mean/max、wire_dist、realization（实际位移/指令位移）、stall step、mean_abs_rotation。

### 6.5 评估种子与逐分支统计

当前 `ReferencePathSet` 在 eval 时按 seed 从 val manifest 采样一条路径；固定 seed 只保证"同 seed 同分支"，不保证"N seeds 覆盖全部分支"。因此：

- 汇总指标：用 25 个 eval seed 覆盖 5 条 val 分支。
- 逐分支指标：在 P1 后补一个"固定单分支 manifest"评估脚本（每条 val 分支一个单条 manifest，跑同一 checkpoint 与 seeds），不改物理基线。

---

## 7. 与旧基准的差异

| 项目 | 旧（双器械） | 新（wire-only） |
|---|---|---|
| 器械数 | 2（导丝 + 导管） | 1（导丝） |
| 动作 | `(2,2)`，4D | `(1,2)`，2D |
| 观测 | 31D | 24D |
| 路径集 | `brain` 29 条 / `brain_stitched` 44 条 | `brain_wire_only_train` 16 + val 5 |
| 插入点 | 随机（沿 branch_1 前段） | 固定 ICA `[57.28, 86.30, 5.91]` |
| 成功口径 | `fluoroscopy.tracking3d[0]`（可能是导管） | `device_trackings3d[0][0]`（导丝 tip） |
| 导管指标 | `cath_success` / `cath_dist` / `distal_dist` | 删除 |
| checkpoint | 714288 / 715138（4D，31D） | 不可复用，需 2D 从头训练 |

**旧双器械成功率与本文结果不可直接比较**；引用历史数字时必须标注口径与路径集。

---

## 8. 启动命令

```bash
cd /data1/wangtao/lerobot_training/endovascular/repositories/stEVE_training/training_scripts
source /data1/wangtao/lerobot_training/endovascular/activate.sh

python MechanicalThrombectomy_train.py \
  --wire-only \
  --fixed-insertion \
  --path-manifest /data1/wangtao/lerobot_training/endovascular/data/ica_paths/brain_wire_only_train/manifest.json \
  --eval-path-manifest /data1/wangtao/lerobot_training/endovascular/data/ica_paths/brain_wire_only_val/manifest.json \
  --dt-simulation 0.003 \
  --lcp-max-iterations 3000 \
  --train-max-steps 200 \
  --eval-max-steps 200 \
  --gentle-heatup \
  --heatup-steps 500 \
  --train-steps 5000 \
  --explore-episodes 16 \
  --eval-every 1000 \
  --n_worker 16 \
  --device cpu \
  --name wire_only_pilot
```

注意：

- `--wire-only` 与 `--push-biased` 互斥，不要同时传。
- GPU 训练路径此前出现过 CUDA 304；在单独验证前，小 pilot 用 `--device cpu` + `CUDA_VISIBLE_DEVICES=""`。
- 高接触步的合法提速只有 `build_lcp=False`（已默认）+ 并行 worker + 步预算；不要改网格/dt/LMD/LCP maxIt。

---

## 9. 已知限制

1. 固定近端平台不模拟导管支撑变化，结论不覆盖"换支撑才能过"的分支。
2. 血管壁为静态刚体空腔，无组织形变、无血流。
3. 导丝 tip 几何（2 mm / 72°）与等效模量是工程假设，需在论文中标注并做敏感性说明。
4. 排除 <0.40 mm 的远端微细分支。
5. 逐分支评估工具与 `branch_entry_accuracy` / `recovery_time` 尚未实现。
6. 2D 动作空间不能表达"导管独立跟进"，这是研究范围的主动取舍，不是实现缺陷。
