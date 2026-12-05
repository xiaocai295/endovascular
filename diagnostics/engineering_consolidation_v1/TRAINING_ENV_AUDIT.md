# 训练环境审计

## 1. 状态结论

**正式训练入口尚未迁移到研究物理后端。** 当前状态：
`LEGACY_NOT_MIGRATED / DISABLED_BY_DEFAULT`。

理由（代码证据）：

1. `MechanicalThrombectomy`（`cerebrovascular.py`）在 `__init__` 中实例化
   `eve.intervention.simulation.SofaBeamAdapter`（上游 Point/Line），没有逐点
   球半径映射。
2. `launch_rl_train.sh` 默认传 `mirage_marathon_v1 + production_point_line_v1`。
3. `device_profile.load_physics_profile("production_point_line_v1")` 默认直接
   抛错（需要 `EVE_ALLOW_LEGACY_POINT_LINE=1`）。
4. 仅把 CLI 改成 `simplified_sphere_line_v1` 不会换 Adapter → 假迁移。

## 2. 本轮加入的硬闸门

### 2.1 启动器

`launch_rl_train.sh` 顶部：

```bash
if [[ "${EVE_ALLOW_LEGACY_TRAINING:-0}" != "1" ]]; then
  echo "拒绝启动：历史 Point/Line 训练入口，未迁移到研究物理后端" >&2
  exit 9
fi
```

历史复现必须同时显式设置：

```bash
EVE_ALLOW_LEGACY_TRAINING=1 EVE_ALLOW_LEGACY_POINT_LINE=1 bash launch_rl_train.sh ...
```

### 2.2 训练 env

`MechanicalThrombectomy.__init__` 在构造任何几何之前调用
`require_legacy_point_line_backend(phy, physics_profile)`；`sphere_line` 直接
`DeviceProfileError`（T01b 覆盖）。

### 2.3 新研究入口

`candidate_env/research_entry.py`：默认只解析配置并写 run manifest，
不启动 SOFA；`--build-scene` 必须同时给 `--confirm-physics`。

## 3. 步骤预算风险

| 项 | 值 | 证据 |
|---|---|---|
| `TRAIN_MAX_STEPS` / `EVAL_MAX_STEPS` | 200 / 200 | `MechanicalThrombectomy_train.py:39-40` |
| 历史长程成功所需步数 | 258–405 | branch_131/75/137 运行记录 |
| 显式配置入口 | `--train-max-steps`、`--eval-max-steps` | 已存在 |
| 本轮默认值 | **未修改** | 纪律要求 |
| 新增 | 启动时打印风险提示（`BRAIN_LONG_RANGE_STEPS_OBSERVED=(258,405)`） | 本轮 |

正式训练步数不在本轮决定；需在物理等价性验证后，由小规模试点确定。

## 4. 动作 / 观测 / 奖励语义

### 动作

- 研究链：`(v_w, ω_w)`、`(v_c, 0)`；44 子步 × 0.003 s；控制器记账 0.132 s。
- 训练链：`BenchEnv` 动作空间 `2×2`（导丝/导管 × 平移/旋转），
  `push_biased` 时非对称裁剪，默认关闭。
- 仍存在重复裁剪风险点：`PushBiasedAction`、`BenchEnv`、`Intervention`
  三处都可裁剪。本轮未改（会改变训练行为），登记为待验证。

### 观测

- 研究链：`InstrumentKinematics` 真实材料尖端/切向。
- 训练链：`TrackingOnly.device_trackings3d`（共享 DOF 折线 + 材料累计长度）。
- 双器械投影缓存：本轮修复方向不更新（T06）；reset 清缓存（T07）。

### 奖励 / 终止

- train/eval 统一 `MaxSteps + SimError`（已在此前修复）。
- `TargetReached` 使用 `use_wire_tip=True`，成功口径为导丝尖端。
- 基础设施故障：本轮改为 `SimulationInvalidError`，episode 只保留故障前的
  有效 transition；故障步从未 `add_transition`。T25/T25b 覆盖。

### Replay / SAC bootstrap

- `Episode.to_replay()` 只保留 `terminals`；truncation 不作为 terminal 写入。
  这是历史语义，本轮未改。
- 无效 transition 不再进入 replay；有效失败经验（安全锁存、目标未达）
  仍会作为正常 episode 保留。

## 5. MP worker 异常语义

`SimulationMP`（`repositories/stEVE/eve/intervention/simulation/simulationmp.py`）：

| 场景 | 行为 | 本轮核查 |
|---|---|---|
| step 超时 | `_kill_sofa_process()` + `simulation_error=True` + 属性置 None | ✅（T09） |
| 属性读取超时 | `default_value` 后仍置错、最终 invalidate | ✅ |
| worker 意外退出 | `EOFError/OSError` 捕获 → 置错 | ✅ |
| 初始状态无效 | reset 抛异常 → `simulation_error` 保持 | ✅（代码路径） |
| reset 后恢复 | `reset` 清除 `simulation_error` 并重新下发 worker reset | ✅ |
| 失效后再次 step | 直接 return，不访问已关闭队列 | ✅（T09） |

## 6. 仍未完成（下一阶段）

1. 把 `research_config` 接入训练 env（新后端 + 观测/奖励契约）。
2. 旧 Adapter → v3.3 Adapter 的构造接口与 MP 序列化验证。
3. **安全锁存 → 训练截断语义**：训练 env 目前只有 `SimError`（MP 故障），
   没有人体/血管安全层；新后端接入时需要新增独立的 SafetyLatch truncation，
   且必须与"到达"区分优先级。`NOT_RUN`。
4. train/eval 动作层裁剪只保留一处。
5. 步数预算的正式值。
6. 真实物理等价性验证与小规模 SAC 试点。

### 已知观测退化（本轮未改）

`pathfollowing._device_tip_and_direction` 在器械只有 1 个 tracking 点时，
用参考路径切向作为"中性朝向"（alignment=1）。这是历史行为，会让未伸出器械
看起来方向完美。它不参与研究链的分支评价（研究链用真实尖端/切向），但在
训练观测中应视为"方向未知"而不是"方向正确"。修改会改变训练观测分布，留待
训练迁移时与新后端一起处理。`PARTIALLY_VERIFIED`。

## 7. 环境事实

- `activate.sh` 的 `_EV_VENV=/data1/envs/rl_sim` 是指向
  `/data1/wangtao/envs/rl_sim` 的符号链接（两边都存在，指向同一目录）。
- venv 内 `eve` / `eve-bench` / `eve-rl` 是 editable install，均指向本仓库
  `repositories/*`；`PYTHONPATH` 又显式加入同一路径，属重复但不遮蔽。
- SOFA：`sofa/SOFA_v23.06.00_Linux`（工程内相对路径）。
- 资源基线：128 核、1.0 TiB 内存、`/data1` 493G 可用；审计期间无实验进程。
