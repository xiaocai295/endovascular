# SOFA 脑血管介入导航工程：全仓库审计与工程收口报告

- 仓库：`/data1/wangtao/lerobot_training/endovascular`
- 审计提交（本轮 HEAD）：`b2ceb4cae7111f97a5bd38664e99b0adaa43e4f0`
- 远端 `refs/heads/main`：`b2ceb4cae7111f97a5bd38664e99b0adaa43e4f0`（与本地一致）
- 工作区起始状态：干净（`git status --short` 为空）
- 本轮原则：证据优先、最小必要、可回归、可追溯；未提交、未推送、未回退。
- 说明：结论等级仅使用 `VERIFIED_OFFLINE` / `VERIFIED_HISTORICAL` /
  `PARTIALLY_VERIFIED` / `UNVERIFIED` / `FAILED` / `NOT_RUN`。
  `VERIFIED_OFFLINE` 仅表示离线测试或静态证据成立，**不表示真实物理等价性**。

---

## 1. 当前工程有哪些活动执行链？

### 1.1 研究物理执行链（当前唯一推荐）

```text
research_entry.py（本轮新增，默认只解析配置）
  → research_config.resolve_research_config()
      → config/device_profile.json
          simplified_research_v1 + variant wire_tip_b_v1
          simplified_sphere_line_v1
      → eve_bench/device_profile.py（validate_pairing / resolve_devices）
  → candidate_env/scene.build_scene(device_variant=..., safety_cls=VesselSafetyV4)
      → eve_bench.brain_assets.scene_paths(verify=True)   181848 面碰撞网格
      → SofaBeamAdapter v3.3（Sphere+Line，逐点半径）
      → VesselSafetyV4（discrete sphere + continuous capsule + budget）
  → InstrumentKinematics（BeamInterpolation 真实材料尖端/切向）
```

长程任务执行链（历史成功入口，本轮未改物理）：

```text
runner_mp.py / runner_v5.py
  → scene.build_scene（历史 monkey patch：apply_tip("B") + VesselSafetyV2=V4）
  → controller_mp.MPController / controller_v4.LongRangeController
  → branch_entry.JunctionEntryMonitor
  → 物理动作（导丝/导管基端进给速度 + 滚转角速度）
  → 安全层逐子步认证 → 到达评价（几何 + 安全 + 拓扑）
```

恢复控制链：

```text
TALControllerV3.2 / V3.3
  → V3Controller（历史 J2 恢复，默认关闭）
  → PracticalController（PRAC 分叉准备）
  → MPController → LongRangeController
  → branch_state_v3.JunctionStateEvaluatorV3（六状态 fail-safe）
```

### 1.2 训练执行链（未迁移，默认禁止启动）

```text
launch_rl_train.sh（本轮改为默认拒绝启动）
  → MechanicalThrombectomy_train.py
  → BenchEnv（util/env.py）
  → MechanicalThrombectomy（cerebrovascular.py，Point/Line 旧 Adapter）
  → SimulationMP（worker 超时/崩溃 → simulation_error）
  → TrackingOnly + pathfollowing（投影/奖励/评估）
  → SAC（stEVE_rl）
```

关键结论：**训练链与研究链不是同一个物理后端**。训练链仍是旧 Point/Line
Adapter；研究链是 v3.3 半径感知 Adapter + V4 安全层。两者尚未做真实物理等价性
验证，因此本轮没有把训练入口"改标签"放行。

---

## 2. 哪些历史代码仍然被当前研究调用？

| 历史位置 | 当前角色 | 证据 |
|---|---|---|
| `diagnostics/long_range_dual_nav_v3/controller_v4.py` | 活动基础控制器（被 `controller_mp`、`controller_practical` 继承） | `runner_mp.py:52`、`controller_mp.py:22` |
| `diagnostics/practical_long_range_navigation_v1/controller_practical.py` | 活动 PRAC 基类 | `controller_v3.py:99` |
| `diagnostics/brain_first_bifurcation_navigation/candidate_env/*` | 活动研究物理后端 | `runner_mp.py:39-57` |
| `diagnostics/long_range_dual_nav_v5/runner_v5.py` | branch_131 历史 as-run 复现 | 与 `runner_mp.py` 71.6% 行相似 |
| `repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py` | 只允许历史训练/回归 | `cerebrovascular.py:291` |

不能因为文件位于 `diagnostics/*_vN/` 就认定其废弃：`controller_v4.py` 与
`controller_practical.py` 虽在历史目录，仍被活动控制器继承。

---

## 3. 哪些冗余代码已经实际清理？

本轮**没有删除任何文件**。原因：

1. 4445 个跟踪文件中，297 组精确重复（739 个文件）绝大多数是
   `code_snapshot/`、`asrun_*/`、历史 run 产物与 `data/ica_paths` 的
   smoothed 副本；这些是科研复现证据，按纪律必须原位置只读保留。
2. 活动链中的重复（TAL v3.2/v3.3 95.2% 行相似、`runner_mp`/`runner_v5`
   71.6%）一旦合并会改变历史动作序列，本轮无法用离线测试证明等价，按纪律
   暂缓合并，明确使用边界。
3. 真正可安全删除的只有 `__pycache__` 等可再生产物，已被 `.gitignore`
   排除，不在版本库内。

因此本轮清理的是**活动链中的歧义与入口风险**（训练入口闸门、配置显式化、
Adapter/安全层隔离），不是文件数量。

---

## 4. 哪些文件不能删除，为什么？

- `diagnostics/*/runs/**`、`actions.csv`、`run_nav.json`、`safety_trace.csv`、
  `progress.npz`：历史物理证据与失败证据。
- `data/ica_paths/**`：原始规划路径与 manifest，删掉将无法复算评价。
- `data/brain/**`：181849684 B 原始 STL、体素与中心线；资产 manifest 以
  SHA256 固定，不可重建等价物。
- `code_snapshot/**`、`asrun_*/**`：as-run 源码快照，是版本漂移审计的唯一证据。
- `repositories/stEVE/**`：上游依赖；旧 Adapter 是历史训练/回归的唯一实现。
- `diagnostics/brain_first_bifurcation_navigation/candidate_env/*`：活动研究后端。

---

## 5. 本轮新发现的确定性缺陷

1. **TAL 单段回撤预算未裁剪**（v3.2/v3.3）：只按总预算 `exit_material_max_mm`
   裁剪，没有同时约束 `exit_seg_material_mm`。A4 归档记录（`A_shallow_exit_b137_v32`）
   逐动作 `d_xtip_w` 显示每段 9×0.33 = **2.97 mm**，超过标称 2.5 mm。
   本轮改为 `min(总剩余, 单段剩余)` 并在单段耗尽时不再多发回撤动作。
2. **控制权计数重复**：`TALControllerV32/V33.step()` 在 `_prac_step()` 已统计
   之后又统计一次。新增 `T17b` 用真实 `ctrl.step()` 入口验证：12 动作 / 12 计数。
3. **v3.3 `err_pause=1e9` 永久污染**：`prac` 缺失、守卫关闭或异常时不会恢复；
   本轮改为调用期局部覆盖 + `finally` 恢复初始阈值，并新增 `T33-F2`。
4. **`V3Controller.__init__(j2=...)` 是死参数**：函数体从未读取。本轮显式合并
   到 `jx["J2"]`，冲突值直接报错。
5. **双器械投影缓存键缺少方向**：纯基端滚转可在尖端位置几乎不变时改变首段
   方向，导致 alignment/offset 特征停留在上一步。本轮缓存键加入 directions。
6. **训练 env 的"假迁移"风险**：把 `physics_profile` 改成 sphere_line 不会
   换掉旧 Point/Line Adapter。本轮在 `MechanicalThrombectomy.__init__` 中
   fail-fast。
7. **训练启动器默认指旧物理环境**：`launch_rl_train.sh` 默认
   `mirage_marathon_v1 + production_point_line_v1`。本轮改为默认拒绝启动。
8. **MP 基础设施故障后仍在无效物理状态上计算观测/奖励**：`Env.step()` 原顺序
   先算 observation/reward 再判 truncation；`SimulationMP` 失效后属性为 None，
   会在无效状态上计算或崩溃。本轮新增 `SimulationInvalidError`，episode 保留
   有效前缀、丢弃故障后缀。
9. **运行清单 porcelain 解析缺陷**（本轮新增模块内发现）：对 `git status
   --porcelain` 整体 `strip()` 会吃掉第一行状态码前导空格，`" M a.py"` 被解析成
   `".py"`。已修复并由 `T24` 覆盖。

历史数据侧的确定性事实（非代码缺陷）：

- `data/ica_paths/brain/manifest.json` 是旧 list 格式（44 条：29 ok / 14 fail /
  1 skip；全部 `out` 为绝对路径、无 units/path_kind/sha256），当前
  `ReferencePathSet` 会直接拒绝加载。29 条 ok 路径文件存在且不是
  `(0.1,0.1,0.1)` 占位值——此前"全是假数据"的结论对本仓库当前文件已不成立，
  应更正为"格式不可用 + 无来源/单位元数据"。
- `brain_ca_dfr` 26/26 的 SHA 与 manifest 一致；p95 曲率最大 1.3318 /mm，
  但 **16/26 的 `kappa_max` > 1.5 /mm**（约束字段是 p95，不是 max）。
- `brain_stitched` / `brain_wire_only_*` 共 65 条 `smoothed_duplicate_is_identity=true`：
  `_smoothed.npy` 与原路径逐字节相同，并未实施平滑。
- A4 单段回撤实际 2.97 mm（`actions.csv` 第 197–205 步每步 −0.33，
  段前 83.8408 → 段末 80.8708），两段相同。
- A2/A3 的"4.29 vs 3.96"：现有归档 `V2_TAL3` / `V2_WRONG2` 的动作逐条累加
  实际为 **3.96 mm**（12 步 × 0.33），与报告部分位置一致；在本仓库现有产物中
  **找不到支持 4.29 mm 的 A2/A3 记录**。4.29 可能是其他产物/其他口径
  （例如把触发前的一步计入），在缺少对应归档前不应作为已证实事实。此前的
  "4.29 而非 3.96"结论应降级为待核实，而不是直接采信。

---

## 6. 哪些已知缺陷已实际修复？

| 编号 | 缺陷 | 状态 | 证据 |
|---|---|---|---|
| B01 | TAL 单段回撤预算超限 | 已修复 | T12/T13/T14；T32-F1c/F1d |
| B02 | 控制权重复计数 | 已修复 | T17/T17b |
| B03 | v3.3 err_pause 永久污染 | 已修复 | T33-F/T33-F2 |
| B04 | `j2` 死参数 | 已修复 | 代码 + 既有 T1/T2 回归 |
| B05 | 投影缓存不随方向更新 | 已修复 | T06 |
| B06 | 训练 env 假迁移 | 已修复（守卫） | T01b |
| B07 | 训练启动器误启动旧物理 | 已修复（默认拒绝） | `bash -n` + 代码审查 |
| B08 | 无效物理状态继续算观测 | 已修复 | T25/T25b |
| B09 | run manifest porcelain 解析 | 已修复 | T24 |

---

## 7. 哪些缺陷仍然存在？

1. **真实物理等价性未验证**：研究后端（显式配置）与历史 monkey-patch 执行链
   只做了配置等价（`T04`），没有真实 SOFA 逐位对照。`UNVERIFIED`。
2. **训练后端未迁移**：`MechanicalThrombectomy` 仍是旧 Point/Line Adapter；
   BenchEnv/观测/奖励与研究方向尚未在同一后端上统一。`UNVERIFIED`。
3. **TAL v3.2/v3.3 代码重复 95.2%**：未合并（合并会改变历史动作序列）。
4. **`data/ica_paths/brain` 不可用**：旧格式 + 14 个缺失文件；未修复（不擅自
   重建历史规划产物）。
5. **安全层 V4 的采样预算上限**：历史 `capsule_sample_budget_exceeded` 只做了
   按段数放大的推导与离线确认，未做真实长构型复验。`PARTIALLY_VERIFIED`。
6. **A4/A2/A3 历史评价口径**：已用原始记录复算数量，但没有重跑真实物理。
   `VERIFIED_HISTORICAL`（仅数据一致性）。
7. **`guide_lateral_min_mm=0.55`**：仍是诊断特征，未升级为通用引导判据；
   本轮未改。
8. **训练观测的方向退化**：单点 tracking 时用路径切向充当中性朝向
   （alignment=1），会让未伸出器械"看起来方向正确"；修改会改变训练观测
   分布，留待训练迁移时处理。`PARTIALLY_VERIFIED`。
9. **安全锁存未接入训练截断**：训练 env 只有 MP 故障截断，没有血管安全层；
   新后端接入时需新增独立 SafetyLatch truncation。`NOT_RUN`。

---

## 8. 当前唯一推荐的物理后端是什么？

- Adapter：`candidate_env/sofabeamadapter_v33.py`
- 安全层：`candidate_env/vessel_safety_v4.py`（V2→V3→V4 继承）
- 几何/资产：`data/brain/asset_manifest.json` →
  `repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj`
  （181848 面，SHA256 `14de5d49…85b7`）
- 器械观测：`instrument_kinematics.py` 的真实材料坐标 + BeamInterpolation
- 配置入口：`research_config.py` + `config/device_profile.json`
  （`simplified_research_v1` + `wire_tip_b_v1` + `simplified_sphere_line_v1`）

历史入口（`runner_mp`/`runner_v5` 的 monkey patch）只用于复现，不再作为新研究
默认路径。

---

## 9. 当前器械与物理配置是否已经能够显式解析？

**是（研究后端）**。`resolve_research_config()` 在建场景之前给出：

- device profile / variant / status / note；
- physics：collision model、contact 0.02、alarm 0.5、dt 0.003、friction 0.1、
  LCP build=False / maxIt=3000；
- safety：class `VesselSafetyV4`、tol 0.02（实体容差 −0.02 mm）、step 0.04；
- action：请求 1/7.5 s、`n_substeps=44`、实际 0.132 s、取整语义；
- devices：B 型导丝 R1.0/72°、导管 R2.0/72°、外径 0.203/0.50 mm；
- 源码 SHA256、config_hash；SOFA 版本/BeamAdapter 与诊断插件路径及 SHA256；
  可选资产 SHA256（`--verify-assets`）。

结论等级：`VERIFIED_OFFLINE`（配置值）+ `UNVERIFIED`（真实物理等价）。

历史入口仍保留运行时覆盖；`T05` 确认新入口没有 monkey patch，历史 runner
保持原样、只读隔离。

---

## 10. 当前基础导航控制器候选是什么？

- **唯一推荐基础控制器**：`MPController`（`controller_mp.py`，继承
  `LongRangeController`），配合 `branch_entry.JunctionEntryMonitor`。
  branch_131 / branch_75 / branch_137 的历史成功都建立在这条基础上。
- **历史参考实现**：`LongRangeController`（v3）与 `PracticalController`（v1，
  PRAC）；不得删除，因为 `MPController`/`V3Controller` 继承它们。
- **科研恢复层**：TAL v3.2（A4 as-run）与 v3.3（候选，接近观测 + 暂停守卫），
  不属于普通推进必需逻辑。
- 尚未物理验证：TAL v3.3 的守卫/接近观测在真实运行中的收益；基础控制器在
  固定多路径上的通行率。`NOT_RUN`。

---

## 11. 正式训练环境的接入代码完成到什么程度？

- 配置解析：完成（device/physics profile、variant、显式 pairing）。
- 研究后端构造接口：完成（`scene.build_scene(..., device_variant, safety_cls)`）。
- 训练入口迁移：**未完成**。`MechanicalThrombectomy` 仍是旧 Adapter，已加
  fail-fast 守卫；`launch_rl_train.sh` 默认拒绝启动。
- 新研究入口：完成"配置解析 + 可选建场景"骨架（`research_entry.py`），
  默认不启动 SOFA；真实训练接入、观测/奖励/动作契约对齐仍未完成。
- 结论等级：`PARTIALLY_VERIFIED`（接口）/ `NOT_RUN`（真实训练）。

---

## 12. 观测、奖励、动作和安全语义是否一致？

- 动作：研究 runner 使用 `(v_w, ω_w)`, `(v_c, 0)`；`SofaBeamAdapter.step`
  在 44 个子步内按 `dt=0.003` 积分；`int(duration/dt)` 取整语义保持历史行为。
  请求 0.1333 s vs 实际 0.132 s 的差异已显式记录，未改取整。
- 观测：研究链用 `instrument_tips()`（真实尖端/切向）；训练链用
  `TrackingOnly.device_trackings3d` + `ReferencePathFinder` 投影。两条链**尚未统一**。
- 奖励：训练链 `PathProgress/PathDeviation` 等基于同一投影缓存；`T06` 修复了
  方向不更新导致的观测/奖励滞后。
- 安全：研究链 `safety_ok` 进入分支评价与到达判据；训练链用 SimError 截断。
  `T10/T11` 证明安全失败优先于目标成功（研究链评价函数）。
- 无效 transition：`T25` 证明 MP 失效后不再计算观测/奖励；有效前缀保留。
- 结论：研究链内部一致（`VERIFIED_OFFLINE`）；研究链与训练链之间**不一致**
  （`UNVERIFIED`，本轮明确保留为下一阶段工作）。

---

## 13. 哪些结论已经通过离线测试？

- 旧 Point/Line 不可用于新研究（T01/T01b）
- 非法器械/物理配对拒绝（T02/T02b）
- B 型导丝显式解析、历史 profile 不被污染（T03/T04）
- 新入口无 monkey patch、历史 runner 隔离（T05）
- 方向变化时投影缓存更新、reset 清缓存（T06/T07）
- 缺失/未知/安全失败不伪造分支归属（T08/T20）
- MP 超时后不访问失效队列、属性置 None（T09）
- 到达判据拒绝无效状态/安全失败/拓扑不足（T10/T11）
- 单段/累计回撤预算与"不再多发动作"（T12/T13/T14；T32-F1c/F1d）
- 请求动作与实际材料位移分离（T16）
- 控制权不重复（T17/T17b）
- 路径单位转换与非法单位拒绝（T22）
- D2_goal 历史成功可离线复算（T23）
- run manifest 记录真实 HEAD/脏状态/源码哈希（T24）
- 无效 transition 语义（T25/T25b）

既有套件：`test_v31_exit_adjust` 7/7、`test_v32_accounting` 8/8、
`test_v33_guide` 8/8、`test_v3_regression` 23/23。

---

## 14. 哪些结论仍需要真实物理验证？

1. 显式研究配置与历史 monkey-patch 执行链的**真实物理逐位等价**（同 seed、
   同动作前缀）。
2. 训练后端迁移后的观测/奖励/终止语义等价。
3. TAL 单段预算修复对历史 A4 动作序列与退出结果的影响。
4. 安全层 V4 在长构型/高接触段的采样预算是否足够。
5. 基础控制器在固定多路径上的通行率与失败类型。
6. 历史 branch_131/75/137 基线的复现一致性。
7. 训练步数预算（≥258）对 SAC 收敛的影响。

---

## 15. 本轮是否影响历史成功路径的复现能力？

- **历史产物**：未修改。7 个关键历史文件（含 6 个 `run_nav.json` 与 D2_goal
  `task_used.json`）的 SHA256 与工作区状态均未变
  （`FROZEN_BASELINE_CHECK.json`，`modified_by_this_round=false`）。

  三条历史成功记录（本轮从原始 `run_nav.json` 复核）：

  | 基线 | 记录路径 | 到达 | 步数 | 最大弧长 | 终点距离 |
  |---|---|---|---|---|---|
  | branch_131 | `long_range_dual_nav_v5/run_goal/run_nav.json` | True | 259 | 97.840 mm | 1.997 mm |
  | branch_75 | `multi_path.../runs/C_branch_75/run_nav.json` | True | 361 | 99.655 mm | 1.840 mm |
  | branch_137 | `practical.../runs/D2_goal/run_nav.json` | True | 405 | 117.223 mm | 1.974 mm |

  注意：`multi_path.../runs/regression_branch131/run_nav.json` 是**回归运行**
  （31 步、arc 19.9、未到达），不是 branch_131 成功记录；不得混用。
- **历史 as-run 源码**：`code_snapshot/`、`asrun_*/` 未改。
- **历史 runner**：`runner_mp.py` / `runner_v5.py` 未改，仍可复现其 monkey patch
  行为。
- **行为变化**：TAL v3.2/v3.3 在触发单段/累计回撤预算上限时会裁剪动作，
  与历史 A4 的 2.97 mm/段不同；这是本轮明确要求的缺陷修复，不是等价重构，
  需下一阶段真实物理复验。控制权计数与 err_pause 恢复只影响统计/对象状态，
  不改变动作。
- 结论：历史**证据**完整保留；历史**动作序列**在预算触发点会有可解释差异。
  `PARTIALLY_VERIFIED`。

---

## 16. 下一轮最小物理验证方案是什么？

见 `NEXT_PHYSICAL_VALIDATION_PLAN.md`。顺序为：入口冒烟 → 短期配置等价 →
安全锁存/MP 异常 → 三条历史基线 → 固定多路径筛查 → 最小控制修正 →
短程 SAC 试点 → 多分叉长程。本轮不执行。

---

## 17. 验收条件对照

| 条件 | 状态 | 说明 |
|---|---|---|
| 完整仓库文件清点 | 完成 | 4445 tracked / 681 py / 74 sh |
| 活动/历史源码分类 | 完成 | `REPOSITORY_INVENTORY.json` / `SOURCE_COVERAGE.csv` |
| 主要调用链明确 | 完成 | `DEPENDENCY_MAP.md` |
| 已确认缺陷实际修复或记录阻塞 | 完成 | `BUG_FIX_REGISTER.md` |
| 配置来源统一、可显式解析 | 完成（研究链） | `CONFIGURATION_AUDIT.md` |
| 新旧物理模型隔离 | 完成（代码级） | T05 / fail-fast 守卫 |
| 关键活动模块离线回归 | 完成 | 94 PASS / 0 FAIL / 3 NOT_RUN（含 28 项本轮新增） |
| 历史原始产物完整 | 完成 | 7 个关键文件未改 |
| 冻结物理条件不变 | 完成 | 20/20 字段通过 |
| 修改可追溯可恢复 | 完成 | `CHANGELOG.md` / `GIT_STATE.md` |
| 未启动长程物理/RL 训练 | 完成 | 无相关进程 |
| 下一阶段最小验收计划 | 完成 | `NEXT_PHYSICAL_VALIDATION_PLAN.md` |

未满足项：真实物理等价性、训练后端迁移、TAL 合并——均已如实标为
`UNVERIFIED` / `NOT_RUN`，未描述为已完成。
