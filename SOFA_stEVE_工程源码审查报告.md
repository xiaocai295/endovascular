# SOFA/stEVE 脑血管双器械自主导航工程 —— 源码审查技术报告

> 审查范围：`/data1/wangtao/lerobot_training/endovascular`（SOFA/stEVE 双器械 RL 导航）与
> `/data1/wangtao/lerobot_training/vascular_navigation`（CA-DFR 静态路径规划）及两者接口。
> 审查方式：只读源码、配置、日志、CSV、checkpoint 目录与交接文档核对。未修改任何文件，未启动训练。
> 审查日期：2026-11-11。所有结论均附代码证据（附录 A 给出文件/类/行号索引与证据等级）。

---

## 1. 工程总体架构及真实实现状态

### 1.1 仓库组成

```
/data1/wangtao/lerobot_training/
├── endovascular/                     ← 第二部分：SOFA/stEVE 双器械 RL 导航（本文主角）
│   ├── repositories/stEVE/           ← eve 框架（环境/观测/奖励/终止/仿真绑定，本地已改）
│   ├── repositories/stEVE_bench/     ← eve_bench：场景定义（cerebrovascular.py 为本项目新建）
│   ├── repositories/stEVE_rl/        ← eve_rl：SAC 算法库（官方，仅少量改动）
│   ├── repositories/stEVE_training/  ← 训练入口 MechanicalThrombectomy_train.py（本项目改写）
│   ├── sofa/SOFA_v23.06.00_Linux/    ← SOFA 二进制发行包 + BeamAdapter 插件（只读依赖）
│   ├── data/ica_paths/brain/         ← CA-DFR/LTTO 批量规划产物（44 条：29 ok/14 fail/1 skip）
│   ├── data/ica_paths/brain_stitched/← 当前训练实际使用的 44 条中心线拼接路径
│   ├── results/mt_cerebral/          ← 全部脑血管 RL 训练 run（CSV+checkpoint+日志）
│   ├── results/eve_paper/            ← stEVE 官方 DualDeviceNav 场景复现 run
│   └── *.md                          ← 穿壁/器械/超时/论文大纲等交接文档
└── vascular_navigation/              ← 第一部分：CA-DFR/LTTO 静态路径规划
    ├── src/vascular_navigation/core/ ← infer_path.py / ltto_optimizer.py / profile_map_optimizer.py 等
    ├── models/ca_dfr_stage1/         ← PPO 预设选择模型（单场景 smoke 级）
    └── data/{raw,processed}/brain/   ← brain_vascular.stl + 体素/ESDF/中心线图
```

### 1.2 软件栈与版本（实证）

| 组件 | 版本/来源 | 证据 |
|---|---|---|
| SOFA | v23.06.00（Linux 二进制发行包） | `endovascular/sofa/SOFA_v23.06.00_Linux/`，`activate.sh` 校验 `bin/runSofa` |
| BeamAdapter | SOFA 插件（随包分发） | `activate.sh` 校验 `plugins/BeamAdapter/lib/libBeamAdapter.so` |
| SofaPython3 | 随 SOFA 包分发，ABI 绑定 **CPython 3.8** | `requirements.txt`："Python itself must be 3.8.x because the bundled SofaPython3 ABI is CPython 3.8" |
| stEVE / eve | 上游开源仓库本地副本 + 多处本地修改 | `repositories/stEVE/eve/`，git status 显示 6 个文件 modified |
| stEVE_rl（SAC） | 上游 eve_rl，基本未改（仅 singelagentprocess.py 加调试钩子） | `repositories/stEVE_rl/eve_rl/` |
| torch | 2.1.2（cu121/cu118 或 cpu） | `requirements.txt` |
| gymnasium | 0.29.1 | `requirements.txt` |
| Python | 3.8 | `requirements.txt`、pyc 文件 cp38 标记 |

### 1.3 启动入口与调用链（端到端）

```
launch_rl_train.sh（setsid 后台、Xvfb :99、CUDA_VISIBLE_DEVICES）
  └─ MechanicalThrombectomy_train.py（mp.set_start_method("spawn")）
       ├─ MechanicalThrombectomy(cerebrovascular.py)          ← 场景：网格/中心线/器械/物理/目标
       │    ├─ FromMesh(血管网格 + 157 分支中心线)
       │    ├─ JShaped×2（Mirage 导丝 + Marathon 导管）
       │    ├─ SofaBeamAdapter(dt=0.003, LMD 0.15/0.5, LCP 1e-4/3000, build_lcp=False)
       │    ├─ TrackingOnly(7.5Hz, image_rot_zx=[20,5])
       │    └─ ReferencePathSet(manifest, train/val split, lookahead 5mm)
       ├─ BenchEnv(util/env.py)  ← 观测栈 / 奖励栈 / 终止与截断 / SimulationMP(step_timeout=120s)
       └─ BenchAgentSynchron(util/agent.py) ← SAC(双Q+自动熵) + LSTM embedder + MLP[900×4]
            └─ Runner(heatup 5e4 → explore+eval 循环 → checkpoint/eval CSV)
```

一个 RL step 的物理-控制闭环（`sofabeamadapter.py:87-131`）：

```
RL 动作 (2×2: [v,ω]×2) → 持续 1/7.5s=0.1333s
   → 44 个 SOFA 子步（dt=0.003）：
         xtip[i] += v_i·dt；rotationInstrument[i] += ω_i·dt
         → Sofa.Simulation.animate(root, dt)
             （EulerImplicit 梁积分 → 碰撞检测 LMD → LCP 约束校正）
   → 读回 dof_positions → vessel_cs→tracking3d→tracking2d → 观测/奖励/终止
```

### 1.4 与上游 stEVE 的差异（git diff 实证）

| 文件 | 改动性质 |
|---|---|
| `eve/intervention/simulation/sofabeamadapter.py` | 物理参数可配置化（LMD/LCP/dt/adaptive_dt）、自适应 dt 逻辑、ContactListener、step_observer |
| `eve/intervention/simulation/simulationmp.py` | `_close_sofa_process` 判空保护、`_get_result` 超时调试钩子（含遗留 http 上报代码，无害但应清理） |
| `eve/reward/tiptotargetdistdelta.py` | 增加 50mm 几何有效性检查，异常置 0 并触发 SimError |
| `stEVE_training/training_scripts/util/env.py` | 全新 BenchEnv：path 观测组、VIST 式奖励栈、direction_constraint、reward_mode |
| `stEVE_bench/eve_bench/cerebrovascular.py` | **本项目新建**：脑血管双器械场景 |
| `stEVE_bench/eve_bench/pathfinder.py` | **本项目新建**：外部参考路径导入（L1 层） |
| `stEVE_bench/eve_bench/pathfollowing.py` | **本项目新建**：路径跟随观测与奖励（L2 层） |
| `stEVE_training/training_scripts/MechanicalThrombectomy_train.py` | **本项目改写**：manifest/split/lookahead/reward-mode/refill 等参数 |

---

## 2. SOFA/stEVE 物理仿真流程与关键代码

### 2.1 场景图（`sofabeamadapter.py:_basic_setup` + `_add_vessel_tree` + `_add_devices`）

```
root（gravity=[0,0,0]，dt=0.003）
├─ FreeMotionAnimationLoop
├─ DefaultPipeline(depth=6) → BruteForceBroadPhase → BVHNarrowPhase
├─ LocalMinDistance(contactDistance=0.15, alarmDistance=0.5, angleCone=0.02)
├─ DefaultContactManager(response=FrictionContactConstraint)
├─ LCPConstraintSolver(mu=0.1, tolerance=1e-4, maxIt=3000, build_lcp=False)
├─ vesselTree（静态刚体血管）
│    MeshObjLoader(cerebral_collision.obj) → MeshTopology → MechanicalObject
│    TriangleCollisionModel + LineCollisionModel + PointCollisionModel（moving=False）
├─ topolines_<device> ×2
│    WireRestShape(程序化：straightLength/length/spireDiameter/radius/
│                  youngModulus/keyPoints/densityOfBeams/numEdgesCollis…)
├─ InstrumentCombined（双器械共用一个梁网格）
│    EulerImplicitSolver(rayleighStiffness=0.2, rayleighMass=0.1)
│    BTDLinearSolver
│    RegularGridTopology(nx = Σ两器械梁数 + 1)      ← 同轴耦合的关键：单条曲线
│    MechanicalObject(DOFs, Rigid3d)
│    WireBeamInterpolation ×2 + AdaptiveBeamForceFieldAndMass ×2
│    InterventionalRadiologyController(instruments="Interpol_w Interpol_c",
│        xtip=[l_w,l_c], rotationInstrument=[θ_w,θ_c], controlledInstrument=0)
│    LinearSolverConstraintCorrection(wire_optimization=true)
│    FixedConstraint(indices=0)；RestShapeSpringsForceField(stiffness=1e8)
│    CollisionModel: EdgeSetTopology + MultiAdaptiveBeamMapping(useCurvAbs=True)
│                    + LineCollisionModel/PointCollisionModel(proximity=0, group=1)
│    ContactListener×2（血管三角形 ↔ 器械点/线）
```

### 2.2 关键数值配置（当前训练基线，经穿壁验证）

| 项 | 值 | 证据 |
|---|---|---|
| 仿真 dt | 0.003 s（固定，adaptive_dt=False） | `cerebrovascular.py:165-172`；`smoke_pathset.py:49-57` 断言 |
| RL 动作时长 | 1/7.5 Hz = 0.1333 s → **每动作 44 子步** | `monoplanestatic.py:81`；`sofabeamadapter.py:88` |
| 碰撞检测 | LMD contact 0.15 / alarm 0.5 / angleCone 0.02 | `sofabeamadapter.py:244-250` |
| 接触响应 | FrictionContactConstraint，摩擦 μ=0.1 | `sofabeamadapter.py:251-253`；`cerebrovascular.py:166` |
| 约束求解 | LCPConstraintSolver tol=1e-4、maxIt=3000、**build_lcp=False** | `sofabeamadapter.py:254-261` |
| 时间积分 | EulerImplicit + Rayleigh 阻尼(0.2/0.1) + BTD 直接法 | `sofabeamadapter.py:328-332` |
| 步超时 | 单步 120s（超时杀 SOFA 进程重启 → SimError） | `util/env.py:126`；`simulationmp.py:96-99,212-222` |
| worker 收尾超时 | 300s（冒烟）/2400s（正式） | `launch_rl_train.sh:46`、CSV 参数列 |
| 进程模型 | 每 RL worker 一个独立 SOFA 子进程（SimulationMP） | `simulationmp.py:191-210` |

### 2.3 血管模型来源与网格体系（重要区分）

- **数据来源**：`vascular_navigation/data/raw/brain/brain_vascular.stl`（181 万顶点，mm，脑血管表面三角网格）。仓库内**没有记录该 STL 的出处**（无数据集名/病人来源/获取方式文档），raw/README.md 仅列文件名。故无法从仓库确认它属于"真实患者影像重建、公共数据集还是人工生成"——**来源未记录**是论文写作前必须补齐的事实性缺口。
- **网格分工（碰撞 ≠ 可视化）**：
  - 碰撞网格 `cerebral_collision.obj`：**90,926 顶点 / 181,848 面**，由原 STL 0.95 减面（`convert_brain_scene.py:43`）；
  - 可视化网格 `cerebral_visual.obj`：18,186 顶点 / 36,368 面（0.99 减面，仅渲染）；
  - 论文大纲 §2.3 记录了顶点数权衡史：1.8 万穿壁 → 9 万可用 → 18 万仿真卡死。
- 穿壁文档中所谓"原血管网格"= 上述 90k 网格；历史临时 10k 粗网格（/tmp，4,548 点）已被淘汰。
- **中心线**：`centerline_graph.json`（5983 点 / 157 分支 / 每点半径，米）→ `branches.json`（mm）。中心线与网格同一世界坐标系，无旋转缩放（`cerebrovascular.py:14-17`，FromMesh rotation=[0,0,0]、scale=[1,1,1]）。
- **单位**：SOFA 侧全 mm；BeamAdapter 材料单位 mm-kg-s（杨氏模量数值 = MPa×1000）。

---

## 3. 导丝、导管的建模及控制接口

### 3.1 器械定义（`cerebrovascular.py:119-159`）

| 参数 | 导丝 Mirage 0.008″ | 导管 Marathon 1.5F |
|---|---|---|
| 远端外径 | 0.203 mm | 0.50 mm |
| 近端外径 | 0.305 mm | 0.90 mm |
| 内径 | 0（实心） | 远端 0.330 / 近端 0.381 mm |
| 等效杨氏模量（远端/近端） | 423.6 / 83.7 MPa（代码值 423600 / 83700） | 79.4 / 79.4 MPa（79400） |
| 质量密度 | 6.45e-6 kg/mm³（镍钛） | 2.0e-6 kg/mm³（聚合物复合） |
| 泊松比 | 0.49（JShaped 默认） | 0.49 |
| 模型长度 | 300 mm（为提速从 900 缩短） | 300 mm |
| 速度上限 | 40 mm/s、3.14 rad/s（180°/s） | 同左 |
| 碰撞边密度 | tip 2/mm、straight 2.0/mm（防细血管中段穿壁） | 同左 |
| 梁密度 straight | 0.6/mm | 0.6/mm |

三点重要澄清（均出自 `器械选型与根因修复_handoff.md`，与代码一致）：

1. **模量是"等效结构标定值"而非实测材料常数**：由 Robertshaw 2025（Synchro 14=43 MPa、Echelon 10=47 MPa）按弯曲刚度 E·d⁴ 守恒换算到新口径，论文中不可宣称"实测参数"。
2. **导管内径未进入力学模型**：`sofabeamadapter.py:294-315` 的 WireRestShape 调用未传内半径参数，当前力学截面为**实心梁近似**。
3. **J 形头为 stEVE 主动脉弓默认值**：`jshaped.py:37-38` tip_radius=12.1 mm、tip_angle=0.4π（弧长约 15.2 mm、螺旋直径 24.2 mm），`cerebrovascular.py` 未覆盖这两个参数。该 J 形头几何是为主动脉弓场景设计的，**对脑血管尺度是否合理未经验证**，是物理建模层的一个悬而未决项。

### 3.2 控制接口（动作 → 物理执行）

- RL 输出 4 维（2 器械 × [平移速度, 旋转速度]），归一化到 [-1,1] 后在环境内映射到 ±(40 mm/s, 3.14 rad/s)（`monoplanestatic.py:59-77`，`single.py:113-116`）。
- 安全限幅（`monoplanestatic.py:79-93`）：插入长度为 0 时禁止回撤；达到最大长度禁止推进；`stop_device_at_tree_end=True` 时，tip 位于开放支末端后禁止任何器械超过当前最长插入器械。
- 子步级防交叉：若一步后最长插入器械发生切换，将速度更快一方的平移清零（`sofabeamadapter.py:91-100`）。
- 速度指令语义：动作是**速度指令并保持 0.1333 s**（7.5 Hz 决策频率），不是位移/增量控制；每动作内 44 个 SOFA 子步为纯物理积分，无动作平滑、无限幅之外的安全停止机制（方向约束 direction_constraint 为可选开关，默认关闭）。

### 3.3 双器械同轴耦合的实现本质

代码上双器械**共用同一根梁网格**（`sofabeamadapter.py:334-351` RegularGridTopology nx=Σ梁数+1，两个 WireBeamInterpolation 映射到同一 DOF 曲线）。即：

- 导丝与导管**在几何上永远同轴**——导管只能沿导丝中心线滑移，无法相对导丝横向偏移或走不同分支；
- 两器械的区别体现在：各自 tip 弧长（xtip）、各自半径/刚度/密度（重叠段刚度叠加）；
- 器械间**没有显式的导丝-导管内壁接触约束**，"同轴"是 BeamAdapter 多器械共梁模型的构造属性，不是本项目提出的协同控制方法。

---

## 4. 强化学习状态、动作、奖励与训练机制

### 4.1 算法（实证）

**SAC（stEVE_rl 官方实现，未做算法级修改）**：双 Q 网络取 min、自动熵温（target entropy = -n_actions = -4）、tanh 高斯策略、γ=0.99、τ=0.005、lr=2.199e-4 线性衰减至 15%（15M 步）、batch=32、replay buffer=5e4、每探索步 0.5 次更新、探索动作附加 N(0,0.25) 噪声。网络：**共享 1 层 500 单元 LSTM embedder** + 各 [900,900,900,900] MLP（q1/q2/policy 共享同一 LSTM 实例）。证据：`MechanicalThrombectomy_train.py:24-29,72-95`、`util/agent.py:152-217`、`eve_rl/algo/sac.py:111-216`。

**热启动**：heatup 5e4 步，动作在 `[[-10,-1],[-11,-1]] ~ [[40,3.14],[40,3.14]]` 均匀采样（正向偏置探索，`MechanicalThrombectomy_train.py:306-308`、`single.py:214-231`）。**无专家示范、无模仿学习、无课程学习**。

### 4.2 观测空间（31 维，全部来自仿真状态，无图像）

| 组 | 维度 | 内容 | 归一化 |
|---|---|---|---|
| tracking | 12 | 器械组合折线（tip 在前）在 2D 透视平面上按 2mm 间隔采 3 点（≈tip+2mm+4mm）×2 帧历史 | 每 episode 按中心线 2D 包围盒归一化到 [-1,1] |
| target | 2 | 参考路径终点在 2D 透视平面坐标 | 同上 |
| last_action | 4 | 上一动作 | 恒等（空间即 [-1,1]⁴） |
| path（仅参考路径模式） | 13 | [r_near, κ_near, r_future, κ_future, align_w, dev_w, n_w, b_w, align_c, dev_c, n_c, b_c, separation]：最近点/前看 5mm 处血管半径与路径曲率；两器械 tip 的切向对齐度、到路径偏差、法向/副法向偏移；两 tip 间距 | 按固定 Box 线性映射到 [-1,1] |

证据：`util/env.py:30-50,59-67`、`eve/observation/tracking2d.py:36-57`、`eve/observation/wrapper/memory.py`、`pathfollowing.py:126-198`、`eve/util/coordtransform.py:5-66`。

要点与局限：

- **2D 坐标观测是模拟单平面透视（C 臂旋转 20°/5°后的 x-z 投影）**，与 stEVE 论文一致；path 组为 3D tracking 系，两组坐标系不同（tracking3d 是 tracking2d 的父系）。
- 观测**不含**：接触力、碰撞标志、壁面距离场、完整器械形状（仅 tip 起 4mm 三点）、血管中心线图/分支语义/下一路点（路点仅以 target 单点 + 最近点局部几何的形式隐含存在）。
- 可观测性问题：tip 3D 位置可通过 tracking3d[0] 随时读取（`trackingonly.py:78-85`），但**策略没有直接拿到 tip 3D 坐标**——它看到的是 2D 投影点和 path 组的标量偏差。在真实机器人中，2D 透视投影与器械跟踪可获得（术中配准下），path 组依赖的"参考路径上的最近点"则要求实时配准到术前规划路径——**这是临床可观测性的真实约束，论文应如实讨论**。

### 4.3 动作空间

- 4 维连续：`[v_w, ω_w, v_c, ω_c]`，归一化 [-1,1] → ±(40 mm/s, 3.14 rad/s)；同一策略**联合控制双器械**，无分层/交替/器械选择机制。
- 1 个 RL 动作 = 44 个 SOFA 物理子步（§2.2）。

### 4.4 奖励函数（path 模式，当前默认，代码级提取）

设导丝 tip 在参考路径上的局部投影弧长为 s_w，最近点索引 i，局部切向对齐度 a_w∈[-1,1]，tip 到路径偏差 d_w，该处血管半径 r_w（导管对应下标 c）：

```
R = R_goal + R_progress + R_deviation + R_separation + R_bend + R_step

R_goal      = 1.0 · 1[导丝tip距路径终点<5mm]                    (TargetReached, factor=1.0)
R_progress  = 0.017 · Δs_w · a_w                                 (PathProgress：只奖励导丝沿路径推进×对齐)
R_deviation = −0.001 · (max(0, d_w−r_w) + max(0, d_c−r_c))       (超半径才罚)
R_separation= −0.0001 · ‖tip_w−tip_c‖ · 1[间距>60mm]             (器械脱节惩罚)
R_bend      = −(0.005·E_w/L_w + 0.002·E_c/L_c)                   (单位长度弯折能 Σψ²/L)
R_step      = −0.005                                              (每步固定惩罚)
```

证据：`util/env.py:53-88`、`pathfollowing.py:201-357`、`eve/reward/targetreached.py`、`eve/reward/step.py`。权重标定说明（VIST 结构按本项目尺度平移）见 `pathfollowing.py:1-13`。

**target_delta 模式**（曾实验，现已弃用）：`R = R_goal + 0.001·(−Δ‖tip−target‖) − 0.005`，带 50mm 单步跳变几何守卫（跳变→奖励置 0 + SimError 截断，`tiptotargetdistdelta.py:40-56`）。弃用原因见 `器械选型与根因修复_handoff.md §10.3`：迂曲血管欧氏距离非单调、无导管引导、buckling 回退误触发 sim_error。

**奖励中没有的项**（明确不推断）：无接触力惩罚、无穿壁惩罚（穿壁靠物理约束与 SimError，不靠奖励）、无旋转惩罚、无中心线距离奖励（path 模式的 progress 是沿**参考路径弧长**）、无分支选择奖励。

### 4.5 训练机制与成功判据

- Episode 初始化：插入点沿主支 brain_branch_1 前段随机采样（弧长 ∈ [0, max(exit_arc)−5mm]，方向=主支切向）；目标 = 从 44 条参考路径按 train/val split 采样一条，并通过 `min_progress_arc_mm` 过滤保证**所选路径必然经过该插入点**（起终点对可达性由构造保证，`cerebrovascular.py:242-278`、`pathfinder.py:309-322`）。
- train/val：44 条路径按分支名排序 + Random(42) 洗牌，前 20% 归 val，互斥（`pathfinder.py:252-264`，`smoke_pathset.py:33-46` 断言验证）。
- 成功 = 导丝 tip 与路径终点欧氏距离 < 5 mm（`target.py:22-29`，阈值 `cerebrovascular.py:189`）。
- 截断：train = MaxSteps(200) + VesselEnd + SimError；eval（path 模式）= 仅 MaxSteps(200)（`util/env.py:94-105`）。target_delta 模式 train/eval 均为 MaxSteps+SimError（已修复"一步终止奖励漏洞"，见 project memory）。
- 评估：98 个固定 seed（`MechanicalThrombectomy_train.py:15-17`），quality = 成功 episode 占比；每次 eval 保存 checkpoint，创新高另存 best_checkpoint。
- 泛化测试：train/val 分支互斥是唯一已实现的"未见目标"测试；**未见血管模型（跨解剖实例）测试不存在**。

### 4.6 RL 承担的角色（直接回答）

RL 承担的是**双器械的连续速度控制 + 沿给定参考路径的局部导航决策**（在分叉处根据路径几何/奖励选择转向），**不是**图级路径选择——参考路径在 episode 开始时已定死，策略无法改选分支序列。这与 CA-DFR 的 PPO（选择 LTTO 权重预设的离散决策）属于**完全不同层次**的强化学习。

---

## 5. 单器械与双器械导航的实际差异

### 5.1 单器械解决/暴露的问题

单导丝开环（导管不动）在长路径上物理上就推不动：branch 37（128.4mm）只推进到路径弧长 44%、距目标最近 28.5mm；branch 23 仅 10.7% 弧长即 buckling 回退（`器械选型与根因修复_handoff.md §10.1-10.2`）。结论：**细长柔性器械远端推力传递是单器械的核心物理瓶颈**（历史上曾被"软 1000 倍"的模量单位错误放大，该错误已修复）。

### 5.2 双器械带来的新耦合与实测增益

- 导管在近端/重叠段增加刚度（共用梁网格），开环同速推进下：branch 37 导丝弧长 44%→77%，branch 123 15%→62%（同文档 §10.1）。
- 双器械+高转速（rot 3.0 rad/s，钻劲）在 branch 37 把 tip 推到距目标 **5.86mm**（仅差成功阈值 0.86mm），证明目标物理可达、瓶颈在控制（"高旋+近目标减速"）。
- 新耦合维度：动作 2→4 维；状态新增导管对齐/偏差/法向副法向偏移 + 器械间距；动力学上两器械通过共梁强耦合（§3.3）。

### 5.3 对比实验现状

- 已有：**开环**单/双器械对比（`verify_dualdev_openloop.py`，结果见上）。
- 没有：**RL 训练后**的单器械 vs 双器械消融；没有"导管不参与控制"的 RL 基线。论文若声称"双器械协同优于单器械"，目前只有开环物理证据，缺 RL 消融证据。

### 5.4 创新性判断（不夸大）

双器械同轴仿真、双器械联合动作空间、InterventionalRadiologyController 多器械控制**全部是 stEVE/BeamAdapter 现成能力**（官方 DualDeviceNav 场景即双器械）。本项目实际贡献是：把该能力移植到脑血管场景 + 商业器械参数标定 + VIST 式路径跟随观测/奖励的双器械适配 + 防穿壁工程。**"建立双器械仿真环境"≠"提出双器械协同控制方法"**——当前没有任何超出 stEVE 框架的协同控制机制（无器械选择、无分层、无交替策略）。

---

## 6. 仿真物理安全性、穿壁问题及当前技术障碍

### 6.1 现有安全机制清单

| 机制 | 实现 | 证据 |
|---|---|---|
| 柔性变形 | FEM 梁（AdaptiveBeamForceFieldAndMass）+ Euler 隐式 + Rayleigh 阻尼 | `sofabeamadapter.py:328-332,373-378` |
| 接触检测 | LMD 0.15/0.5（点-三角形/线-三角形）+ 曲率自适应碰撞映射（useCurvAbs） | `sofabeamadapter.py:244-250,419-437` |
| 接触响应 | FrictionContactConstraint + LCP 求解 | 同上 251-261 |
| 越界防护 | 仅物理约束（无显式几何距离检查/奖励惩罚） | — |
| 安全终止 | VesselEnd 截断（train）、SimError 截断（SOFA NaN/超时杀进程） | `util/env.py:94-105`、`sofabeamadapter.py:208-221` |
| 器械动作限幅 | 速度上限/零位/最大长度/tree-end 锁 | `monoplanestatic.py:79-93` |
| 接触力 | **未测量**：ContactListener 仅用于计数接触对数（自适应 dt 触发），无力/破裂阈值；论文大纲中"尖端接触力≤1.5N"目前只是计划 | `sofabeamadapter.py:102-114,438-449` |

### 6.2 穿壁问题的定论状态（依据 `穿壁问题完整梳理与交接.md` + `debug-sofa-tip-penetration.md`）

三层根因（已定位）：
1. **碰撞几何误差**：10k 临时粗网格相对 90k 网格局部外扩 p95 0.27mm/max 0.47mm，叠加 contactDistance 0.15 → 有效管腔放大 ~0.6mm → 器械沿"假墙"滑出真壁。**修复：换 90k 网格**（验证：穿出点 outer 10 → 推迟/消失）。
2. **凸嵴跨棱单步失约束**：tip 沿壁跨过三角棱线时 LMD 最近三角形切换、一步无约束（SOFA v23.06 LMD 无 Triangle-Line 交叉）。**修复：dt 0.006→0.003**（验证：120 步无穿壁）。
3. **多接触 LCP 未收敛**：200+ 接触下 Gauss-Seidel 达不到收敛判据，校正阶段产生毫米级错误位移（单步 1.8mm）。**修复：tol 1e-6→1e-4、maxIt 1000→3000、build_lcp=False**（验证：145 步跑满无穿壁，min_wall 0.297mm）。

**最终基线（已定为训练配置）**：90k 网格 + dt=0.003 + LMD 0.15/0.5 + LCP tol 1e-4/maxIt 3000/build_lcp=False，friction 0.1。验证记录：**200 步 / 370 接触全程零穿壁，branch 1 主支 reached=True**（文档 §7；`cerebrovascular.py:161-172` 注释同）。

**已修复且验证充分**：第 1 层（网格误差量化 + A/B 对照）。**修复但验证有限**：第 2、3 层仅在"固定动作 + 固定起点"的开环回放下验证，未在多进程 RL 长时间训练中做过穿壁统计。**仍然存在/未决**：
- tol×dt 稳定域未知（自适应 dt + tol 1e-4 组合可复现 55.8mm 校正爆炸，该组合已放弃但机理未明）；
- LMD 0.15 + dt003 + tol 1e-4 + 90k 网格组合未测过（当前用的是它，但开环验证时部分序列用的 0.3/0.8，需注意文档 §5.2 与 §7 的配置演变）；
- 导管 tip 轨迹从未被检查；GenericConstraintSolver 等更稳健求解器未尝试；
- **当前无可重复触发的穿壁失败案例**（文档明确"运行中/未复现"，严重双网格穿壁事件未再出现）。

### 6.3 两类"失败"的区分（论文写作关键）

- **数值错误**：LCP 不收敛/超时 → SimError 截断，样本被丢弃，不进入成功率分母（eval 模式下 SimError 也被截断但**计入失败**）。训练 CSVs 中 steps 远低于 200 的 eval episode 多数是此类。
- **策略不安全动作**：策略把器械顶在壁上或推进错误分支——物理上被约束、不穿壁，表现为 200 步跑满未达目标（成功率分母中的普通失败）。
- 结论：当前物理基线能防止"穿壁型"数值灾难进入训练，但**尚无训练期穿壁率统计**；成功率评价不受数值错误污染的前提（SimError 是否在 eval 中偶发）尚未被系统验证。

### 6.4 大规模训练稳定性

具备：SOFA 进程级隔离与超时重启、120s 单步超时、worker 收尾超时、内存/worker 数监控与自动停机（`monitor_rl_train.sh`）、setsid 脱离终端生命周期。已知残余：`simulationmp.py:216-218` 与 `singelagentprocess.py:131-133,217-225` 遗留调试 HTTP 上报钩子（正常时静默失败，无功能影响）。

---

## 7. 现有导航实验与可信结果

### 7.1 训练 run 与成功率（CSV 实证，quality=98 seed 成功率）

| Run | 配置 | 最佳成功率 | 备注 |
|---|---|---|---|
| eve_paper/…run_large | 官方 DualDeviceNav 场景（神经血管主动脉弓，1000 步/episode） | **57.1%**（9.77M 步，path_ratio 0.80） | stEVE 官方基准复现，非脑血管场景 |
| mt_cerebral_path_v1（2026-10-27） | 脑血管 path 奖励 + **raw** LTTO 路径 | 35.7%（564k 步） | 历史最佳来源 |
| mt_cerebral_path_smoothed_fast（2026-11-06） | 切 smoothed 路径 + timeout 2400 | 26.5%（10 次 eval 震荡，未收敛） | |
| mt_cerebral_path_smoothed_fast_r1（2026-11-07，续训） | 同上续训 | **42.9%**（344k 步；后续 eval 回落到 31.6%） | 当前脑血管最好 checkpoint 所在 |
| mt_cerebral_target_delta_*（2026-11-07） | target_delta 奖励 | 12.2% | 已判不适用 |
| rl_smoke2（2026-11-11，进行中） | 2 worker 冒烟（heatup 20/train 40） | 尚未产出 eval | 验证 120s/300s 超时修复 |

关键解读：成功率**未收敛**（26.5% run 的 10 次 eval 序列 0→0→26.5→11.2→24.5→2.0→11.2→8.2→11.2→18.4），42.9% 是单点峰值后回落。**不能据训练脚本/单点峰值宣称策略已收敛或具备稳定导航能力**。

### 7.2 分层成功率（离线 98-seed 回放 checkpoint714288，器械选型 handoff §1）

- 短路径：branch 153(80mm)=100%、48(86.5mm)=77.8%、49(93mm)=52.9%；
- 长路径：branch 37(128.4mm)=0%、23(175mm)=0%、123(249.6mm)=0%（总 36.7%）。
- 即：**当前策略只能完成短/中距离主干任务，长路径与多分叉任务为 0**。这是器械参数修复前的 checkpoint，新参数下无同等分层数据。

### 7.3 其他证据资产

- **可用权重**：多 run 存在 `best_checkpoint.everl`（如 r1 run 与 42.9% 对应 checkpoint344665.everl）；`evaluate_checkpoint.py` 提供离线评估入口。
- **轨迹/视频**：大量开环验证视频（branch*.mp4，穿壁/器械参数调试用）与 4 个 RL rollout 视频（rollout_seed1/6/14_best.mp4 等）；`rollout_714288_seed6_branch23_fail.mp4` 记录长路径失败轨迹。
- **开环可达性**：branch 37 双器械高旋开环达 5.86mm（§5.2）。
- **尚无**：训练曲线图/论文级定量表格、连续多分叉导航实验、成功率-路径长度系统曲线（仅一次性分层回放）。

### 7.4 仅停留在方案层面、未实现的事项（论文大纲 §实验欠账 + 本文核对）

- 4.4 对照实验（LTTO 路径 vs 中心线路径喂 SOFA）：**路径导入接口现已具备，但对照实验未跑**；
- RL 单/双器械消融；接触力定量评价（1.5N 阈值未接入）；训练期穿壁统计；跨场景（腹主/颈/冠脉）物理验证；CA-DFR 侧 A*/BiRRT/CHOMP/RRT*/centerline 正式对比（`benchmarking/STATUS.md` 明确"无合格结果集"）、消融三阶段、LOAO 仅完成 test=brain 一组。

---

## 8. 参考路径、分支序列和目标路点的接入可行性

### 8.1 当前导航策略使用参考路径的方式（已实现）

- 目标 = **单点**（路径终点 2D 投影）进观测；参考路径本体进入 13 维 path 观测组（最近点半径/曲率/对齐/偏差/法向副法向 + 前看 5mm future 点）；
- 进度奖励沿参考路径弧长（局部连续投影 `closest_index_continuous`，防自接近段跳变，`pathfinder.py:106-133`）；
- **没有**：显式路点序列观测、分支序列语义、运行时局部目标切换（interim target 机制在 eve 中存在但 BenchEnv 未启用，`util/env.py:138` 传 None）、路径跟踪控制器（跟踪完全由 RL 隐式完成）。

### 8.2 接口能力（"已实现 / 有接口未接入 / 需新增"）

| 能力 | 状态 | 位置 |
|---|---|---|
| 导入外部 (N,3) 路径（m→mm×1000、goal_at_end 反转、lookahead） | 已实现 | `pathfinder.py:30-73` |
| 多路径 manifest + train/val 切分 + 可达性过滤 | 已实现 | `pathfinder.py:199-322` |
| 路径几何（切向/曲率/法向/副法向/弧长/半径挂接） | 已实现 | `pathfinder.py:135-196` |
| tip 3D 位置读取（tracking3d[0]） | 已实现 | `trackingonly.py:78-85` |
| tip→路径距离/弧长进度（局部连续投影） | 已实现 | `pathfinder.py:106-133`、`pathfollowing.py:82-97` |
| 观测构造与奖励的扩展点 | 已实现（Observation/Reward 抽象类，ObsDict/Combination 组合器） | `util/env.py` 组装处 |
| 分支级识别（当前 tip 属于哪条分支/是否通过分叉） | 有接口未接入：BruteForceBFS 每步计算 tip→目标中心线最短路（含分支点序列）但仅用于 path_ratio | `eve/pathfinder/bruteforcebfs.py:45-87` |
| 局部目标/路点切换机制 | 接口存在未接入：eve.interimtarget 模块 + SOFA interim target 可视化 | `util/env.py:138` |
| 障碍物模型 | 未实现（SOFA 场景无除血管壁外的障碍物；规划侧 obstacles.yaml 存在但无 SOFA 对应物） | — |

### 8.3 两部分血管模型一致性（数据级实证）

- **同一解剖模型**：SOFA 的 `cerebral_collision.obj` 直接由规划侧的 `brain_vascular.stl` 减面而来（`convert_brain_scene.py:30-53`）；两部分的中心线来自同一 `centerline_graph.json`。
- **坐标系**：STL 为 mm 世界坐标；中心线 graph 为米 → ×1000 转 mm；规划器输出为米（`pathfinder.py:8-12` 注明"已验证 vascular_navigation 的 brain 场景与本仓库 branches.json 同坐标系，采样点距中心线云 mean 0.17mm / max 0.4mm"）。**严格坐标对齐已具备且经验证**。
- **真实兼容性障碍**（非"能不能导入"层面的）：(1) 碰撞网格是 95% 减面的近似几何，规划侧 ESDF/间隙计算用的是完整几何与体素化（0.1388mm 体素），**两侧对"壁面距离"的认知存在亚毫米级系统差**，若用规划侧安全裕度（0.15mm 器械包络+0.05mm 裕度）评估 SOFA 执行路径会有偏差；(2) 规划侧障碍物/贴壁约束在 SOFA 无对应物理实体；(3) CA-DFR 路径是 LTTO 平滑结果，训练目前实际用的是**中心线拼接链**（brain_stitched，非 LTTO 优化），两者曲率分布不同（LTTO 29 条 ok 路径 κ_p95≤1.36，中心线链未经该验证）。
- **当前训练用的参考路径**：`launch_rl_train.sh:39` 与 `cerebrovascular.py:82` 默认指向 `data/ica_paths/brain_stitched/manifest.json`（44 条中心线连通链）；CA-DFR 产物（`data/ica_paths/brain/`，29 条 ok）**已可加载但未用于当前训练**——这是"规划-执行整合"的关键现状。

---

## 9. 与 CA-DFR 形成统一研究框架的三种方案比较

### 方案 A：参考路径引导的强化学习导航

- 已有基础：**最成熟**——路径导入、13 维 path 观测、弧长进度/偏差/弯折能奖励、局部连续投影全部已实现并正在训练（42.9% 峰值即该配置）。
- 需新增最小功能：把当前中心线拼接路径换成 CA-DFR/LTTO 的 29 条 ok 路径（改 manifest 即可，零代码）；可选加曲率/前看窗配置调优。
- 对 RL 框架影响：无（接口同构）；对物理稳定性依赖：中（路径越贴壁，接触越密，越考验 §6 的 LCP 基线）。
- 验证实验：同 44 目标、同 seeds，中心线链 vs LTTO 路径两臂对照（即论文大纲 4.4 节，欠账项）；指标：成功率、path_dev_mean/max、path_arc_progress、壁面接触统计。
- 论文贡献评估：**可作为第四章主体实验**，工作量可控（训练两臂各 1-3 天级），但"路径差异→成功率差异"的因果解读需小心（历史教训：切 smoothed 后成功率并未超过 raw 的 35.7%，说明路径质量不是成功率唯一瓶颈，见 SESSION_HANDOFF §四.4）。
- 柔性器械不严格贴合路径的问题已由设计兜住：deviation 超半径才罚 + 局部连续投影（不要求严格贴合，只要求沿路径前进）。

### 方案 B：高层分支规划 + 低层强化学习导航

- 已有基础：薄。分支图在 eve 侧存在（BruteForceBFS 可给出 tip→目标的分支序列与分叉点），但未暴露给策略；分叉通过判定、局部目标切换均未实现。
- 需新增：分支进入检测（tip 最近分支 + 投影弧长越过分叉点）、局部目标/路点调度器（eve.interimtarget 接口现成）、分叉奖励或子目标奖励。
- 影响：观测/奖励接口要扩展（BranchInfo obs、interim target reward），SAC 结构不变；训练工作量 > 方案 A。
- 论文贡献评估：**这是真正的"分层决策"故事**，但当前工程距此最远；若无充分消融（vs 方案 A），贡献叙事容易空洞。

### 方案 C：规划结果辅助奖励或安全评估

- 已有基础：path 观测已含半径/偏差/曲率，PathFollowError info 已输出 path_dev_mean/max；规划侧 ESDF（2mm band）与安全裕度协议现成。
- 需新增：SOFA 侧壁面距离查询（点到网格有符号距离，诊断脚本 record_sofa_video.py 中已有 vtk 距离实现可复用）→ 安全裕度观测/奖励/终止；接触力统计（ContactListener 扩展或 SOFA Monitor）。
- 影响：不改任务目标（target 与 path 奖励不动），只加 shaping/guard；物理稳定性依赖最低。
- 论文贡献评估：适合做**安全性指标与"规划裕度-物理执行裕度"一致性分析**，工作量小、风险低，可与方案 A 组合。

### 方案对比速览

| | A 参考路径引导 | B 分支规划+低层 RL | C 规划辅助安全评估 |
|---|---|---|---|
| 代码基础 | 90% 已实现 | ~20%（仅有图搜索与 interim 接口） | ~50%（观测有、距离查询需接） |
| 最小新增 | 换 manifest + 对照实验 | 分叉检测+子目标调度+新奖励 | 壁距查询+安全观测/统计 |
| 训练工作量 | 中（两臂训练） | 高（新奖励需重新标定） | 低（shaping 微调） |
| 物理稳定性依赖 | 中 | 高 | 低 |
| 可作为论文主体 | 是（4.4 对照实验） | 可作为展望/部分章节 | 是（安全评估小节） |

### 即使不整合，两部分的研究递进关系（客观判断）

- 第一部分解决：给定静态几何，找一条**几何上**平滑、贴壁裕度可控、避障的路径——它假设器械是点/运动学模型。
- 第二部分暴露：柔性器械在接触、摩擦、被动弯曲、双器械同轴约束、速度/旋转受限下**不能执行任意几何路径**（开环单导丝 44% 弧长即 buckling 是直接证据）。
- 因此两者是"**几何可行 → 物理可执行**"的递进关系，第二部分**确实弥补了第一部分的局限**（而不是无关并列），前提是用统一场景/统一起终点对/统一指标（成功率、弧长进度、壁距）把两段连起来。当前工程恰好已具备这一连接所需的一切技术条件（同源几何、对齐坐标系、路径导入接口），**只缺把 CA-DFR 路径真正喂进 RL 并跑对照实验这一步**。

---

## 10. 适合作为硕士论文章节的真实创新点、技术边界与必要补充工作

### 10.1 真实创新点（按证据强度排序）

1. **LTTO + CA-DFR 规划方法**（第一部分，论文大纲定位为"核心原创"）：LTTO 局部管道轨迹优化 + PPO 权重预设选择。注意：仓库内现有 PPO 模型仅单场景 60k 步 smoke 级（models/README 自述"不能支撑成功率/泛化结论"），正式训练/消融/对比是**必补工作**。
2. **规划-执行一致性验证框架**（交叉贡献，最有整合价值）：同源脑血管场景下"静态规划路径 vs 中心线"喂入 SOFA 的对照协议（路径导入接口已实现，对照实验未跑）。这是把两部分绑成一篇论文的关键实验，也是当前**性价比最高**的欠账。
3. **脑血管双器械仿真环境工程**：商业器械参数标定（E·d⁴ 等效模量流程 + 参数错误根因定位）、防穿壁三层根因定位与工程修复（网格误差量化、dt/LMD/LCP 联合调参、build_lcp 性能开关）、VIST 式路径跟随奖励在 SOFA 双器械上的适配。定位为"工程贡献/方法支撑"，不宜拔高为"协同控制方法"。

### 10.2 技术边界（论文必须诚实声明）

- 血管壁为**静态刚体空腔**（与 stEVE/Robertshaw 一致）：无组织形变、无血流、无血栓。
- 同轴耦合是共梁构造近似：导管无法相对导丝横向偏离；两器械共享同一中心线。
- 器械模量为 d⁴ 换算标定值；导管内径未入力学模型（实心梁）；J 形头参数沿用主动脉弓默认值，脑血管尺度未验证。
- 无接触力测量 → 论文大纲中"接触力 ≤1.5N"指标目前不可实现，需补或删。
- RL 成功率 42.9% 峰值未收敛、长路径 0%（旧 checkpoint 数据）；不能宣称"自主导航能力"。
- 血管 STL 来源未记录（第 2 章数据溯源必须补）。
- 训练/验证均为同一解剖实例（train/val 只切分了目标分支），无跨实例泛化。

### 10.3 必要补充工作（按优先级）

1. **4.4 对照实验**（LTTO 29 条 vs 中心线链 44 条，同 seeds/同目标臂）：低风险、可直接产出论文第四章核心数据。
2. **接触力/壁距统计**：打通 ContactListener 力输出或复用 vtk 距离查询，支撑安全性小节与"规划裕度 vs 执行裕度"分析。
3. **CA-DFR 侧正式实验**：消融三阶段、基线对比（A*/BiRRT/CHOMP/RRT*/centerline）、LOAO——第三章数据目前基本空缺。
4. **收敛性再验证**：新器械参数下重训至收敛或明确报告未收敛；补长路径分层成功率。
5. **RL 单/双器械消融**（可选，若论文要写双器械价值，这是最低限度的证据）。

---

## 附录 A：代码证据索引

标记：✅=已实现且有测试证据；⚠️=已实现但缺乏验证；📄=仅在设计文档中存在；❌=尚未实现；❓=无法从仓库确认。

| # | 结论 | 证据位置 | 等级 |
|---|---|---|---|
| 1 | SOFA v23.06 + BeamAdapter + SofaPython3(Py3.8 ABI) | `activate.sh`、`requirements.txt` | ✅ |
| 2 | SAC（双Q+自动熵+tanh高斯）为实际算法，官方 eve_rl | `eve_rl/algo/sac.py:111-216` | ✅ |
| 3 | LSTM(1×500) 共享 embedder + MLP[900×4] | `util/agent.py:152-217`、`MechanicalThrombectomy_train.py:76-95` | ✅ |
| 4 | 观测 31 维 = tracking12 + target2 + last_action4 + path13 | `util/env.py:30-50,59-67`、`pathfollowing.py:126-198` | ✅ |
| 5 | 观测为 2D 透视投影坐标 + 3D tracking 系 path 组，无图像 | `trackingonly.py:41-117`、`coordtransform.py:5-66` | ✅ |
| 6 | 动作 4 维 = 双器械[平移 mm/s, 旋转 rad/s]，速度指令，±(40,3.14) | `monoplanestatic.py:59-77` | ✅ |
| 7 | 1 RL 动作 = 44 SOFA 子步（0.1333s/0.003s） | `monoplanestatic.py:81`、`sofabeamadapter.py:87-131` | ✅ |
| 8 | 奖励公式（path 模式五分量） | `util/env.py:53-88`、`pathfollowing.py:201-357` | ✅ |
| 9 | target_delta 模式 + 50mm 几何守卫 | `util/env.py:68-77`、`tiptotargetdistdelta.py:40-56` | ✅ |
| 10 | 成功 = 导丝 tip 距路径终点 <5mm | `target.py:22-29`、`cerebrovascular.py:189` | ✅ |
| 11 | 截断：train=MaxSteps(200)+VesselEnd+SimError；eval=仅 MaxSteps（path 模式） | `util/env.py:94-105` | ✅ |
| 12 | 随机插入点 + 可达性过滤（插入点必在所选路径上） | `cerebrovascular.py:242-278`、`pathfinder.py:309-322` | ✅（smoke_pathset 断言 ✅） |
| 13 | train/val 按分支 20% 切分、互斥 | `pathfinder.py:252-264` | ✅（smoke_pathset.py:33-46） |
| 14 | 双器械共用单梁网格（同轴构造耦合） | `sofabeamadapter.py:334-417` | ✅ |
| 15 | 无器械选择/分层/交替机制 | 全文检索无相关代码 | ✅（否定性结论） |
| 16 | 器械参数（Mirage/Marathon、等效模量） | `cerebrovascular.py:114-159` | ✅（写入）+ ⚠️（等效模量无独立标定实验） |
| 17 | 导管内径未入力学模型（实心梁） | `sofabeamadapter.py:294-315` 无 innerRadius 参数 | ✅ |
| 18 | J 形头沿用 12.1mm/0.4π 默认值 | `jshaped.py:37-38`；`cerebrovascular.py` 未覆盖 | ✅（事实）+ ⚠️（脑血管尺度未验证） |
| 19 | 碰撞网格(90k)≠可视化网格(18k)，均由同源 STL 减面 | `convert_brain_scene.py:37-53` | ✅ |
| 20 | 血管 STL 来源（数据集名/病人） | `data/raw/README.md` 仅列文件 | ❓ |
| 21 | 穿壁三层根因与修复（网格/dt/LCP） | `穿壁问题完整梳理与交接.md §3-4`、`debug-sofa-tip-penetration.md` | ✅（第1层）+ ⚠️（2/3层仅开环验证） |
| 22 | 当前物理基线：dt0.003/LMD0.15-0.5/LCP1e-4-3000/no-build_lcp | `cerebrovascular.py:161-172` | ✅（150/200 步无穿壁验证） |
| 23 | 自适应 dt + 松 tol 可复现 55.8mm 爆炸（已弃用该组合） | `穿壁问题完整梳理与交接.md §3 行 G` | ⚠️（机理未明） |
| 24 | 单步超时 120s、worker 收尾超时 | `util/env.py:126`、`MechanicalThrombectomy_train.py:195-201` | ✅（探针 40.9s 验证） |
| 25 | 接触力测量/破裂阈值 | 无（ContactListener 仅计数） | ❌（论文大纲提及 1.5N 📄） |
| 26 | 参考路径导入接口（m→mm、goal_at_end、lookahead、smoothed 无回退） | `pathfinder.py:30-73,275-291` | ✅（诊断脚本验证 29 条 smoothed） |
| 27 | 局部连续投影（防自接近跳变） | `pathfinder.py:106-133` | ✅（projfix run 训练使用中） |
| 28 | 路径几何/半径挂接/future 索引 | `pathfinder.py:135-196` | ✅ |
| 29 | 当前训练参考路径 = 44 条中心线拼接链（非 LTTO 优化） | `launch_rl_train.sh:39`、`gen_stitched_paths.py` | ✅ |
| 30 | CA-DFR 产物 44 条（29 ok/14 fail/1 skip）可加载未用于训练 | `data/ica_paths/brain/manifest.json` | ✅ |
| 31 | 两场景同源同坐标系（对齐验证 mean 0.17mm） | `pathfinder.py:8-12`、`convert_brain_scene.py` | ✅ |
| 32 | 无路点序列观测/局部目标切换/路径跟踪控制器 | `util/env.py:138`（interim_target=None） | ❌（接口存在未接入 ⚠️） |
| 33 | 分支级信息接口存在（BruteForceBFS）但仅用于 path_ratio | `eve/pathfinder/bruteforcebfs.py:45-87` | ⚠️ |
| 34 | 障碍物模型在 SOFA 侧 | 无 | ❌ |
| 35 | 脑血管训练结果（42.9% 峰值/26.5% 未收敛/12.2% target_delta） | `results/mt_cerebral/*.csv` | ✅ |
| 36 | stEVE 官方场景复现 57.1% | `results/eve_paper/.../run_large.csv` | ✅ |
| 37 | 长路径 0%（checkpoint714288 分层回放） | `器械选型与根因修复_handoff.md §1` | ✅（该 checkpoint 的一次性回放） |
| 38 | 可用权重（best_checkpoint.everl） | 多 run checkpoints 目录 | ✅ |
| 39 | 开环单/双器械对比（44%→77% 弧长；双+高旋 5.86mm） | `器械选型与根因修复_handoff.md §10`、`verify_dualdev_openloop.py` | ✅（开环） |
| 40 | RL 单/双器械消融 | 无 | ❌ |
| 41 | 无专家示范/模仿学习/课程学习 | heatup 为均匀随机（`single.py:214-231`） | ✅（否定性结论） |
| 42 | CA-DFR 用 PPO（SB3）离散选 LTTO 预设（compact5） | `infer_path.py:157-166,180-210`、`policy_environment.py:1-19` | ✅ |
| 43 | CA-DFR 物理验证：κ_p95≤1.5/mm、wall≥0.2mm、obs≥0.2mm | `infer_path.py:929-956` | ✅ |
| 44 | CA-DFR 正式对比/消融结果 | `benchmarking/STATUS.md`：无合格结果集 | ❌（缺实验） |
| 45 | CA-DFR 现有模型仅 smoke 级（单场景/60k 步/负奖励） | `models/README.md` | ✅ |
| 46 | 训练监控/自动停机（RSS/内存/worker 数） | `monitor_rl_train.sh` | ✅ |
| 47 | 论文定位与实验欠账表 | `论文大纲.md`（4.4 对照实验"代码完全未写"为 11-07 前状态，接口现已就绪） | ✅/📄 混合 |

---

## 附录 B：针对硕士论文的最终诊断（约 500 字）

这个工程最合理的论文定位是：**"CA-DFR/LTTO 静态路径规划 + SOFA 物理仿真执行验证"的规划-执行闭环研究**——第一部分提出几何规划方法（核心原创），第二部分用高保真物理仿真回答"几何可行的路径是否物理可执行、规划改进能否转化为执行收益"。两部分的强化学习属于**不同层次**：CA-DFR 的 PPO 是离散的**优化超参选择决策**（选 LTTO 权重预设），SOFA 侧的 SAC 是连续的**器械速度控制决策**（沿参考路径的局部导航），两者不冲突、也不重叠，正好构成"规划层-执行层"的分层叙事。

要形成完整论文，最值得优先完成的是**"LTTO 路径 vs 中心线路径"喂入 SOFA 的对照实验**：路径导入接口（ReferencePathFinder/ReferencePathSet）、同源同坐标系血管模型、98-seed 评估协议、path_dev/path_arc_progress 指标全部现成，只需把 CA-DFR 的 29 条 ok 路径接入训练并跑两臂对照即可产出第四章核心数据，风险低、工作量可控。其次必须补接触力/壁距统计（否则大纲中的 1.5N 安全指标无数据支撑）与 CA-DFR 侧消融/基线对比实验。

当前直接威胁论文结论的未完成项：RL 成功率未收敛（42.9% 为单点峰值，长路径历史 0%）；血管 STL 来源未记录；CA-DFR 模型仅 smoke 级且无正式对比结果；接触力未测量；器械等效模量与 J 形头未经独立标定。这些若不补齐或如实降级表述，论文关键结论将缺乏实证支撑。

低风险整合方向明确存在：**统一脑血管场景 + 统一 44 起终点对 + 统一评价指标（成功率、弧长进度、壁距偏差）**，以"规划路径 vs 中心线"双臂 RL 对照为主实验，安全裕度分析为辅——既不需要新算法，也不依赖 RL 收敛到临床水平，即可形成"几何规划改进→物理执行收益"的可定量验证的完整硕士论文链条。

---

*报告完。所有事实均可在附录 A 所列文件与行号处复核；未注明之处均为"无法从仓库确认"。*
