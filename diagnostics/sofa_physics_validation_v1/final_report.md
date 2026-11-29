# SOFA 双器械高保真建模：第一阶段物理一致性审计报告

- 日期：2026-11-23
- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 审计对象：`repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py`、
  `MultiAdaptiveBeamMapping`、`PointCollisionModel`、`LineCollisionModel`、
  `LocalMinDistance`、`WireRestShape` / `WireBeamInterpolation` / `InterventionalRadiologyController`
- 本轮约束：未修改任何原始 SOFA/stEVE 源码、接触参数、器械刚度、J-tip 几何或控制器；
  未开展 branch_37 搜索、导管位置扫描或 SAC 训练。所有新增文件只在本目录
  `diagnostics/sofa_physics_validation_v1/` 下。

---

## 0. 结论摘要

| # | 问题 | 结论 | 证据级别 |
|---|---|---|---|
| 1 | 当前 0.15 mm 接触距离代表什么？ | `LocalMinDistance.contactDistance`，即“距离小于该值即创建接触”的全局检测阈值。在当前生产栈中，它同时表现为所有有效接触通道与血管壁之间被保持的**中心线间隙**：两例稳定运行均为 **0.1500 mm**。它不是导丝/导管半径，也不是管壁厚度。 | 源码确认 + 运行验证 |
| 2 | 导丝/导管的尖端、近端物理半径是否参与真实碰撞约束？ | **不参与**。半径只进入 `WireRestShape`（力学截面）、`WireBeamInterpolation`（力学截面/回退）和 `Edge2QuadTopologicalMapping`（可视化，且只用直段半径）；`PointCollisionModel` / `LineCollisionModel` 没有半径参数，碰撞几何是零半径中心线。两例器械（半径 0.1015 vs 0.25 mm）稳定间隙完全相同，直接证明碰撞与器械半径无关。 | 源码确认 + 运行验证 |
| 3 | 多器械共用碰撞模型是否造成不同半径无法独立表示？ | **是**。`MultiAdaptiveBeamMapping` 为全部器械建立**一套**碰撞拓扑、**一个** `PointCollisionModel` 和**一个** `LineCollisionModel`，所有碰撞点/线共享同一个 `proximity=0` 与同一个 LMD `contactDistance`。每个点只会被分配给某个器械用于插值定位，不携带该器械的半径。`addBaryPoint` 中按 `BeamSection._r` 选器械的逻辑只在 `isBarycentricMapping=true` 时生效，当前场景未启用。 | 源码确认（未跑双器械运行对照） |
| 4 | Line–Triangle 接触是否真实生效？ | **Triangle–Line 不生效**（LMD 明确忽略该图元对；生产 `n_contacts_line=0`）。但 **Vessel-Line ↔ Instrument-Line 生效**：同一 vessel 节点上还有一个 `LineCollisionModel`，它与器械 `LineCollisionModel` 的 Line/Line 接触在完整模型保持段为 **19–65 个**（后段稳定在 **60–65**）。生产 `vessel_line_contact_listener` 只监听 Triangle–Line，因此它的 0 是**假阴性**，不能说明“没有线接触”。 | 源码确认 + 运行验证 |
| 5 | Point 接触是否可能遗漏两碰撞点之间的梁段穿透？ | **会，而且已用消融实验直接证明**：关闭 vessel 线模型或 instrument 线模型（二者都会去掉 Line/Line 通道）后，仅靠 Triangle–Point（首次接触 2 个点）无法支撑梁，导丝在弯道穿壁，最小中心线间隙到 **−7.81 mm**，holding 段有 **20 个碰撞点出壁**。完整模型依靠 Line/Line 通道兜底。残余盲区是**三角面内部**（Line/Line 只覆盖 vessel 网格边，不覆盖面内）；脑血管碰撞网格中位边长 **0.648 mm**、p95 **1.788 mm**，小分支中仍有约 0.1 mm 量级的面内漏检风险。 | 源码 + 运行 + 消融 |
| 6 | 自适应节点切换是否产生非物理运动？ | 在无接触直管、100 次 0.2 mm 脉冲中：12 次梁节点激活，材料进给每次严格 0.2 mm；实际尖端位移均值 0.1980 mm（初始瞬态最小 0.1024 mm，稳定后 0.1997–0.2000 mm）；激活步的实际位移 0.1990–0.2000 mm，无跳变；新激活节点从插入点（距离 0）开始。**判定为正常自适应离散，未观察到由节点激活引起的非物理位置跳变**。但 material 弧长/xtip 比真实尖端位移稳定多约 **0.303 mm**，不能把活动弧长变化直接当作真实进给。 | 运行验证（直管无接触；接触下未逐事件隔离） |

**一句话总结**：当前碰撞把导丝和导管都当成“半径为 0.15 mm 的不可见中心线胶囊”。导丝（r=0.1015 mm）被高估约 0.049 mm，导管（r=0.25 mm）被低估约 0.100 mm。实际支撑主力是 **Vessel-Line ↔ Instrument-Line**，而不是生产日志里计数的 Triangle–Point；Triangle–Line 确实不工作，但把“线接触”整体判为无效是错误的。消融实验证明仅靠点通道会让导丝穿壁 7.8 mm。节点自适应本身不是主要问题，但它使 material 弧长不等于真实进给。

---

## 1. 审查范围与方法

### 1.1 源码范围

| 文件 | 关注点 |
|---|---|
| [sofabeamadapter.py](file:///data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py) | 场景搭建、LMD/LCP 参数、碰撞模型、半径传递、ContactListener |
| [MultiAdaptiveBeamMapping.inl](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/mapping/MultiAdaptiveBeamMapping.inl) | 碰撞拓扑规模、每步碰撞点重定位、器械归属 |
| [InterventionalRadiologyController.inl](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/controller/InterventionalRadiologyController.inl) | 自适应采样、节点激活、`totalLengthIsChanging`、固定节点 |
| [AdaptiveBeamMapping.inl](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/mapping/AdaptiveBeamMapping.inl) | 碰撞点如何从梁中心线插值得到 |
| [LocalMinDistance.h](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/include/Sofa.Component.Collision.Detection.Intersection/sofa/component/collision/detection/intersection/LocalMinDistance.h) | 支持的碰撞图元对、被忽略的图元对 |
| [BaseProximityIntersection.h](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/include/Sofa.Component.Collision.Detection.Intersection/sofa/component/collision/detection/intersection/BaseProximityIntersection.h) | `alarmDistance` / `contactDistance` 的官方定义 |
| [WireRestShape.inl](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/engine/WireRestShape.inl) | 半径 → 力学截面、碰撞采样密度 |
| [AdaptiveBeamForceFieldAndMass.inl](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/forcefield/AdaptiveBeamForceFieldAndMass.inl) | 力学截面参数从 WireRestShape 读取 |
| [SphereModel.h](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/include/Sofa.Component.Collision.Geometry/sofa/component/collision/geometry/SphereModel.h) | `SphereCollisionModel` 支持逐球半径（用于修复建议） |

### 1.2 运行范围

新增独立目录：`diagnostics/sofa_physics_validation_v1/`

- `geom_tube.py`：生成已知半径的直管/弯管三角网格，提供解析中心线间隙与弦穿透计算。
- `run_device_case.py`：复用**生产** `SofaBeamAdapter`（同一 `MultiAdaptiveBeamMapping`、
  同一 `PointCollisionModel`/`LineCollisionModel`、同一 LMD 0.15/0.5、同一 LCP 1e-4/3000/build_lcp=False），
  只把血管换成已知几何圆管，器械换成同直径的直线截面器械。
  额外挂上生产未监控的两条 vessel-line → instrument 监听，用于审计完整接触通道。
- `run_node_switch_case.py`：100 次 0.2 mm 进给脉冲，记录材料进给、活动节点、实际尖端位移。
- `analyze.py`：汇总表与图。

基线参数（与脑血管生产配置一致，未改）：

```
dt = 0.003 s
LocalMinDistance: contactDistance = 0.15 mm, alarmDistance = 0.5 mm, angleCone = 0.02
LCPConstraintSolver: mu = 0.1, tolerance = 1e-4, maxIt = 3000, build_lcp = False
response = FrictionContactConstraint
```

### 1.3 证据分级

- **源码确认**：直接读取仓库内源文件（含 BeamAdapter 头文件/内联实现、SOFA 头文件）得到的
  结构、参数流向和图元对支持列表。
- **运行验证**：本目录独立场景中实际运行 SOFA 得到的数值（间隙、接触数、消融结果、
  节点激活序列）。所有运行都使用生产 `SofaBeamAdapter` 栈和冻结的物理基线。
- **尚不确定**：
  - LMD 的 `.cpp` 未随二进制安装包提供，“约束目标严格等于 `contactDistance`”是从运行行为
    （0.1500 mm 平台）推断，未逐行核对内部公式；
  - 双器械同时在场的运行对照未做，“共享模型无法独立表示半径”来自源码；
  - 球模型修复后的稳定间隙（`r + margin`）是设计预期，尚未实施/实测；
  - 三角面内部漏检的 0.1 mm 量级是几何估计，不是实测穿壁事件。

---

## 2. 碰撞实现结构审查（源码）

### 2.1 场景结构

`SofaBeamAdapter._add_devices_combined()` 建立的结构（简化）：

```
root
├─ FreeMotionAnimationLoop / DefaultPipeline / BruteForceBroadPhase / BVHNarrowPhase
├─ LocalMinDistance(contactDistance=0.15, alarmDistance=0.5)
├─ DefaultContactManager(FrictionContactConstraint)
├─ LCPConstraintSolver(tolerance=1e-4, maxIt=3000, build_lcp=False)
├─ vesselTree
│   ├─ MeshObjLoader + MeshTopology + MechanicalObject
│   ├─ TriangleCollisionModel(moving=False, simulated=False, bothSide=False)
│   └─ LineCollisionModel(moving=False, simulated=False)      # 未被生产监听，但与器械线模型有效
└─ InstrumentCombined
    ├─ EulerImplicitSolver + BTDLinearSolver + MechanicalObject(DOFs, Rigid3d)
    ├─ WireBeamInterpolation / AdaptiveBeamForceFieldAndMass / InterventionalRadiologyController
    └─ CollisionModel
        ├─ EdgeSetTopologyContainer + MechanicalObject(CollisionDOFs, Vec3d)
        ├─ MultiAdaptiveBeamMapping(controller="../m_ircontroller", useCurvAbs=True)
        ├─ LineCollisionModel(proximity=0.0, group=1)
        └─ PointCollisionModel(proximity=0.0, group=1)
```

生产代码只建立两个 `ContactListener`：
`vessel_triangles ↔ instrument_points` 与 `vessel_triangles ↔ instrument_lines`
（[sofabeamadapter.py:477-488](file:///data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py#L477-L488)）。
`vesselTree` 节点上还有一个未命名的 `LineCollisionModel`
（[sofabeamadapter.py:316](file:///data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py#L316)），
它与器械点/线模型的接触**不在生产统计里**。

### 2.2 `MultiAdaptiveBeamMapping`：一张碰撞点网，所有器械共享

关键源码事实：

1. `MultiAdaptiveBeamMapping::init()` 取所有器械中碰撞段数最大者：
   `numSeg = max_i(numLines_i)`，`DX = 该器械 length / numSeg`；
   碰撞 DOF 固定为 `numSeg + 1`，拓扑是一条固定索引的边链
   （[MultiAdaptiveBeamMapping.inl:304-341](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/mapping/MultiAdaptiveBeamMapping.inl#L304-L341)）。
2. 每个 `AnimateBeginEvent` 调用 `assignSubMappingFromControllerInfo()`，
   由 `InterventionalRadiologyController::interventionalRadiologyCollisionControls()`
   重新计算每个碰撞点的局部材料坐标与所属器械
   （[MultiAdaptiveBeamMapping.inl:146-246](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/mapping/MultiAdaptiveBeamMapping.inl#L146-L246)、
   [InterventionalRadiologyController.inl:617-723](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/controller/InterventionalRadiologyController.inl#L617-L723)）。
   - 碰撞点从远端尖端向近端按 `getCollisionSampling()` 的间隔排布；
   - 超出已插入段的点被截断到 `xAbsCurv = 0`，即全部堆在插入点；
   - `m_activatedPointsBuf` 只标记“是否激活”，不会改变点总数。
3. 每个点的空间位置由 `AdaptiveBeamMapping::apply()` 在梁的**中心线**上插值得到
   （[AdaptiveBeamMapping.inl:190-256](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/mapping/AdaptiveBeamMapping.inl#L190-L256)）。
   `Vec3 localPos = (0, baryPoint[1], baryPoint[2])`，没有半径偏移。
4. `MultiAdaptiveBeamMapping::addBaryPoint()` 中确实有一段“取最大 `BeamSection._r` 的器械”
   逻辑（[MultiAdaptiveBeamMapping.inl:371-407](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/mapping/MultiAdaptiveBeamMapping.inl#L371-L407)），
   但它只在 `isBarycentricMapping == true` 时被调用；当前场景没有调用
   `setBarycentricMapping()`，因此该逻辑不生效。即便生效，它也只是决定“这个碰撞点归哪根器械”，
   不是给该点设置接触半径。

**结论**：多器械共享同一套碰撞点/线，且碰撞图元没有半径属性；不同器械/不同截面无法在碰撞层独立表示。

### 2.3 `PointCollisionModel` / `LineCollisionModel` / `LocalMinDistance`

- `PointCollisionModel(proximity=0.0, group=1)`：碰撞图元是 `CollisionDOFs` 的**点**，位于梁中心线。
- `LineCollisionModel(proximity=0.0, group=1)`：碰撞图元是相邻碰撞点之间的线段，位于梁中心线。
- vessel 侧：
  - `TriangleCollisionModel`：管腔表面三角形；
  - `LineCollisionModel`：管腔网格的**边**。
- `LocalMinDistance` 明确列出：

  - 支持：Cube/Cube、Sphere/Sphere、Sphere/Point、Point/Point、**Line/Line**、**Line/Point**、
    Line/Sphere、**Triangle/Point**、Triangle/Sphere、Ray/Triangle、Ray/Sphere
  - **忽略：Triangle/Line、Triangle/Triangle、Ray/Point、Ray/Line**
    （[LocalMinDistance.h:37-56](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/include/Sofa.Component.Collision.Detection.Intersection/sofa/component/collision/detection/intersection/LocalMinDistance.h#L37-L56)）

  因此实际存在的接触通道是：

  | 通道 | 是否有效 | 生产是否统计 |
  |---|---|---|
  | vessel Triangle ↔ instrument Point | **有效** | 是（`vessel_contact_listener`） |
  | vessel Triangle ↔ instrument Line | **无效**（ignored pair） | 是（`vessel_line_contact_listener`，恒 0） |
  | vessel Line ↔ instrument Point | **有效** | **否** |
  | vessel Line ↔ instrument Line | **有效** | **否** |

  生产日志里的 `n_contacts_line=0` 只证明 Triangle–Line 无效，不能证明“没有线接触”。
  本轮运行中，未监控的 **Vessel-Line ↔ Instrument-Line** 在完整模型保持段为 **19–65 个接触**
  （后段稳定在 60–65），是实际支撑的主力。

- `alarmDistance` 是“Proximity detection distance”，`contactDistance` 是
  “Distance below which a contact is created”
  （[BaseProximityIntersection.h:40-41](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/include/Sofa.Component.Collision.Detection.Intersection/sofa/component/collision/detection/intersection/BaseProximityIntersection.h#L40-L41)）。
  在本栈的运行中，0.15 mm 同时成为稳定中心线间隙（见第 3 节），即它等效于一个**全局碰撞皮肤**。
  这个皮肤作用于所有有效通道（Triangle–Point、Line–Point、Line–Line），不是某个通道专属。

### 2.4 半径传递链路

`JShaped.__post_init__()` 把外径转成半径：
`radius = straight_outer_diameter/2`，`radius_extremity = tip_outer_diameter/2`
（[jshaped.py:55-86](file:///data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/device/jshaped.py#L55-L86)）。
脑血管生产配置：导丝远端 0.203 mm / 近端 0.305 mm；导管远端 0.50 mm / 近端 0.90 mm
（[cerebrovascular.py:170-256](file:///data1/wangtao/lerobot_training/endovascular/repositories/stEVE_bench/eve_bench/cerebrovascular.py#L170-L256)）。

| 半径参数 | 实际去向 | 是否进入碰撞 |
|---|---|---|
| `radius`（直段） | `WireRestShape.radius`（力学截面）、`WireBeamInterpolation.radius`（力学截面/`getBeamSection` 回退）、`Edge2QuadTopologicalMapping.radius`（可视化） | **否** |
| `radius_extremity`（尖端） | `WireRestShape.radiusExtremity`（力学截面） | **否** |
| `inner_radius` / `inner_radius_extremity` | **没有传给 `WireRestShape`**（`sofabeamadapter.py` 的 `WireRestShape` 参数表里没有 `innerRadius`） | **否**（力学上也是实心截面） |
| `num_edges_collis` | 碰撞拓扑的点数/间距 | 只决定“多少个点”，不决定半径 |
| `PointCollisionModel.proximity` | 固定 0.0 | 是，但为 0 |
| `LineCollisionModel.proximity` | 固定 0.0 | 是，但为 0 |
| `LocalMinDistance.contactDistance` | 固定 0.15 mm | **是（全局皮肤）** |

力学侧确认：`AdaptiveBeamForceFieldAndMass` 优先从 `WireRestShape::getInterpolationParam()`
读取 `_A/_Iy/_Iz/_J`，该函数按 `x_curv <= straightLength` 选择 `radius`，否则选择
`radiusExtremity`（[WireRestShape.inl:248-269](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/engine/WireRestShape.inl#L248-L269)、
[WireRestShape.inl:464-508](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/engine/WireRestShape.inl#L464-L508)、
[AdaptiveBeamForceFieldAndMass.inl:512-529](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/plugins/BeamAdapter/include/BeamAdapter/component/forcefield/AdaptiveBeamForceFieldAndMass.inl#L512-L529)）。
所以尖端/近端半径**在力学上**被区分，但在**碰撞上**没有。

另外两处相关不一致（源码确认，非本轮修复项）：

1. 可视化 `Edge2QuadTopologicalMapping` 只传 `radius=device.sofa_device.radius`（直段半径），
   没有传 `radius_extremity`，因此渲染出的尖端也是直段半径，不是真实远端半径
   （[sofabeamadapter.py:543-551](file:///data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py#L543-L551)）。
2. 导丝/导管的内径没有进入 `WireRestShape`，BeamAdapter 按实心圆截面计算 `A/I/J`；
   Marathon 1.5F 的 0.33 mm 内腔在力学上不存在。这是力学/刚度问题，不是碰撞问题。

---

## 3. 最小物理验证

### 3.1 场景

- 管腔：直段 8 mm → 90° 圆弧弯（弯曲半径 3 mm）→ 直段 8 mm；管腔半径 **0.8 mm**；
  96 周向分段、0.2 mm 轴向采样；法向指向管腔内部（与脑血管碰撞网格一致）。
- 器械：均匀直线截面，长度 60 mm，碰撞采样 2 条/mm（点间距 0.5 mm），
  梁采样 0.6 条/mm（材料节点间距 ≈1.667 mm）。
  - 导丝：外径 0.203 mm（r=0.1015），E_tip=423600、E_straight=83700（生产值）。
  - 微导管：外径 0.50 mm（r=0.25），E=79400（生产值）。
- 插入：插入点 `(-2, 0, 0)`，方向 `+x`，以 10 mm/s 推进 20 mm，然后零速保持 12 个环境步。
  每个环境步 44 个 3 ms 子步（与 7.5 Hz 影像频率一致）。
- 全部接触/求解参数与生产基线完全一致。
- 额外监听：`vessel Line ↔ instrument Point`、`vessel Line ↔ instrument Line`。
- 消融（仅诊断，不改生产代码）：
  - `wire_bent_noline_v1`：关闭 vessel `LineCollisionModel`；
  - `wire_noinstline_v1`：关闭 instrument `LineCollisionModel`。

### 3.2 结果

| 指标 | 导丝（OD 0.203） | 微导管（OD 0.50） |
|---|---|---|
| 首次出现接触时的最小中心线间隙 | 0.15051 mm | 0.15052 mm |
| 首次接触通道 | Triangle–Point=2, Line–Point=1 | Triangle–Point=2, Line–Point=1 |
| 前一个记录步的最小间隙 | 0.52816 mm | 0.52816 mm |
| 保持段最小间隙（12 步） | 0.14983 – 0.15018 mm | 0.14881 – 0.15018 mm |
| 保持段平均间隙 | **0.15003 mm** | **0.14993 mm** |
| Triangle–Point 接触数（保持段） | 12–18（稳定 16） | 14–18（稳定 16） |
| Triangle–Line 接触数 | 0 | 0 |
| **Vessel-Line ↔ Instrument-Line** | **19–65（稳定 60–63）** | **28–65（稳定 62–65）** |
| Vessel-Line ↔ Instrument-Point | 0–5 | 0–4 |
| 中心线穿出管壁的点数 | 0 | 0 |
| 点间弦穿透（本几何） | 0 mm | 0 mm |
| 器械真实半径 | 0.1015 mm | 0.2500 mm |
| 真实截面与壁面的关系 | **间隙 +0.0485 mm** | **穿透 −0.1001 mm** |

![clearance](results/fig_clearance.png)

图：两例的最小中心线间隙都在 xtip≈14.62 mm 处从 0.528 mm 直接落到 0.15 mm，随后稳定在
0.150 mm；与器械真实半径（0.1015 / 0.25 mm）无关。两条曲线完全重合，图中用不同线宽区分。

### 3.3 消融结果（关键）

| 模型 | 首次接触 | 保持段最小间隙 | 出壁点数 | 保持段接触通道 |
|---|---|---|---|---|
| 完整（Triangle+Line 两侧） | 0.1505 mm | +0.1500 mm | 0 | Point-Tri 16, Line-Point 2–4, **Line-Line 60–63** |
| 关闭 vessel Line | 0.1504 mm | **−7.81 mm** | 20 | Point-Tri 0, Line-Point 0, Line-Line 0 |
| 关闭 instrument Line | 0.1505 mm | **−7.81 mm** | 20 | Point-Tri 0, Line-Point 0, Line-Line 0 |

解释：

1. **点通道触发但撑不住。** 首次接触（xtip≈14.62 mm）由 Triangle–Point（2 个点）和
   Vessel-Line ↔ Instrument-Point（1 个）触发，间隙为 0.1505 mm；但下一步梁继续推进时，
   仅靠 1–2 个点级约束无法约束 40 mm 长的柔性梁，导丝在弯道穿壁。
   完整模型中 Line/Line 通道在下一步（insert_11）出现 8 个接触，
   随后增长到 60–65 个，分布在整个弯道段，才把梁稳定在 0.15 mm。
2. **生产日志低估了接触活动约 4–5 倍。** 完整模型中 Triangle–Point 只有 16 个，
   但 Line/Line 有 60–65 个；生产 `n_contacts_line=0` 完全看不到后者。
   任何用 `n_contacts_point` / `n_contacts_line` 判断“接触是否发生/是否足够”的分析都会失真。
3. **0.15 mm 是组合约束的结果，但仍是全局皮肤。**
   Triangle–Point、Line–Point、Line–Line 都使用同一个 `contactDistance=0.15`；
   稳定间隙 0.1500 mm 是三者共同作用的稳态，不是某个通道的物理半径。
4. **三条通道都进入约束求解（LCP 直接验证）。** 在同一场景的复跑最终保持步，
   `ContactListener` 计数为 Triangle–Point=20、Vessel-Line ↔ Instrument-Line=76、
   Vessel-Line ↔ Instrument-Point=5，合计 101 个接触；同一时刻 LCP 打印
   **303 constraints = 3 × 101**（每个摩擦接触 3 个约束）。
   这证明 Line/Line 和 Line/Point 不只是被监听器记录，而是确实参与了接触约束；
   生产日志只统计其中的 Triangle–Point 部分。接触集在不同复跑间会有波动
   （本目录主 run 的保持段 Line/Line 为 60–65，复跑最终步为 76），但通道结构和量级一致。

### 3.4 解读

1. **0.15 mm 是全局皮肤，不是器械半径。**
   源码把 `contactDistance` 定义为检测阈值；运行中它同时是约束保持的中心线间隙。
   `ContactListener.getDistances()` 在稳定段约为 0（|d| < 0.02 mm），而几何中心线间隙是
   0.150 mm，说明该 0.15 mm 是接触面偏移/检测裕量，不是穿透量。
2. **导丝被轻微高估。** 真实 r=0.1015 < 0.15，模型让导丝中心线停在 0.15 mm，
   因此导丝外表面与壁面还有 0.0485 mm 的虚假间隙；在 0.8 mm 半径管腔中这是 6% 管径。
3. **微导管被明显低估。** 真实 r=0.25 > 0.15，模型允许中心线停在 0.15 mm，
   真实外表面已经穿出管壁 **0.100 mm**（40% 导管半径；在 0.3 mm 半径的小分支中
   相当于 2 倍的可用径向余量）。这正是“可视化看起来贴壁/穿壁，但 ContactListener 没报接触”的物理解释。
4. **弦穿透在本几何为 0，但不能外推。** 导丝在 90° 弯中贴的是**外壁**，相邻碰撞点弦向内凹，
   不会切外壁，所以实测弦穿透为 0。真正的盲区是 Line/Line 不覆盖的**三角面内部**，
   在脑血管网格（中位边长 0.648 mm）的小分支中仍可能发生。

---

## 4. 自适应节点切换验证

### 4.1 实验

- 直管（半径 0.8 mm），无接触；导丝直线截面，长度 60 mm；
- 每环境步进给 **0.2 mm**（v = 0.2 / (44×0.003) = 1.515 mm/s），共 **100 次脉冲**（20 mm）；
- 记录：`xtip`（材料进给）、`indexFirstNode`、活动梁节点数、实际尖端位置、
  活动链空间弧长、活动碰撞点数、接触数。

### 4.2 结果

- 100 次脉冲，材料进给 `Δxtip` 每次严格 **0.2000 mm**。
- 发生 **12 次**梁节点激活，脉冲序号：
  `7, 16, 24, 32, 41, 49, 57, 66, 74, 82, 91, 99`
  （间距 8–9 次脉冲，与梁材料间距 1.667 mm / 0.2 mm ≈ 8.3 一致）。
- 实际尖端位移（空间）：
  - 全程均值 **0.1980 mm**，标准差 0.0112 mm；
  - 初始瞬态最小 0.1024 mm（前几个脉冲，梁刚从基座建立）；
  - 稳定后 0.1997–0.2000 mm；
  - **激活步**：0.1990–0.2000 mm（与非激活步无差异，未见跳变）。
- 每次激活时，新的近端节点位于插入点（到插入点距离 0），即从上一时刻的固定位置连续进入仿真；
  没有观察到位置突变。
- 碰撞点激活约每 2.5 次脉冲一次（0.5 mm 间距），与梁节点激活（1.667 mm）**不同步**；
  两类激活互不耦合。
- material − spatial 差值：0.1976–0.3030 mm；稳定后恒为 **0.3030 mm**。

![node switch](results/fig_node_switch.png)

### 4.3 判定

- **节点激活本身是正常自适应离散**：DOF 数变化，但新节点由上一时刻位置插值初始化，
  实际尖端位移在激活步没有超过材料进给的异常跳变。
- **但 material 弧长/活动弧长不能当作真实进给**：材料进给每次 0.2 mm，
  实际尖端位移在初始阶段只有 0.10 mm，稳定后也有约 0.30 mm 的恒定 material−spatial 偏移。
  原实验如果直接用“活动弧长变化”作为进给量，会系统性高估真实推进。
- **限制**：本实验是直管无接触，不能完全排除“接触约束 + 节点激活”耦合下的瞬态；
  弯管两例中跨了 12–14 次梁节点激活，间隙序列没有出现跳变（0.8 → 0.528 → 0.150 平滑过渡），
  支持“接触下也未观察到明显不连续”的判断，但没有做逐子步隔离。

---

## 5. 审计结论表

| 项目 | 结论 | 证据级别 |
|---|---|---|
| 0.15 mm 的含义 | LMD `contactDistance`，全局检测阈值；运行中表现为所有有效通道与壁面之间的稳定中心线间隙（0.1500 mm） | 源码 + 运行 |
| 导丝尖端半径参与碰撞 | 否 | 源码 + 运行 |
| 导丝近端半径参与碰撞 | 否 | 源码 |
| 导管尖端/近端半径参与碰撞 | 否 | 源码 + 运行 |
| 尖端与近端在碰撞上可区分 | 否（所有图元共享 0.15 mm） | 源码 + 运行 |
| 尖端与近端在力学上可区分 | 是（`WireRestShape` 按 `x_curv` 选 `radius`/`radiusExtremity`） | 源码 |
| 多器械独立半径 | 否（一套共享 Point/Line 模型，无半径属性） | 源码（未跑双器械对照） |
| Triangle–Line 有效 | 否（LMD ignored pair；运行 0） | 源码 + 运行 |
| Triangle–Point 有效 | 是（稳定 16） | 运行 |
| Vessel-Line ↔ Instrument-Line 有效 | **是（稳定 60–65），生产未统计** | 源码 + 运行 |
| Vessel-Line ↔ Instrument-Point 有效 | 是（0–5，生产未统计） | 源码 + 运行 |
| 生产 `n_contacts_line` 是否完整 | **否（只统计 Triangle–Line，漏掉 Line–Line/Line–Point）** | 源码 + 运行 |
| 仅靠点通道能否支撑梁 | **否**（消融：穿壁 7.8 mm、20 点出壁） | 运行 |
| 点间梁段碰撞 | 部分：Line/Line 覆盖梁段 vs vessel 边；**不覆盖三角面内部** | 源码 + 运行 |
| 面内漏检风险（脑血管网格） | 中位边长 0.648 mm、p95 1.788 mm；小分支仍有约 0.1 mm 级风险 | 网格统计 + 几何推断 |
| 自适应节点激活 | 正常离散，无位置跳变 | 运行（直管；接触下未逐事件隔离） |
| material 弧长 = 真实进给 | 否（稳定多约 0.303 mm） | 运行 |
| 可视化半径 | 恒为直段半径，尖端不收缩 | 源码 |
| 内径/中空截面 | 未传入 `WireRestShape`，按实心截面计算 | 源码 |

---

## 6. 最小修复建议（下一阶段，本轮未实施）

### 6.1 最高优先级、最小改动

**把器械侧 `PointCollisionModel` 替换为 `SphereCollisionModel`，为每个碰撞点填入其局部真实外半径；
同时把 `LocalMinDistance.contactDistance` 从 0.15 mm 降到纯数值检测裕量（建议 0.02–0.05 mm）。
保留两侧 `LineCollisionModel`。**

为什么必须同时做两件事：

- 当前稳定间隙 0.15 mm 主要由 **Line/Line** 通道维持（60–65 个接触），不是点通道；
  如果只加球、不降 `contactDistance`，Line/Line 仍会把中心线按 0.15 mm 顶住，
  球半径不会生效。
- 如果只降 `contactDistance`、不加球，中心线会贴到约 0.02 mm，导管穿壁反而更严重。
- 球半径 `r` + 小裕量 `margin` 后，球–三角接触的稳定间隙为 `r + margin`；
  Line/Line 的稳定间隙为 `margin`，小于 `r + margin`，因此**球约束占主导**，
  Line/Line 退化为梁段–vessel 边的安全网，不会再覆盖球半径。
- 消融实验已经证明：不能把 Line/Line 通道删掉来换球（仅点通道会穿壁 7.8 mm）；
  正确做法是保留 Line/Line，但把它的全局皮肤降到小于球半径的数值裕量。

`SphereCollisionModel` 的 `radius` 是 `Data<VecReal>`，支持**逐点半径**
（[SphereModel.h:162](file:///data1/wangtao/lerobot_training/endovascular/sofa/SOFA_v23.06.00_Linux/include/Sofa.Component.Collision.Geometry/sofa/component/collision/geometry/SphereModel.h#L162)）；
Sphere/Triangle 是 `LocalMinDistance` 明确支持的图元对。

伪代码（仅示意，本轮未写入生产代码）：

```python
# CollisionModel 子节点
beam_collis.addObject(
    "SphereCollisionModel",
    name="instrument_spheres",
    radius=radius_per_collision_point,   # VecReal，长度 = numSeg + 1
    group=1,
)
```

半径填充规则（每个 `AnimateBegin` 或每个环境步）：

- 由 `interventionalRadiologyCollisionControls()` 得到的每个碰撞点局部材料坐标 `x_local`；
- 单器械：`r = radius_extremity if x_local > straight_length else radius`；
- 双器械：按该点所属器械取对应 `radius/radius_extremity`；若两点/两器械重叠，
  取 `max(r_i, r_j)` 或“可见器械”的半径（需要明确规则）；
- `contactDistance` 设为 0.02–0.05 mm 的纯检测裕量；`alarmDistance` 保持 0.5 mm；
- 保留 vessel 和 instrument 的 `LineCollisionModel`，不要再依赖 0.15 mm 皮肤。

预期效果（按 `standoff = r_local + contactDistance`）：

| 器械 | 当前 standoff | 修复后（margin=0.02） | 与真实半径的关系 |
|---|---|---|---|
| 导丝远端 r=0.1015 | 0.1500 | 0.1215 | 仍有 0.02 mm 数值裕量，不再有 0.0485 mm 虚假间隙 |
| 微导管远端 r=0.25 | 0.1500 | 0.2700 | 消除 0.100 mm 穿壁，保留 0.02 mm 数值裕量 |
| 导丝近端 r=0.1525 | 0.1500 | 0.1725 | 近端锥度得到表达 |

验收方式：重跑本目录的 `wire_bent_v2` / `cath_bent_v2`，稳定间隙应分别落到
≈0.1215 mm 与 ≈0.2700 mm（而不是 0.1500 mm）；Line/Line 接触应显著减少
（因为 `contactDistance` 变小），但不应完全消失；出壁点数保持 0。

### 6.2 不建议的“快速修复”

- **不要只把 `contactDistance` 改成 0.25 mm**：会让导丝被高估到 0.25 mm（比真实 0.1015 大 2.5 倍），
  Line/Line 接触数暴增，求解规模上升，且仍无法表达双器械/锥度。
- **不要只加球、不降 `contactDistance`**：Line/Line 的 0.15 mm 皮肤会覆盖球半径，修复无效。
- **不要删除 Line/Line 通道**：消融实验证明点通道单独会穿壁 7.8 mm。
- **不要 clamp DOFs.position 或加几何安全层**：会掩盖物理不一致，破坏约束/映射一致性。
- **不要改 J-tip、刚度或控制器**：本轮已确认它们不是碰撞半径缺口的根因。

### 6.3 修复后的残余限制

- Line/Line 只覆盖梁段 vs vessel **网格边**，不覆盖三角面内部；球模型也不覆盖面内。
  脑血管碰撞网格中位边长 0.648 mm、p95 1.788 mm，小分支（R≈0.3 mm）中
  面内漏检仍可能达到约 0.1 mm 量级，与导丝半径相当。
  第二阶段的选项是加密 vessel 碰撞网格 / 加密器械碰撞点 / 引入连续碰撞（CCD；
  SOFA v23.06 不具备 TightInclusion CCD）。
- 双器械重叠点的半径归属规则需要明确；本轮未跑双器械运行对照。
- 内径仍未进入力学截面；若后续关心导管弯曲刚度，需要单独修正
  `innerRadius/innerRadiusExtremity` 的传递（本轮禁止修改刚度，故只记录）。

---

## 7. 复现

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
export DISPLAY=:99   # Xvfb :99 需已运行

# 1) 碰撞截面两例（各约 1 分钟级）
python diagnostics/sofa_physics_validation_v1/run_device_case.py \
    --case wire_bent_v2 --device wire --tube bent --insert-mm 20 --hold-steps 12
python diagnostics/sofa_physics_validation_v1/run_device_case.py \
    --case cath_bent_v2 --device catheter --tube bent --insert-mm 20 --hold-steps 12

# 1b) 消融（仅诊断）
python diagnostics/sofa_physics_validation_v1/run_device_case.py \
    --case wire_bent_noline_v1 --device wire --tube bent --insert-mm 20 --hold-steps 12 \
    --disable-vessel-lines
python diagnostics/sofa_physics_validation_v1/run_device_case.py \
    --case wire_noinstline_v1 --device wire --tube bent --insert-mm 20 --hold-steps 12 \
    --disable-instrument-lines

# 2) 0.2 mm 脉冲节点切换
python diagnostics/sofa_physics_validation_v1/run_node_switch_case.py \
    --case node_switch_v1 --pulses 100

# 3) 汇总与图
MPLCONFIGDIR=/tmp/mpl_sofa_val python diagnostics/sofa_physics_validation_v1/analyze.py
```

产物：

- `results/wire_bent_v2.json` / `.npz`
- `results/cath_bent_v2.json` / `.npz`
- `results/wire_bent_noline_v1.json` / `.npz`
- `results/wire_noinstline_v1.json` / `.npz`
- `results/node_switch_v1.json` / `.npz`
- `results/summary.csv`
- `results/fig_clearance.png`
- `results/fig_node_switch.png`
- `results/tube_bent.obj` / `tube_straight.obj`

---

## 8. 限制与未验证项

1. **双器械运行对照未做**：“共享碰撞模型无法独立表示半径”的结论来自源码
   （一套 `PointCollisionModel`/`LineCollisionModel`、无半径属性、`addBaryPoint`
   仅在 barycentric 模式生效）；没有在本轮跑导丝+导管同时在场的短场景。
2. **LMD 内部公式未逐行核对**：安装包只提供头文件与二进制库，没有
   `LocalMinDistance.cpp`。0.15 mm 作为稳定间隙是**运行观测**（两例、两种半径、24 个保持步），
   与头文件“distance below which a contact is created”一致，但“约束目标严格等于 contactDistance”
   的精确实现未从源码逐行确认。
3. **消融改变了碰撞模型**：`--disable-vessel-lines` / `--disable-instrument-lines`
   只在本诊断目录的临时场景里设置 `active=False`，不修改生产代码；它用于证明
   “仅点通道不足”，不代表推荐的最终模型（推荐模型是球 + 保留线）。
4. **弯管几何是理想化圆管**：没有分叉、薄隔、真实血管的曲率突变。
   点间弦穿透在本几何为 0，不能外推到 branch_37 的小分支/分叉。
5. **接触下的节点激活未逐子步隔离**：弯管两例跨了多次节点激活且间隙平滑，
   但没有像直管实验那样按激活事件做统计对照。
6. **本轮没有评估**：穿壁修复后的导航成功率、SAC 训练、branch_116 进入能力。
   这些按约束留到下一阶段。
7. **历史诊断口径需要修正**：此前 branch_37 诊断中的 `n_contacts_point` / `n_contacts_line`
   只覆盖 Triangle–Point / Triangle–Line；Vessel-Line ↔ Instrument-Line（以及 Line–Point）
   未统计，且在本轮被证明是支撑主力。因此“线接触恒为 0”“有效通道只有 Triangle–Point”
   的旧结论不成立。涉及“接触是否足够/是否失效”的历史判断需要按新的四通道口径重新解读；
   纯几何轨迹结论（位置、弧长、分支）不受影响，不必重跑全部实验。

---

## 9. 总体结论

- 当前生产栈的碰撞几何与器械真实截面**不一致**：所有器械都是“中心线 + 0.15 mm 全局皮肤”。
  导丝被轻微高估，微导管被明显低估（0.10 mm 穿壁）。
- 器械半径确实进入了力学与可视化链路，但没有进入碰撞链路；
  多器械共享无半径的点/线碰撞模型，无法独立表达导丝/导管或尖端/近端截面。
- **接触通道的真实结构**：Triangle–Line 无效；Triangle–Point 有效但只提供 16 个约束；
  Vessel-Line ↔ Instrument-Point 有效（0–5）；Vessel-Line ↔ Instrument-Line 有效且是支撑主力
  （60–65），但**生产日志没有统计它**。仅靠点通道的消融会让导丝穿壁 7.8 mm。
- 0.2 mm 进给引起的活动节点数变化是**正常自适应离散**，没有观察到非物理跳变；
  但 material/活动弧长比真实尖端位移稳定多约 0.303 mm，不能当作真实进给。
- 下一阶段优先级最高的最小修复是：**逐点半径 `SphereCollisionModel` +
  把 `contactDistance` 降到 0.02–0.05 mm 的纯数值裕量，保留 Line/Line 作为面–边安全网**。
  修复后必须用本目录同一套两例 + 消融回归，确认：
  1）稳定间隙从 0.1500 mm 变为 `r_local + margin`；
  2）出壁点数仍为 0；
  3）Line/Line 接触数下降但没有完全消失；
  4）再评估小分支/三角面内部的残余风险。
