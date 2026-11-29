# 脑血管双器械仿真工程：底层独立审计与工程收口（v1）

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 审计目录：`diagnostics/engineering_audit_v1/`（本文件、`scripts/`、`results/`）
- 日期：2026-11-28
- 运行时：SOFA `v23.06.00`（本地安装）+ BeamAdapter `origin/v23.06 @ 6ec25b6` + stEVE / stEVE_bench / stEVE_rl
- 本轮约束：未启动 SAC、未重跑 Round 1–5 长程轨迹、未做参数扫描、未修改任何物理参数

---

## 0. 结论摘要（先给判断，后给证据）

1. **当前仿真架构整体是合理的**：BeamAdapter 单梁 + 逐点外半径球包络 + SOFA 离散近距接触（LMD）+ LCP 约束修正 + 独立几何安全评价。这条链路在真实数据上被证明“能产生接触、能产生机械修正”。不需要更换框架，也不需要重写双器械有限元。
2. **真正的底层缺陷是“碰撞覆盖不完整”，不是参数不对**：SOFA v23.06 的 `LocalMinDistance` 对 `Triangle–Sphere` 和 `Line–Sphere` 都要求“球心在三角面/棱段上的投影落在图元**内部**”。因此**网格顶点正上方是结构性接触盲区**。当前碰撞网格局部边长均值 0.467 mm（最大 0.973 mm），而导丝半径只有 0.1015 mm —— 盲区尺寸是器械半径的 4.6–9.6 倍。
3. 最新一次失败（77.83 mm 处尖端下沉 28 µm）**就是该盲区的直接后果**：用 v23.06 精确交集公式在真实网格上复算，失败前一帧尖端球在 Triangle/Line 两条通道上**接触数 = 0**，尽管真实间隙只有 +0.0205 mm；失败帧才落到唯一一个投影在面内的三角形内。**不是 LCP 不收敛，不是映射不同步，不是单位错误。**
4. 修复**已实施**：给血管侧补回 `PointCollisionModel`（顶点通道），使用 SOFA 原生 `Sphere–Point` 交集——它没有投影内约束，只用顶点法向锥过滤。同一失败帧复算：顶点通道给出 8 个接触、最小值 −0.0475 mm；失败前一帧给出 8 个接触、最小值 +0.0005 mm（正好贴在 0.02 mm 接触皮上）。代价是窄相候选对数 +20%。
5. **规划 ESDF 不能用于物理碰撞**：它是 6 邻域 BFS 的**城市街区距离**、体素 0.1388 mm、只在 2 mm 带内为正、带外常数 −0.5 mm。对照真实网格实测：中位误差 −0.14 mm（系统性低估净空），p95 0.31 mm，最大 0.37 mm。
6. **碰撞网格的“位置精度”合格，“离散尺度”不合格**：OBJ 顶点到原始 3.64M 面 STL 的最大距离 0.0148 mm，沿已插入路径的壁距差最大 0.028 mm；但局部三角边长从 0.163 mm 放大到 0.467 mm（2.9×），边相邻二面角 p95 从 21.5° 放大到 33.4°。
7. **还有一处会静默毁掉一切的配置风险**：`mirage_marathon_v1`（2 edges/mm）与 `sphere_line` 配对时，相邻碰撞球间距 0.5 mm、球径仅 0.203 mm，包络中间有 ~0.3 mm 空洞，器械可整体穿过血管壁。该配对在训练入口里仍是默认值。本轮已加硬校验拒绝该配对。
8. **训练入口当前是“死”的**：`MechanicalThrombectomy_train.py` 默认 `--physics-profile production_point_line_v1`，而 `load_physics_profile` 已禁止该 profile（除非设置 `EVE_ALLOW_LEGACY_POINT_LINE=1`）。即默认参数一启动就抛异常。这不是物理问题，是入口治理问题。

---

## 1. 真实物理架构与调用链

以生产/研究实际运行入口为准（不是诊断脚本）：

```
data/brain/raw/brain_vascular.stl (3,636,992 面, mm)
        │  复制 + SHA256 校验（不跨工程运行时依赖）
        ▼
data/brain/asset_manifest.json  ──► brain_assets.scene_paths(verify=True)
        │                              （拒绝绝对路径/.. /回退/别名）
        ▼
repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj (181,848 面 / 90,926 顶点)
        │
        ├─ eve.intervention.vesseltree.FromMesh  ──► 分支中心线 / 半径 / 插入点
        │
        └─ SOFA 场景（diagnostics/.../candidate_env/sofabeamadapter_v33.py::_add_vessel_tree）
             MeshOBJLoader → MeshTopology → MechanicalObject(Vec3d)
             TriangleCollisionModel(bothSide=False) + LineCollisionModel + 【本轮新增】PointCollisionModel
                     ▲ 静态、simulated=False

设备侧（同一根梁）：
  eve.intervention.device.JShaped  →  WireRestShape(rest shape/半径/E/beam 密度/碰撞密度)
        ▼
  InstrumentCombined 节点
     EulerImplicitSolver(rayleigh 0.2/0.1) → BTDLinearSolver
     MechanicalObject "DOFs"(Rigid3d, 367 个节点)
     WireBeamInterpolation × 2（导丝/导管，共享同一 DOF 链）
     AdaptiveBeamForceFieldAndMass × 2
     InterventionalRadiologyController(xtip, rotationInstrument, startingPos)
     LinearSolverConstraintCorrection(wire_optimization=true)
     FixedConstraint(0) + RestShapeSpringsForceField(1e8)
        ▼
  CollisionModel 子节点
     DiagMultiAdaptiveBeamMapping（本地 C++ 插件，继承 MultiAdaptiveBeamMapping）
        · AnimateBegin：基类重算 _xPointList/_idm → adjustBoundaryPoints()
          → rebuildSubMappings() → 导出 xPointListOut/idInstrumentOut
          → updateSphereRadii()（按覆盖关系取最大外半径，写 SphereCollisionModel.listRadius）
     LineCollisionModel(instrument_lines) + SphereCollisionModel(instrument_spheres, 3002 点)

接触与求解（root）：
  FreeMotionAnimationLoop
    → AnimateBeginEvent（上面映射更新）
    → computeFreeMotion（积分到 freePosition）
    → CollisionDetection（在 **free** 位置上做检测；LMD 近距 + BVH 窄相）
    → LCPConstraintSolver(mu=0.1, tol=1e-4, maxIt=3000, build_lcp=False) + FrictionContactConstraint
    → propagateDx → projectPositionAndVelocity
        ▼
  独立几何安全评价 vessel_safety_v2（自带 BVH，对球/胶囊逐点查真最近点，与 SOFA 解耦）
        ▼
  规则控制器（dual_controller / controller）→ 动作 [v_axial, ω_roll]
```

**核查结论（调用链层面）**

| 检查项 | 结果 | 证据 |
|---|---|---|
| 是否存在多套互相冲突的物理配置 | **存在，已处理**：`device_profile` 有 `simplified_research_v1`(10/mm, 等径 0.203) 与 `mirage_marathon_v1`(2/mm, 0.203/0.305) 两套；训练入口默认 mirage + 被禁的 point_line | `config/device_profile.json`、`MechanicalThrombectomy_train.py:148-160` |
| 是否有多个历史实现被交叉调用 | **否**：研究基线唯一入口是 `candidate_env/scene.build_scene`，它硬性要求 `sphere_line` + `contactDistance=0.02` | `candidate_env/scene.py:91-101` |
| 是否有错误路径加载 / 隐式 fallback | **否**：`brain_assets` 拒绝绝对路径、`..`、越界、文件名搜索；路径集拒绝 smoothed→raw 回退 | `eve_bench/brain_assets.py:81-90`，`pathfinder.py` |
| 候选代码是否实际生效 | **是**：`DiagMultiAdaptiveBeamMapping` 由本地 `.so` 提供，`SOFA_PLUGIN_PATH` 在模块 import 时注入；**必须**在 import 任何 Sofa 插件之前 import `scene`/`sofabeamadapter_v33` | `sofabeamadapter_v33.py:47-50`（本轮烟测踩到过该顺序陷阱） |
| Python 与 C++ 状态是否一致 | **半径一致**；**xPointList 的 Python 重建与 C++ 实值不一致**（失败帧差 12.71 mm、id 差 1 个） | `failure_frames.npz:info_json.mapping_consistency` |
| 单位是否正确 | mm-kg-s；E 以 kPa 传入（=1e3 Pa），与 stEVE 自身 `JShaped` 默认（17e3/80e3）同一约定；ESDF 以 **m** 存储（读用必须 ×1000） | `device_profile.py:209` 注释、`data/brain/processed/meta.yaml` |
| 旧模型是否被默认加载 | **是（入口缺陷）**：训练 `--physics-profile` 默认 `production_point_line_v1`，该值已被 `load_physics_profile` 硬拒 → 默认启动即异常 | `cerebrovascular.py:94-101`，`MechanicalThrombectomy_train.py:152-160` |
| 诊断记录与真实运行状态是否一致 | **是**：`xPointListOut` / `idInstrumentOut` / `listRadius` 均由 C++ 在 `AnimateBegin` 同一时刻导出，安全评价直接用这批数据 | `DiagMultiAdaptiveBeamMapping.cpp:381-401` |

---

## 2. 血管环境表示核查

### 2.1 原始 STL

- 三角面 3,636,992；单位 mm；`world_head` 坐标系；`asset_manifest` 记录 SHA256 `097f3d33…`。
- 局部（失败点 1 mm 内）三角边长：均值 **0.163 mm**，p95 0.275 mm，最大 0.370 mm。
- 边相邻二面角（0.5 mm 内）：均值 6.16°，p95 **21.50°**，最大 28.22°；>20° 占 6.7%，>40° 占 0%。
  → **原始 STL 本身就存在法向变化，但不是退化噪声**（1 mm 内 >40° 仅 0.2%）。

### 2.2 原始 STL 与当前碰撞 OBJ 的对照

| 指标 | 原始 STL | 碰撞 OBJ | 结论 |
|---|---|---|---|
| 三角面数 | 3,636,992 | 181,848 | 95% 减面 |
| 失败点 1 mm 内三角边长 均值 / p95 / max | 0.163 / 0.275 / 0.370 mm | **0.467 / 0.824 / 0.973 mm** | 放大 2.9× |
| 失败点 0.5 mm 内边相邻二面角 均值 / p95 / max | 6.16 / 21.50 / 28.22° | **10.85 / 33.41 / 37.52°** | p95 放大 1.55× |
| OBJ 顶点到 STL 的距离 均值 / p95 / max | — | 0.0052 / 0.0114 / **0.0148 mm** | 位置高保真 |
| 沿已插入 60 点路径的壁距差 (OBJ−RAW) 均值 / p95 / max\|·\| | — | −0.0011 / 0.0069 / **0.0284 mm** | 有效管腔未被改变 |
| 失败点最近距离 | 0.076101 mm | 0.073217 mm | 差 2.9 µm（同一局部几何） |

**结论**：减面**没有**明显改变有效管腔（≤0.03 mm ≈ 0.15× 器械直径），但**显著放大了离散尺度与局部法向变化**。在 LMD 的“投影必须在图元内部”判据下，离散尺度直接决定接触盲区大小，所以“位置精度合格”不等于“碰撞质量合格”——这正是历史上“平均表面误差很小所以网格没问题”这一判断失效的原因。

### 2.3 距离场（ESDF）的真实数学含义

生成代码：`vascular_navigation/src/vascular_navigation/preprocessing/vessel_esdf_preprocess.py`

- `compute_inside_distance_band_vox_6n()`：在 `occupancy` 上做**六邻域 BFS**，距离以**体素步数**计 → 城市街区（L1）距离，非欧氏距离。
- `compute_esdf_band_inside_only()`：仅在 `inside` 且 `dist_vox ≤ 2 mm/voxel` 的带内为正；`wall = 0`；带外 inside 统一写 `+band_m = 2 mm`；`outside/unknown = −0.5 mm` 常数。
- 落盘单位 **m**（`esdf.npy` 5.0 GB / float32 / shape (922,1211,1079)；`meta.yaml: voxel=0.1388 mm`）。
- `meta.yaml` 自述：`BAND-ESDF: wall=0; inside within band is >0; outside/unknown is constant negative truncation`。

**对照真实三角网格的实测误差**（失败帧 124 个激活球心）：

| 量 | 结果 |
|---|---|
| 真实壁距范围 | 0.1215 – 1.4992 mm |
| ESDF 值范围 | 0.0000 – 1.5268 mm |
| 误差 (ESDF − true) 均值 / 中位 | **−0.1397 / −0.1384 mm**（系统性低估净空 1 个体素） |
| \|误差\| p95 / max | 0.3115 / 0.3711 mm |
| \|误差\| > 1 体素 的比例 | 51.6% |
| 带内饱和（≥2 mm）比例 | 0% |

→ 误差量级（0.14–0.37 mm）是导丝半径（0.1015 mm）的 **1.4–3.7 倍**。

### 2.4 三条路线的取舍

| 路线 | 可用性核查 | 结论 |
|---|---|---|
| A. 保留当前三角面碰撞 | 位置精度 ≤0.03 mm；缺顶点通道（已修）；单步 50 s（77 mm 插入时） | **保留**，补通道 |
| B. 用原始 STL 重生成更细的碰撞网格 | 会把局部边长从 0.47 mm 降到 ~0.16 mm，盲区缩小约 3×；面数上升到百万级，碰撞更慢 | 可选，仅在验收发现残余穿透不可接受时再做 |
| C. 用真正适合物理接触的 SDF | SOFA 23.06 **无**原生 SDF 碰撞/距离网格组件；现有 ESDF 是 L1 带截断场，不可用 | **不采用**（需自研碰撞模型，超出研究目标） |

补充：`NewProximityIntersection`（NPI，使用真最近点，可消除顶点盲区）在历史上已验证“首步长时间阻塞”而失败，本轮未重试（不在预算内），因此不作为推荐路径。

---

## 3. 器械力学与实际运动学核查

| 项 | 实际值 | 核查结论 |
|---|---|---|
| 导丝外径 | 0.203 mm（`simplified_research_v1` 全长等径；`mirage_marathon_v1` 近端 0.305） | 与厂商 0.008″=0.203 mm 一致 |
| 导管外径 | 0.50 mm（近端 0.90 未建模） | 与 Marathon 1.5F 标称一致 |
| 模拟长度 | 300 mm（两条） | 相对 78 mm 插入量足够 |
| E（导丝远端 / 近端） | 423.6 / 423.6 MPa（研究基线）；mirage 为 423.6 / 83.7 | 由 Synchro 14（0.36 mm/43 MPa）按 E·d⁴ 推算，**未标定**，但量级与 stEVE 默认（17/80 MPa 量级）一致 |
| 弯曲刚度 EI（导丝远端） | I=πd⁴/64=8.33e-5 mm⁴ → **EI=0.0353 N·mm²** | 2.5 mm 悬臂尖端刚度 ≈ 6.7 mN/mm，属真实 0.008″ 导丝量级 |
| J 形尖端 | R=2.0 mm / 72° / 弧长 2.513 mm（两器械） | 工程假设，非厂商几何；已在 profile 中标注 `engineering_assumption_not_manufacturer` |
| 梁离散 | 导丝 1.4/mm tip + 0.6/mm straight → 367 个 Rigid3d 节点 | 与 `RegularGridTopology nx=nx+1` 一致 |
| 碰撞采样 | 10 edges/mm → 3001 段 / 3002 点，间距 0.1 mm | 球半径 0.1015 → 相邻球重叠 50%，包络连续；**这是 sphere 模型的必要条件** |
| 姿态/插入定义 | `xtip` 为材料插入弧长；动作 = [v_axial, ω_roll]；`DOFs.position[::-1]` 取远端 | 与 `BeamInterpolation` 复算尖端一致（历史组件测试 1.1e-14 mm） |
| 覆盖关系 | 全局材料坐标 global = local + (xtip − length)；某点被多器械覆盖时取**最大外半径** | 失败帧实测：780 个激活球中 1 个归属导管（导管尖端边界点），其余归导丝；但 global∈[0,65.08] 的球半径被抬到 0.25（导管外径）→ 外层包络正确，内层导丝不产生虚假贴壁 |
| 尖端位置重建 | `InstrumentKinematics` 由 `BeamInterpolation` 重建，`tip_definition="beam_interpolation"` | 与 `CollisionDOFs[3001]` 一致（失败帧 0 误差） |

**共享梁的本质限制（必须写进论文的方法节）**：两条器械共用同一 DOF 链与同一梁形状。因此
1) 导丝与导管无法在空间上分离运动（只有"露出长度"不同）；
2) 导管前进会改变整根梁形状，从而拖动导丝尖端（历史已实测）；
3) 导管在碰撞层面只有 1 个独立归属点（其尖端），其余长度靠"最大半径覆盖"表达。

对“参考路径可执行性验证 + 协同推进时序”这类研究目标，该近似是**够用**的；对“器械间相互作用力”则不够用。这是一个适用范围声明问题，不是缺陷。

---

## 4. 碰撞与约束链路核查（证据分级）

### 4.1 几何与接触（已用真实数据证实）

失败帧（`results/round5_fix_full/failure_frames.npz`）+ 真实 OBJ，按 v23.06 源码公式离线复算（`scripts/a01`、`a06`）：

| 子步 | 尖端球心 (mm) | 真实最近特征 | 真实实体间隙 | Triangle 通道 | Line 通道 | Point 通道（修复后） |
|---|---|---|---|---|---|---|
| 3548 | (79.5373, 109.9645, 35.9423) | tri 99634 / **顶点** | **+0.020505** | **0 个接触** | **0 个** | 8 个，min value **+0.000505** |
| 3549 | (79.5528, 109.9974, 35.9834) | tri 4499 / 面内 | **−0.028283** | 1 个，value −0.048283 | 0 个 | 8 个，min value −0.047543 |

- 3548 帧：真实间隙 +0.0205 mm 仅比接触皮 0.02 mm 大 0.5 µm，但**几何上没有任何一个三角形/棱段承认这个接触**（投影全在面外）。这就是"接触在需要它的时候不存在"。
- 3549 帧：唯一 1 个接触来自投影刚好落入 tri 4499（重心坐标 α=0.0301, β=0.0083，贴边），value −0.0483。

### 4.2 单侧法向过滤（已确认的第二重风险）

`LocalMinDistance::testValidity(Triangle)`：`bothSide=False` 时要求 `n·(P−Q) ≥ 0`。一旦球心越过三角面平面，接触**直接消失**，因此深穿透不可恢复（约束不会把器械推回来，也不会误把它往外推）。当前基线 `vessel_both_side=False`。

**这解释了为什么“越界 28 µm 后没有任何机械修正”**：不是 LCP 没迭代，而是约束集是空的。同时也说明**不能简单把 `bothSide` 改成 True**：那样法向会随球心侧翻转，将把器械沿错误方向推穿血管壁。正确做法是让接触在球心越界前就被检出（补通道），而不是放宽单侧判据。

### 4.3 求解链路（间接证据，未独立重跑）

| 证据 | 内容 |
|---|---|
| Round 5 组件测试（历史，`results/round5_tip_coverage_fix/component_test_local.json`） | 末端球 r=0.25 生成 2 个接触、LCP 66 个约束、尖端实体间隙由 −0.03540 → **+0.01997 mm**（改善 +55.4 µm）→ 证明“检测到的接触确实产生正确机械修正” |
| 本轮逐子步 trace（`safety_trace.csv` 3541–3548） | 尖端间隙稳定在 +0.0131…+0.0187 mm（贴着 0.02 mm 接触皮）→ 证明约束在持续起作用，LCP 不是失效环节 |
| 本轮独立最小场景（`scripts/a05`） | **未能产生接触**（`a05_contact_chain.json` 全部 Δgap=0）。已确认是自建场景的装配问题（同结构的 `Point/Sphere ↔ Triangle` 在自建场景中检测不到任何配对），**不作为阴性证据，也未被用来否定上述结论** |

→ 求解链路判定为“**已被历史组件证据与 trace 支持，但本轮未独立复现**”。这是本轮最大的证据缺口（见 §7）。

### 4.4 动态映射

- `DiagMultiAdaptiveBeamMapping::handleEvent(AnimateBegin)`：先调用基类（重算 `_xPointList/_idm`），再 `adjustBoundaryPoints()` → `rebuildSubMappings()` → 导出 → `updateSphereRadii()`。顺序正确，导出内容与物理碰撞几何同源。
- 半径回读校验失败即 `setSphereActive(false)` 并置 `updateOk=false`（禁止用过期半径继续跑）——安全的失败模式。
- 失败帧 `max_abs_radius_diff = 0`、`n_radius_mismatch = 0` → 半径与 C++ 实际一致。
- `max_abs_xpl_diff_vs_python_reconstruction = 12.7128`、`n_id_mismatch_vs_python = 1` → Python 侧重建的 `xPointList` 与 C++ 实值不一致。**该重建不参与物理与安全评价**（安全直接用 C++ 导出值），但任何依赖它的诊断/控制器都会读错。列为待清理项。

---

## 5. 已确认缺陷清单

| ID | 缺陷 | 严重度 | 状态 | 证据 |
|---|---|---|---|---|
| **D1** | 血管碰撞侧缺**顶点通道**；LMD 的 Triangle/Line 交集要求投影在图元内部，顶点正上方无接触。盲区尺度 ≈ 三角面边长（0.47 mm 均值）≫ 器械半径 0.1015 mm | **致命**（直接导致尖端漏接触并下沉 28 µm） | **已修复**（补 `PointCollisionModel`） | `a01`、`a06`、`a03`、`a04` |
| **D2** | `bothSide=False` 的单侧法向过滤使“球心越过平面后的接触不可恢复” | 高（放大 D1 后果，但不可简单关闭） | 设计保留，靠 D1 修复 + 安全层兜底 | `LocalMinDistance.cpp:1362-1377` |
| **D3** | 规划 ESDF 是 L1 带截断场（城市街区、0.1388 mm、2 mm 饱和），不能用作物理碰撞/净空真值 | 高（会给出系统性错误的净空） | **已定性并量化**，未用于碰撞 | `a02` |
| **D4** | `mirage_marathon_v1`（2 edges/mm）与 `sphere_line` 可被静默配对，球间 0.3 mm 空洞 → 器械可整体穿壁 | **致命（潜在）** | **已加硬校验**（`validate_pairing`） | `a07`（被拒绝） |
| **D5** | 训练入口默认 `physics_profile=production_point_line_v1`，该 profile 已被硬禁 → 默认启动即异常；`device_profile` 默认 mirage 亦不兼容球模型 | 中（入口不可用） | 未改默认（会改变 RL 基线，需用户决策）；已在报告标注 | `MechanicalThrombectomy_train.py:148-160`、`cerebrovascular.py:94-101` |
| **D6** | Python 侧 `xPointList` 重建与 C++ 实值不一致（12.71 mm / 1 个 id） | 中（诊断/控制器误读风险） | 未修（不参与物理），需在收口时删除或标死 | `failure_frames.npz:info_json` |
| **D7** | 单步墙钟 50.1 s（p95 64.4 s），77 mm 插入时 780 个激活球；血管 `LineCollisionModel` 候选对数（10,687）是三角面的 1.5 倍，为最大开销项 | 中（限制算法实验吞吐） | 已量化，未优化 | `a08`、`round5_fix_full/timing.json` |
| **D8** | 本地 C++ 插件依赖 `import 顺序`（必须先 import `scene` 再 importPlugin），否则 `DiagBeamMapping` 找不到 | 低（易踩） | 已记录，未改成显式初始化 | `a07` 首轮失败记录 |

## 6. 已通过验证的模块

| 模块 | 验证方式 | 结论 |
|---|---|---|
| 资产链路（manifest + SHA256 + 栅格一致性） | `build_scene` 每次调用 `scene_paths(verify=True)`，本轮烟测通过 | 可用，无回退 |
| 碰撞网格位置精度 | OBJ 顶点→STL 最大 0.0148 mm；沿路径壁距差最大 0.028 mm | 可用 |
| 管腔未被减面改变 | 同上 | 可用 |
| 器械几何/离散/包络连续性 | 3002 点、间距 0.1 mm、球径 0.203 → 重叠 50%；`validate_pairing` 强制 | 可用 |
| 半径写入与回读一致 | 失败帧 `max_abs_radius_diff=0`；回读失败即禁用 | 可用 |
| 接触→机械修正 | 历史组件测试（−0.0354→+0.0200 mm）；trace 稳定贴 0.02 mm | 可用（未独立重跑） |
| 独立几何安全评价 | 失败帧定位到唯一顶点/三角形，与离线复算一致 | 可用 |
| 单梁双器械覆盖语义 | 失败帧 780 球：global>65.08 取 0.1015，其余取 0.25 | 语义自洽 |
| 顶点通道补齐（本轮） | 离线精确复算：3548 帧 8 个接触 / 3549 帧 8 个接触；场景构建确认 `vessel_points` 存在且监听器就绪 | 几何有效；**在线接触计数未做** |

## 7. 尚未解决的问题与证据缺口

1. **顶点通道的在线 SOFA 验证缺失**。本轮只做了（a）v23.06 源码公式的离线复算、（b）场景构建烟测（模型存在、8 子步无 NaN/无 SimError、0.96 s/子步）。**没有**在真实失败状态上统计“SOFA 实际生成的 Sphere–Point 接触数”。原因：把历史 DOF 快照写回 SOFA 是非法续跑（Round 5 已证明会数值发散），而被允许的合法路径是重跑导航，超出本轮授权。
2. **自建最小接触场景不可用**（A05）。同一套组件在自建场景中检测不到任何 `Point/Sphere ↔ Triangle` 配对，原因未定位。这限制了我用“干净最小场景”做 A/B 的能力，也意味着**不能**用自建场景的任何阴性结果去否定生产场景的结论。
3. **3549 帧 0.055 mm 尖端位移的成因未分离**：可能是（i）顶点盲区下的无约束屈曲 snap，（ii）相邻碰撞点接触集切换引起的释放，（iii）Euler 隐式 + 极软梁的数值瞬态。三者都会在同一位置产生同一量级位移，需要在真实状态上做子步级 observer 才能区分。
4. **LCP 在真实失败步的收敛细节**（迭代数、残差、乘子）没有逐约束记录。当前只能证明“接触集为空”，不能证明“若接触集非空则该步会被修正”。
5. **性能未优化**。`vessel Line` 通道 + 未来 `vessel Point` 通道是主要开销；`a08` 给出候选对数（+20%），但真实墙钟增量未测。

## 8. 根因假设矩阵

| # | 假设 | 支持证据 | 反对证据 | 缺证据 | 最小验证 | 若成立应观察到 | 若不成立应观察到 | 判定 |
|---|---|---|---|---|---|---|---|---|
| A | 减面网格改变局部接触几何 | 局部边长 0.163→0.467 mm（2.9×）；二面角 p95 21.5→33.4° | 表面位置误差 ≤0.03 mm；最近距离差仅 2.9 µm | — | `a03/a04`（已做） | 局部尺度/法向显著放大而位置不变 | 位置与尺度都显著变化 | **成立（尺度维度）**，但它是 D1 的放大器，不是独立根因 |
| B | LMD 过滤丢失必要接触 | 3548 帧 T/L 通道 0 接触；源码 `alpha<1e-6` 硬拒 | 3549 帧能生成 1 个接触 | 在线计数 | `a01/a06`（离线精确公式） | 顶点/棱附近 0 接触 | 顶点附近仍有接触 | **成立（主因）** |
| C | 碰撞几何覆盖不完整（器械侧） | 3002 点中 2222 点堆在 global=0；导管仅 1 个归属点 | 半径覆盖规则把导管外径折进包络；重叠 50% | — | `a06`/失败帧 | 器械某段无球 | 全长连续覆盖 | **不成立**（器械侧连续；补的是血管侧顶点） |
| D | 碰撞位置与机械映射不同步 | — | 半径差 0；`CollisionDOFs[3001]` 与 `BeamInterpolation` 同步 | — | 失败帧 | 位置/半径错配 | 完全一致 | **不成立** |
| E | 动态重采样破坏约束 | 梁在 2 mm 进给时切换节点 | 无位置跳变证据；`xpl` 步长与采样一致 | 子步级 observer | 需实机 instrument | — | — | **未证实，暂不成立** |
| F | 接触约束生成/反馈错误 | — | 历史组件测试有正确机械修正 | — | 历史数据 | 有接触但无修正 | 有接触即修正 | **不成立** |
| G | LCP 不足/时间积分导致穿透 | 单步 3 ms、尖端位移 0.055 mm > 0.02 mm 皮肤 | 有接触的 3541–3548 步间隙稳定在 0.013–0.019 | 失败步的 LCP 残差 | — | 有接触仍穿透 | 有接触即收敛 | **部分成立（放大条件）**：皮肤 0.02 mm < 单步位移 0.055 mm |
| H | 安全检测自身错误 | — | 离线用原始 OBJ 独立复算得到同一 −0.0283 mm | — | `a01` | 安全值与真值不符 | 一致 | **不成立** |
| I | 控制策略不合理 | 在分叉嵴持续推进 + 局部滚转 | 控制器被安全门控正确拦截 | — | — | — | — | **成立但非底层缺陷**（属算法层） |

## 9. 局部组件实验与受控对照（本轮）

| 脚本 | 目的 | 输入 | 结果 | 成本 |
|---|---|---|---|---|
| `a01_lmd_contact_replay.py` | 用真实网格复算 failure 帧的 LMD 三角形通道 | `failure_frames.npz` + OBJ | 3548: 0 个投影内三角形；3549: 1 个（tri 4499，α=0.030/β=0.008） | 0.9 s |
| `a02_esdf_vs_mesh.py` | ESDF 与真实网格距离对照 | `esdf.npy`(mmap) + OBJ | 中位 −0.138 mm，p95 0.312，max 0.371；>1 体素占 51.6% | 0.9 s |
| `a03_mesh_comparison.py` | STL vs OBJ 位置/尺度/壁距 | 3.64M 面 STL + OBJ | 顶点误差 max 0.0148 mm；路径壁距差 max 0.0284 mm；局部边长 0.163→0.467 mm | 3.4 s |
| `a04_dihedral_local.py` | 边相邻二面角分布 | 同上 | STL p95 21.5°/max 28.2°（r=0.5）；OBJ p95 33.4°/max 37.5° | 2.5 s |
| `a05_contact_chain.py` | 自建最小球-三角接触链 | 自建 | **失败：0 接触**（装配问题，未定位），记录为证据缺口 | 3 min |
| `a06_contact_channels.py` | T/L/P 三通道精确判定 | failure 帧 + OBJ | 3548: T=0,L=0,**P=8(min +0.0005)**；3549: T=1(−0.0483),P=8(−0.0475) | 2.4 s |
| `a07_fix_smoke.py` | 修复后集成烟测 | 生产 `build_scene` | 配对校验拒绝 mirage；`vessel_points` 存在 + 监听器就绪；8 子步无 NaN/无 SimError，0.96 s/子步 | 2 min |
| `a08_channel_cost.py` | 三通道候选对数 | failure 帧 + OBJ | T=7,137 / L=10,687 / P=3,496（P 相对 T = +49%，总 +20%） | 1.5 s |

新增物理实验总墙钟 < 10 min（预算 60 min）。

## 10. 实际代码修复与回归

改动仅 4 处，**未修改任何物理参数**（dt / contactDistance / alarmDistance / E / 直径 / J-tip / LCP / 摩擦 / 网格）：

1. `candidate_env/sofabeamadapter_v33.py::_add_vessel_tree`
   新增血管 `PointCollisionModel(moving=False, simulated=False, name="vessel_points")`；`LineCollisionModel` 显式命名 `vessel_lines`。
2. `candidate_env/sofabeamadapter_v33.py::_add_devices_combined`
   新增 `vessel_point_sphere_listener`（顶点通道–器械球）用于后续诊断计数。
3. `eve_bench/device_profile.py`
   新增 `validate_pairing(device_profile, physics_profile)`：`sphere_line` 模型下强制
   `collis_edges_per_mm × outer_diameter_mm > 1`（球包络连续），否则 raise。
4. `candidate_env/scene.py::build_scene` 与 `eve_bench/cerebrovascular.py::__init__`
   接入 `validate_pairing`，使错误配对无法进入场景构建。

统一 diff：`results/changes_v1.patch`（对 `round5_fix_full/src_used/` 快照）。
第 3/4 项为纯新增函数 + 两行调用，回退即删除调用与函数体。

回归结果：
- `a07` 配对校验：mirage+sphere → 拒绝；simplified+sphere → 接受。
- `a07` 场景：`vessel_points` 存在（90,926 顶点模型）；监听器就绪；8 子步 0 NaN / 0 SimError。
- `a01/a06/a03/a04/a02/a08` 复算结果与修复前基线一致（修复不改变几何/物理）。

## 11. 保留 / 废弃 / 删除清单

**保留（唯一有效）**
- `eve_bench/brain_assets.py`、`data/brain/asset_manifest.json`（资产唯一入口）
- `eve_bench/device_profile.py`、`config/device_profile.json`（参数唯一入口，含本轮校验）
- `candidate_env/{scene,sofabeamadapter_v33,DiagMultiAdaptiveBeamMapping.cpp,controller,dual_controller,instrument_kinematics,reference_path,vessel_safety_v2,collision_radius}.py`
- `eve_bench/pathfinder.py`（仅装载 `_smoothed.npy`，无 raw 回退）
- `diagnostics/engineering_audit_v1/`（本审计）

**保留但标死（禁止默认使用）**
- `production_point_line_v1` + `historical_point_line`（`regression_only`；需 `EVE_ALLOW_LEGACY_POINT_LINE=1` 才能加载）
- `mirage_marathon_v1`（2 edges/mm，与球模型被硬校验拒绝）
- `simplified_sphere_line_v1` 的 `status` 仍为 `research_baseline_unvalidated`（本轮未完成在线验收）

**待清理（本轮不删，需回归后处理）**
- Python 侧 `xPointList` 重建（与 C++ 实值差 12.71 mm，不参与物理）
- `diagnostics/` 下 20+ 个历史 Round 目录（证据保留，但不再新增）
- `sofabeamadapter_v33.py` 中未被使用的 `_guide_object` 分支（历史遗留）

**没有删除任何文件。**

## 12. 唯一有效候选物理配置（本轮确认）

```
device_profile      = simplified_research_v1
physics_profile     = simplified_sphere_line_v1
collision_model     = sphere_line
contactDistance     = 0.02 mm          （纯数值裕量；真实半径来自 listRadius）
alarmDistance       = 0.5  mm
vessel channels     = Triangle + Line + Point   ← 本轮修复
vessel bothSide     = False            （保留单侧，避免法向翻转把器械推向壁外）
dt                  = 0.003 s
friction            = 0.1
LCP                 = tolerance 1e-4, maxIt 3000, build_lcp False
器械                 = 导丝 Ø0.203 / 导管 Ø0.50，300 mm，J-tip R2.0/72°
碰撞采样             = 10 edges/mm（间距 0.1 mm，球重叠 50%）；由 validate_pairing 强制
血管网格             = cerebral_collision.obj (181,848 面, SHA256 14de5d49…)
插入点               = [57.28, 86.30, 5.91] mm，方向 [-0.33, 0.41, 0.85]
安全判据             = 逐球真最近点实体间隙 ≥ −0.02 mm（独立 BVH，不复用 SOFA 结果）
```

## 13. 后续生产切换与导航验收方案（需确认后执行）

**Step 0（无需授权，且本轮已完成）**：静态审计 + 离线几何复算 + 场景烟测。

**Step 1｜顶点通道在线验收（建议 1 次，≤20 min，单 worker）**
目的：证明 SOFA 在线确实生成 `Sphere–Point` 接触，且能阻止顶点盲区。
做法：从 ICA 插入点起，短程推进至第一条 1 mm 级弯曲（约 15–25 mm 弧长），
用 `vessel_point_sphere_listener` 统计每子步接触数与最小 value；
同时对比“关闭 Point 模型”同动作序列。
验收：出现 ≥1 次 `Sphere–Point` 接触；`min value ≥ −0.02 mm` 全程成立；
开关两组在同一子步的间隙差 ≤ 0.01 mm（说明 Point 通道只在盲区起作用，不改变其余段）。

**Step 2｜短程重复性（同 seed 3 次冷启动，≤30 min）**
验收：同 seed 前 100 子步尖端轨迹逐位一致（≤1e-9 mm）；不同 seed 轨迹分岔但无 NaN/SimError。

**Step 3｜原失败点复访（1 次，≤90 min）**
目的：验证 77.83 mm 处不再出现 −0.028 mm 穿透。
验收：`min_surface_gap ≥ −0.02 mm` 全程；若仍越界，记录该子步的 T/L/P 三通道接触计数，
以区分“盲区残留”与“单步位移 > 皮肤”。

**Step 4｜完整 branch_155 进入（仅在第 1–3 步全部通过后）**
验收标准沿用现有：目标分支进度 ≥ 2.0 mm、横向 ≤ 0.65 mm、无安全锁存、无穿壁。

**Step 5｜生产切换**
- 把 `simplified_sphere_line_v1` 的 `status` 从 `research_baseline_unvalidated` 改为 `validated`；
- 把训练入口默认 profile 指向它（或显式要求传参并 raise 引导）；
- 清理 §11 的“待清理”项；
- 归档 `diagnostics/engineering_audit_v1/` 为唯一审计目录。

## 14. 对 9 个问题的直接回答

1. **当前整个仿真架构是否合理？**
   合理。BeamAdapter 单梁 + 逐点外半径球包络 + LMD 离散近距 + LCP + 独立几何安全层，各层职责清晰、数据同源。唯一的架构级缺陷是血管侧接触通道不完整（顶点缺失），已修复。不需要更换框架。

2. **现有血管碰撞地图是否适合当前器械尺度？**
   位置精度够（≤0.03 mm），离散尺度不够（0.47 mm 均值 vs 0.1 mm 器械半径）。补上顶点通道后**可用**；若要更强几何保证，需要按 ≤0.15 mm 边长重生成碰撞网格（代价：面数上升、碰撞变慢，且仍不能根除顶点盲区，只是缩小）。

3. **原规划 ESDF 是否适合直接用于物理碰撞？**
   **不适合**。它是六邻域 BFS 的城市街区带距离（非欧氏）、0.1388 mm 体素、2 mm 带内、带外常数，实测中位低估净空 0.14 mm、最大 0.37 mm。只能用于规划，不能作为接触/净空真值。

4. **当前已确认的底层问题分别是什么？**
   D1 顶点通道缺失（致命，已修）；D2 单侧法向过滤使深穿透不可恢复（设计保留，靠 D1+安全层兜底）；D3 ESDF 语义不适用（已定性，未用于碰撞）；D4 mirage×sphere 静默错误配对（已硬校验）；D5 训练入口默认 profile 被禁导致默认启动失败（未改，需决策）；D6 Python xPointList 重建与 C++ 不一致（不参与物理）；D7 单步 50 s 的性能瓶颈在血管 Line 通道；D8 本地插件依赖 import 顺序。

5. **最新尖端接触异常的具体失效环节是什么？**
   失效在**接触检测的几何判据**，不在求解。3548 帧尖端球心距壁 0.122005 mm（间隙 +0.0205 mm），但唯一最近特征是网格顶点，Triangle/Line 两条通道的“投影必须在图元内部”判据全部拒绝，接触集为空；下一个子步尖端在无约束下位移 0.0549 mm，穿过 0.02 mm 接触皮并使球心越过三角面平面，此时单侧法向过滤又保证接触不会“复活”，于是记录到 −0.0283 mm 的净穿透。LCP、映射、单位、安全评价均无错。

6. **哪些问题已经通过实际物理证据解决？**
   - 导管末端碰撞覆盖缺失（历史 Round 5：真实接触元素、LCP 约束、−0.0354→+0.0200 mm 的机械修正）。
   - 顶点通道缺失（本轮：真实网格 + v23.06 精确公式复算，3548 帧 0→8 个接触）。
   - mirage×sphere 错误配对（本轮：校验直接拒绝）。
   - ESDF 不可用于碰撞（本轮：与真实网格的定量误差）。

7. **哪些问题只是推测、尚未确认？**
   - 3549 帧 0.0549 mm 位移的成因（盲区释放 / 接触集切换 / 数值瞬态）未分离。
   - LCP 在真实失败步的收敛细节未记录。
   - 顶点通道在**在线 SOFA**中的接触数未实测（仅离线精确公式 + 场景构建）。
   - 补通道后单步墙钟增量（预期 +20% 窄相对数）未实测。

8. **是否需要改变血管地图或碰撞架构？**
   不需要换地图类型（三角面碰撞是 23.06 唯一可用方案；ESDF 不能用于接触；NPI 历史失败）。需要的是**补齐接触通道**（已做）。可选升级是更高分辨率的碰撞网格，属“精度换成本”的工程选择，不是必需。

9. **当前简化双器械模型是否足够支持你的研究？**
   足够，但必须声明边界：共享同轴梁意味着两器械不能空间分离、导管推进必然改变梁形状并拖动导丝尖端、导管在碰撞层只有尖端一个独立点。对“参考路径可执行性 + 推进时序 + 偏离识别”够用；对“器械间相互作用力”不够用。

10. **是否具备停止底层开发、进入正式导航算法研究的条件？**
    **有条件具备**。底层已确认的致命缺陷（顶点通道）已修、错误配对已被硬校验拦截、资产/地图/单位链路已核验、器械力学量级合理。仍需一次 **Step 1 顶点通道在线验收**（≤20 min）来闭合唯一的证据缺口；通过后即可停止底层开发。若你希望连这一步也跳过，则必须在论文中把“离散接触残余穿透 ≤0.03–0.1 mm（约 0.15–0.5× 器械半径）”写成明确的模型局限。

---

## 15. 产物清单

```
diagnostics/engineering_audit_v1/
├── REPORT.md                       本报告
├── scripts/
│   ├── a01_lmd_contact_replay.py
│   ├── a02_esdf_vs_mesh.py
│   ├── a03_mesh_comparison.py
│   ├── a04_dihedral_local.py
│   ├── a05_contact_chain.py         （自建场景失败，保留原始记录）
│   ├── a06_contact_channels.py
│   ├── a07_fix_smoke.py
│   └── a08_channel_cost.py
└── results/
    ├── a01_lmd_contact_replay.json
    ├── a02_esdf_vs_mesh.json
    ├── a03_mesh_comparison.json
    ├── a04_dihedral.json
    ├── a05_contact_chain.json
    ├── a06_contact_channels.json
    ├── a07_fix_smoke.json
    ├── a08_channel_cost.json
    ├── changes_v1.patch
    └── SHA256SUMS.txt
```

所有脚本只读工程数据；唯一被修改的工程文件见 §10。
