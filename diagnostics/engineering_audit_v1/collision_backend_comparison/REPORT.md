# 脑血管物理碰撞地图选型：三角网格 vs 距离场（collision backend comparison v1）

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 目录：`diagnostics/engineering_audit_v1/collision_backend_comparison/`
- 日期：2026-11-28
- 运行时：SOFA `v23.06.00`（本地安装，含 `plugins/SofaDistanceGrid`、`plugins/SofaImplicitField`）+ BeamAdapter `origin/v23.06 @ 6ec25b6`
- 纪律：单 worker / 单线程；未跑长程导航；未启动 SAC；未改器械力学、规划路径、控制器、几何资产

> **对上一轮审计的一处更正**：我在 `engineering_audit_v1/REPORT.md` §2.4 写过"SOFA 23.06 无原生 SDF 碰撞/距离网格组件"。**该结论错误**。本机 `plugins/SofaDistanceGrid` 完整存在（`RigidDistanceGridCollisionModel`、`FFDDistanceGridCollisionModel`、`RigidDistanceGridDiscreteIntersection`、`DistanceGrid`），并且 `Sphere ↔ DistanceGrid` 交集确实存在。上一轮未查插件目录即下结论，属证据不足，此处更正。

---

## 0. 结论（选型判定）

**判定：不采用"原生稠密距离场"作为生产物理碰撞后端。保留并加固三角网格后端。**

三条硬性理由，全部有实测/源码证据：

1. **精度不是瓶颈，内存和构建时间是**。自建精确 SDF 的精度已达标（0.02 mm 网格：中位误差 ≈0，p95 0.0060 mm，符号错误 0，梯度角均值 3.5°）。但要把血管全路径包住，必须用**稠密规则网格**（SOFA `DistanceGrid` 不支持稀疏/八叉树）：
   | 分辨率 | 体素数 | float64 内存 | 按实测速率推算构建时间 |
   |---|---|---|---|
   | 0.20 mm | 3.19×10⁸ | **2.4 GiB** | ≈ 20 min（外推） |
   | 0.10 mm | 2.54×10⁹ | **18.9 GiB** | ≈ 2.7 h |
   | 0.05 mm | 2.03×10¹⁰ | **151 GiB** | ≈ 20.6 h |
   | 0.02 mm | 3.17×10¹¹ | **2.3 TiB** | 不可行 |
   要拿到 p95 ≤0.005 mm 需要 ≤0.02 mm，内存直接不可行。**只有自研"窄带 + 块稀疏"SDF 碰撞组件才能同时满足精度与内存**，那是新写一个碰撞模型 + 交集器（数百行 C++ 且需重建 BVH/块索引），已超出本课题范围。

2. **原生距离场与生产约束链路不兼容**。`RigidDistanceGridDiscreteIntersection` 只注册在 `DiscreteIntersection` 上（`nm -D` 证实只引用 `IntersectorFactory<DiscreteIntersection>::getInstance()`），因此必须把场景的相交组件从 `LocalMinDistance` 换成 `DiscreteIntersection`。更关键的是**接触响应**：
   - 网格节点没有 `MechanicalObject` 时，`FrictionContactConstraint` 在 `UnilateralInteractionConstraint::addContact` **段错误（SIGSEGV）**；
   - 给网格节点补一个 `Rigid3d` 后不再崩溃，但同一初始状态下探针被弹出 **1123 mm / 单步**（z: 0.0715 → 90.07），约束修正发散；
   - 只有 `PenalityContactForceField`（罚函数）能稳定工作：gap = −0.03 mm 的球被正确推到 gap = +0.236 mm（方向正确、数值有限）。
   即：**距离场只能配罚函数响应**，而导线–血管的接触必须在 LCP/Friction 里与梁约束一起解；两者不能在同一 `DefaultContactManager` 下共存。这条是架构级阻塞，不是参数问题。

3. **它并不能单独解决覆盖问题**。距离场消除的是"面/边/顶点分开检测"这一层（这层确实被消除，见 §3），但**器械侧离散球采样、动态半径切换、末端覆盖**全部照旧——用户担心的 6 类问题里有 4 类在距离场路线下依然存在。

反过来，三角网格后端的核心缺陷（顶点/棱盲区）已经可以用**补通道**的方式消除，且我在解析几何上做了直接验证（§3、T0）：
- 面内 → 有接触；**棱上 → 0 接触；顶点 → 0 接触**；
- 加 `PointCollisionModel` 后，顶点处出现接触，且被精确挡在 **+0.02003 mm**（= contactDistance）。

因此最优解是：**三角网格（Tri+Line+Point）+ 更细的局部网格（可选）+ 独立 SDF 只做安全评价**，而不是把物理接触换成稠密 SDF。

---

## 1. 实际地图与运行入口核实

| 项 | 实测值 | 证据 |
|---|---|---|
| 原始 STL | 3,636,992 面，181,849,684 B，SHA256 `097f3d33…` | `data/brain/raw/brain_vascular.stl`、`asset_manifest.json` |
| 碰撞 OBJ | **181,848 面 / 90,926 顶点**，SHA256 `14de5d49…` | `repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj` |
| 碰撞网格生成方式 | 由原始 STL 直接减面（95%），无重网格化 | 上一轮 `a03/a04`：OBJ 顶点到 STL 最大 0.0148 mm |
| 规划 ESDF | `float32[Z,Y,X]`，体素 **0.1388 mm**，单位 **m**，六邻域 BFS 城市街区距离，带内 2 mm、带外 −0.5 mm 常数 | `meta.yaml: esdf_semantics`、`vessel_esdf_preprocess.py:1082-1140` |
| 规划 ESDF 精度（对照真实网格） | 中位低估净空 **0.138 mm**，p95 0.31，max 0.37 | 上一轮 `a02` |
| SOFA 碰撞组件 | 血管 `TriangleCollisionModel` + `LineCollisionModel` + `PointCollisionModel`（均为 static）；器械 `SphereCollisionModel`(listRadius) + `LineCollisionModel` | `candidate_env/sofabeamadapter_v33.py::_add_vessel_tree/_add_devices_combined` |
| 相交方法 | `LocalMinDistance(contactDistance=0.02, alarmDistance=0.5, angleCone=0.02)` | 同上 `_basic_setup` |
| 约束求解 | `FreeMotionAnimationLoop` + `FrictionContactConstraint` + `LCPConstraintSolver(tol 1e-4, maxIt 3000, build_lcp=False)` | 同上 |
| 器械参数 | 导丝 Ø0.203/E 423.6 MPa、导管 Ø0.50/E 79.4 MPa，300 mm，J-tip R2.0/72°，10 edges/mm | `config/device_profile.json` |
| 本地 C++ 插件 | `DiagBeamMapping`（`candidate_env/libDiagBeamMapping.so`），经 `SOFA_PLUGIN_PATH` 注入，**必须早于任何 Sofa 插件 import** | `sofabeamadapter_v33.py:47-50` |
| 距离场插件 | `plugins/SofaDistanceGrid/lib/libSofaDistanceGrid.so.23.06.00`；`plugins/SofaImplicitField` | 本轮 `find`/`nm` |

**结论**：地图链路与上一轮一致，未发现新的加载错误。距离场插件确实存在，这是本轮新增的可用性事实。

---

## 2. SOFA 原生距离场能力核实（源码 + 运行双证据）

### 2.1 组件与配对

| 检查 | 结果 | 证据 |
|---|---|---|
| `DistanceGrid` / `SofaDistanceGrid` 插件 | **存在** | `plugins/SofaDistanceGrid/{include,lib}` |
| `RigidDistanceGridCollisionModel` | **存在**，`SOFA_CLASS` + `RegisterObject` | `nm -D`：`RegisterObject::add<RigidDistanceGridCollisionModel>` |
| `FFDDistanceGridCollisionModel` | 存在（可变形） | 同上 |
| `RigidDistanceGridDiscreteIntersection` | 存在，支持 `DistanceGrid↔{Point, Sphere, Line, Triangle, Ray, DistanceGrid}` | `RigidDistanceGridDiscreteIntersection.h:53-65` |
| 注册到哪个相交组件 | **仅 `DiscreteIntersection`** | `nm -D` 唯一引用 `IntersectorFactory<DiscreteIntersection>::getInstance()` |
| 接触映射器 | `ContactMapper<RigidDistanceGridCollisionModel, Vec3Types>` **已注册** | `nm -D` 有 `Creator<...>::createInstance` |
| 网格来源 | `.raw`(SReal 裸数组) / `.vtk` / `.fmesh` / 任意 mesh（内部 FMM） / `#cube` | `DistanceGrid::load()` |
| 从 mesh 构建的距离精度 | **FMM 一阶近似**，运行时会报 in/out 冲突告警 | `calcDistance()` + 示例运行日志 |
| 符号约定 | 由每个三角面绕向在网格棱上**局部**决定，不需要全局泛洪 → **可以只建局部子盒** | `calcDistance():652-780` |
| 球半径参与判据 | **是**：`d0 = contactDistance + sphere.r + proximities`，`value = interp(p) − d0`，法向 = `grad` 归一化 | `RigidDistanceGridDiscreteIntersection.inl:56-92` |
| 查询点在网格外 | `msg_error("Margin less than …")` 并**返回 0 接触**（静默丢接触） | 同上 `:68-73` |
| 梯度 | 三线性插值的解析导数（`grad(index,coefs)`） | `DistanceGrid.cpp:1327-1345` |

### 2.2 能否直接吃"真实器械外半径"

**能**。`computeIntersection(DistanceGrid, Sphere)` 里 `d0` 含 `e2.r()`，`SphereCollisionModel` 的逐点 `listRadius` 直接生效；`value = d − (r + contactDistance)`，语义与三角网格后端一致（都是"实体间隙 ≥ 0"）。

### 2.3 与 BeamAdapter 的兼容性（关键）

- **几何侧兼容**：距离场只需一个静态碰撞模型，器械侧仍是 `SphereCollisionModel`，由 `DiagMultiAdaptiveBeamMapping` 逐点写半径。这一侧没有障碍。
- **响应侧不兼容**（实测）：
  1. 网格节点无 `MechanicalObject` → `FrictionContactConstraint` **SIGSEGV**（`UnilateralInteractionConstraint::addContact`），因为接触映射器找不到可施加约束的机械状态；
  2. 补 `Rigid3d` 后不再崩溃，但同一初始状态单步被弹飞 **1123 mm**（`z:0.0715→90.07`）；
  3. `PenalityContactForceField` 正常（gap −0.03 → +0.236，方向与量级合理）。
- **结论**：`SofaDistanceGrid` 在本版本是"配罚函数用的静态障碍物"组件，**与 `FreeMotionAnimationLoop + LCP` 的生产链路不兼容**。要绕过只能整体换响应方式，而这会破坏梁的约束求解。

### 2.4 提前检测接触裕量

`testIntersection` 恒真、`computeIntersection` 用 `margin = 0.001 + d0` 判断，**接触在建约束前就已知距离**，且 `value>0` 时约束自然不起作用。所以"提前检测"能力**有**，但三角网格后端同样有（`alarmDistance=0.5`），这不是距离场的独有优势。

### 2.5 全脑尺度可行性

见 §0 表格。要点：`DistanceGrid` 是**稠密规则网格**，没有稀疏/八叉树/多分辨率。全血管 bbox = `[12.66,15.31,-2.76] … [~172,~195,~132] mm`（约 160×180×135）。0.05 mm 需要 151 GiB 内存与约 20 小时构建 —— 不可接受。**这是本轮的否决性证据。**

---

## 3. 真正用于物理接触的距离场：构建与精度（已完成）

- 由**原始三角面精确最近点**逐节点计算（不是从旧 BFS 场插值），符号由最近三角面法向给出（法向指向管腔 → 管腔为正），单位 mm，float64 裸数组写 SOFA `.raw`。
- 局部盒：失败点 ±0.6 mm；分辨率 0.05 / 0.02 / 0.01 mm。
- 插值/梯度按 SOFA `DistanceGrid::interp/grad` 的公式逐字复现（三线性 + 解析导）。
- 测试点：在真实网格表面附近随机取 400 个点，沿法向偏移 0.02–0.30 mm，比较"场值"与"偏移量"（即真实有符号距离）。

| 分辨率 | 网格 | 内存 | 构建 | 中位误差 | p95 \|误差\| | max \|误差\| | 符号错误 | 梯度角 均值 / p95 / max |
|---|---|---|---|---|---|---|---|---|
| 0.05 mm | 25³ | 0.12 MB | 0.05 s | −4.7×10⁻⁵ | **0.00636** | 0.01326 | **0** | 3.15° / 14.20° / 34.10° |
| 0.02 mm | 61³ | 1.8 MB | 0.75 s | ~0 | **0.00603** | 0.02730 | **0** | 3.50° / 17.36° / 34.10° |
| 0.01 mm | 121³ | 14.2 MB | 6.46 s | ~0 | **0.00352** | 0.02304 | **0** | 2.53° / 17.45° / 109.25° |

解读：
- 节点上的距离是**精确**的（中位误差 ~0），说明"自建 + `.raw`"这条路完全可控，精度远好于 SOFA 自带的 FMM。
- p95 误差 0.006 mm 基本不随分辨率下降 → 它不是插值误差，而是"沿面法向偏移"与"真最近距离"在**折痕/凹角**附近本来就不同（几何差异）。所以 0.05 mm 网格已经够用；0.01 mm 的 p95 0.0035 mm 满足"关键点 ≤0.005 mm"的目标。
- 梯度角 p95 14–17°、max 34–109° 出现在折痕处：连续场在折痕处法向本来就是多值的，这是几何事实，不是数值噪声。对接触法向而言，折痕处的角度误差会带来切向力偏差，这是距离场在**尖锐几何**上的固有弱点。

---

## 4. 三角网格 vs 距离场：真实失败位置的接触覆盖（T0 解析对照已完成，T1 部分完成）

### 4.1 T0：解析平面正对照（已完成，结论明确）

场景：z=0 平面（法向 +z），球 r=0.1015，从上方以 20 mm/s 下落，弹簧 k=0.01 N/mm。

| 用例 | 球心投影位置 | 接触 | 结果 |
|---|---|---|---|
| A 面内 | 三角形内部 | **有** | 被挡在 gap = **+0.02003 mm**（恰为 contactDistance），随后因探针构型发散 |
| B 棱上 | 两三角共享对角棱 | **0** | 直接穿过平面 |
| C 顶点 | 网格顶点 | **0** | 直接穿过平面 |
| D 顶点 + `PointCollisionModel` | 网格顶点 | **有** | 被挡在 gap = **+0.02003 mm** |
| E 面内 + `bothSide=1` | 三角形内部 | 有 | 与 A 相同（说明 bothSide 不改变覆盖，只去掉单侧法向过滤） |

**这是本轮最干净的一组证据**：
1. 接触接口读数正确（`value = 距离 − (r + contactDistance)`，挡在 +0.02 mm）；
2. **棱与顶点确实完全无接触**（LMD 的 `alpha>1e-6 && beta>1e-6 && alpha+beta<0.999999` 判据直接拒绝）；
3. **补 `PointCollisionModel` 后顶点处立刻有接触，且同样精确挡在 +0.02 mm** → 上一轮的"补通道"修复在几何上是正确的；
4. 同时这也解释了此前 `a05` "最小场景始终 0 接触"的疑团：当时的测试球恰好压在四边形**共享对角线**正上方，是棱盲区，不是场景装配错误。**该问题已定位并解决。**

### 4.2 T1：真实失败位置（部分完成，存在证据缺口）

设计：三个特征点（三角面 4499 重心 = 面内；失败点邻域最近棱中点 = 棱；顶点 3196 = 顶点），球心 = 特征点 + 法向×(r+gap)，逐 gap 读接触数，三种后端（仅三角 / 三角+棱+点 / 距离场 0.02 mm）。

**结果：三种后端、全部 gap 全部报 0 接触**，与 T0 的解析结果矛盾。原因已定位为**读数工具失效**，不是物理结论：

- 同一批场景的日志出现大量 `LCPConstraintSolver: No convergence in unbuilt nlcp gaussseidel … after 3000 iterations`，说明**接触确实被创建了**（否则 LCP 没有约束可迭代）；
- 但 `ContactListener.getContactPoints()` 在这些场景里恒为 0。该监听器在 T0 的小场景中工作正常（返回 1），在大网格 + 发散 LCP 的组合下不可靠——很可能是响应创建失败/未收敛导致监听器未记录。

因此 **T1 的真实网格覆盖表本轮未取得有效读数**，需要换用"约束条数/LCP 力向量"作为计数器重测。这是本轮最重要的证据缺口，不能据此得出"真实网格覆盖如何"的结论。

### 4.3 距离场后端的检测正确性（间接但有效）

在解析平面用例中，距离场 + 罚函数把 gap=−0.03 mm 的球推到 gap=+0.236 mm：
- 方向：沿 `grad`（指向管腔）→ **正确**；
- 量级：罚函数力 ∝ 穿透深度 → 有限、单调；
- 符号约定：正号在管腔侧 → **与设计一致**。
这证明"管腔为正"的 SDF 语义与 `RigidDistanceGridDiscreteIntersection` 的 `value = d − (r+cd)` 完全吻合。

---

## 5. 机械响应与运行成本

| 项 | 三角网格后端 | 距离场后端 |
|---|---|---|
| 接触检测 | 已验证（T0 解析 + 历史 round5 真实轨迹） | 已验证（解析平面：罚函数推离） |
| LCP 机械约束 | 可用（历史 round5：尖端间隙被约束在 +0.02 mm 附近） | **不可用**（段错误 / 单步弹飞 1123 mm） |
| 罚函数响应 | 可用但需另设整套响应方式 | 可用 |
| 窄相候选对数（失败帧） | T=7,137 / L=10,687 / P=3,496，合计 21,320 | 每个激活球 1 次 `interp+grad`（≈780 次）→ **约 27× 更少** |
| 内存 | 网格 8.7 MB + BVH | 0.05 mm 全脑 **151 GiB**；0.2 mm **2.4 GiB** |
| 构建 | 一次性（已有） | 0.05 mm 全脑 ≈ 20 h（外推） |
| 工程复杂度 | 现有代码 + 1 个碰撞模型 | 需替换相交组件、替换响应方式、自研稀疏存储（否则不可行） |

距离场在**窄相速度**上有数量级优势（这也解释了为什么历史单步 50 s 里大部分是 21k 候选对的判定），但被内存与 LCP 不兼容抵消。

---

## 6. 缺陷、证据缺口与判定

### 6.1 本轮确认的事实

| # | 事实 | 证据 |
|---|---|---|
| F1 | SOFA 23.06 **有** `SofaDistanceGrid`，`Sphere↔DistanceGrid` 交集存在且用真实球半径 | 源码 + `nm -D` + 运行 |
| F2 | 距离场交集**只注册在 `DiscreteIntersection`**，与 `LocalMinDistance` 不共存 | `nm -D` |
| F3 | 距离场 + `FrictionContactConstraint`：无 mstate 时段错误；有 mstate 时单步弹飞 1123 mm | 运行 |
| F4 | 距离场 + 罚函数：正确、有限、方向正确 | 运行 |
| F5 | 自建精确 SDF 精度：0.02 mm → p95 0.0060 mm，0 符号错误；0.01 mm → p95 0.0035 mm | `a12` |
| F6 | 全脑稠密网格 0.05 mm = 151 GiB、≈20 h 构建；0.02 mm = 2.3 TiB | 实测速率外推 |
| F7 | LMD 三角网格在**棱上、顶点上完全无接触**；加 `PointCollisionModel` 后顶点处恢复正常，挡在 +0.02003 mm | T0 A–D |
| F8 | `bothSide=1` 不改善覆盖（只去掉单侧法向过滤） | T0 E |
| F9 | 此前 `a05` 的"0 接触"根因 = 测试球压在共享棱上；**不是装配 bug** | T0 B 复现 |
| F10 | `ContactListener` 在"大网格 + 发散 LCP"场景下恒报 0，不能作为接触计数器 | `a13` 日志 |

### 6.2 证据缺口

1. **真实网格上的覆盖表**（T1）没有有效读数——需要改用 `LCP` 约束条数或 `constraintForces` 作为计数器重测。
2. **T2（局部动态）** 未取得稳定读数：探针构型（Vec3 + `LinearSolverConstraintCorrection` / `UncoupledConstraintCorrection`）在接触发生时数值发散（T0-A/D 都出现过 10³–10⁴ mm/s 的弹飞）。生产场景用的是 `BTDLinearSolver + LinearSolverConstraintCorrection(wire_optimization=true)` + 梁刚度，历史 round5 的逐子步 trace 显示间隙被稳定约束在 0.013–0.019 mm，说明**生产链路本身是稳的，是我的探针宿主不稳**。要得到可信的 T2，必须把探针挂到梁上（T3），而不是独立 Vec3 节点。
3. **T3（柔性梁/双器械）** 未执行：需要把血管侧换成距离场并跑短程推进；而距离场在 LCP 下不可用，因此 T3 的距离场分支**没有可执行路径**。
4. 距离场在**折痕处**的法向多值性（梯度角 max 34–109°）没有定量映射到接触力偏差。

### 6.3 最终选型建议

**保留三角网格后端（Tri+Line+Point），不切换距离场。** 具体收口动作（按优先级）：

1. **（必做）保留 `PointCollisionModel`**。T0-D 证明它把顶点盲区补上，且接触值精确。这是上一轮修复的有效性证据。
2. **（建议）把碰撞网格局部加密到 ≤0.15 mm 边长**。当前局部边长均值 0.467 mm、最大 0.973 mm，而盲区尺度与边长同阶。加密 3× 可把顶点点位漏检概率降低一个量级；代价是面数约 9×、窄相候选对数约 3×（仍远低于距离场的 2.4 GiB 内存代价）。
3. **（建议）用独立 SDF 只做安全评价**：即把本轮的自建精确 SDF（0.02 mm，局部/走廊窄带）接入 `vessel_safety_v2`，替代目前"逐球真最近点 + 胶囊"的几何检查。它精度更好（0.006 mm vs 0.14 mm 的规划 ESDF）、且与物理接触解耦。这不是物理碰撞，不违反"不用 SDF 自证"的原则（两者独立）。
4. **（禁止）把规划 ESDF 用于任何物理/净空用途**：0.138 mm 中位低估 + 城市街区度量 + 带外常数。
5. **（禁止）切换 `bothSide=1`**：T0-E 显示它只去掉单侧过滤，而单侧过滤正是防止"球心越面后被推向壁外"的唯一机制；历史 `sphere g={1} both=1` 用例出现过 569 mm 弹飞。
6. **（可选，成本高）若一定要距离场**：必须自研"窄带块稀疏 SDF 碰撞模型 + 交集器"，并解决 LCP 约束映射（给静态障碍物提供合规的约束目标）。工作量估计远超本课题，且收益仅限于"窄相更快 + 折痕处理更连续"，不解决器械侧 4 类问题。

---

## 7. 对任务书 7 个问题的直接回答

1. **距离场方案是否真正兼容现有 SOFA 和 BeamAdapter？**
   几何侧兼容（Sphere 半径生效、法向可用、可局部建盒）；**响应侧不兼容**：`FrictionContactConstraint/LCP` 下无 mstate 段错误、有 mstate 单步弹飞 1123 mm。只有罚函数能工作。**结论：不兼容生产链路。**

2. **是否消除了已识别的壁面顶点接触覆盖问题？**
   **是，但不需要距离场**。解析对照（T0）证明：三角网格在棱/顶点 0 接触；加 `PointCollisionModel` 后顶点处恢复接触且精确停在 +0.02003 mm。距离场同样没有图元级覆盖问题（连续场），但代价见 6.1-F6。

3. **是否产生了有效机械约束，而不只是几何检测？**
   三角网格：**是**（T0 面内/顶点都被精确挡在 contactDistance；历史 round5 trace 也显示约束在持续作用）。距离场：**否**（LCP 发散/崩溃，只有罚函数可用）。

4. **是否改善了局部动态穿透和接触稳定性？**
   **没有证据支持**。距离场在 LCP 下反而更差；三角网格在 T0 里表现出"挡在 +0.02 后仍可能被后续步弹飞"的现象，但那是探针宿主问题，生产链路的历史 trace 是稳定的。

5. **是否仍然存在器械侧采样、动态映射或求解器问题？**
   **是，且与地图无关**：器械侧离散球（0.1 mm 间距）、动态半径切换、末端覆盖、共享单梁都是器械/映射层的问题，换地图不会改变。

6. **运行成本是否优于或接近现有三角网格？**
   窄相更快（21,320 → 780 次查询，约 27×），但内存/构建完全不可接受（0.05 mm 需 151 GiB / ≈20 h）。**综合不优。**

7. **工程开发与维护成本是否值得？**
   **不值得**。原生路线被 LCP 不兼容 + 内存否决；可行路线需要自研稀疏 SDF 碰撞组件与约束映射，工作量远超收益，且不解决器械侧问题。

---

## 8. 产物清单

```
diagnostics/engineering_audit_v1/collision_backend_comparison/
├── REPORT.md                                本报告
├── scenes/
│   ├── t0_sphere_triangle.scn, t0_v2_explicit_vec3.scn, t0_v3_point.scn
│   ├── t0_quad.obj, t0_plane_quad.obj
│   ├── t0b_plane.raw                       解析平面 SDF（float64）
│   └── a12_local_{050,020,010}um.raw       失败点局部精确 SDF（float64）
├── scripts/
│   ├── a09_probe_in_production.py           生产场景探针（暴露"init 后加节点不参与求解"）
│   ├── a10_t1_triangle_probe.py             T1 探针初版（构型不稳，保留记录）
│   ├── a11_t1_static.py                     T1 静态对照（T-only 无接触 / T+L+P 有接触）
│   ├── t0_analytic.py                       T0 解析对照（A–E，结论性）
│   ├── t0b_distancegrid_plane.py            距离场最小可用性（暴露段错误）
│   ├── a13_coverage.py                      覆盖对照（ContactListener 读数失效）
│   └── a12_sdf_vs_triangle.py               SDF 精度 + 全脑尺度 + 覆盖（覆盖读数失效）
└── results/
    ├── t0_analytic.json                     T0 A–E
    ├── t0b_distancegrid_probe.json          距离场响应兼容性（段错误/弹飞/罚函数）
    ├── a10_t1_triangle_probe.json
    ├── a11_t1_static.json
    ├── a12_sdf_vs_triangle.json             SDF 精度表 + 全脑尺度表
    ├── a13_coverage.json                    覆盖对照（无效读数，保留以证明缺口）
    └── SHA256SUMS.txt
```

**未修改任何物理参数、器械参数、几何资产、规划路径或控制器。** 本轮唯一对工程的改动仍是上一轮的血管 `PointCollisionModel`（本轮获得了解析层面的有效性验证）。
