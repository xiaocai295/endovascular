# 碰撞与多器械映射架构（阶段 B）

日期：2026-11-24
工程：`/data1/wangtao/lerobot_training/endovascular`

---

## 1. 实际运行版本（不是最新文档）

| 组件 | 实际版本/位置 | 证据 |
|---|---|---|
| SOFA | **v23.06.00**，`sofa/SOFA_v23.06.00_Linux` | `SOFA_ROOT`；`libSofa.Component.Collision.Detection.Intersection.so.23.06.00` |
| BeamAdapter | 随该安装构建；二进制内源路径 `/tmp/BeamAdapter-v2306/src/...` | `strings libBeamAdapter.so`；源码头文件在 `sofa/.../plugins/BeamAdapter/include/BeamAdapter/` |
| SofaPython3 | 随该安装的 `plugins/SofaPython3` | `Sofa.__file__` |
| Intersector | `LocalMinDistance` | 生产 `_basic_setup()` |
| CollisionModel（旧） | vessel Triangle + Line；instrument Point + Line | `sofabeamadapter.py:294-320, 459-476` |
| CollisionModel（新原型） | vessel Triangle + Line；instrument **Sphere(`listRadius`)** + Line；Point 关闭 | `radius_aware_sofabeamadapter.py` |
| CollisionResponse | `FrictionContactConstraint` | 生产 `_basic_setup()` |
| 约束求解器 | `LCPConstraintSolver(mu=0.1, tolerance=1e-4, maxIt=3000, build_lcp=False)` | 生产 `_basic_setup()` |
| 梁求解器 | `EulerImplicitSolver` + `BTDLinearSolver` + `LinearSolverConstraintCorrection` | 生产 `_add_devices_combined()` |

关键文件 SHA256：

```
8fd88f1b86b5a430c53ef50954a97889bc1de79a35cd2237ee9cbda18c9f7b4e  libBeamAdapter.so
3954d414be0cd09f78ece917fb8d89e81e0c2fc052f995b28fa15b54a9ec76b5  libSofa.Component.Collision.Detection.Intersection.so
bab7a01fda4ee4e0c67678ee091ee9d2bc30918fca9c3b9fa2f9803485bde5da  repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py
```

本报告不把 SOFA 官方最新文档当成当前安装的行为；所有组件能力都在本机
SOFA v23.06 上实际加载/运行验证。

---

## 2. 完整数据链路

```
器械材料坐标 x_local
  → WireBeamInterpolation / WireRestShape（力学截面、静止形状）
  → InterventionalRadiologyController::applyInterventionalRadiologyController()
       （自适应梁节点、m_nodeCurvAbs、indexFirstNode）
  → MultiAdaptiveBeamMapping（碰撞点拓扑 + AdaptiveBeamMapping 子映射）
       （xPointList 全局材料坐标、所属器械、每步重定位）
  → CollisionModel（Point/Line 旧；Sphere+Line 新）
  → LocalMinDistance + FrictionContactConstraint + LCPConstraintSolver
  → AdaptiveBeamMapping::applyJT（接触约束反投影到 Rigid3 梁 DOF）
```

### 2.1 器械材料坐标 → 梁

- `WireRestShape` 的 `key_points` 把器械分成区间；`getCollisionSampling()` 用
  `(x_{i+1}-x_i)/numEdgesCollis_i` 作为碰撞点步长。
- `getInterpolationParam(x_curv)` 按 `x_curv <= straightLength` 选 `radius`，
  否则选 `radiusExtremity`。这证明**半径只进入力学截面**（`_A/_Iy/_Iz/_J`），
  不进入碰撞图元。
- `InterventionalRadiologyController` 每个 `AnimateBegin` 重建 `newCurvAbs`；
  新节点由上一时刻位置插值初始化；`totalLengthIsChanging()` 会把单器械尾部节点
  的 `modifiedCurvAbs` 回退 `dLength`，再用弹性把尖端带过去。
  → material 弧长/`xtip` 不是真实尖端位移；不能把活动弧长当进给。

### 2.2 碰撞点分布与归属

旧/新原型的共同基础（`MultiAdaptiveBeamMapping::init()`）：

- `numSeg = max_i(sum(num_edges_collis_i))`，碰撞 DOF 固定为 `numSeg+1`；
- 拓扑是一条固定索引链，`useCurvAbs=True`；
- `interventionalRadiologyCollisionControls()` 从组合器械最远端向近端，
  按当前器械的 `getCollisionSampling()` 步长逐个放置碰撞点；
- 每个点有：全局材料坐标 `x_abs`、局部材料坐标 `x_local`、所属器械
  （C++ 的 `firstInstruOnx`，即覆盖该点的最低 id 器械）；
- 超出已插入段的点被截断到 `x_abs=0`，全部堆在插入点；
- 当前生产器械的采样：tip 0.4189 mm、直段 0.500 mm；两种器械相同，
  但**不是均匀采样**，不能用“索引 × 0.5 mm”猜材料坐标。

本原型的 `src/device_profiles.py` **复现了同一算法**（不是索引猜测），
并用实际碰撞点的空间弧长做交叉校验：

- `n_points` 与 `MultiAdaptiveBeamMapping` 的 `numSeg+1` 一致；
- 单器械导丝 `xtip=20 mm` 时重建 41 个激活点，tip 区 6 个点半径 0.1015，
  直段 0.1525；实际碰撞点的相邻间距与重建的材料步长一致（直段 0.5 mm，
  tip 0.419 mm）；
- 双器械（导管 15 mm、导丝 25 mm）时重建的激活点 52 个，
  包络半径唯一值为 `{0.1015, 0.1525, 0.25, 0.45}`，导管覆盖区没有出现导丝半径，
  裸露区没有出现导管半径（D3 运行验证）。

### 2.3 半径怎样进入碰撞约束

`LocalMinDistance` 支持/忽略的图元对（`LocalMinDistance.h:37-56`）：

- 支持：**Triangle/Point、Sphere/Triangle、Line/Sphere、Line/Line、Line/Point** 等；
- 忽略：**Triangle/Line、Triangle/Triangle**。

因此：

| 通道 | 旧模型 | 新原型 |
|---|---|---|
| Triangle ↔ Point | 有效（全局 0.15 skin） | 关闭 |
| Triangle ↔ Sphere | 不适用 | **有效（逐球半径 + 0.02 裕量）** |
| Triangle ↔ Line | 无效（ignored） | 无效（ignored） |
| Vessel Line ↔ Point | 有效（未统计） | 关闭 |
| Vessel Line ↔ Sphere | 不适用 | **有效（未统计于生产）** |
| Vessel Line ↔ Line | **有效（未统计于生产）** | 有效（安全网） |

**关键安装版细节**：本机 `SphereCollisionModel` 的 Python 数据字段是
`radius`（标量默认值）和 **`listRadius`（逐球向量）**。只设 `radius=[...]`
只会把标量默认值设为列表第一个元素，逐球半径仍是默认值；必须设 `listRadius`。
这已在独立 SOFA 探针中用 bbox 实测验证：
`listRadius=[0.1,0.2]` → bbox `[-0.1,-0.2,-0.2] .. [1.2,0.2,0.2]`。
本轮所有原型运行都使用 `listRadius`。

**半径是否真的影响求解器**：D1 四种截面半径的稳定中心线间隙分别为
0.12182 / 0.16904 / 0.26959 / 0.46885 mm，对应 `r + 0.02`（0.1216 / 0.1724 /
0.27 / 0.47），最大误差 0.00336 mm。这直接证明半径进入了有效接触约束，
而不是只改了可视化或 bbox。

**概念分离**：

| 概念 | 当前值/含义 | 是否物理半径 |
|---|---|---|
| 器械实体半径 | 0.1016 / 0.1524 / 0.25 / 0.45 mm | 是 |
| 数值接触裕量 | 0.02 mm（候选） | 否，数值参数 |
| 检测报警范围 | `alarmDistance=0.5 mm` | 否，broad-phase 范围 |
| 旧全局皮肤 | 0.15 mm | 否，旧 `contactDistance` |
| 可视化半径 | 直段半径（尖端不收缩） | 近似 |
| 梁力学截面半径 | `WireRestShape.radius/radiusExtremity` | 力学，不是碰撞 |

### 2.4 约束反投影

- `AdaptiveBeamMapping::applyJT(cparams, ...)` 把碰撞图元上的约束
  `(n, v)` 通过 `J^T n` 映射回 Rigid3 梁节点的力和力矩；
- 旧模型只有 Point 时，点约束的反投影只能约束离散点；消融实验证明
  仅 2 个点接触无法约束 40 mm 柔性梁，导丝穿壁 7.8 mm；
- 新原型的球约束使用同一映射（`MultiAdaptiveBeamMapping` → 子映射 →
  `applyJT`），Line/Line 通道保留；D1/D3 的接触位置和间隙随梁运动变化，
  说明约束确实反投影回了梁自由度，而不是只存在于 collision DOFs。
- E1 短探针：最后一步 21 Triangle–Sphere + 9 Line–Sphere + 6 Line–Line = 36 接触，
  LCP 输出 **108 constraints = 3×36**，证明三条通道都进入约束求解。
- 约束乘子：Python 端 `LCP.constraintForces` 在步后为空，**不可观测**；
  本报告只使用检测接触数和 LCP 约束数，不把接触数当接触力。

---

## 3. 多器械内部耦合：当前是什么物理近似

当前生产实现是**共享机械自由度的同轴等效模型**：

- 所有器械共用一根 BeamAdapter 梁（一个 DOF 链）；
- 每个器械有自己的 `WireBeamInterpolation`，但共享 `MultiAdaptiveBeamMapping`
  和碰撞拓扑；
- 导管与导丝在重叠区**没有独立的内部接触约束**：没有导丝相对导管的内腔间隙、
  轴向滑移、相对滚转、内壁摩擦；
- “导管支撑导丝”在当前模型中体现为：重叠区的梁截面/刚度按所属器械计算，
  碰撞包络取最大半径；这不是经过验证的真实器械间接触；
- 因此，本轮新原型的“外包络半径”是**几何等效**，不是双器械内部接触模型。
  它适用于：
  - 导航层面的外轮廓碰撞、支撑近似；
  - 不适合：导丝在导管内滑动阻力、导管内腔间隙、导丝相对滚转的定量结论。

这一近似必须在论文/报告中明确标注，不能写成“真实导丝-导管接触”。

---

## 4. 旧模型到底错在哪里

1. **全局 0.15 mm 皮肤代替真实半径**：所有器械的碰撞中心线距壁都是 0.15 mm，
   与真实 r 无关。导丝（r=0.1016）被高估，微导管（r=0.25/0.45）被低估，
   导管真实外表面可穿壁 0.10–0.30 mm。
2. **Point 通道单独不足**：旧模型虽然 Line/Line 有效，但生产日志只统计
   Triangle–Point；仅点通道消融会让导丝穿壁 7.8 mm。
3. **观测口径不完整**：生产只监听 Triangle–Point 和 Triangle–Line；
   Vessel-Line ↔ Instrument-Line、Vessel-Line ↔ Instrument-Point 未统计。
   `n_contacts_line=0` 是假阴性。
4. **半径传递链路缺失**：`radius/radiusExtremity` 只进入 `WireRestShape` 力学截面
   和可视化；`PointCollisionModel`/`LineCollisionModel` 没有半径参数。
5. **内径未进入力学**：`inner_radius` 没有传给 `WireRestShape`，导管按实心截面计算。
6. **可视化尖端不收缩**：`Edge2QuadTopologicalMapping` 只用直段半径。

---

## 5. 新原型实际修复了什么

- 新增 `SphereCollisionModel`，逐点 `listRadius` = 外包裹半径（max over covering
  instruments），在每步碰撞检测前更新；
- 保留 `LineCollisionModel` 作为梁段–vessel 边的安全网；
- 关闭 `PointCollisionModel`，避免重复/覆盖球半径的旧皮肤；
- `contactDistance` 从 0.15 mm 降到 0.02 mm 纯数值裕量；
- 增加 Vessel-Line ↔ Sphere、Vessel-Line ↔ Line 监听，补齐观测通道；
- 半径归属基于材料坐标和覆盖器械，不按数组索引猜；
- 双器械重叠区取最大半径（导管包络），裸露导丝区用导丝半径；
- 梁节点自适应时每个子步重新计算半径，长度不符直接报错，不静默填充。

---

## 6. 仍未解决 / 未验证

1. **内部耦合**：仍是共享同轴梁；没有独立的导丝/导管内部接触、滑移、滚转、
   内腔摩擦。
2. **连续碰撞**：球+Line/Line 对三角面内部的覆盖不是数学完备的；粗网格 D2
   在本轮几何中最小弦间隙 +0.0059 mm，但分叉薄隔/更薄管腔仍需更细网格或 CCD。
3. **真实力学参数**：Mirage/Marathon 的 EI/GJ 未知；当前 E 值是等效推算。
4. **自然形状**：J-tip 2 mm/72° 是工程假设；真实 Marathon 是 flow-directed。
5. **内径/中空截面**：未进入力学。
6. **双器械运行**只在缓 S 形管上验证了包络归属；没有在 branch_37 全路径上验证。
