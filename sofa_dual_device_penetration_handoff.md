# SOFA / BeamAdapter 双器械脑血管导航穿壁问题交接

日期：2026-11-09  
当前结论：**穿壁仍未解决，不能宣称物理稳定，也尚未恢复全量 RL 训练。**

## 1. 项目背景与目标

项目使用 SOFA v23.06、BeamAdapter、SofaPython3 和 stEVE，模拟导丝与导管在脑血管内的联合推进，最终目标是训练双器械 RL 导航策略。

当前阻塞不是 RL 算法本身，而是固定起点、固定开环动作下，导丝真实尖端仍会穿出血管壁。需要先得到可复现、性能可接受的接触物理，再恢复训练主线。

### 不得更改的器械尺寸

- 导丝：Medtronic Mirage 0.008″
  - 远端直径 0.203 mm
  - 近端直径 0.305 mm
- 导管：Medtronic Marathon 1.5F
  - 远端直径 0.50 mm
  - 近端直径 0.90 mm

器械杨氏模量、密度、长度、半径和当前碰撞采样密度也不应被当作无依据扫参变量。

## 2. 当前仿真配置

核心文件：

```text
/data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py
```

当前已经回退到以下物理配置：

```text
FreeMotionAnimationLoop
DefaultPipeline
BruteForceBroadPhase
BVHNarrowPhase
LocalMinDistance
  contactDistance = 0.15 mm
  alarmDistance   = 0.5 mm
  angleCone       = 0.02
DefaultContactManager(response=FrictionContactConstraint)
LCPConstraintSolver
  mu        = 0.1
  tolerance = 1e-6
  maxIt     = 1000
  build_lcp = True
```

器械节点还使用：

```text
EulerImplicitSolver(rayleighStiffness=0.2, rayleighMass=0.1)
BTDLinearSolver
LinearSolverConstraintCorrection(wire_optimization=true)
```

血管碰撞模型包含 Triangle、Line、Point；器械包含 Line 和 Point，器械碰撞模型 `group=1`、`proximity=0`。

### 时间步与外层动作

```text
SOFA dt = 0.006 s
外层动作频率 = 7.5 Hz
每个外层动作 = 22 个 SOFA 子步
```

开环诊断动作：

```text
导丝：平移 8.0 mm/s，旋转 0.6 rad/s
导管：平移 6.0 mm/s，旋转 0.4 rad/s
导管 tip 处路径半径 < 0.45 mm 时停止导管，导丝继续
```

## 3. 固定完整起点

所有关键对照必须同时固定目标分支、目标 seed、插入点、插入方向和双器械初始旋转。只固定配置文本或目标分支是不够的。

```text
插入点：    [57.28, 86.30, 5.91]
插入方向：  [-0.33, 0.41, 0.85]
初始旋转：  [0.25744424357926954, 0.10384619671527331]
friction：  0.1

branch123：seed 2
branch37： seed 0
branch23： seed 7
```

注意：`MonoPlaneStatic.reset()` 不会把 seed 传给 SOFA simulation，因此验证脚本单独固定：

```python
env.intervention.simulation._rng = np.random.default_rng(0)
env.reset(seed=seed)
```

## 4. 测量链路中已经修复的问题

### 4.1 stEVE tracking 的 DOF off-by-one

SOFA 原始 `InstrumentCombined.DOFs.position` 顺序为插入端到尖端；`SofaBeamAdapter._update_properties()` 会反转一次，`TrackingOnly.device_trackings3d` 再反转回来计算累计长度。

原实现累计长度漏掉起点 0：

```python
cum_length = np.cumsum(length_btw_points)
```

导致非零插入长度下选中真实尖端后面的一个 DOF。现已改为：

```python
cum_length = np.cumsum(length_btw_points)
cum_length = np.concatenate(([0.0], cum_length))
```

最小例子：位置 `[0, 1, 2, 4]`、插入长度 `4`，旧逻辑返回 tip `2`，新逻辑返回真实 tip `4`。

修复文件：

```text
/data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/fluoroscopy/trackingonly.py
```

这只是测量与 RL 观察修复，不是接触物理修复。修复后 `tip_collision_gap=0`，说明真实 tip 确实位于碰撞点/线段覆盖上。

### 4.2 内部与外层 tip 一致性

诊断脚本在每个 SOFA 子步直接计算真实 tip，并在外层动作结束后与 `TrackingOnly` 的 tip 做 `1e-6` 一致性断言，避免再次测错位置。

### 4.3 壁面距离约定与双网格判定

使用 VTK `vtkImplicitPolyDataDistance`：

```text
当前腔内法线约定下：> 0 表示在腔内，<= 0 表示所测点中心已经出壁。
原始脑血管 OBJ 不可翻转法线，flipNormals=False。
```

穿壁判定同时测量：

1. 当前粗碰撞网格；
2. 原始高密网格。

**任一网格距离 <= 0 就判失败。** 不能只看粗网格仍为正就宣称安全，因为粗网格局部可能向外偏移。

### 4.4 LCP graph 不是穿透深度

`LCPConstraintSolver.graph` 输出的是 Gauss–Seidel `Error` 迭代序列，不是空间穿透深度。SOFA NLCP 收敛判据还涉及接触数 N，外部源码形式为 `error < tol * (N + 1)`。不能把 graph 最后的数值直接当作穿透残差并与 `1e-6` 比较。

`initial_guess` 的运行时默认值已经是 1，只是使用历史解加速，不是尚未启用的新修复。

## 5. 当前最关键的穿壁证据

日志：

```text
/tmp/branch123_trackingfix.log
```

对应失败视频：

```text
/data1/wangtao/lerobot_training/endovascular/branch123_trackingfix.mp4
```

### 5.1 接触曾经正常存在

在 outer 64 的大部分内部子步：

- 真实 tip 粗网格壁面距离约 `0.149–0.151 mm`；
- `tip_contact_gap` 多为 `0.001–0.007 mm`；
- 说明真实 tip 的 Point–Triangle 接触确实曾工作，并将 tip 保持在 `contactDistance=0.15` 附近。

这里的 `tip_contact_gap` 是“真实 tip 到现有点接触对位置的最小距离”，不是物理壁面间隙；没有接触时不能把它解释为壁面 clearance。

### 5.2 越界前先发生点接触丢失

```text
internal 1431：wall= 0.149497 mm，tip_contact_gap=0.291 mm
internal 1432：wall= 0.150266 mm，tip_contact_gap=0.178 mm
internal 1433：wall= 0.149739 mm，tip_contact_gap=0.211 mm
internal 1434：wall= 0.150303 mm，tip_contact_gap=0.819 mm
internal 1435：wall= 0.149760 mm，tip_contact_gap=1.178 mm
internal 1436：wall= 0.149967 mm，tip_contact_gap=1.040 mm
internal 1437：wall=-0.083158 mm，original=-0.086790 mm
               tip_contact_gap=0.971 mm，tip_segment_gap=0
```

首次真实 tip 越界：

```text
outer = 66
internal = 1437
wall_signed = -0.083158 mm
wall_original = -0.086790 mm
tip_vessel = [78.19312040099972, 115.77393007202934, 27.797179997207817]
```

### 5.3 当前最有依据的因果链

1. 真实 tip 位于器械碰撞拓扑内，碰撞点和碰撞线段覆盖正常。
2. Point–Triangle 接触此前正常存在，并维持约 0.15 mm stand-off。
3. outer 66 的局部运动过程中，tip 附近的 Point–Triangle 接触消失。
4. SOFA v23.06 的 `LocalMinDistance` 没有 Triangle–Line `computeIntersection`，因此器械线段不能由当前 intersector 自动生成血管三角形后备接触。
5. 随后真实 tip 在粗网格和原始网格上同时穿出。

该链条有日志和源码支持，但“为什么局部点接触在这一步消失”仍是需要进一步解释的核心问题。不能仅凭上述链条认定某一种修复必然有效。

## 6. 已尝试方案与真实效果

| 方案 | 结果 | 当前处理 |
|---|---|---|
| 固定目标 seed，但不固定器械初始旋转 | 不同进程失败步数仍不同 | 已修复，显式固定 SOFA RNG |
| tracking off-by-one | 旧测点落后一个 DOF，接触与越界时刻被误读 | 已修复，不是物理修复 |
| `contactDistance=0.3` | 仍在第 64 步附近穿出，未改善 | 已回退到 0.15 |
| 单纯提高 `maxIt=10000` | outer 64 / internal 1405 严重失控：粗网格 `-18.664066 mm`，原网格 `-18.550560 mm` | 已回退到 1000，不再沿此方向扫参 |
| 把 `initial_guess` 当作新修复 | 检查发现默认已经为 1 | 无改动 |
| 怀疑只是粗网格假穿出 | 同一时刻原始高密网格也为负，排除单纯误报 | 保留双网格测量 |
| NPI，`useLineLine=True`，`build_lcp=True` | 超过 4 分 35 秒仍未完成第一个外层动作，堆栈在 `FrictionContact<Line, Line>::setDetectionOutputs` | 失败，未产生有效视频 |
| NPI，`useLineLine=False`，`build_lcp=True` | 首步未完成，堆栈在 `nlcp_gaussseidel` | 失败 |
| NPI，`useLineLine=False`，`build_lcp=False` | 单步冒烟测试仍未完成，堆栈仍在 Line–Line 接触响应 | 失败 |
| 回退 LMD，`build_lcp=True` | 单步正常完成，14.77 秒，包含初始化与两帧渲染；step 1 粗/原网格距离为 `1.856/1.953 mm` | 当前代码状态，只是恢复可运行基线，不是完整穿壁验证 |

NPI 三次实验都在首步终止，没有生成能证明物理改善的视频。不能将“理论上增加检测类型”写成“已经修复”。

## 7. NPI 调研后确认的事实与误区

### 7.1 LMD 与 NPI 的检测差异

SOFA v23.06 `LocalMinDistance.h` 声明了 Line–Line、Triangle–Point 等，但没有 Triangle–Line `computeIntersection`。

`NewProximityIntersection` 通过 `MeshNewProximityIntersection` 注册 Triangle–Line，默认计算：

- 三角形三个顶点–器械线段；
- 器械线段两个端点–三角形；
- 当 `useLineLine=True` 时，再增加三角形边–器械线段的离散边–边检测。

官方源码：

```text
https://github.com/sofa-framework/sofa/blob/v23.06.00/Sofa/Component/Collision/Detection/Intersection/src/sofa/component/collision/detection/intersection/MeshNewProximityIntersection.cpp#L150-L185
```

### 7.2 `useLineLine=False` 不会关闭独立 Line–Line 模型对

NPI 无条件注册 `LineCollisionModel`–`LineCollisionModel`。`useLineLine` 只控制 Triangle–Line / Triangle–Triangle 内部的边–边部分。因此即使设为 False，当前场景仍可能创建 Line–Line 接触并进入相应 `FrictionContact<Line, Line>` 响应。

注册源码：

```text
https://github.com/sofa-framework/sofa/blob/v23.06.00/Sofa/Component/Collision/Detection/Intersection/src/sofa/component/collision/detection/intersection/MeshNewProximityIntersection.cpp#L32-L49
```

### 7.3 NPI 不是 CCD

NPI 的所有这些检测都是当前时间步的离散几何检测，不计算器械在一个时间步内的扫掠碰撞时刻，不能保证薄壁不穿透。

SOFA 官方到 v25.12 才发布基于 TightInclusion 的点–三角/边–边 CCD：

```text
https://www.sofa-framework.org/about/sofa-v25-12/
```

但 SOFA 升级与 BeamAdapter/stEVE 的兼容性尚未验证，不能把升级当作已确定方案。

### 7.4 其他成熟项目怎么做

- BeamAdapter 官方血管碰撞示例使用 LMD + 摩擦接触，没有专用 tip 防穿透约束：
  https://github.com/sofa-framework/BeamAdapter/blob/master/examples/SingleBeamDeploymentCollision.scn
- BeamAdapter 三器械示例同样使用 stock collision pipeline：
  https://github.com/sofa-framework/BeamAdapter/blob/release-v23.06/examples/3instruments_collis.scn
- stEVE 上游使用 LMD，约为 `contactDistance=0.3`、`alarmDistance=0.5`、LCP tolerance `1e-4`，没有专用 tip 约束：
  https://github.com/lkarstensen/stEVE/blob/main/eve/intervention/simulation/sofabeamadapter.py
- 未找到 NPI 在 BeamAdapter 导丝/导管场景中的官方性能基准或稳定性保证，也未找到可直接照抄的薄壁防穿透专项方案。

官方示例的接触距离多为厘米/较大尺度场景参数，不能直接照搬到亚毫米脑血管。

## 8. 碰撞网格本身的限制

临时粗网格：

```text
/tmp/cerebral_collision_10k.obj
```

统计：

```text
粗网格：4,548 点，9,092 三角面，3 条非流形边
原网格：90,926 点，181,848 三角面
中心线处粗/原有符号距离平均绝对差约 0.159 mm
局部最大差约 0.310 mm
```

真实 tip 日志也出现过粗网格保持约 `0.150 mm` 时，原网格约为 `-0.003` 到 `-0.009 mm` 的局部差异。

因此：

- 粗网格误差不是本次全部穿壁的解释，因为严重穿出时两层网格同时为负；
- 但粗网格也不能直接作为正式训练定稿；
- 后续需要修复非流形边并控制局部几何误差，不能用粗网格正距离掩盖原网格小幅穿出。

## 9. 当前关键文件

```text
仿真与接触配置：
/data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py

真实 tracking 修复：
/data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/fluoroscopy/trackingonly.py

固定起点、开环动作、内部子步诊断、双网格判定和视频：
/data1/wangtao/lerobot_training/endovascular/record_sofa_video.py

双器械尺寸与碰撞采样：
/data1/wangtao/lerobot_training/endovascular/repositories/stEVE_bench/eve_bench/cerebrovascular.py

关键完整基线日志：
/tmp/branch123_trackingfix.log

maxIt=10000 失败日志：
/tmp/branch123_lcp10000.log

NPI 首次失败日志：
/tmp/branch123_npi.log

NPI 第二组失败日志：
/tmp/branch123_npi_noll.log

NPI 单步冒烟失败日志：
/tmp/branch123_npi_smoke.log

回退后 LMD 单步验证：
/tmp/branch123_lmd_restore_smoke.log

真实 tip 失败视频：
/data1/wangtao/lerobot_training/endovascular/branch123_trackingfix.mp4
```

`/tmp` 是临时目录，交接给其他 AI 或另一台机器时需要另外打包日志与临时网格。

## 10. 复现方法

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
DISPLAY=:99 CUDA_VISIBLE_DEVICES=1 python record_sofa_video.py \
  --branch 123 \
  --collision-mesh /tmp/cerebral_collision_10k.obj \
  --out /data1/wangtao/lerobot_training/endovascular/branch123_repro.mp4 \
  --render-from 60 \
  --max-steps 200
```

branch37 和 branch23 只需替换 `--branch`，脚本会根据目标分支找到固定 seed，并固定相同插入状态与初始旋转。

最终通过标准不是“运行更久”或“失败形式改变”，而是：

1. 三条分支均从完整固定起点复验；
2. 每个 SOFA 内部子步的真实 tip 均被监测；
3. 粗网格和原始网格距离均保持为正；
4. 内部/外层 tip 一致；
5. 接触求解没有失控；
6. 单步性能能够支持后续 RL；
7. 双器械相互作用没有被静默禁用；
8. 最终碰撞网格几何误差和非流形问题得到处理。

## 11. 希望其他 AI 重点解决的问题

1. 解释 outer 66 中 Point–Triangle 接触丢失的具体几何/拓扑/求解原因，而不仅是重复“增加接触”。
2. 判断当前因果链是否还有未排除的假设，例如接触法线、三角面 flags、粗网格局部拓扑、BeamAdapter 碰撞 DOF 映射、约束响应或单步位移。
3. 若提出自定义 Triangle–Line / segment–wall 接触，说明如何注册到 SOFA、如何去重、如何限制接触对数量、如何与 `FrictionContactConstraint` 和 BeamAdapter mapping 配合，以及为什么不会重演 NPI 的首步性能问题。
4. 若提出 CCD 或自适应子步，说明当前 SOFA v23.06 上具体可用的实现路径；安全停止只能算缓解，不能冒充无穿透物理解。
5. 若建议升级 SOFA v25.12，先分析 BeamAdapter、SofaPython3、stEVE 的兼容性和迁移成本，不要只给版本名。
6. 所有建议必须给出可证伪的实验、关键日志指标和回退条件。不要继续无依据扫 `maxIt`、接触距离、器械刚度或器械尺寸。

## 12. 可直接复制给其他 AI 的提示词

```text
你是一名熟悉 SOFA、BeamAdapter、SofaPython3、stEVE 和介入器械接触仿真的高级工程师。请阅读我上传的《sofa_dual_device_penetration_handoff.md》以及随附源码、日志和失败视频，独立诊断双导丝/导管脑血管仿真中的真实 tip 穿壁问题。

背景要点：SOFA v23.06 + BeamAdapter + stEVE，当前 LMD + FrictionContactConstraint。固定起点 branch123 在 outer 66 / internal 1437 首次穿出，粗网格和原始网格距离分别为 -0.083158 和 -0.086790 mm。真实 tip 的 Point–Triangle 接触此前维持约 0.15 mm，但越界前先丢失；LMD 不实现 Triangle–Line。NPI 的三种有依据组合都因 Line–Line 接触响应或 NLCP 首步无法完成而失败，现已回退。tracking off-by-one、初始旋转未固定等测量问题已经修复，不要把它们再次当作当前物理根因。

请按以下格式输出：
1. 先复述你理解的完整因果链，并将每一项标为“已有直接证据 / 合理推断 / 尚未验证”。
2. 指出当前诊断还可能遗漏的关键因素，以及需要补充的最小 instrumentation；不要泛泛而谈。
3. 给出最多 3 个解决方案，按优先级排序。每个方案必须包含：官方源码或论文依据、具体修改文件/类/函数、为什么能解决接触丢失、接触对数量与性能影响、最小验证实验、失败判据和回退条件。
4. 选择其中一个首选方案，给出最小代码 patch 或可实现的伪代码。若信息不足，不要编造 API；明确列出需要我提供的源码或运行时数据。
5. 设计 branch123 -> branch37 -> branch23 的固定起点验证矩阵，必须同时检查粗/原网格真实 tip 距离、内部/外层 tip 一致性、接触类型、LCP 状态和运行性能。
6. 区分“物理修复”“安全停止/ mitigation”“测量修复”，不要把推迟穿壁或改变失败形式称为根治。

硬约束：
- 导丝 Mirage 0.008″ 和导管 Marathon 1.5F 的真实尺寸不得更改。
- 不翻转血管法线；当前 flipNormals=False 符合腔内距离约定。
- 不把 NPI 称为 CCD；SOFA v23.06 的 NPI 是离散检测。
- 不建议无依据重复 maxIt=10000、contactDistance 扫参或器械刚度/密度扫参。
- 不直接使用临时粗网格作为训练定稿。
- 不静默关闭双器械相互作用来换取表观稳定。
- 所有关键论断尽量给 SOFA/BeamAdapter 官方源码、issue 或论文链接；没有证据就明确写未知。
- 在三分支固定起点、双网格距离和性能全部通过前，不得宣称可以恢复全量 RL。

请用中文回答，优先做有源码依据、可复现、可回退的工程诊断，而不是通用碰撞科普。
```

## 13. 建议随文档提供给其他 AI 的材料

最低集合：

1. 本 Markdown 文档；
2. `sofabeamadapter.py`、`trackingonly.py`、`record_sofa_video.py`、`cerebrovascular.py`；
3. `/tmp/branch123_trackingfix.log`；
4. 三个 NPI 失败日志和 `maxIt=10000` 失败日志；
5. `branch123_trackingfix.mp4`；
6. 若对方需要查看网格，再提供原始血管 OBJ 与临时粗网格，并明确粗网格不是训练定稿。
