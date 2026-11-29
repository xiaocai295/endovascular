# SOFA/BeamAdapter 脑血管双器械：器械规格定案、碰撞模型修复与物理验收

日期：2026-11-24
工程：`/data1/wangtao/lerobot_training/endovascular`
独立目录：`diagnostics/device_collision_resolution_v1/`

---

## 0. 执行摘要

本轮完成了三件事：

1. **器械规格定案**：确定 Medtronic Mirage 0.008″（103-0608）和 Marathon 1.5F
   （105-5056）的厂家几何；把当前仿真的力学参数、工程假设和数值参数逐项分类。
   真实 EI/GJ、真实 taper、真实自然形状仍缺数据，已明确标为待标定。
2. **半径感知碰撞原型**：在独立源码副本中把器械 `PointCollisionModel` 替换为
   `SphereCollisionModel`（逐点 `listRadius` = 外包裹半径），保留 `LineCollisionModel`，
   把 `contactDistance` 从 0.15 mm 降到 0.02 mm 纯数值裕量；半径在每个子步碰撞检测前
   按材料坐标/器械覆盖关系更新。
3. **有限短实验验收**：8 条正式短实验全部通过；原型碰撞状态 **PASS**。
   双器械物理保真度仍为 **PARTIAL**（共享同轴 DOF、无内部接触、真实 EI/GJ 未知、
   连续面内碰撞非数学完备）；branch_37 导航 **NOT_EVALUATED**（按约束未跑）。

关键数字：

| 截面 | 真实半径 | 实测稳定中心线间隙 | 与 `r+0.02` 误差 | 真实表面间隙 |
|---|---|---|---|---|
| 导丝远端 | 0.1016 | **0.121819** | +0.000220 | +0.020220 |
| 导丝近端 | 0.1524 | **0.169045** | −0.003355 | +0.016645 |
| 微导管远端 | 0.2500 | **0.269585** | −0.000415 | +0.019585 |
| 微导管近端 | 0.4500 | **0.468845** | −0.001155 | +0.018845 |

旧模型中四种截面全部约 0.1500 mm；新模型按真实半径分离。

---

## 1. 当前真实规格是否已经定案？

**几何规格：是。力学参数：部分。**

| 项目 | 结论 |
|---|---|
| Mirage 0.008″（103-0608） | 远端 0.2032 mm、近端 0.3048 mm、线圈 100 mm、可用长度 2000 mm；实心 |
| Marathon 1.5F（105-5056） | 远端 0.50 mm、近端 0.90 mm、远端 ID 0.3302 mm、近端 ID 0.3810 mm、可用 1650 mm、涂层 250 mm |
| 仿真长度 | 300 mm 是截短，不是真实长度 |
| J-tip 2 mm/72° | **工程假设/可控塑形参数**，不是厂家形状 |
| 100 mm 线圈 | 未作为独立柔顺段建模 |
| 250 mm 涂层 | 未作为柔软段/厚度建模 |
| E_tip / E_straight | 由 Synchro 14 / Echelon 10 按 E·d⁴ 推算，**不是 Mirage/Marathon 实测** |
| 真实 EI(s)/GJ(s)、taper 剖面 | **未获取，标为待标定** |
| 导管内径 | 厂家有数据，但**没有传入 WireRestShape**；力学按实心截面 |
| 可视化尖端 | 用直段半径，尖端不收缩 |

证据：`device_specification.md`、`parameter_source_matrix.csv`、
`device_model_baseline.json`。

---

## 2. 旧碰撞模型究竟错在哪里？

1. **全局 0.15 mm 皮肤代替真实半径。**
   `LocalMinDistance.contactDistance=0.15` 是检测阈值，但在旧栈中成为所有器械
   碰撞点与壁面的稳定中心线间隙。导丝 r=0.1016 被高估约 0.049 mm；
   微导管 r=0.25/0.45 被低估，真实外表面可穿壁 0.10–0.30 mm。
2. **半径没有进入碰撞链路。**
   `radius/radiusExtremity` 只进入 `WireRestShape` 的力学截面和 `Edge2Quad` 可视化；
   `PointCollisionModel`/`LineCollisionModel` 没有半径参数。
3. **观测通道不完整。**
   生产只监听 Triangle–Point 和 Triangle–Line；Triangle–Line 被 LMD 忽略（恒 0），
   但 **Vessel-Line ↔ Instrument-Line 有效且是旧模型的支撑主力**（60–65 接触），
   生产日志完全看不到。旧结论“线接触恒为 0 / 只有 Triangle–Point 有效”不成立。
4. **仅点通道不足。**
   旧模型消融：关闭任一侧线模型后，仅 2 个点接触无法约束 40 mm 柔性梁，
   导丝穿壁到 **−7.81 mm**，20 个碰撞点出壁。
5. **内径/中空截面未进入力学。**
   `inner_radius` 没有传给 `WireRestShape`；导管按实心截面计算。
6. **可视化尖端不收缩。**
   `Edge2QuadTopologicalMapping` 只传直段半径。

---

## 3. 新模型实际修复了什么？

- 器械侧 `PointCollisionModel` → **`SphereCollisionModel`**；
- 每个球使用 **`listRadius`**（逐球向量）而不是 `radius` 标量；
  本机 SOFA v23.06 的 `SphereCollisionModel` 同时有这两个字段，
  只设 `radius=[...]` 不会设置逐球半径（已用 bbox 实测验证）。
- 每个碰撞点的半径 = **所有覆盖该全局材料坐标的器械的截面半径最大值**
  （外包裹/outer envelope）；
- 半径在每个子步 `Sofa.Simulation.animate()` 之前更新；
- 保留 `LineCollisionModel` 作为梁段–vessel 边的安全网；
- `contactDistance` 从 0.15 mm 降到 **0.02 mm** 纯数值裕量；
- 补齐 Vessel-Line ↔ Sphere、Vessel-Line ↔ Line 监听；
- 半径长度与 `MultiAdaptiveBeamMapping` 的 `numSeg+1` 不一致时直接 `RuntimeError`，
  不做静默截断/按索引猜。

代码：`src/radius_aware_sofabeamadapter.py`、`src/collision_radius.py`；
候选补丁：`integration.patch`（`git apply --check` 通过，未应用）。

---

## 4. 每种器械、每个典型截面的实际碰撞距离

正式实验 D1（已知弯管：管腔 R=0.8 mm，bend R=3 mm，margin=0.02 mm；
比直管更不利，几何完全已知）。
D1/D5 使用 60 mm 均匀直线截面器械（121 个碰撞点）隔离半径变量；
D3 使用 300 mm 真实 Mirage/Marathon（602 个碰撞点）验证双器械包络。

| 测试 | 真实半径 | 预期 `r+margin` | 实测稳定中心线间隙 | 误差 | 最小表面间隙 | 接触通道 |
|---|---|---|---|---|---|---|
| 导丝远端 | 0.1016 | 0.1216 | **0.121819** | +0.000220 | +0.020220 | 66 / 0 / 33 / 51 |
| 导丝近端 | 0.1524 | 0.1724 | **0.169045** | −0.003355 | +0.016645 | 80 / 0 / 34 / 59 |
| 微导管远端 | 0.2500 | 0.2700 | **0.269585** | −0.000415 | +0.019585 | 100 / 0 / 70 / 74 |
| 微导管近端 | 0.4500 | 0.4700 | **0.468845** | −0.001155 | +0.018845 | 223 / 0 / 241 / 131 |

通道顺序：Triangle–Sphere / Triangle–Line / Vessel-Line ↔ Sphere / Vessel-Line ↔ Line。
最大中心距误差 **0.0034 mm**，远小于暂定 0.02 mm 工程上限；所有表面间隙为正。

图：`results/fig_radius_validation.png`。

![radius validation](results/fig_radius_validation.png)

---

## 5. 导丝–导管共享自由度/内部耦合是什么物理近似？

**当前是共享机械自由度的同轴等效模型，不是独立的双器械内部接触模型。**

- 所有器械共用一根 BeamAdapter 梁（一个 Rigid3 DOF 链）；
- 每个器械有自己的 `WireBeamInterpolation`，但共享 `MultiAdaptiveBeamMapping`
  和碰撞拓扑；
- 重叠区没有导丝相对导管的轴向滑移、相对滚转、内腔间隙、内壁摩擦；
- “导管支撑导丝”是几何/刚度等效，不是经过验证的器械间接触；
- 新原型的半径规则是“覆盖器械的最大外半径”，即**外包裹近似**；
  它解决的是碰撞外轮廓，不是内部接触力学。

适用范围：导航层面的外轮廓碰撞、支撑近似、半径归属验证。
不适用范围：导丝在导管内滑动阻力、内腔间隙、相对滚转的定量结论。

D3 双器械验证（缓 S 形管 R=1.0 mm，bend R=6 mm）：

| 项目 | 结果 |
|---|---|
| 导管 xtip / 导丝 xtip | 14.52 / 25.18 mm |
| 导管覆盖区半径集合 | **{0.25, 0.45}**（无 0.1015/0.1525） |
| 裸露导丝区半径集合 | **{0.1015, 0.1525}**（无 0.25/0.45） |
| 最小表面间隙 | **+0.019077 mm** |
| 通道 | 148 / 0 / 78 / 17 |
| 交叉污染 | 无 |

---

## 6. 连续梁碰撞是否可信？

**在已测几何内可信；不是数学完备的连续碰撞。**

- D2 粗网格（R=0.6 mm，bend R=2 mm，n_circ=16，轴向 2 mm）：
  - 球中心最小表面间隙 **+0.018812 mm**；
  - 球中心之间完整折线 41 点/段细分后，最小表面间隙 **+0.005936 mm**；
  - 低于 −0.02 mm 的采样数 **0**；
  - 通道 144 / 0 / 53 / 41，无 NaN。
- 这说明“球 + Line/Line”在本粗网格最不利几何中没有出现实体穿壁；
  但 Line/Line 只覆盖 vessel 网格边，不覆盖三角面内部；
  分叉薄隔、更薄管腔、极粗网格仍可能漏检。
- SOFA v23.06 不提供 TightInclusion CCD；本轮没有升级系统。
  → 结论：连续碰撞“在验收几何内 PASS”，但“全局数学完备”仍为 **未解决**。

---

## 7. 是否存在新的数值问题？

- 8 条正式短实验：**无 NaN/Inf**，无求解崩溃。
- D1 最大中心距误差 0.0034 mm；D5 dt 减半（0.0015 s）与 dt=0.003 的差
  **0.001085 mm**，不敏感。
- 大半径（r=0.45）接触数较高（223 Triangle–Sphere / 241 Line–Sphere / 131 Line–Line），
  但稳定、无 NaN；这是紧配合的预期代价。
- E1 短探针：最后一步 21 Triangle–Sphere + 9 Line–Sphere + 6 Line–Line = 36 接触，
  LCP 输出 **108 constraints = 3×36**，证明三条通道都进入约束求解。
- 约束乘子：Python 端 `LCP.constraintForces` 在步后为空，**不可观测**；
  本报告只使用检测接触数和 LCP 约束数，不把接触数当接触力。
- debug 失败（不计入正式验收）：
  1. **紧 S 弯双器械**（R=0.8，bend R=3）：导管在第一个弯后卡住，
     最终中心线间隙 −14.9 mm；这是紧弯+共享梁的几何/稳定性问题。
  2. **真实 J-tip 直管入口**：20.1 mm 材料进给仅 3.44 mm 实际尖端位移；
     J-tip 横向占用在 0.8 mm 半径入口卡住。这是自然形状/入口几何问题，
     不是半径映射问题；本轮按约束未修改 J-tip。

---

## 8. 已解决 / 未解决

### 已解决

- 器械真实几何定案与参数来源分级；
- 半径进入有效碰撞约束（四种截面，误差 ≤0.0034 mm）；
- 导丝/导管外包裹半径独立表示；
- 导管覆盖区/裸露导丝区半径归属正确（D3）；
- 动态梁节点激活不破坏半径数组（D4：60 mm 器械 121 点、0 mismatch、无 NaN；
  生产 300 mm 器械对应 602 点）；
- 保留并验证 Line/Line 通道；
- 接触通道观测补齐（Triangle–Sphere / Line–Sphere / Line–Line）；
- 旧 `fwd116` 量纲/语义修复（拆成 mm/step、位移方向余弦、尖端切向余弦）；
- 旧分支滞回缺陷修复并做历史轨迹离线回归；
- 候选补丁可应用性检查通过。

### 未解决

- 双器械独立 DOF/内部接触（轴向滑移、滚转、内腔间隙、摩擦）；
- Mirage/Marathon 真实 EI(s)/GJ(s)、taper 剖面；
- 真实 Mirage 100 mm coil 柔顺段、真实 Marathon flow-directed 形状；
- 导管内径/中空截面力学；
- 三角面内部/分叉薄隔的数学完备连续碰撞；
- branch_37 全路径双器械导航验证；
- J-tip 在 0.8 mm 入口的几何卡住（自然形状问题）。

---

## 9. 新评测逻辑与历史回归

### E2：`fwd116` 量纲修复

旧 `fwd116 = dot(move_dir, tan116)` 实际是**方向余弦（无量纲）**，
不是 mm/step。新字段：

- `tip_disp_mm_per_step`：尖端有向位移大小，mm/step；
- `tip_disp_dir_cos`：位移方向与 116 切向的余弦，无量纲；
- `tip_tangent_dot_goal`：器械尖端切向与 116 切向的余弦，无量纲；
- 位移接近零时方向余弦置 NaN，并记录 `move_dir_valid=false`。

历史数据（pc_a 228 步 / pc_b 226 步）：

| 指标 | pc_a | pc_b |
|---|---|---|
| 平均 mm/step | 0.5171 | 0.5223 |
| 位移方向余弦均值 | 0.4812 | 0.5188 |
| 尖端切向余弦均值 | 0.2984 | 0.5113 |
| 零位移步 | 0 | 0 |

典型反例：pc_b 步 190 的旧 `fwd116≈0.971`（看起来“很向前”），
但真实位移只有 **0.0063 mm/step**；把方向余弦当成位移会误判。

### E3：分支滞回修复

旧逻辑：`if prev in cand and (best_d - prev_d) < margin: return prev`。
当 `best_d` 比 `prev_d` 小很多时，差值仍为负，**永远保留 prev**。

新逻辑：只有 `abs(best_d - prev_d) <= margin` 才保留 prev；
若 best 比 prev 近超过 margin，切换到 best；交汇区返回 junction。

历史回归：

| 项目 | pc_a | pc_b |
|---|---|---|
| old/new 标签或状态变化 | 1 | 24 |
| old 标签与 new 不同 | 1 | 23 |
| 旧 116 计数 | 0 | 13 |
| 新 116 计数 | 0 | 36 |
| 最大持续 116 run（2 mm 标准） | 0 | 12 步 / arc 增益 0.088 mm |

pc_b 步 190 起旧逻辑保持 51，而 116 更近（d116=0.652 mm，r116=0.694 mm）；
新逻辑归到 116，但状态是 **wall**（d116 > 0.6·r+0.05），不是“进入”。
**原冻结的 2 mm 持续进入标准没有降低；结论仍是未实现持续 116 进入。**

CSV：`results/e2_metrics_pc_a_3mm.csv`、`results/e2_metrics_pc_b_3mm.csv`、
`results/e3_branch_regression_pc_a_3mm.csv`、
`results/e3_branch_regression_pc_b_3mm.csv`、`results/e_metrics_summary.json`。

---

## 10. 新模型能否进入下一阶段脑血管导航对照？

**可以进入“碰撞模型 A/B 对照”，但必须保留以下前提：**

1. 先把 `integration.patch` 应用到生产 `sofabeamadapter.py` 的**独立分支/副本**，
   不要直接改当前生产文件；
2. 先跑 wire-only 与短双器械 case，确认新模型在真实脑血管网格上无 NaN、
   无大面积穿壁、接触数可接受；
3. 再做旧模型 vs 新模型的 A/B（同一路径、同一动作、同一 seed）；
4. 不能把新模型的导航成功率提升归因于“更真实的内部接触”——
   它只是外包裹半径碰撞；内部耦合仍是同轴共享 DOF；
5. branch_37 全路径搜索、SAC 训练、长程导航按本轮约束**不得启动**，
   必须等碰撞模型在真实血管网格上通过短验收后再评估。

**集成注意**：候选 patch 中 `_contact_listener` 改为监听 **Triangle–Sphere**；
下游 `env.contact_counts()` 若仍把它标成 “point contact” 会误读，应在评测层改名为
sphere 或增加独立字段。`_line_contact_listener` 仍是 Triangle–Line（恒 0）；
新增的 `_vessel_line_sphere_listener` / `_vessel_line_line_listener` 才覆盖另外两条有效通道。

---

## 11. 是否还缺少关键力学参数或插件能力？

### 缺少的参数

- Mirage/Marathon 的真实 EI(s)、GJ(s) 沿长度分布；
- 真实 taper 长度/剖面；
- Mirage 100 mm coil 的柔顺段力学；
- Marathon flow-directed 真实自然形状；
- Marathon 近端真实模量；
- 导管内径/中空截面的力学参数。

### 插件/版本能力

- SOFA v23.06 `LocalMinDistance` **不支持 Triangle/Line**；Line/Line 是有效通道；
- `SphereCollisionModel` 在本机有 `listRadius` 逐球半径，**可用**；
- 没有 TightInclusion CCD；连续碰撞需升级 SOFA 或自己实现；
- Python 端读不到约束乘子（`constraintForces` 空），只能读接触计数和 LCP 约束数；
- 没有独立的导丝/导管 DOF 或内部接触插件；需要改 BeamAdapter/自建双梁。

详见 `missing_evidence.md`。

---

## 12. 产物清单

| 文件 | 内容 |
|---|---|
| `device_specification.md` | 器械规格定案与参数分类 |
| `parameter_source_matrix.csv` | 逐项参数来源 |
| `device_model_baseline.json` | 机器可读基线 |
| `collision_architecture.md` | 碰撞/映射/半径/内部耦合架构 |
| `experiment_manifest.csv` | 8 条正式实验 + 2 条 debug |
| `run_config.json` | 公共运行配置（SOFA v23.06、LMD margin、LCP、threads） |
| `validation_summary.csv` | D1–D5 汇总 |
| `acceptance_checklist.json` | 10 条验收关口 |
| `integration.patch` | 候选补丁（未应用，`git apply --check` 通过） |
| `reproduce.sh` | 复现脚本 |
| `src/` | 原型、几何、实验、E2/E3、分析源码 |
| `results/` | JSON/NPZ/CSV/图 |
| `logs/` | 完整运行日志 |

证据压缩包：`/data1/wangtao/lerobot_training/device_collision_resolution_evidence.tar.gz`
（含 `MANIFEST.txt` 与 `SHA256SUMS`，已用 `sha256sum -c` 验证）。

实验计数说明：正式验收 8 条；另有 2 条 debug（紧 S 弯双器械、真实 J-tip 入口）
和 1 个 E1 LCP 短探针（仅 12 步）用于原型调试/通道验证，不计入正式验收。
本轮总仿真墙钟远低于 90 min 预算；所有运行均单 worker、单线程数值库。

图：

![node switch](results/fig_node_switch.png)

---

## 13. 最终状态

- **碰撞半径原型：PASS**（8/8 正式短实验）。
- **双器械物理保真度：PARTIAL**（共享同轴 DOF；内部接触/真实 EI-GJ/连续面内碰撞未解决）。
- **branch_37 导航：NOT_EVALUATED**（按约束未跑）。
- **生产源码：未修改**；`integration.patch` 仅作为候选补丁。
