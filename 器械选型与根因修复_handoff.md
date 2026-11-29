# 脑血管导管器械选型与训练根因修复 — Handoff

> 用途：下一次对话直接接上。本文件固化本次「为什么训练卡在 35% → 器械参数哪里错了 → 最终选哪款器械 → 下一步做什么」的完整结论。
> 更新日期：2026-11-08

---

## 1. 背景与核心问题

- 场景：脑血管机械取栓（MT 第二阶段）双器械自主导航，SAC + SOFA/BeamAdapter 仿真，stEVE 框架。
- 症状：训练成功率长期卡在 **25%~35%**（历史最佳 35.7%），感觉「一直徘徊没进步」。
- 离线 98-seed 分层 eval（checkpoint714288）结果：总成功率 36.7%，**随路径长度分层**：
  - 153(80mm)=100%、48(86.5mm)=77.8%、49(93mm)=52.9%
  - **37(128.4mm)=0%、23(175mm)=0%、123(249.6mm)=0%** ← 长路径全 0%

## 2. 根因定位结论

1. 用 `verify_direction.py` 定量回放 seed 6（brain_branch_23, 175mm）：
   - step 30 弧长进度达到峰值 31.8% → 之后回退 → 冻结在 23%，200 步结束 `terminal=False`。
   - **结论：是「推进到一半卡住/打转」，不是步数不够。**
2. 用户看渲染视频给出的关键观察：导丝还能前进一点，但导管在中间已经推不动，导丝和导管在中段**成团（buckling）**。
3. 参数排查实锤根因：`cerebrovascular.py` 里器械杨氏模量写成 `43 / 47`（注释标「MPa」但数值少乘 1000），
   比 Robertshaw 原文（43 MPa / 47 MPa）**软了 1000 倍**，导管软成面条、急弯处屈曲成团。

> 结论：**唯一根因 = young_modulus 数值错误导致被动器械过软**，在长路径/急弯处 buckling 打转，推力传不到远端。

## 3. 关键物理约定（后续所有改动都依赖这两条）

### 3.1 stEVE/BeamAdapter 单位制
- SOFA 采用 **mm-kg-s**；BeamAdapter 的 `youngModulus` 数值 = **MPa × 1000**（即 kPa）。
- 因此 Robertshaw 的 43 MPa 要写 `43000`、47 MPa 写 `47000`，**不是 `43/47`**。
- 佐证：stEVE 默认导丝 `JShaped`（straight.py）= `17e3/80e3`（=17/80 MPa）；
  stEVE 双器械基准 `dualdevicenav.py` = `1e3`。

### 3.2 直径与等效模量的 d⁴ 耦合
- BeamAdapter 把器械当**实心圆梁**，弯曲刚度 `EI ∝ E·d⁴`。
- 换更细直径必须按 `E_new = E_old · (d_old/d_new)^4` 上调等效模量，否则又细又软、更易成团。
- 「等效模量」是**结构标定值**（螺旋缠绕/编织复合结构，用拉伸试验机/dynamometry 实测得到），
  不是单一材料常数，**绑定具体产品口径**，换口径不能沿用旧值，只能按 d⁴ 守恒换算作起点。

## 4. 器械选型历程（逐步收敛）

| 候选 | 口径 | 结论 |
|---|---|---|
| 硕士论文 VIST（Chalmers） | 导丝 0.010″、导管 0.014″、鞘 0.078″ | 用的是 VIST 模拟器（Mentice，闭源），**无杨氏模量参数**，无法作力学参照 |
| Robertshaw 2025（权威，stEVE+BeamAdapter） | Synchro 14（0.36mm/43MPa）+ Echelon 10（0.57mm/47MPa） | 只做 ICA→MCA(M1) 主干，血管直径 1.3~3.8mm 远大于器械；0.36/0.57 进不了项目的细末梢 |
| 项目约束（规划器） | `robot_radius_mm=0.150` + `safety_margin_mm=0.050` | **器械直径必须 ≤ 0.30mm** 才能进 min 半径 0.23mm 的细末梢 |
| 最终选定 | **Mirage 0.008″ + Marathon 1.5F** | 同厂商（Medtronic）、官方明示兼容、能过 0.15 包络；两者均为锥形/渐变，精确分口径见第 5 节 |

### 关键澄清
- **成功判据 = 导丝 tip 到目标 < 5mm**（`verify_direction.py` 里 `d_target = norm(tip_w - target)`），
  与导管到不到无关。所以目标可达性看导丝（0.20mm 细导丝 44 条目标都能进），**目标集合无需剔除**。
  （早前「导管 0.57mm 进不了 branch_23 导致失败」是误判，已纠正。）
- 导管 0.50mm 只走主干（ICA→MCA），导丝进细支，与临床标准一致。

## 5. 最终器械参数（已定案，待写入代码）

### 5.1 几何参数（来自官方订购信息页，项目编号见第 9 节）

| 器械 | 段 | 外径 | 内径 | 产品长度 |
|---|---|---|---|---|
| 导丝 Mirage（103-0608） | 远端 tip | 0.008″ = **0.203mm** | 0（实心） | 200cm |
| 导丝 Mirage | 近端 straight | 0.012″ = **0.305mm** | 0（实心） | |
| 导管 Marathon（105-5056） | 远端 tip | 1.5F = **0.50mm** | 0.013″ = **0.330mm** | 165cm |
| 导管 Marathon | 近端 straight | 2.7F = **0.90mm** | 0.015″ = **0.381mm** | |

> 关键修正：Mirage 是**阶梯变径**（0.012″→0.008″），并非早前误判的「全程 0.20mm 无近端变粗」；
> Marathon 同样是渐变（外径 2.7F→1.5F、内径 0.015″→0.013″）。
> 产品长度（200/165cm）与仿真 `length`（mm）无关，后者仅为提速缩短的模型长度。

### 5.2 等效杨氏模量（d⁴ 守恒分段换算，BeamAdapter 按实心截面建模）

| 器械段 | 直径 | 基准 | d⁴ 换算 | 填代码值 |
|---|---|---|---|---|
| 导丝 tip | 0.2032mm | Synchro 14: 0.36mm/43MPa | 43×(0.36/0.2032)⁴ ≈ 423.6 MPa | `423600` |
| 导丝 straight | 0.3048mm | 同上 | 43×(0.36/0.3048)⁴ ≈ 83.7 MPa | `83700` |
| 导管 tip | 0.50mm | Echelon 10: 0.57mm/47MPa | 47×(0.57/0.50)⁴ ≈ 79.4 MPa | `79400` |
| 导管 straight | 0.90mm | 缺 Echelon 近端基准 | 与 tip 同值（已定案） | `79400` |

### 5.3 其它不变项

- 速度 40mm/s · 旋转 180°/s（3.14 rad/s）· 成功阈值 tip-target <5mm · 刚性壁（Robertshaw 原文）
- 导丝密度 `6.45e-6`（镍钛 ≈6450 kg/m³）；导管密度 `2.0e-6`（聚合物+编织复合 ≈2000 kg/m³）

> 注意：以上模量都是 d⁴ 守恒推算的**标定起点**，任何论文都没有 0.008″/1.5F 的现成实测模量。
> 尤其 Marathon 是 flow-directed（血流漂浮）导管，远端刚度在临床设计上就比 Echelon 类推力导管软，
> 用 47MPa 做纯几何缩放的起点可能仍然偏硬，必须靠单器械短验证迭代确认。
> 官方 Features 原文佐证：Marathon "highly flexible distal shaft"（高度柔韧远端轴）+ "kink resistant"（抗扭结）、
> 最低急性爆破压 135 PSI；Mirage "taper profile (.008" distal) + soft coil tip"。均印证远端是刻意做软的漂浮段。

> 官方订购信息两个型号规格一致（渐变 2.7F→1.5F、远端内径 0.013″）：
> Marathon = 105-5056（第1轮截图）与 105-5061C（第2轮截图），参数取值不受型号差异影响。

## 6. 当前代码状态

- `cerebrovascular.py` 已写入第 5 节最终方案（2026-11-08 定案）：
  - 导丝 = Mirage：tip 0.203/`423600`、straight 0.305/`83700`（实心）
  - 导管 = Marathon：tip 0.50/`79400`+内径 0.33、straight 0.90/`79400`+内径 0.381
- 已修正（早期）：导丝 `straight_inner_diameter` 从 0.36（照抄 bug，内径=外径）改为 0.0（实心）。
- 单器械短验证已跑完（checkpoint714288，seed 6 = brain_branch_23/175mm，200 步，均 Xvfb:99 + GPU 空闲卡）：
  - **方式 A（旧软策略回放 `verify_direction.py`）**：arc 峰值 18.2% → 回退 0%，tip 弹回起点。→ 判定为「软策略推硬导丝不适配」假象。
  - **方式 B（开环旋转推进 trans=40/rot=1.0、导管不动，`verify_guidewire_openloop.py`）**：arc 峰值 **87.5% → 稳定 86%**，无 buckling、无弹回。
  - 结论：新参数导丝物理上能稳定推进到路径 87%（旧软导丝仅 31.8%→23%），方式 A 负向非参数错。

## 7. 下一步计划

1. ✅ 把 `cerebrovascular.py` 改为第 5 节最终方案（导丝 Mirage + 导管 Marathon）。
2. ✅ 单器械短验证（方式 B 开环旋转推进）：导丝能稳定推进到 arc 87%、不再 buckling/弹回。
3. ✅ 标定结论：导丝 tip 423.6MPa 标定合适，无需再调；导管 flow-directed 段未单独验证（方式 B 导管保持不动），重训时若仍卡再单独调导管。
4. **待执行：标定通过后重训**，观察长路径（37/23/123）是否突破 0%、总成功率是否突破 35.7%。

## 8. 关键文件清单

- `endovascular/repositories/stEVE_bench/eve_bench/cerebrovascular.py` ← 器械定义（要改）
- `endovascular/verify_direction.py` ← 定量回放验证（arc 进度 + tip 距离）
- `endovascular/repositories/stEVE_bench/data/cerebrovascular/branches.json` ← 157 条分支（min 半径 0.23mm）
- `endovascular/repositories/stEVE/eve/intervention/device/straight.py` ← stEVE 单导丝默认参数（17e3/80e3 参照）
- `endovascular/repositories/stEVE_bench/eve_bench/dualdevicenav.py` ← stEVE 双器械基准（1e3 参照）

## 9. 参考链接

- Medtronic Mirage 0.008″ 导丝：
  https://www.medtronic.com/en-ae/healthcare-professionals/products/neurological/neurovascular/guidewires/mirage-hydrophilic-guidewire.html
- Medtronic Marathon 1.5F 导管（官方明示「Compatible with Mirage 0.008″」）：
  https://www.medtronic.com/en-us/healthcare-professionals/products/neurological/neurovascular/catheters/micro-catheters/marathon-flow-directed-micro-catheter.html
- Medtronic Apollo 1.5F 导管：
  https://www.medtronic.com/en-us/healthcare-professionals/products/neurological/neurovascular/catheters/micro-catheters/apollo-onyx-delivery-micro-catheter.html
- Robertshaw 2025 论文（Synchro 14=43MPa / Echelon 10=47MPa，stEVE+BeamAdapter）：
  https://arxiv.org/html/2503.24140
- 论文 VIST（Chalmers 硕士论文，非 SOFA，无杨氏模量）：
  /data1/wangtao/lerobot_training/endovascular/Autonomous_Navigation_In_Real_Time_Endovascular_Simulation.pdf
- Medtronic Echelon-10 微导管（Robertshaw 基准，1.7F/47MPa）：
  https://www.medtronic.com/en-us/healthcare-professionals/products/neurological/neurovascular/catheters/micro-catheters/echelon-micro-catheter.html
- Synchro-10 导丝规格（0.010″/0.012″=0.254/0.305mm，经销商目录 PDF）：
  https://www.biyotem.com.tr/stryker.pdf

---

## 10. 开环验证更正（2026-11-08 补录，重要）

> §6 里「新参数导丝能推进到路径 87%」的结论**作废**。那是用 `target.closest_index`
> （全局最近点）量出来的——在自接近的迂曲血管上，全局最近点会跳到远处路径段，读数虚高。
> 本轮改为 `closest_index_continuous`（局部弧长窗口投影）+ 直接看「导丝 tip 到目标欧氏距离」，
> 后者与投影方式无关，是地面真值。开环动作 τ 上限 40mm/s、ω 上限 3.14rad/s。

### 10.1 更正后的开环结果（branch 37=128.4mm / 23=175mm / 123=249.6mm，均为新参数）

| 配置 | 37 min-tip→tgt | 37 wire 弧长 | 23 min-tip→tgt | 123 min-tip→tgt |
|---|---|---|---|---|
| 单导丝（导管不动，trans40/rot1） | 28.5mm | 44% | 65.6mm | 46.2mm |
| 双器械（wire40/1 + cath30/0.5） | 28.8mm | 77% | 30.6mm | 19.0mm(62%弧长) |
| 双器械 + 高旋（rot3.0，trans40/30） | **5.86mm** | 78% | — | — |
| 双器械 + 高旋慢推（rot3.0，trans20/15） | 26.8mm | 77% | — | — |

### 10.2 三个问题的定案

1. **此前「器械参数修复」未真正解决长路径导航**：单导丝开环仍在 10~44% 弧长处就 buckling
   回退（37 只到 44%、23 只到 10.7%），从未到 5mm 成功阈值。原「87%」是测量伪影。

2. **双器械协同（Q2）是必须的、且物理上有效**：导管提供近端支撑，导丝弧长 37: 44%→77%、
   123: 15%→62%。无耦合（两独立梁，仅 `stop_device_at_tree_end` 限制导管长度），但协同推进仍显著优于单导丝。

3. **长路径（Q3）瓶颈是「控制」而非纯物理死路**：双器械+高旋（钻劲）在 37 上把 tip 推到
   **5.86mm**（仅差成功阈值 0.86mm）后因开环恒速过推而回退。慢推反而更差（26.8mm），说明
   drilling 转速是穿越急弯的关键。结论：目标物理可达，但 RL 必须学「高旋 + 近目标减速/停」。

### 10.3 对奖励/重训的结论修正

- `target_delta`（仅导丝欧氏距离）：迂曲血管里欧氏距离非单调、且无导管引导；水域性弱，
  buckling 回退还会误触发 `distance_jump`→sim_error。**不建议**。
- `path`：方向对，但 `PathProgress` 取 wire/cath 弧长的**均值**（导管在末段只到 44~48% 就
  卡住），把导丝最后一段（48%→目标）的梯度稀释了一半。这是最该改的点。
- `DeviceSeparation(>60mm)` 本轮基本不触发（sep<57mm），非主要矛盾。
- **最该改的一处**：PathProgress 改为 wire 加权（如 0.7/0.3 或仅 wire）+ 弱化/单侧化导管
  跟上项；TargetReached（wire,5mm）保持为主判据。旋转无需专门奖励（本就 free），但不要惩罚。

### 10.4 仍需确认

- branch 23/123 在「双器械+高旋」下还未测（本轮 23/123 只测了 rot1.0）。若高旋能把 23/123
  的 min-tip→tgt 也压到 ~6mm，则三条长路径都可判「物理可达」，可放心重训。

验证脚本：`endovascular/verify_dualdev_openloop.py`
（`--branch 37/23/123`、`--wire-rot/--cath-rot/--wire-trans/--cath-trans`、`--cath-trans 0` 即单导丝）。