# 脑血管统一几何基线：资产复用、碰撞网格审查与版本收口

日期：2026-11-24  
工程：`/data1/wangtao/lerobot_training/endovascular`  
审查目录：`endovascular/diagnostics/brain_geometry_baseline/`  
性质：**纯离线只读审查**。未运行 SOFA 导航、未运行 SAC、未重新生成 ESDF/中心线/路径、未修改生产代码与数据。

> ## ERRATA（2026-11-24 第二轮修正，由 `diagnostics/brain_model_consolidation/` 记录）
>
> 本报告以下旧结论已作废，后文对应位置已改正：
> 1. **候选网格规格错误**：`target_reduction=0.60` 保留的是 40%（约 1,454,797 面），不是"约 363k 面"；
>    由此推导的"max 偏差 0.09 mm"也作废。修正后该候选**不推荐**。
> 2. **截面相对误差**：1542 个采样中有 **2 个**超过 5%（branch_9 6.12%、branch_104 5.04%），
>    不能再声称"所有截面相对误差 <5%"。
> 3. **轨迹统计**：6 条轨迹合计 **1204 帧**（不是 791 帧）；旧脚本用 `(s_r>0)&(s_c>0)` 过滤节点，
>    且只算中心线节点壁距。修正版统计：0 个内外分类不一致节点；按冻结半径归属计算的**实体表面间隙**
>    在原始/碰撞网格上最小分别为 **−0.0191 / −0.0214 mm**（不是正间隙）。
> 4. **v3 D2 解释**：失败帧的**球实体间隙本身已为负**（−0.021 mm），最近壁面特征是网格折痕/边，
>    不能再仅解释为"球间采样不足"。
> 5. **候选碰撞配置**：v3 Sphere/Line 必须使用真实球半径 + `contactDistance=0.02 mm`；
>    0.15 mm 只属于历史 Point/Line 回归，二者不得混用。
> 6. **brain_stitched 来源**：`gen_stitched_paths.py:224-229` 把同一条**未平滑**中心线拼接折线
>    同时写成 raw 与 `_smoothed`；不得描述为已完成 CA-DFR 或曲率优化，`_smoothed` 只是命名遗留。
> 7. **工程自包含**：`active_asset_manifest.json` 已迁移为 endovascular 内部 `data/brain/asset_manifest.json`；
>    旧路径不再被生产加载器引用。

---

## 0. 七个必答问题

### Q1. 之前已经处理好的哪些数据可以直接复用？

**全部几何/规划资产均可直接复用，且已用 SHA256 逐一确认：**

| 资产 | 状态 | 依据 |
|---|---|---|
| `brain_vascular.stl`（181,849,684 B，3,636,992 面） | RAW | 实测 SHA256 `097f3d33…` = `scene_manifest.json` 声明值，**MATCH** |
| `meta.yaml` / `inside.npy` / `occupancy.npy` / `esdf.npy` | ACTIVE | 8 个派生资产与 manifest 逐文件哈希 **8/8 MATCH** |
| `centerline.vtp` / `centerline_m.npy` / `centerline_m_feats.npy` / `centerline_graph.json` | ACTIVE | 5983 点 / 157 分支；与 branches.json 同源 |
| `obstacles.yaml` / `pairs_100.json` / LOO split | ACTIVE | 哈希 MATCH |
| `cerebral_collision.obj` | ACTIVE | 本轮证明 = `clean(raw)+decimate(keep 5%)`，逐三角形完全一致 |
| `cerebral_visual.obj` | ACTIVE_VISUAL | 仅渲染，不可作碰撞 |
| `branches.json` | ACTIVE | 157 分支，m→mm 换算，无筛选 |
| `brain_stitched` 44 条参考路径 | ACTIVE | 生产 manifest；`_smoothed` 被实际加载 |

不需要重新执行 ESDF 生成、中心线提取、拓扑图构建、路径规划或 RL 训练。

### Q2. 规划与仿真的血管几何是否真正一致？

**是，同一世界坐标系、同一单位（mm）、无法向翻转。**

- 原始 STL 包围盒 `[18.213, 20.859, 2.790] → [156.603, 177.672, 119.472]` mm；
- 碰撞 OBJ 包围盒与之最大差 **0.006 mm**；
- ESDF 栅格（origin/voxel/shape 换算）完整包住原始几何（40 voxel padding）；
- `branches.json` = `centerline_graph.json` × 1000，点与半径同步换算，无旋转；
- ICA 插入点对原始/碰撞网格有符号距离 **+1.932 / +1.929 mm**（均为腔内）；
- 三个网格的有符号体积均为负 ⇒ 法向统一朝内，符合 `TriangleCollisionModel(bothSide=False)` 约定。

**注意：不存在 `brain_vascular_aligned_to_grid_mm.stl`。** 该场景的"对齐"是 `meta.yaml` 中的
`origin_xyz / voxel / shape_zyx` 栅格描述，不是另一份 STL。任何按该文件名查找的脚本都会失败。

### Q3. 95% 减面造成了多大的实际局部几何误差？

**极小。全局最大 0.0284 mm（碰撞→原始）与 0.0436 mm（原始→碰撞）。**

| 指标 | 中位 | p95 | p99 | max |
|---|---|---|---|---|
| 碰撞顶点 → 原始表面（mm） | 0.0050 | 0.0117 | 0.0138 | **0.0284** |
| 原始表面采样 → 碰撞（mm，400k 点） | 0.0040 | 0.0114 | 0.0150 | **0.0436** |
| 有符号偏差（碰撞顶点，腔内为正） | −0.0047 | +0.0038 | +0.0064 | +0.0284 |

- 偏差 > 0.1 mm 的顶点：**0 / 90,926**；> 0.2 mm：**0**。
- 有符号偏差范围 **−0.0247 ~ +0.0284 mm**（负 = 碰撞面落在原始管壁外侧，管腔略缩小；中位 −0.0047 mm）。
- 最大偏差位置：`branch_111 [104.12, 61.29, 70.85]`（+0.0284）、
  `branch_7 [105.33, 35.01, 82.79]`（0.0436）——均**不在**关键路径分支上。
- 157 条分支 1542 个中心线采样点的最小截面半径变化：
  p50 **−0.0041 mm**、p05 **−0.0117**、p95 **+0.0039**、max abs **0.0241 mm**；
  **相对误差 2/1542 超过 5%**（branch_9 6.12%、branch_104 5.04%，绝对偏差 0.0241/0.0161 mm）；
  最窄截面 0.283 mm（branch_110），无任何分支被夹窄到 < 0.25 mm。
- 关键分支（1/156/48/49/51/116/65/37）路径到壁距离变化 **≤ 0.0153 mm**。
- 独立校验：VTK 最近点距离 vs 局部暴力 point-triangle 距离，3000 点最大误差 **1.5×10⁻¹⁴ mm**。

体积层面：碰撞网格 −6134.5 mm³ vs 原始 −6163.9 mm³（**−0.48%**）；
视觉网格 −5928.3 mm³（−3.82%，明显更粗，不能替代碰撞网格）。

### Q4. 是否存在现成的更优网格？

**不存在。**

- 全工程（排除 SOFA 官方示例）只有两份脑网格：`cerebral_collision.obj`（182k 面）与
  `cerebral_visual.obj`（36k 面，视觉用，更粗）。
- 未发现任何未使用的高分辨率脑网格、体素重建网格或旧版本 OBJ。
- 历史诊断 `branch37_*` 的 `frozen_baseline.json` 记录的碰撞网格 SHA256 为 `14de5d49…`，
  与当前文件完全一致，说明历史实验也没有另一份更细网格。

### Q5. 如果需要新网格，选择它的依据是什么？

**本轮不需要新网格。** 绝对形状误差（G1–G4、G6–G7）远低于阈值；G5 只有 2/1542 个相对 5% 例外，
绝对偏差 ≤0.0241 mm。按任务约束应如实报告、不得强制重建。

若下一轮物理 A/B 证明存在离散化效应，唯一候选规格是：

- 从**原始 STL** 重新做 `vtkQuadricDecimation(target_reduction=0.60)`（保留 40%，**约 1,454,797 面**，不是 363k 面）；
- 不得以旧简化网格为输入做细分（细分不能恢复原始曲面）；
- 修正后的预测：中位边长 0.648→约 0.20 mm，max 偏差 0.044→约 0.006 mm；代价约为当前面数的 8 倍；
- **该候选不推荐**；只有 A/B 证明离散化效应 ≥0.02 mm 时才考虑，且必须重跑 G1–G9。

详见 `mesh_candidate_report.md`。

### Q6. 哪些旧文件已经确认错误，哪些仍需作为对照？

**确认错误 / 禁止默认使用：**

| 文件 | 问题 | 处置 |
|---|---|---|
| `data/ica_paths/brain/brain_branch_*.npy`（CA-DFR 原始，米制） | 实测 90 条，kappa_p95 中位 1.222 mm⁻¹、最大 1.694、4 条 >1.5；曲率超限 | **DEPRECATED**：训练/评估不得加载 |
| v1 `Python 缓存 xtip 半径更新` | 滞后一个环境步，最大差 1.32 mm | **DEPRECATED** |
| v2 `Python 重建碰撞映射` | 双器械导管领先阶段 xpl 差 13.1 mm、id 595/602 不一致 | **DEPRECATED** |
| `cerebral_visual.obj` 作为碰撞网格 | 1% 减面、体积偏差 −3.8% | **禁止**；仅渲染 |
| v3 `integration.patch` 的 `_safety_stopped` | reset 不清除，跨 episode 永久锁死 | 已确认漏洞；修复 diff 见 `safety_latch_fix.diff`（**未应用**） |

**仍需保留作为对照：**

- `data/ica_paths/brain/*_smoothed.npy`（30 条，kappa_p95 最大 1.332，全部达标）——历史 CA-DFR 对照；
- `data/ica_paths/brain/brain_branch_37_smoothed.npy`（1289 点）——与生产 stitched 版几何一致（最大差 0.61 mm），可作交叉验证；
- `brain_feasible/`（2 条早期可行性路径）——早期筛选对照；
- v3 `integration.patch` + C++ 源码 + `device_collision_resolution_v1/v2/v3` 全部结果——物理修复证据，不得删除；
- 当前 `cerebral_collision.obj`——在替代版本通过验收前必须保留。

### Q7. 下一次最小物理对照应该如何执行？

由于当前网格的**形状误差已证伪为可忽略**，下一次对照不应再比较"新网格 vs 旧网格"，而应比较
**同一网格下的两种碰撞离散/半径模型**，并同时保留"若未来出现候选网格"的对照模板。具体协议见
本报告 §7。核心约束：

- 固定物理参数（dt=0.003、LMD 0.15/0.5、LCP build=False/maxIt=3000、friction=0.1）；
- 固定动作序列（复用 `branch37_postentry_pulse_completion` 的冻结前缀与 4×0.2 mm 脉冲，seed 固定）；
- 不修改控制器、不改 EI/GJ、不改器械自然形状；
- 通过判据：几何间隙差 ≥0.02 mm 或成功率出现可复现差异；单步耗时增幅 ≤2.5×；
- 若比较网格：A = 当前 OBJ，B = 40%（1.45M 面）候选（不推荐；需先生成并通过 G1–G9）。

---

## 1. 本轮做了什么（方法）

1. **哈希与清单**：对 248 个关键文件计算 SHA256，与 `scene_manifest.json` 逐项比对（9/9 MATCH）。
2. **转换链复现**：用 `convert_brain_scene.py` 同一 API 重跑 `clean + decimate(0.95)`，
   与现有 OBJ 做逐三角形比较（完全一致）。
3. **双向表面距离**：对全部 90,926 个碰撞顶点与 400,000 个原始表面面积加权采样点，
   用 `vtkStaticCellLocator` 精确最近点 + 面法向定符号；另用局部暴力 point-triangle 独立校验。
4. **关键区域分析**：入口、branch_1、49、51、116、65、37、156、48 的中心线与生产参考路径，
   逐点计算壁距、有符号距离、法向平面 48 射线最小截面半径。
5. **全分支扫描**：157 条分支、1542 个采样点，24 射线截面 + 有符号距离。
6. **历史轨迹复用**：6 条已保存的 branch_37 轨迹（1204 帧、367 个器械节点），
   把同一组节点位置分别投影到两套网格，比较间隙。
7. **接触三角形尺度**：对每帧距壁最近的节点，取其最近碰撞三角形的边长/面积/相邻面夹角。
8. **ESDF 与网格的分辨率区分**：把 BAND-ESDF 采样值与精确网格壁距逐点比较。
9. **版本收口**：生成 `active_asset_manifest.json`、`obsolete_asset_inventory.csv`、`dependency_check.md`。

---

## 2. 网格全局对比

| 网格 | 面数 | 中位边长 | p95 边长 | p95 二面角 | p99 二面角 | 体积 (mm³) | 拓扑 |
|---|---|---|---|---|---|---|---|
| 原始 STL | 3,636,992 | 0.129 | 0.174 | 7.5° | 7.7° | −6163.9 | 封闭/单连通/流形 |
| 碰撞 OBJ | 181,848（5.00%） | 0.648 | 1.788 | 26.3° | 36.7° | −6134.5 | 封闭/单连通/流形 |
| 视觉 OBJ | 36,368（1.00%） | 1.479 | 3.826 | 61.4° | 91.4° | −5928.3 | 封闭/单连通/流形 |

三者均为 0 边界边、0 非流形边、1 连通域、朝向一致；碰撞与视觉网格的长宽比 p99 分别为 30.9 / 34.9。

---

## 3. 关键分支的毫米级结果

| 分支 | 长度 (mm) | 中心线半径 min/mean (mm) | 截面 rmin 原始/碰撞 中位 (mm) | 路径壁距 原始/碰撞 min (mm) | 壁距差 max abs (mm) |
|---|---|---|---|---|---|
| branch_1（入口/短路径） | 67.2 | 0.809 / 1.522 | 1.613 / 1.611 | 0.908 / 0.903 | 0.0130 |
| branch_156 | 12.0 | 0.789 / 0.839 | 0.899 / 0.895 | 0.812 / 0.806 | 0.0130 |
| branch_48 | 7.6 | 0.649 / 0.754 | 0.880 / 0.872 | 0.726 / 0.722 | 0.0130 |
| branch_49 | 6.6 | 0.678 / 0.712 | 0.810 / 0.811 | 0.726 / 0.722 | 0.0153 |
| branch_51 | 10.9 | 0.509 / 0.564 | 0.663 / 0.659 | 0.570 / 0.576 | 0.0153 |
| branch_116 | 5.8 | 0.528 / 0.566 | 0.635 / 0.633 | 0.554 / 0.549 | 0.0153 |
| branch_65 | 4.5 | 0.555 / 0.560 | 0.703 / 0.701 | 0.584 / 0.585 | 0.0153 |
| branch_37 | 14.2 | 0.555 / 0.659 | 0.677 / 0.682 | 0.584 / 0.585 | 0.0153 |

`51→116` 交汇处（[93.78, 108.85, 34.31]）截面最小半径：原始 0.689 mm / 碰撞 0.685 mm（差 <0.01 mm）。
`49→51`：0.744 / 0.740 mm；`116→65`：0.628 / 0.630 mm。

---

## 4. 历史器械轨迹的间隙差异（A/B 离线证据）

6 条 branch_37 轨迹（`pc_a/b_3mm`、`val_train_a/b_3mm`、`e1_a_41mm`、`e2_pulse_a_01_late`），
合计 **1204 帧**，每帧 367 个器械节点（441,868 个节点采样）：

| 指标 | 原始 STL | 碰撞 OBJ | 差 |
|---|---|---|---|
| 内外分类不一致节点 | — | — | **0 / 441,868** |
| 已出壁节点（signed < −0.02 mm） | 0 | 0 | 0 |
| **实体表面间隙**（中心线有符号距离 − 冻结半径）全过程最小 | **−0.0191 mm** | **−0.0214 mm** | −0.0023 mm |
| 每帧最小实体间隙的中位数 | −0.0024 ~ −0.0039 mm | −0.0030 ~ −0.0048 mm | 约 −0.001 mm |
| 逐帧最小实体间隙差 max | — | — | **0.0089 mm** |

半径归属依据冻结配置：wire tip 0.1015 / straight 0.1525，catheter tip 0.25 / straight 0.45；
仅统计已插入的活动节点。旧版只报告中心线节点壁距（0.1334 / 0.1311 mm）是**正间隙**，
会掩盖实体表面已经出现约 20 µm 重叠这一事实；修正后两套网格都显示同一量级的轻微重叠。

**含义：当前碰撞网格相对原始几何只增加约 2.3 µm 的间隙差；历史轨迹的实体重叠来自
Point/Line 模型不携带器械半径，而不是网格简化。**

---

## 5. A 类（形状误差）与 B 类（碰撞离散）的分离

### A 类：已量化，可忽略

- 最大表面偏差 0.0436 mm（原始→碰撞），关键分支 ≤0.0241 mm；
- 是导丝半径 0.1016 mm 的 0.43 倍、碰撞接触距离 0.15 mm 的 0.29 倍；
- 轨迹实体间隙差 ≤0.0089 mm/帧（最小间隙 −0.0191 vs −0.0214 mm）；
- **结论：95% 减面造成的形状误差不足以解释约 20 µm 的实体重叠；后者来自碰撞模型不含半径。**

### B 类：存在，但尚未证明会造成行为差异

| 尺度 | 数值 | 与器械截面比较 |
|---|---|---|
| 碰撞网格中位边长 | 0.648 mm | 3.2× 导丝直径（0.203） |
| 碰撞网格 p95 边长 | 1.788 mm | 8.8× 导丝直径 |
| 轨迹接触三角形最大边（p50 / p95 / max） | 1.014 / 1.987 / 2.814 mm | 5.0× / 9.8× / 13.9× 导丝直径；2.0× / 4.0× / 5.6× 导管直径 |
| 接触三角形相邻面夹角（p95） | 15.3° | 折痕明显 |
| 器械碰撞点间距 | 0.5 mm | 与三角面同量级 |
| LMD 接触距离 | 0.15 mm | 小于三角面尺度 |

补充：原始三角面边长 p99 = 0.251 mm；碰撞网格把这一尺度放大到 p50 0.648 mm / p99 2.712 mm。
v3 的 D2 实验在 16 边、ds=2.0 mm 的合成管上失败：失败帧**球实体间隙本身已为负 −0.021 mm**，
最近壁面特征是该处的**网格折痕/边**（不是球间空档）；把采样提高到 10 edges/mm 后送进阶段通过，
但 hold 阶段仍在折痕处失败。因此 B 型问题应表述为"球实体与粗网格折痕/边的几何-接触离散残差"，
不能再仅解释为"球间采样不足"。它是否在真实脑血管上主导失败，需要 §7 的最小对照回答。

### 明确不成立的推断

- 不能把 ESDF 体素分辨率（0.1388 mm）当成三角面分辨率；
- 不能因为碰撞网格只有 5% 面数就直接判定它"不可用"；
- 也不能因为全局体积只差 0.48% 就忽略局部截面——本轮已用 1542 点局部截面扫描排除该风险。

---

## 6. ESDF 与网格是两套独立离散

| 对比 | 结果 |
|---|---|
| ESDF voxel | 0.1388 mm，band 2.0 mm，outside 截断 −0.5 mm |
| ESDF 采样值 − 精确网格壁距（关键分支中心线） | 中位偏差 **−0.058 ~ −0.159 mm**（ESDF 系统性偏保守） |
| 网格-网格偏差 | 中位 0.004–0.005 mm |

**结论：ESDF 的分辨率比三角网格粗约一个数量级，且带系统性保守偏差；它适合规划代价，
不能用来评价碰撞网格的几何精度。**

---

## 7. 下一次最小物理对照（可直接执行）

### 7.1 目的

在同一几何基线上，判断"碰撞离散/半径模型"是否产生超过 0.02 mm 工程容差的行为差异；
不重新训练、不调控制器、不改器械力学。

### 7.2 固定项（全部冻结）

| 项 | 值 |
|---|---|
| 场景 | `eve_bench.cerebrovascular.MechanicalThrombectomy` |
| 碰撞网格 | 当前 `cerebral_collision.obj`（SHA256 `14de5d49…`） |
| 物理 | **A（生产）**：dt=0.003 s；LMD contact **0.15** / alarm 0.5 mm；LCP build=False，maxIt=3000；friction=0.1；bothSide=False<br>**B（候选）**：同 dt/LCP/friction，但 LMD contact **0.02**（真实球半径 + 数值裕量）；禁止把 0.15 用于 B |
| 器械 | Mirage 0.008″（Ø0.203/0.305，J-tip 2.0 mm/72°）+ Marathon 1.5F（Ø0.50/0.90，J-tip 近似） |
| 初始条件 | 插入点 `[57.28, 86.30, 5.91]`，方向 `[-0.33, 0.41, 0.85]`，seed 固定 |
| 动作序列 | 复用 `diagnostics/branch37_postentry_pulse_completion/` 的冻结前缀 + 4×0.2 mm 微脉冲（228 步） |
| 判据 | 与历史 `pc_a_3mm` 逐位可复现（prefix_diff=0） |

### 7.3 A/B 配置

- **A（当前生产）**：BeamAdapter 默认 Point/Line 碰撞（无球半径）。
- **B（v3 候选）**：应用 `diagnostics/brain_model_consolidation/integration.patch`（v3 C++ 半径映射 +
  Sphere/Line + 安全锁存修复），并使用 `--physics-profile candidate_sphere_line_v1`
  （真实截面半径 + contactDistance **0.02 mm**）；网格、动作、seed 与 A 完全相同。
- 两组的网格、物理参数、动作序列、seed 完全相同；**唯一变量是碰撞模型**。

### 7.4 记录指标

- 每步 `tip / xtip / path_s / path_dist`，以及 `d155/d156/d48/d49/d51/d116/d65/d37`；
- 每帧最小实体间隙（用**原始 STL** 作为几何真值离线计算，避免用碰撞网格自证）；
- 接触点数（point/line）、LCP 收敛次数、单步耗时、wall time；
- 结束时是否产生穿壁（间隙 < −0.02 mm）、是否安全停止、是否误入侧支。

### 7.5 通过/否决

- B 必须在同一动作序列上**可复现**地改变至少一个关键量（间隙 ≥0.02 mm 或成功/失败翻转），
  且单步耗时 ≤2.5×，才值得进入下一阶段；
- 若 A/B 轨迹在 0.02 mm 内一致，则 B 类离散化不是当前瓶颈，应停止网格方向的投入，
  转向控制器/动作空间/初始相位等已证实因素；
- 若未来要比较"新网格"，把 B 换成 40% 候选网格，其余协议不变。

### 7.6 成本参考

历史同规模运行：228 步约 **2400 s**（单 worker）。A/B 两组约 80 分钟，可在一次性短场景对照内完成。

---

## 8. 版本收口结果

- 唯一有效数据入口：`active_asset_manifest.json`（含绝对路径、SHA256、网格参数、路径 manifest、
  物理基线参数、禁止的加载模式）。
- 生产入口全部落到同一组绝对路径；无 glob / 无"取最新文件" / 无 raw 回退。
- `cerebral_visual.obj` 明确标记为 `ACTIVE_VISUAL`，仅通过 `OglModel + BarycentricMapping` 渲染。
- v1/v2 半径实现标记 DEPRECATED；v3 标记 CANDIDATE（未应用）。
- 未删除任何生产网格、源码或历史证据。

---

## 9. 局限与本轮未覆盖

1. 未运行 SOFA，因此没有新的物理轨迹；A/B 离线结论仅基于历史轨迹的几何重投影。
2. 截面最小半径用"中心线点 + 法平面 24/48 射线"近似，不是严格的 maximal inscribed sphere；
   但两套网格使用完全相同的射线方法，差值可信。
3. 原始→碰撞距离用 400k 面积加权采样（最大 0.0436 mm）；碰撞→原始用全部 90,926 顶点（最大 0.0284 mm）。
   小血管表面积小，采样覆盖相对稀疏，但已用 157 分支中心线截面扫描补足。
4. 接触三角形尺度基于历史轨迹的最近节点近似，不等价于 SOFA 实际接触对。
5. 本轮没有评估"血管壁力学/摩擦/器械刚度"对失败的影响——那些属于 v3 及后续物理验证范围。

---

## 10. 交付物

| 文件 | 内容 |
|---|---|
| `final_report.md` | 本报告 |
| `existing_asset_inventory.csv` | 248 个资产的路径/大小/mtime/SHA256/manifest 比对/状态 |
| `active_asset_manifest.json` | 唯一有效入口、哈希、栅格参数、物理基线、禁止模式 |
| `geometry_provenance.md` | 原始→ESDF/中心线/OBJ 的来源、单位、坐标与法向证据 |
| `mesh_comparison.csv` | 原始/碰撞/视觉网格全局几何与质量 |
| `branch_geometry_comparison.csv` | 8 条关键分支的毫米级对比 |
| `path_clearance_comparison.csv` | 8 条生产参考路径逐点壁距 |
| `mesh_candidate_report.md` | 验收标准、当前网格逐项判定、候选决策与规格 |
| `obsolete_asset_inventory.csv` | DEPRECATED / ARCHIVED / CANDIDATE 资产及原因 |
| `dependency_check.md` | 入口、加载方式、版本状态、锁存漏洞、替换清单 |
| `safety_latch_fix.diff` | v3 补丁的 reset 清锁存修复（未应用） |
| `relevant_source_snapshot/` | 12 份关键源码/manifest 快照 |
| `figures/` | 8 张图（偏差分布、三角尺度、分支路径间隙、37 路径、分叉截面、3 处分叉 3D、偏差云图、分叉偏差） |
| `results/` | 详细扫描数据、日志与中间采样（含独立校验、复现日志） |
| `scripts/` | 01–09 全部分析代码（可复现） |

### 图目录

1. `fig01_surface_deviation.png` — 双向表面距离直方图与 CDF
2. `fig02_triangle_scale.png` — 三种网格边长/二面角与器械尺寸对比
3. `fig03_branch_path_clearance.png` — 6 条关键路径沿弧长的壁距
4. `fig04_branch37_path_clearance.png` — branch_37 全长壁距与差值
5. `fig05_junction_cross_sections.png` — 3 个关键分叉的极坐标截面
6. `fig06_junction_{49_to_51,51_to_116,116_to_65}.png` — 局部剖切 3D 对比
7. `fig07_deviation_map.png` — 全脑血管有符号偏差云图
8. `fig08_deviation_junction_51_116.png` — 51→116 分叉局部偏差云图

### 复现

```bash
cd /data1/wangtao/lerobot_training/endovascular/diagnostics/brain_geometry_baseline
python scripts/01_global_audit.py
python scripts/02_distance_analysis.py
python scripts/03_trajectory_gap.py
python scripts/04_branch_section_scan.py
python scripts/05_inventory.py
python scripts/06_contact_triangle_scale.py
DISPLAY=:99 python scripts/07_make_figures.py
python scripts/08_validation.py
python scripts/09_reproduce_decimation.py
```

（使用 `endovascular/.venv/bin/python`；`07` 需要 Xvfb `:99` 做无头渲染。全部脚本只读生产资产。）
