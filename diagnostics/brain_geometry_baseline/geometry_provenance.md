# 几何来源与坐标关系（brain 场景）

日期：2026-11-24  
范围：只读审查，未运行 SOFA / SAC，未修改生产资产。

---

## 1. 唯一原始输入

| 项 | 值 |
|---|---|
| 文件 | `vascular_navigation/data/raw/brain/brain_vascular.stl` |
| 大小 | 181,849,684 bytes |
| 二进制三角形数 | 3,636,992 |
| 焊接后顶点数 | 1,818,498 |
| SHA256（实测） | `097f3d33ac4a0a1303d06c606adf838123e4c40dfc745ee8bbe9589b963d33fb` |
| `scene_manifest.json` 声明 | 同上，**MATCH** |
| 单位 | mm（包围盒跨度 138×157×117 mm，符合颅内动脉尺度） |
| 坐标系 | 头模型世界系；无旋转、无缩放 |
| 拓扑 | 1 个连通域、0 边界边、0 非流形边、朝向一致 |
| 法向 | 指向管腔**内侧**（有符号体积 −6163.9 mm³；腔内探针有符号距离为正） |

> 结论：原始数据本身是干净、封闭、单连通、法向朝内的血管内腔表面。后续所有几何都以它为真值。

---

## 2. 三条下游分支（各自由同一原始 STL 派生，不存在第二份原始几何）

```
brain_vascular.stl (mm, 同一世界系)
│
├─(A) 体素化：vessel_esdf_preprocess.py
│      AABB + 40 voxel padding，voxel = 0.1388 mm
│      → data/processed/brain/{occupancy, inside, esdf}.npy  (ZYX, origin 单位 m)
│      → meta.yaml 记录 origin / voxel / shape / 语义
│      不重采样、不旋转、不平移原始表面；只是在其 AABB 上建规则栅格
│
├─(B) 中心线：vessel_centerline_graph.py
│      → centerline_graph.json（points/point_radius_m，单位 **米**）
│      5983 点 / 157 分支 / 78 junction
│
└─(C) SOFA 网格：convert_brain_scene.py
       pv.read(STL) → .clean() → .decimate(target_reduction=0.95)
       → cerebral_collision.obj  (181,848 面, 5.0006%)
       visual = .decimate(target_reduction=0.99)
       → cerebral_visual.obj    (36,368 面, 1.000%)
       无旋转、无平移、无缩放、无法向翻转、无额外修复
```

`centerline_graph.json` → `branches.json`：`convert_brain_scene.py` 只做 **×1000（m→mm）**，坐标与半径同时换算；不改几何。157 分支全部写入，未筛选。

---

## 3. 同一世界坐标系与单位链的量化核验

| 对象 | x 范围 (mm) | y 范围 (mm) | z 范围 (mm) |
|---|---|---|---|
| 原始 STL | 18.213 → 156.603 | 20.859 → 177.672 | 2.790 → 119.472 |
| 碰撞 OBJ | 18.213 → 156.600 | 20.855 → 177.682 | 2.785 → 119.467 |
| 视觉 OBJ | 18.236 → 156.630 | 20.875 → 177.663 | 2.798 → 119.499 |
| ESDF 栅格（由 origin+voxel+shape 换算） | 12.661 → 162.44 | 15.307 → 183.40 | −2.762 → 125.19 |
| branches.json 中心线 | 18.608 → 155.890 | 21.623 → 177.268 | 5.330 → 118.886 |

- 碰撞 OBJ 与原始 STL 包围盒差 ≤ 0.006 mm（纯粹由减面造成）。
- ESDF 栅格完整包住原始几何（四周各 40 voxel ≈ 5.55 mm padding）。
- 中心线落在原始几何包围盒内；`branches.json` 共 **157 条分支全部保留**（最短 6 点），点距中位数 **0.893 mm**（p5–p95：0.702–1.031 mm）。
- 中心线半径范围 0.234–2.082 mm，中位数 **0.323 mm**；即多数远端血管半径与微导管半径（0.25 mm）同量级、大于导丝半径（0.102 mm）。
- ICA 插入点 `[57.28, 86.30, 5.91]` 对原始/碰撞网格的有符号距离分别为 **+1.932 / +1.929 mm**（腔内），证明二者同系同向。

> 不存在 `brain_vascular_aligned_to_grid_mm.stl` 这类"对齐后的 STL"。  
> 该场景的"对齐"是以 `meta.yaml` 的 `origin_xyz / voxel / shape_zyx` 描述的栅格变换，原始 STL 从未被写回为新 STL。任何脚本若按文件名寻找"aligned STL"都会失败，正确做法是读取 `meta.yaml`。

---

## 4. 转换链的可复现证明（本轮新增）

用当前 `convert_brain_scene.py` 的同一 API 重新执行：

```
pv.read(raw STL)  -> 1,818,498 pts / 3,636,992 cells
.clean()          -> 1,818,498 pts / 3,636,992 cells   (无重复点可清)
.decimate(0.95)   ->    90,926 pts /   181,848 cells
```

结果与现有 `cerebral_collision.obj`：

- 顶点数、面数 **完全一致**；
- 逐三角形坐标排序后比较：**TRIANGLE_FOR_TRIANGLE_IDENTICAL = True，maxdiff = 0.0**；
- 只有 OBJ 文本序列化顺序/浮点打印不同，导致字节 SHA256 不同（两次独立重跑之间字节 SHA256 也不稳定）。

结论：

1. 当前碰撞 OBJ **确实**来自上述原始 STL；
2. **确实**使用了 `target_reduction=0.95`（保留 5% 面）；
3. 没有额外的平移/旋转/缩放/法向翻转/网格修复；
4. **版本身份必须用现有 OBJ 的字节 SHA256 固定，不能用"重新生成后比对字节哈希"作为校验手段**（重生成字节不稳定，但几何可逐三角形复现）。

证据文件：`results/09_reproduce_decimation.log`。

---

## 5. 法向与 SOFA 接触约定

- 原始 STL 与两个 OBJ 的有符号体积均为负（−6163.9 / −6134.5 / −5928.3 mm³）⇒ 三角面法向统一朝管腔内侧。
- SOFA 场景 `_add_vessel_tree()`：
  - `MeshObjLoader(flipNormals=False)`；
  - `TriangleCollisionModel(bothSide=False)`（`vessel_collision_both_side` 默认 False）；
  - 额外 `LineCollisionModel`；
  - 未添加 vessel 的 `PointCollisionModel`。
- 因此"法向朝内 + bothSide=False"是当前生产接触约定；若未来替换网格，**必须保持法向朝内**，否则腔内器械将失去三角面接触。

---

## 6. 与参考路径的关系

| 路径集 | 位置 | 单位 | 用途 | 状态 |
|---|---|---|---|---|
| CA-DFR/LTTO 原始 | `endovascular/data/ica_paths/brain/*.npy` | m | 历史规划结果 | DEPRECATED（训练禁用） |
| CA-DFR/LTTO 平滑 | `.../brain/*_smoothed.npy` | m | 历史诊断 | ARCHIVED |
| 拼接路径 | `.../brain_stitched/*.npy` | mm | **生产加载（ReferencePathSet 直接读 out）** | ACTIVE |
| 拼接平滑副本 | `.../brain_stitched/*_smoothed.npy` | mm | 历史命名遗留，不再被生产加载 | ACTIVE_DUPLICATE |

- v2 manifest 后，`ReferencePathSet` **直接加载 `out`**，不再拼接 `_smoothed` 后缀；
  路径不存在、SHA256 不符、单位不符或 goal 不符都会 `raise`，不存在回退。
- 本轮核验：44 条 stitched 路径的 raw 与 `_smoothed` **逐字节相同**。原因不是"已经足够平滑"，
  而是 `gen_stitched_paths.py:224-229` 明确把同一条**未平滑**中心线拼接折线同时写入两个文件名；
  `_smoothed` 只是历史命名遗留，**不代表做过平滑或 CA-DFR 优化**。
  该路径集的 `kappa_p95` 中位数 0.475、最大 0.571 mm⁻¹，`kappa_max` 最大 0.90 mm⁻¹，
  满足 `kappa_p95 ≤ 1.5 mm⁻¹` 的物理约束，但它仍是中心线拼接基线，不是 CA-DFR 优化结果。
- `brain_branch_37_smoothed.npy` 两个版本均存在且几何一致（端点相同，双向最大偏差 0.61 mm）：
  - 生产 stitched 版：152 点，129.0 mm，kappa_max 0.90；
  - CA-DFR 归档版：1289 点，127.7 mm，kappa_max 1.58。
  - 当前生产路径是 stitched 版；CA-DFR 版作为独立的 26 条优化子集保存在 `brain_ca_dfr/`。

---

## 7. 资产哈希核验结果

`scene_manifest.json` 中 brain 场景 9 个文件（含原始 STL 与 8 个派生资产）全部实测 **MATCH**，0 个 MISMATCH。逐文件哈希见
`existing_asset_inventory.csv`（列 `manifest_sha256` / `hash_match`）。

新增（本轮生成、不属于原始资产）：
- `cerebral_collision.obj` / `cerebral_visual.obj` / `branches.json` 的 SHA256 已写入
  `active_asset_manifest.json`，并被历史诊断 `branch37_*` 的 `frozen_baseline.json`
  以同一哈希固定（`14de5d49…`），说明训练、评估、诊断三处加载的是同一份网格。
