# 路径资产审计

扫描：`tools/audit_inventory.py` → `PATH_ASSET_SCAN.json`（137 条路径记录）。
本轮**未修改**任何原始路径、manifest 或历史规划结果。

## 1. manifest 总表

| manifest | 条目 | 格式 | units | path_kind | SHA 校验 | 备注 |
|---|---|---|---|---|---|---|
| `brain/manifest.json` | 44（29 ok / 14 fail / 1 skip） | 旧 list | 无 | 无 | 无 | 全部 `out` 为绝对路径；`ReferencePathSet` 直接拒绝 |
| `brain_stitched/manifest.json` | 44 | v2 | mm | centerline_stitched_unsmoothed | 44/44 通过 | 44 条 smoothed 为逐字节副本 |
| `brain_ca_dfr/manifest.json` | 26 | v2 | m | ltto_ca_dfr_smoothed | 26/26 通过 | `physical_feasible=True` 仅表示仿真侧标记 |
| `brain_feasible/manifest.json` | 2 | v2 | mm | postprocessed_feasible_centerline | 2/2 通过 | 几何可行，非物理到达 |
| `brain_wire_only_train/manifest.json` | 16 | v2 | mm | centerline_stitched_unsmoothed | 16/16 通过 | 引用 `brain_stitched` 文件 |
| `brain_wire_only_val/manifest.json` | 5 | v2 | mm | centerline_stitched_unsmoothed | 5/5 通过 | 同上 |

## 2. 关键发现

### 2.1 `brain`（CA-DFR/LTTO 批量规划产物）

- 44 条：29 ok、14 fail、1 `skip_exists`。
- 29 条 ok 的文件均存在，**不是** `(0.1,0.1,0.1)` 占位值（逐条 allclose 检查为
  false）。此前"全部是假数据"的结论应限定为历史 checkpoint 时代；当前仓库
  文件已是真实坐标。
- 仍然不可用于当前训练：旧 list 格式、绝对路径、无 units / path_kind /
  ca_dfr_optimized / sha256；`ReferencePathSet` 会直接 `ValueError`。
- 本轮不重建、不改写：它属于历史规划产物，且重建会覆盖原始实验事实。

### 2.2 `brain_stitched`

- 44/44 SHA 与 manifest 一致；单位 mm；来源为中心线连通链拼接，
  **不是** CA-DFR/GVE 优化结果（manifest 已注明 `ca_dfr_optimized=false`）。
- 44/44 的 `_smoothed.npy` 标记 `smoothed_duplicate_is_identity=true`，
  扫描确认逐字节相同：并未实施平滑，只是副本。
- 影响：不能把 `_smoothed` 当作"已平滑/已优化"路径；训练/评价若依赖文件名
  会误判路径质量。

### 2.3 `brain_ca_dfr`

- 26/26 SHA 一致；单位 m（加载时必须 ×1000）。
- `kappa_p95` 最大 1.3318 /mm（约束 ≤1.5），但 **16/26 的 `kappa_max` > 1.5 /mm**
  （历史复核结论一致）。约束字段是 p95，不是 max；不能据此宣称"所有点都满足
  曲率约束"。
- `physical_feasible=True` 是 CA-DFR/仿真侧标记，**不等于**真实 SOFA 通行，
  也不等于统一控制器可达。
- `path_kind=ltto_ca_dfr_smoothed`，provenance 说明为 10 次 Laplacian 平滑后
  原样复制；与 `brain_stitched` 的"假 smoothed"不是同一问题。

### 2.4 `brain_feasible`

- 2 条（branch_156 等），`ca_dfr_optimized=false`，
  `path_kind=postprocessed_feasible_centerline`。
- 含 `wire_ok`、`cath_clearance_min_mm`、`cath_stop_arc_mm` 等几何指标；
  只表示几何后处理可行，**不是**物理通行验证。

### 2.5 `brain_wire_only_train/val`

- 共 21 条（16+5），引用 `brain_stitched` 的同一 `.npy`（sha 相同）；
- 同样存在 `smoothed_duplicate_is_identity=true`；
- 过滤条件（rmin20 ≥0.6 mm、开口转角 ≤80°/10 mm）记录在 manifest 条目里，
  可用于主实验/边界案例区分。

## 3. 语义状态（必须区分）

| 状态 | 本仓库证据 | 可否宣称 |
|---|---|---|
| 拓扑可达 | manifest branch 连通链 | ✅ |
| 几何可行 | `brain_feasible` 的 wire_ok / clearance | ✅（仅几何） |
| 物理通行已验证 | 仅 branch_131 / branch_75 / branch_137 的历史 run | ✅（仅这三条） |
| 统一控制器可达 | 无固定多路径筛查 | ❌ `NOT_RUN` |
| 学习策略可达 | 无成功 SAC 基线 | ❌ `NOT_RUN` |
| 尚未验证 | 其余绝大多数路径 | ❌ |

## 4. 建议（本轮只记录，不执行）

1. 新增 `data/ica_paths/PATH_INDEX.json`（新文件，不改原 manifest），字段：
   `file`、`units`、`path_kind`、`ca_dfr_optimized`、`sha256`、
   `geometric_feasible`、`physical_traversal_verified`、
   `controller_reachable`、`validation_evidence`。
2. 对 `_smoothed.npy` 明确命名/标记为 identity copy，禁止下游把文件名当质量。
3. `brain_ca_dfr` 的 `physical_feasible` 字段改名为
   `simulation_feasible`（需与用户确认后再改历史 manifest，本轮不动）。
4. 任何"路径可用"的结论必须绑定具体验证等级，不能只写 manifest 路径。
