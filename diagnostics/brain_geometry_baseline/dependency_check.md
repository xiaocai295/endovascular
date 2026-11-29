# 依赖检查与版本收口

日期：2026-11-24  
范围：只读审查。未替换网格、未删除资产、未应用任何补丁。

---

## 1. 生产入口与实际加载的绝对路径

| 入口 | 作用 | 实际加载的几何 | 配置版本 |
|---|---|---|---|
| `endovascular/repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py` | SAC 训练 | 经 `eve_bench.cerebrovascular.MechanicalThrombectomy` 加载下述三个文件 | `--path-manifest` 默认 `data/ica_paths/brain_stitched/manifest.json`（44 条）；`launch_rl_train.sh` 显式传同一路径 |
| `endovascular/evaluate_checkpoint.py` / `evaluate_official.py` | 评估 | 同上 | 复用训练配置中的 env 参数 |
| `endovascular/repositories/stEVE_bench/eve_bench/cerebrovascular.py` | 环境定义 | `/data1/wangtao/lerobot_training/endovascular/repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj`（SHA256 `14de5d49…`）<br>`…/cerebral_visual.obj`（`e19add8b…`，仅渲染）<br>`…/branches.json`（`67380863…`） | 内置默认：dt=0.003、LMD 0.15/0.5、LCP build=False、maxIt=3000、friction=0.1、bothSide=False |
| `endovascular/convert_brain_scene.py` | 网格/分支转换 | 原始 `vascular_navigation/data/raw/brain/brain_vascular.stl`（`097f3d33…`）+ `centerline_graph.json`（`34292921…`） | `--decimate` 默认 0.95 |
| `endovascular/gen_stitched_paths.py` | 参考路径生成 | `repositories/stEVE_bench/data/cerebrovascular/branches.json` | 输出 `data/ica_paths/brain_stitched/` |
| `vascular_navigation/src/.../vessel_esdf_preprocess.py` | ESDF/体素 | 原始 STL（同一路径） | `VOXEL_SIZE=1.2e-4`，实际 meta 记录 0.1388 mm（含 pad/自适应） |

绝对路径（`Path.resolve()`）与逐文件 SHA256 见
`active_asset_manifest.json` 与 `existing_asset_inventory.csv`。

---

## 2. 加载方式审计

### 2.1 网格加载

- `cerebrovascular.py:34`：`DATA_DIR = Path(__file__).parent.parent / "data/cerebrovascular"`，路径唯一。
- `cerebrovascular.py:149-168`：碰撞网格、视觉网格、分支文件均从 `DATA_DIR` 拼接固定文件名。
- **没有** glob、`os.listdir`、按 mtime 取最新、或"找不到就退回旧目录"的逻辑。
- `FromMesh` 内部 `load_mesh()` 只调用 `pv.read(path)`，无自动修复/单位推断。

### 2.2 参考路径加载

- `pathfinder.py:ReferencePathSet.__init__`：读取 manifest 的 `status=="ok"` 条目，对每条 `out`
  **强制**改写为 `<stem>_smoothed<ext>`；文件不存在直接 `raise ValueError`，**拒绝回退 raw**。
- `path_unit` 必须显式为 `"m"` 或 `"mm"`，否则 `raise`。
- 无目录扫描。

### 2.3 非生产脚本中的 glob

`plan_feasible_paths.py:804` 的 `out_dir.glob("*.npy")` 只用于清理**生成目录**中上一轮遗留的路径文件，
不参与网格或生产路径加载，不构成回退风险。

### 2.4 结论

当前生产链路满足"唯一有效数据入口"要求：所有入口最终落到同一组绝对路径与同一组 SHA256。
本轮的 `active_asset_manifest.json` 可作为后续脚本的显式校验源（建议加载前比对 SHA256，而不是按文件名猜版本）。

---

## 3. 版本状态（摘要）

完整 248 行见 `existing_asset_inventory.csv`；问题资产见 `obsolete_asset_inventory.csv`。

| 状态 | 数量 | 代表 |
|---|---|---|
| RAW | 1 | `brain_vascular.stl` |
| ACTIVE | 71 | 处理后的体素/中心线、碰撞 OBJ、branches.json、stitched 平滑路径、生产源码 |
| ACTIVE_METADATA | 44 | `brain_stitched/*.npy`（未平滑基名，仅作为命名锚点，不被数值消费） |
| ACTIVE_VISUAL | 1 | `cerebral_visual.obj`（只允许渲染） |
| CANDIDATE | 2 | v3 `integration.patch`、`DiagMultiAdaptiveBeamMapping.cpp`（均未应用） |
| DEPRECATED | 90 | `data/ica_paths/brain/*.npy` 全部 CA-DFR/LTTO 原始路径（训练禁用） |
| ARCHIVED | 39 | 30 条 `brain/*_smoothed.npy`、`brain_feasible/`、`path_coarse*`、D2 粗管几何 |

关键判定：

- `cerebral_visual.obj` **不是**碰撞网格：`cerebrovascular.py` 把它作为 `visu_mesh` 传入，
  在 `sofabeamadapter._add_visual()` 中只挂 `OglModel`，通过 `BarycentricMapping` 跟随碰撞网格 DOF。
- `data/ica_paths/brain/*.npy`（米制 CA-DFR 原始结果）实测 90 条：kappa_p95 中位数 1.222 mm⁻¹、
  最大 1.694 mm⁻¹，4 条 > 1.5 mm⁻¹（对应最小曲率半径 < 0.67 mm）；
  同目录 30 条 `*_smoothed.npy` 的 kappa_p95 中位数 0.583、最大 1.332，全部达标。
  生产已改用 `brain_stitched`（44 条，kappa_p95 最大 0.571 mm⁻¹）；`brain/` 原始路径不得再作为训练输入。
- `brain_stitched/*.npy` 与 `*_smoothed.npy` 逐字节相同（44/44），说明该路径集生成时已平滑；
  保留两套文件名只是为了满足 `ReferencePathSet` 的命名约定。

---

## 4. 物理修复成果的复用边界

| 来源 | 内容 | 本轮处置 |
|---|---|---|
| v1 | Python 侧按缓存 xtip 动态改写半径 | **DEPRECATED**，不得复用（缓存滞后一个环境步，最大差 1.32 mm） |
| v2 | Python 重建实际碰撞映射 | **DEPRECATED**（双器械导管领先阶段 xpl 最大差 13.1 mm、id 595/602 不一致） |
| v3 | C++ `DiagMultiAdaptiveBeamMapping` 在 `AnimateBeginEvent` 写逐点半径；`SphereCollisionModel` 真实截面半径；Line/Line 辅助碰撞；独立状态快照；正确的自然形状构造（`newLength = straightLength + m_absOfGeometry`，2.513274 mm）；入口条件 | **CANDIDATE**，完整保留在 v3 诊断目录，未合并生产 |
| v3 | `integration.patch` | **未应用**；生产 `sofabeamadapter.py` 仍为 `Point/Line` 默认碰撞（SHA256 `bab7a01f…`，与 `branch37_junction51_prerotation/baseline_code/sofabeamadapter.py` 一致） |

因此当前生产状态必须表述为：**半径感知碰撞尚未进入生产**；任何"真实截面半径"结论只能引用 v3 独立目录。

---

## 5. 已确认的安全停止锁存漏洞（未应用修复）

在 v3 的 `integration.patch` 中：

- `self._safety_stopped` 仅在 `__init__` 初始化为 `False`；
- `_after_substep()` 中两处将其置 `True`；
- `reset()` **没有**清除它。

后果：如果同一个 `SofaBeamAdapter` 对象被多个 episode 复用（训练/评估的正常用法），
一旦某个 episode 触发安全停止，后续所有 episode 的 `step()` 都会在第一个 substep 后立即 break，
且 `_safety_trace` 会持续追加旧状态 —— 表现为"训练突然全部零步长/零进展"。

最小修复（**未应用**，见 `safety_latch_fix.diff`）：在 `reset()` 开头清除
`_safety_stopped / _safety_info / _safety_failure / _safety_trace / _substep_index / _prev_substep_snapshot`。

按本轮约束：

- 不修改 EI/GJ、摩擦、器械自然形状、碰撞裕量或控制策略；
- 不把该补丁合入生产；
- 在下一轮最小物理对照前，先对 v3 补丁应用此修复，再做 A/B。

---

## 6. 如果未来替换碰撞网格，需要同步修改的入口

按当前代码结构，替换必须同时满足：

1. `repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj` 本体替换（保留备份）；
2. 更新 `active_asset_manifest.json` 中的 SHA256；
3. 更新 `cerebrovascular.py` 中的注释/SHA 记录（如存在）；
4. 复核 `convert_brain_scene.py` 的 `--decimate` 记录，避免下次误覆盖；
5. 复核 `branch37_*` 诊断的 `frozen_baseline.json`（它们按旧 SHA 冻结，替换后不可再声称同一基线）；
6. 重跑一次固定动作序列的最小物理 A/B，并记录单步耗时；
7. 确认无脚本按文件名/时间戳回退旧网格（当前审计为 0 处）。

在完成 1–6 之前，**不得**删除当前 `cerebral_collision.obj`。

---

## 7. 本轮依赖检查结论

- 训练、评估、诊断三条链路加载的是**同一份**碰撞网格、视觉网格与 branches.json；
- 三份文件的 SHA256 与历史 `frozen_baseline.json` 完全一致；
- 不存在未被使用的更细脑网格；
- 不存在 glob/最新文件回退；
- 视觉网格未被误用为碰撞网格；
- v1/v2 的半径实现已明确废弃，v3 仍为候选且带一个已确认的锁存漏洞。
