# endovascular 工程收口报告

日期：2026-11-24  
工程：`/data1/wangtao/lerobot_training/endovascular`  
审查目录：`endovascular/diagnostics/brain_model_consolidation/`  
性质：离线工程一致性与单元测试。未运行 SOFA 长程导航、未启动 SAC、未做碰撞参数扫描。

---

## 0. 七个必答问题

### 1. endovascular 是否实现了不依赖 vascular_navigation 的数据加载？

**是（运行期）。**

- 已把 `brain_vascular.stl`、`meta.yaml`、`inside.npy`、`occupancy.npy`、`esdf.npy`、
  `centerline.vtp`、`centerline_m.npy`、`centerline_m_feats.npy`、`centerline_graph.json`、
  `obstacles.yaml`、场景 manifest 复制到 `endovascular/data/brain/`（**真实独立文件**，非符号/硬链接）。
  11 个文件全部 `COPIED_VERIFIED`，复制前后 SHA256 一致，合计 7.0 GB。
- 新增唯一入口 `data/brain/asset_manifest.json`（14 个资产：含 SOFA 三件套）和加载器
  `eve_bench/brain_assets.py`：路径必须是相对 endovascular 根目录、禁止 `..`/绝对路径、
  校验 size + SHA256、校验 meta.yaml 栅格参数；任何不一致直接报错。
- `cerebrovascular.py`、`convert_brain_scene.py` 已改为从该 manifest 读取；
  源码中不再出现 `/data1/wangtao/lerobot_training/vascular_navigation` 或 `vascular_navigation/data`。
- `runtime_dependency_check.json` 实测：生产/候选两套场景解析到的碰撞网格、视觉网格、分支、
  参考路径全部位于 endovascular 内；`forbidden_patterns_found = []`。
- 运行期没有 `sys.path` 引用 vascular_navigation；没有 glob / 最新文件 / 旧路径回退。

**保留的静态来源记录**：`data/ica_paths/brain/*_summary.json` 中的 `case_root/model_path`
仍指向 vascular_navigation，这是历史规划产物不可篡改的来源证据；它们不被任何加载器读取。
`safety_latch_fix.diff`/旧报告中的路径引用属于文档，不是运行依赖。

### 2. 哪些已有规划资产已经直接复用？

| 资产 | 复用方式 |
|---|---|
| `brain_vascular.stl` | 原样复制，SHA256 `097f3d33…` |
| `meta.yaml` / `inside.npy` / `occupancy.npy` / `esdf.npy` | 原样复制，哈希全部一致 |
| `centerline.vtp` / `centerline_m.npy` / `centerline_m_feats.npy` | 原样复制 |
| `centerline_graph.json`（5983 点/157 分支） | 原样复制；`convert_brain_scene.py` 仍用它生成 branches.json |
| `obstacles.yaml` / 源 `scene_manifest.json` | 原样复制 |
| `cerebral_collision.obj` / `cerebral_visual.obj` / `branches.json` | 保留原位，纳入 manifest |
| `brain_stitched` 44 条路径 | 生产参考路径（升级为 v2 manifest，直接加载 `out`） |
| `brain_wire_only_train/val` 16/5 条 | 生产 wire-only 子集（v2 manifest） |
| CA-DFR/LTTO 30 条平滑路径 | 逐条验证后 **26 条复用**为独立优化子集（`brain_ca_dfr/`） |
| `brain_feasible` 2 条 | 归档对照（不进入生产） |

### 3. 当前生产参考路径是否真正来自 CA-DFR？

**不是。** 生产是 `brain_stitched` 的中心线拼接基线（44 条，明确标注 `ca_dfr_optimized=false`）；
CA-DFR 优化路径作为**独立对照 profile**（26 条）复用，二者不混用。

逐条验证结果（`reference_path_validation.csv`，76 条）：

| 路径集 | 条数 | 判定 | 依据 |
|---|---|---|---|
| CA-DFR/LTTO 平滑 | 30 | **REUSE 26** | 起点=ICA 插入点（误差 0）；终点=benchmark goal（误差 0）；目标分支覆盖率 ≥0.988；kappa_p95 ≤1.33（限 1.5）；kappa_max ≤2.11；壁距 ≥0.329 mm；无重复点/跳点 |
| CA-DFR/LTTO 平滑 | 30 | **ENTRY_ONLY 4**（24/47/153/156） | 路径停在目标分支入口（覆盖率 0），未到达 benchmark 目标；不能作为该分支的完整路径 |
| 中心线拼接 | 44 | **BASELINE_ONLY 44** | 覆盖率 0.989–1.0、kappa_p95 ≤0.571、kappa_max ≤0.90、壁距 ≥0.55；**未经 CA-DFR 优化**，`_smoothed` 与 raw 逐字节相同，只是命名遗留 |
| 后处理可行路径 | 2 | VALIDATE | 仅 2 条，保留为对照 |

为什么生产不直接切到 CA-DFR：

1. CA-DFR 只覆盖 26/44 个生产分支（14 个分支没有 CA-DFR 输出，另有 4 条只到入口）；
2. 把 CA-DFR 与 stitched 混在同一 manifest 会违反"不得混用"的要求；
3. 若改成 26 条，wire-only benchmark 会从 16/5 缩到 10/3，属于研究口径变更，需要单独立项；
4. stitched 基线本身满足 `kappa_p95 ≤1.5` 与壁距 ≥0.2 mm 的物理约束，可作为完整、可复现的基线。

因此：**生产 = stitched 44；CA-DFR 26 = 独立优化对照（`data/ica_paths/brain_ca_dfr/manifest.json`）**。

### 4. 哪些错误实现已经删除，哪些暂时必须保留？

**已删除（先整目录归档到工程外）：**

| 内容 | 文件数 | 归档 |
|---|---|---|
| `diagnostics/device_collision_resolution_v1/src/`（v1 Python 缓存 xtip 半径更新） | 12 | `_archive_endovascular_deprecated/2026-11-24/device_collision_resolution_v1.tar.gz` |
| v1 `integration.patch` / `reproduce.sh` / 冗余 `run_config.json` | 3 | 同上 |
| `diagnostics/device_collision_resolution_v2/src/`（Python 重建双器械映射） | 9 | `.../device_collision_resolution_v2.tar.gz` |
| v2 `cpp/`（旧插件与 .so）、`integration.patch`、`reproduce.sh`、`INTEGRATION.md` | 6+ | 同上 |

共 32 个文件，逐文件 SHA256/大小/替代实现见 `deleted_files_manifest.csv`。
归档目录位于 `endovascular` 之外，不在 import、插件加载或数据搜索路径中。

**必须保留：**

- 原始 STL、ESDF、中心线、当前碰撞/视觉网格、branches.json；
- 44 条 stitched 与 26 条 CA-DFR 路径；
- v1/v2 的 `results/`、`final_report.md`、`missing_evidence.md`、实验清单（失败证据）；
- v3 的 `final_report.md`、`cpp/`、`src/`（唯一待集成候选）；
- 生产源码（在替代模型通过物理验收前不得删除）。

### 5. 当前唯一的器械配置和碰撞候选配置是什么？

唯一配置文件：`config/device_profile.json`（SHA256 见 `device_parameter_source_matrix.csv` /
`runtime_dependency_check.json`）。

器械型号固定：

- 导丝 **Medtronic Mirage 0.008″（103-0608）**：远端 Ø0.203 / 近端 Ø0.305 mm，实心；
- 微导管 **Medtronic Marathon 1.5F（105-5056）**：远端 Ø0.50 / 近端 Ø0.90 mm，内腔 0.33/0.381 mm。

参数分层：

| 类别 | 值 | 状态 |
|---|---|---|
| 厂家名义尺寸 | 上述外径/内径/长度 | 事实 |
| 等效力学 | wire E 423600/83700 kPa；cath 79400/79400 kPa | **未标定**（由 Synchro/Echelon 按 E·d⁴ 推算） |
| 自然形状 | J-tip 2.0 mm/72°（wire 与 cath） | **工程假设**，非厂家形状 |
| 数值离散 | collis 2/mm；beams tip 1.4/mm、straight 0.6/mm；速度 40 mm/s、3.14 rad/s | 求解参数 |

碰撞配置严格配对：

| 配置 | 模型 | contactDistance | 状态 |
|---|---|---|---|
| `production_point_line_v1` | Point/Line | **0.15 mm** | 生产（仅历史回归） |
| `candidate_sphere_line_v1` | Sphere/Line（真实逐点半径） | **0.02 mm** | 候选，**未进入生产** |

加载器 `device_profile.py` 会拒绝任何交叉配对（0.15 + Sphere 或 0.02 + Point 都报错）。

### 6. 是否存在旧模型隐式回退？

**不存在（并有负向测试覆盖）。**

- 参考路径 manifest 必须是 `reference_path_manifest_v2`；旧 list 格式直接 `raise`；
- 路径直接加载 `out`，不再自动拼接 `_smoothed` 后缀；
- 每条路径校验 SHA256、`units`、`n_points`、`goal_mm`（单位错误会在这里暴露）、
  重复点、`kappa_p95` 上限；
- 资产加载器禁止绝对路径、`..`、工程外路径、SHA/size 不符；
- `forbidden_patterns_found = []`（源码中无 glob、最新文件、`DATA_DIR`、跨工程路径）；
- 测试包含：旧 list manifest 拒绝、单位不一致拒绝、SHA 篡改拒绝、未知 profile 拒绝、
  `safety_fn=None` 拒绝。

### 7. 下一次真实脑血管短场景应该使用哪些明确配置？

见 `next_physical_validation_protocol.md`。摘要：

- 场景：同一碰撞网格 `14de5d49…`、branches `67380863…`、固定 ICA 插入点；
- A：`production_point_line_v1`（Point/Line，0.15 mm）；
- B：`candidate_sphere_line_v1`（Sphere/Line，真实半径，0.02 mm）+
  `integration.patch`（v3.1，含安全锁存修复）；
- 动作：复用 `branch37_postentry_pulse_completion` 的 228 步冻结序列与 seed；
- 判据：实体间隙 ≥−0.02 mm 或改善 ≥0.02 mm、可复现、无 NaN/安全停止、单步耗时 ≤2.5×；
- 若差异 <0.02 mm，则判定 B 类离散化不是瓶颈，不替换生产。

---

## 1. 已完成的工程修改

| 文件 | 修改 |
|---|---|
| `repositories/stEVE_bench/eve_bench/brain_assets.py` | **新增**：manifest 加载/校验（相对路径、size、SHA256、栅格一致性） |
| `repositories/stEVE_bench/eve_bench/device_profile.py` | **新增**：器械/物理 profile 加载与配对校验 |
| `config/device_profile.json` | **新增**：唯一器械/物理配置 |
| `repositories/stEVE_bench/eve_bench/cerebrovascular.py` | 改用 `brain_assets.scene_paths()`；所有器械/物理默认值改为 profile 解析；`path_unit` 默认 None（由 manifest 决定） |
| `repositories/stEVE_bench/eve_bench/pathfinder.py` | 仅接受 v2 manifest；直接加载 `out`；校验 units/SHA/n_points/goal/kappa/重复点；禁止 `_smoothed` 后缀推断 |
| `convert_brain_scene.py` | 输入改为 endovascular 内部资产并校验 SHA；不再引用 vascular_navigation |
| `validate_l2_rewards.py` | 默认路径改为 `brain_ca_dfr/brain_branch_1_smoothed.npy`；显式 `--path-unit m` |
| `MechanicalThrombectomy_train.py` | 新增 `--device-profile/--physics-profile`；器械/物理 CLI 默认改为 None（不再重复默认值）；两套 env 显式传 profile |
| `launch_rl_train.sh` | 显式传 `--device-profile mirage_marathon_v1 --physics-profile production_point_line_v1` |
| `data/brain/**` | 新增 11 个复制资产 + `asset_manifest.json` |
| `data/ica_paths/brain_ca_dfr/**` | 新增 26 条 CA-DFR 原始+平滑路径、manifest、wire-only 子集 |
| `brain_stitched` / `brain_wire_only_*` / `brain_feasible` manifest | 升级为 v2（相对路径、units、path_kind、sha256、goal） |
| v1/v2 src/cpp/patch/config | 删除并归档（见 §0.4） |

未修改：`repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py`（生产 SHA `bab7a01f…` 不变）、
原始 SOFA 安装、碰撞/视觉网格、器械力学。

---

## 2. 修正上一轮报告的错误

已在 `diagnostics/brain_geometry_baseline/final_report.md` 顶部加入 ERRATA，并修正：

1. **候选网格**：`target_reduction=0.60` → 保留 40% = 1,454,797 面，不是 363k；
   由此预测的偏差与成本全部作废。修正后该候选**不推荐**。
2. **截面相对误差**：1542 个采样中 2 个 >5%（branch_9 6.12%、branch_104 5.04%），
   不再声称"全部 <5%"。绝对偏差 0.0241/0.0161 mm。
3. **轨迹统计**：6 条轨迹共 **1204 帧**（不是 791）；旧脚本的 `(s_r>0)&(s_c>0)` 过滤
   与中心线壁距口径已废弃。修正版：0 个内外分类不一致；实体间隙最小 **−0.0191（原始）/
   −0.0214 mm（碰撞）**。
4. **v3 D2 解释**：失败帧球实体间隙本身为负，最近壁面是网格折痕/边，不能只归因于球间采样。
5. **候选碰撞配置**：Sphere/Line 必须用真实半径 + 0.02 mm；0.15 mm 只属于历史 Point/Line。
6. **brain_stitched 来源**：`gen_stitched_paths.py:224-229` 显示 raw 与 `_smoothed` 是同一条
   未平滑折线；不得描述为 CA-DFR/曲率优化结果。
7. **自包含**：旧 `active_asset_manifest.json` 引用跨工程路径的问题已由新的
   `data/brain/asset_manifest.json` 解决。

---

## 3. 安全锁存修复（候选，未进入生产）

v3 原补丁的 `_safety_stopped` 只在 `__init__` 初始化，`reset()` 不清除。v3.1 修复：

1. `step()` 入口若已停止直接返回，**不再执行 animate**；
2. `reset()` 仅在重建成功且 `dof_positions/xtip` 有限性校验通过后清除锁存；
   校验失败抛异常并保留锁存；
3. 首次失败快照只在 `_safety_failure is None` 时写入，后续失败不覆盖；
4. `safety_fn=None` 默认报错，必须显式 `allow_no_safety=True` 才允许无安全检查；
5. C++ 半径更新失败仍触发 `_safety_stopped=True`。

修复清单：`integration.patch`（相对生产 `sofabeamadapter.py`）、
`candidate/sofabeamadapter_v31.py`、`candidate/collision_radius.py`、
`candidate/DiagMultiAdaptiveBeamMapping.cpp`、`candidate/build_plugin.sh`。
补丁 `patch -p1 --dry-run` 通过。

---

## 4. 验收结果

`test_results.log`：**22/22 通过**（unittest）。

| 验收项 | 结果 |
|---|---|
| 本地资产 SHA256 一致性 | 14/14 资产通过；11 个复制文件复制前后一致 |
| 路径解析与单位 | stitched mm / CA-DFR m；单位不符、goal 不符、SHA 篡改均报错 |
| 生产代码 import 路径 | 无跨工程源码 import；资产全部在 endovascular 内 |
| 训练/评估/诊断配置解析 | 两套 physics profile 均可构造 env；`contact=0.15/0.02` 正确 |
| 安全锁存与 reset | 4 个针对性测试通过 |
| 新旧器械配置冲突 | 交叉配对、未知 profile 均报错 |
| 禁止旧模型负向测试 | 旧 list manifest、`_smoothed` 推断、跨工程路径均拒绝 |
| 删除后依赖完整性 | v3 `classify_entrance.py` 只依赖 v2 `results/`（保留）；无导入缺失 |

---

## 5. 局限与风险

1. 器械等效力学、J-tip 自然形状仍是**未标定**的工程假设；本轮只做配置收口，没有标定。
2. CA-DFR 26 条路径虽满足 `kappa_p95 ≤1.5`，但 `kappa_max` 最高 2.11（branch_75），
   局部尖峰仍存在；生产 stitched 路径的 `kappa_max` 更低（≤0.90）。
3. 4 条 CA-DFR 路径只到分支入口；不得把它们当作完整目标路径。
4. v3.1 候选尚未在真实脑血管上做物理验收；本轮只做离线单元测试与补丁校验。
5. 历史轨迹的实体间隙依赖冻结半径归属；如果未来器械半径改变，必须重新计算。
6. 本轮未跑 SOFA/SAC，无法给出成功率或穿壁率的最终结论。

---

## 6. 交付物

| 文件 | 内容 |
|---|---|
| `final_report.md` | 本报告 |
| `local_asset_manifest.json` | endovascular 内部唯一资产 + 路径 profile + 器械配置摘要 |
| `asset_copy_verification.csv` | 11 个复制文件的源/目标 SHA256 |
| `runtime_dependency_check.json` | 两套生产的实际解析路径、哈希、profile、禁止模式检查 |
| `reference_path_validation.csv` | 76 条路径的逐条判定（REUSE/ENTRY_ONLY/BASELINE/VALIDATE） |
| `device_parameter_source_matrix.csv` | 器械/物理参数分层与来源 |
| `deleted_files_manifest.csv` | 32 个删除文件的 SHA256、原因、替代、归档位置 |
| `retained_assets_manifest.csv` | 保留资产及状态/原因 |
| `integration.patch` | v3.1 候选补丁（未应用） |
| `candidate/` | 候选补丁所需的 4 个支持文件 |
| `test_results.log` | 22 项单元测试输出 |
| `next_physical_validation_protocol.md` | 下一次最小物理验证协议 |
| `scripts/` | 复制、路径验证、manifest 生成、清理、交付物生成脚本 |
| `results/` | 轨迹修正统计、路径目录、日志 |

### 复现

```bash
cd /data1/wangtao/lerobot_training/endovascular
python diagnostics/brain_model_consolidation/scripts/copy_brain_assets.py
python diagnostics/brain_model_consolidation/scripts/make_asset_manifest.py
python diagnostics/brain_model_consolidation/scripts/build_reference_path_catalog.py
python diagnostics/brain_model_consolidation/scripts/convert_manifests_v2.py
source activate.sh && python -m unittest discover -s diagnostics/brain_model_consolidation/tests -v
```
