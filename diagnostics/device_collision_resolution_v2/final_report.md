# device_collision_resolution_v2 最终报告

日期：2026-11-24
工程：`/data1/wangtao/lerobot_training/endovascular`
独立目录：`diagnostics/device_collision_resolution_v2/`

---

## 0. 最终状态

| 项目 | 状态 |
|---|---|
| 半径与真实子步同步 | **PASS**（C++ 实际映射在碰撞检测前更新 `listRadius`） |
| Python 重建 vs 实际映射 | **单器械 PASS；双器械导管领先阶段 FAIL**（xpl 最大差 13.1 mm，id 595/602 不一致） |
| NPZ 数据保存 | **PASS**（所有动态 run 帧间不同，last frame 与 JSON 一致） |
| 运行时安全终止 | **PASS**（R2/R4/D2 均在首次异常立即停止并保存前后构型） |
| J-tip 入口失败 | **仍存在**（R2：入口 s≈0.054 mm，实体穿透 0.618 mm） |
| 紧 S 弯首次异常 | **仍存在**（R4：入口 s≈0.055 mm，导管实体穿透 2.009 mm；不是弯道穿壁） |
| 连续梁段实体碰撞 | **FAIL**（D2 粗网格：球心安全，但球间弦在三角面内部穿透 0.0232 mm） |
| 内径进入力学 | **否**（微导管按实心截面；远端 EI 高估约 23%） |
| 整体 | **PARTIAL** |

核心原因：v2 修复了半径时序、实际映射、数据保存和安全终止；但
**球 + Line/Line 仍不能保证碰撞点之间的梁段覆盖三角面内部**，粗网格下实测弦穿透
−0.0232 mm，超过 0.02 mm 工程容差。

---

## 1. 半径是否与实际动态碰撞点同步？

**是，但必须使用 C++ 实际映射，不能用 Python 重建。**

修复前：`_update_collision_radii()` 读 `self.inserted_lengths`（`_update_properties`
缓存，滞后一个环境步）；D3 推进阶段 `max(x_global)` 与当前最大 xtip 最多差 1.32 mm，
D4 差 0.2 mm。

修复后：

- 新增本地只读诊断组件 `DiagMultiAdaptiveBeamMapping`（`cpp/DiagMultiAdaptiveBeamMapping.cpp`）；
- 它继承 `MultiAdaptiveBeamMapping`，在 `handleEvent(AnimateBeginEvent)` 中：
  1. 调用基类 `handleEvent` → `assignSubMappingFromControllerInfo()` 更新真实
     `_xPointList` / `_idm_instrumentList`；
  2. 复制真实 `xtip` / `m_nodeCurvAbs` / `m_activatedPointsBuf` 到 Data（只读导出）；
  3. **在碰撞检测前**用真实 `_xPointList` + `idInstrument` + `xtip` + 器械 profile
     计算每个点的外包络半径，写入同节点 `SphereCollisionModel` 的 `listRadius`
     （通过 `findData("listRadius")->read(...)`，绕开安装版 C++ 头文件与二进制的
     Data 名不一致）。
- Python 侧只负责设置一次 profile Data；不再用 `inserted_lengths` 的缓存值。
- 实测：所有单器械 run 的 actual xtip / xPointList / id / listRadius 与 Python 重建
  逐点一致（0 差异）；双器械在**导管领先阶段**不一致，见第 2 节。

执行顺序（实际验证）：

```
controller 更新 xtip
→ animate()
  → InterventionalRadiologyController::onBeginAnimationStep (m_nodeCurvAbs)
  → MultiAdaptiveBeamMapping::handleEvent
      → interventionalRadiologyCollisionControls (_xPointList / idInstrument)
      → DiagMultiAdaptiveBeamMapping::updateSphereRadii (listRadius)
  → CollisionPipeline / LocalMinDistance
  → LCP / 梁约束反投影
```

---

## 2. Python 半径分配是否与实际 BeamAdapter 映射逐点一致？

**单器械：是。双器械：只在导丝领先/最终状态一致；导管领先阶段不一致。**

`mapping_validation.csv`（逐 run 最坏值）：

| run | n rows | max abs xpl diff (mm) | max id mismatch | activation rule mismatch | max radius diff (mm) |
|---|---|---|---|---|---|
| r1_dual | 40 | **13.10** | **595 / 602** | 0 | **0.20** |
| r2_entrance_jtip | 15 | 0.0 | 0 | 0 | 0.0 |
| r4_tight_s | 8 | **10.25** | **595 / 602** | 0 | 0.0 |
| r5_dt0015 | 28 | 0.0 | 0 | 0 | 0.0 |
| d2_continuous_ds2 | 20 | 0.0 | 0 | 0 | 0.0 |
| d2_continuous_ds2_meshsafe | 10 | 0.0 | 0 | 0 | 0.0 |

双器械不一致的具体阶段（r1_dual）：

- `cat_1`–`cat_9`（导管领先、导丝仍为 0.1 mm 初始 stub）：
  - 实际映射所有 602 点 id=1（导管），`xPointList` 约为 297–300（导管局部坐标）；
  - Python 重建使用 id=0（导丝）作为 base，`xPointList` 约 299.9，最大差 13.1 mm，
    595/602 个 id 不一致；
  - 实际半径与 Python 半径最大差 0.20 mm（例如 0.45 vs 0.25）。
- `wire_0`–`wire_29`（导丝领先）及最终 `wire_29/retract`：
  - 实际与 Python 逐点一致（xpl diff ≈ 5.7e-14，id 0，radius 0）。
- `r4_tight_s` 失败帧（导管在入口卡住、导丝仍为 0.1）：
  - 同样是导管领先阶段，xpl 差 10.25 mm、595 个 id 不一致。

**结论**：

- v1 声称的“Python 重建 0 mismatch”是**自证**：用同一个 Python 函数生成坐标并验证半径，
  不能证明与实际 C++ 映射一致；
- 实际 C++ 映射在导管领先阶段与 Python 重建显著不同；
- v2 物理模型**使用 C++ 实际映射更新半径**，因此半径是逐点正确的；
- Python 重建只能作为单器械/导丝领先状态的 fallback，不能在双器械导管领先阶段使用。
- 候选生产补丁必须包含 C++ 诊断/半径组件，不能只改 Python。

激活状态：`n_activation_rule_mismatch=0`（所有 run）。即用实际 `xPointList/id/xtip`
按 C++ 规则重算的激活状态与 `m_activatedPointsBuf` 一致；说明激活规则本身可复现，
问题在**器械归属/base 选择**，不在激活公式。

---

## 3. J-tip 入口失败是否仍然存在，发生在哪里？

**是。R2 在直管 R=0.8 mm 入口处首次异常，安全终止。**

- 初始：直管 24 mm，R=0.8 mm；真实 Mirage J-tip（2 mm/72°）；0.2 mm/步，60 步上限。
- 安全停止：`pulse_14`，xtip=2.918 mm。
- 最坏实体表面间隙：**−0.6176 mm**；最坏点 `[0.053, −0.998, 0.858]`；
  投影弧长 s≈**0.054 mm**（管腔入口）。
- 该点半径 0.1015 mm；径向位置约 1.32 mm，超过管腔半径 0.8 mm。
- 结论：J-tip 在入口处横向占用过大，撞到入口边缘并穿出管壁；
  不是弯道、不是碰撞半径映射（映射逐点 0 差异）。
- R3 无预弯对照：**BLOCKED**。
  - 尝试用与 J-tip 同长度/同 key_points/同 num_edges_collis/同 density_of_beams/
    同半径/同 E 的非程序化直线 rest shape 做单因素对照；
  - `WireRestShape` 非程序化采样报错 `x_curv 596.387 is not between keyPoints 0 297.487 300`，
    无法保持相同分段力学/离散；
  - 按任务要求停止该对照，**没有**用 60 mm 均匀直梁冒充单因素对照；
  - 因此“J-tip 是唯一原因”仍不能 100% 证明，只能说是入口失败的主要几何因素。

---

## 4. 紧 S 弯穿壁是否仍然存在，首次发生的原因？

**仍存在，但首次异常不在弯道，而在管腔入口。**

- R4：原始紧 S 几何（R=0.8 mm，bend R=3 mm），真实导丝+导管；
  导管推进 11 步上限，运行到首次安全异常。
- 安全停止：`cat_7`，xtip_c=10.35 mm。
- 最坏实体表面间隙：**−2.009 mm**；最坏点 `[0.055, 0.352, 2.332]`；
  投影弧长 s≈**0.055 mm**（入口），该点半径 0.45 mm。
- 远端 tip 位置 `[−0.144, 0.974, 0.201]`，仍在入口附近；
  说明导管 **在入口就卡住并屈曲到管外**，并未真正进入第一个弯。
- 与 v1 debug 的 −15.049 mm 相比，v2 在 **−2.009 mm** 就更早停止；原因是
  v2 每子步检查实体表面间隙，而不是等整段动作跑完。
- 失败原因证据：入口处、导管半径 0.45 mm、实体穿透 2.0 mm、远端未进入管腔；
  这是入口几何/导管刚度/屈曲问题，不是弯道局部方向或球采样问题。
- 该 run 的导管领先阶段同时暴露 Python 映射不一致（10.25 mm / 595 id），
  但物理半径由 C++ 实际映射更新，失败不是半径归属错误造成的。

---

## 5. 微导管内径是否进入实际截面力学计算？

**没有。当前按实心圆截面计算。**

- `jshaped.py` 有 `inner_radius`/`inner_radius_extremity`；
- `cerebrovascular.py` 传入了 Marathon 0.33/0.381 mm 内径；
- `sofabeamadapter.py` 构造 `WireRestShape` 时**没有传** `innerRadius`/`innerRadiusExtremity`；
- `WireRestShape` 默认 `innerRadius=0`，所以：
  - `Iz = π*r^4/4`，`J = 2*Iz`，`A = π*r^2`；
  - `EI = E*Iz`，`GJ = G*J`，`EA = E*A`，全部按实心。
- 量化：
  - 微导管远端 r=0.25、ri=0.165：实心 EI 高估约 **23.4%**；
  - 微导管近端 r=0.45、ri=0.1905：实心 EI 高估约 **3.3%**；
  - 导丝是实心丝，内径 0 正确。
- 最小修复：在 `sofabeamadapter.py` 的 `WireRestShape` 构造中补
  `innerRadius=sofa_device.inner_radius`、
  `innerRadiusExtremity=sofa_device.inner_radius_extremity`；
  但这会改变刚度，必须重新标定，本轮未实施。

详见 `section_mechanics_audit.md`。

---

## 6. 数据保存与运行时安全

### 6.1 数据保存审计

v1 的 NPZ 保存了 SOFA 内存视图，导致同一 run 内 `coll` 帧相同。v2 所有保存使用
`np.array(..., copy=True)`，自动审计：

| run | frames | unique coll frames | all frames same | last coll vs JSON tip | last xtip vs JSON |
|---|---|---|---|---|---|
| r1_dual | 40 | 40 | false | 7.4e-14 | 0.0 |
| r2_entrance_jtip | 15 | 15 | false | ~1e-14 | 0.0 |
| r4_tight_s | 8 | 8 | false | ~1e-14 | 0.0 |
| r5_dt0015 | 28 | 28 | false | ~1e-14 | 0.0 |
| d2_continuous_ds2 | 20 | 20 | false | 7.4e-14 | 0.0 |
| d2_continuous_ds2_meshsafe | 10 | 10 | false | 2.7e-15 | 0.0 |

没有“全部位置帧相同仍通过验收”的情况。

### 6.2 运行时安全终止

- 安全函数在**每个子步后**检查：
  - 管腔内点（s∈[0.05, L−0.05]）的实体表面间隙 = 壁面有符号距离 − 该点半径；
  - 点间弦（球心折线细分）的实体表面间隙；
  - NaN/Inf。
- 超过 −0.02 mm 立即停止，保存 before/after 完整构型、半径、xPointList、id、xtip。
- R2/R4 用解析圆管安全；D2 用**实际三角网格**安全（`--mesh-safety`），能捕获球心之间的
  面内弦穿透。
- 失败前最后一步完整保存在 `<case>_failure.npz`。

---

## 7. 连续梁段碰撞：D2 粗网格 FAIL

v1 D2 的 `args.ds` 没有真正用于几何生成（`make_centerline` 固定 ds=0.5），
所以 v1 的“粗网格”结论无效。v2 修正为 `ds=2.0 mm`、`n_circ=16`、bend R=2 mm、
tube R=0.6 mm、器械 r=0.25 mm。

- 无 mesh-safety 的基线 run：球心最小间隙 +0.0143 mm（安全），但离线实际网格检查：
  - 球间弦最小间隙 **−0.0617 mm**（frame 14，hold_2）；
  - 球心全部在壁内（点级安全），弦穿过三角面内部。
- 启用实际网格运行时安全（`--mesh-safety`）：
  - `insert_9`（xtip=12.49 mm）即停止；
  - 弦最小间隙 **−0.0232 mm**，**4 个弦采样**低于 −0.02 mm；
  - `n_outside_wall=0`，即不是球心穿壁，而是球间梁段穿面；
  - 首异常点 `[7.119, 0.817, −0.004]`，s≈7.35 mm（弯道内）。
- 结论：**球 + Line/Line 仍不能保证碰撞点之间的梁段覆盖三角面内部**；
  这正是 v2 整体 PARTIAL 的核心原因。加密碰撞点、加密 vessel 网格或 CCD 是下一阶段候选。

---

## 8. 其他回归：R1 / R5

### R1 双器械 + 回撤

- 缓 S 管 R=1.0 mm，bend R=6 mm；导管 14.52 mm，导丝 25.18 mm，回撤到 23.20 mm；
- 全程安全，最小实体表面间隙 **+0.0139 mm**；
- 半径集合包含 0.1015/0.1525/0.25/0.45，过渡正确；
- 导丝领先/最终回撤阶段 Python 重建与实际映射逐点一致；
- 导管领先阶段 Python 重建不一致（见第 2 节），但 C++ 实际半径正确。
- 回撤（`retract_*`）未触发节点/半径长度异常，`n_coll` 保持 602。

### R5 dt 对照

- v2 dt=0.0015，固定基端进给 16 环境步 × 1.32 mm = 21.22 mm，hold 12；
- 最终最小中心线间隙 **0.270346 mm**；
- v1 dt=0.003 同进给基线 **0.269585 mm**；
- 差 **0.000761 mm**，远小于 0.02 mm 工程容差；
- 单器械映射逐点一致（xpl/id/radius 0 差异）。

---

## 9. 评测修复（E2/E3）

- `identify_new` 中 `prev == best` 时不再恒返回 `junction`：
  - 只有另一分支与 best 的差距在 margin 内才判 `junction`；
  - 否则按 `in`/`wall` 返回。
- 在线/离线字段已拆分：
  - `tip_displacement_mm`（mm/step）
  - `signed_forward_displacement_mm`（mm/step，投影到 116 切向）
  - `movement_direction_cosine`（无量纲）
  - `tip_tangent_cosine`（无量纲）
- 历史离线回归（pc_a 228 步 / pc_b 226 步）：

| 指标 | pc_a | pc_b |
|---|---|---|
| 平均位移 mm/step | 0.5171 | 0.5223 |
| 有符号前向位移均值 | 0.2180 | 0.2227 |
| 位移方向余弦均值 | 0.4812 | 0.5188 |
| 尖端切向余弦均值 | 0.2984 | 0.5113 |
| old/new 标签或状态变化 | 129 | 158 |
| old 标签与 new 不同 | 11 | 33 |

- 116 持续进入标准未改变：唯一 ≥2 步的 116 run 是 214–225（12 步，arc 增益 0.088 mm），
  远低于原冻结的 2 mm；结论仍是**未实现持续 116 进入**。

---

## 10. 六个问题的直接回答

1. **半径是否与实际动态碰撞点同步？**
   是。C++ 诊断映射在 `AnimateBeginEvent` 内、碰撞检测前用真实
   `_xPointList/idInstrument/xtip` 更新 `listRadius`；不再使用上一环境步缓存。
2. **Python 半径分配是否与实际 BeamAdapter 映射逐点一致？**
   单器械是；双器械只在导丝领先/最终状态一致。导管领先阶段 xpl 最大差 13.1 mm、
   595/602 id 不一致。物理模型使用 C++ 实际映射，不依赖 Python 重建；
   候选补丁必须带 C++ 组件。
3. **J-tip 入口失败是否仍然存在，发生在哪里？**
   是。R2 在管腔入口 s≈0.054 mm 处安全停止，实体穿透 0.618 mm；R3 无预弯对照因
   非程序化 WireRestShape 采样不兼容而 BLOCKED，未用均匀直梁冒充。
4. **紧 S 弯穿壁是否仍然存在，首次发生的原因？**
   是，但首次异常在入口 s≈0.055 mm，导管实体穿透 2.009 mm；导管在入口卡住/屈曲，
   未进入第一个弯。不是弯道局部方向或球采样问题。
5. **微导管内径是否进入实际截面力学计算？**
   没有。按实心圆截面计算；远端 EI 高估约 23.4%，近端约 3.3%。
6. **是否具备进入真实脑血管短场景验证的条件？**
   **有条件具备，但不建议直接进入 branch_37 导航对照。**
   - 半径时序/实际映射/数据保存/安全终止已修复；
   - 但 D2 粗网格连续梁段仍 FAIL（弦穿透 −0.0232 mm），真实脑血管网格的三角面
     内覆盖风险未解决；
   - R3 单因素自然形状对照缺失；
   - 微导管内径未进入力学；
   - 建议先在真实脑血管网格上做 **wire-only + 短双器械静态/准静态** 碰撞复验，
     通过连续段检查后再谈导航对照。

---

## 11. 产物与复现

- `final_report.md`（本文件）
- `section_mechanics_audit.md`
- `mapping_validation.csv`（`results/mapping_validation.csv`）
- `validation_summary_v2.csv`（`results/validation_summary_v2.csv`）
- `experiment_manifest.csv`
- `acceptance_checklist.json`
- `integration.patch` / `INTEGRATION.md` / `cpp/` / `src/`
- `results/`：JSON/NPZ/CSV/首异常图 `results/fig_first_anomaly.png`
- `logs/`：完整运行日志
- `reproduce.sh`

证据包：`/data1/wangtao/lerobot_training/device_collision_resolution_v2_evidence.tar.gz`
（含 MANIFEST/SHA256SUMS）。

---

## 12. 最终判定

**PARTIAL。**

已修复：半径时序、实际映射半径、NPZ 保存、运行时安全终止、评测滞回/量纲。

未修复：
- 球间梁段三角面内连续碰撞（D2 实测 −0.0232 mm > 0.02 mm）；
- 双器械导管领先阶段的 Python 映射 fallback（物理模型用 C++，fallback 不可用）；
- J-tip 入口几何失败（自然形状）；
- 微导管内径未进入力学；
- 真实脑血管网格/ branch_37 未验证。
