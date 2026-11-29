# device_collision_resolution_v3 最终报告

工程：`/data1/wangtao/lerobot_training/endovascular`
产物：`diagnostics/device_collision_resolution_v3/`
日期：2026-11-24
SOFA：v23.06.00（共享安装只读，未修改）
BeamAdapter：`/tmp/BeamAdapter-v2306`（只读使用）

---

## 0. 五个结论（先给答案）

| # | 问题 | 结论 |
|---|---|---|
| 1 | 连续碰撞 | **FAIL** |
| 2 | J-tip / 无预弯对照是否成立 | **成立（VALID）** |
| 3 | 基础单器械 / 双器械可控性 | **PASS** |
| 4 | 真实脑血管短场景 | **NOT_EVALUATED** |
| 5 | 是否具备恢复局部分叉导航的条件 | **不具备（NO）** |

1. **连续碰撞 FAIL。** D2 原始几何、器械、动作、dt、摩擦、contactDistance=0.02 不变，仅把采样密度提高到 10 edges/mm（601 点，最大间距 0.09994 mm）。dt=0.003 时 `insert_8`（xtip=11.68 mm）实际网格间隙 −0.021368 mm，连续梁三次样条细分采样 −0.021440 mm（5 个采样点低于 −0.02）。按规则只做一次有依据的对照：dt=0.0015、相同实际进给与物理观察时间；送进阶段全部通过（最坏 −0.00552 mm），但尖端越过开口远端后的第一个 hold 出现 −0.023856 mm（9 个采样点低于 −0.02），随后衰减。仍失败，停止，不再扫描密度/dt。
2. **J-tip/无预弯对照成立。** 无预弯 OBJ 已按 `newLength = straightLength + m_absOfGeometry` 修正为 **2.51327412287185 mm**；SOFA 真实 Data 核对：两者 `length=300`、`straightLength=297.48672587712815`、`keyPoints=[0, 297.4867, 300]`、`numEdgesCollis=[595,6]`、`densityOfBeams=[179,4]`、`r/r_e=0.1525/0.1015`、`E/E_e=83700/423600`、`innerRadius=0`。除自然形状（procedural 1 vs 0；自由尖端 3 mm 转角 62.7° vs 0°）外一致。
3. **基础可控性 PASS。** 单器械：导引通道（ID 1.0 mm、长 6 mm、x∈[−4,2]、与 ID 1.6 mm 血管同轴、重叠 2 mm）内，J-tip 与无预弯各 30×0.2 mm 相同进给，均进入血管且无安全停止；J-tip 尖端 (3.392,−0.513,0.444) mm、血管实体最小间隙 +0.01973 mm（全过程最小，pulse_026）；无预弯尖端 (3.797,0,0) mm、间隙 +0.64707 mm。双器械：导管 6 步（7.92 mm）+ 导丝 8 步（8.02 mm）+ hold/回撤/post-hold，24 帧无安全停止，最小实体间隙 +0.01843 mm（hold_2，全过程最小；结束帧 +0.02000 mm），导引间隙最小 +0.01168 mm（wire_0），实际映射逐点一致。
4. **真实脑血管短场景 NOT_EVALUATED。** D2 未通过，按前置条件不启动；没有对真实脑血管网格做任何成功/失败声明。
5. **不具备恢复局部分叉导航的条件。** 基础可控性与导引通道可用，但连续碰撞在弯道内角仍超出 0.02 mm 工程容差；非活动重合球没有安装版逐球激活机制（仅几何隔离+审计）；真实脑血管短场景未评估。

---

## 1. 最小工程加固（C++ 唯一半径写入 + 安全停止）

### 1.1 实际半径写入来源

- `DiagMultiAdaptiveBeamMapping`（C++）在每个 `AnimateBeginEvent`、碰撞检测前，用控制器真实的 `_xPointList / _idm_instrumentList / d_xTip` 计算每个碰撞点的截面外半径，并写入 `SphereCollisionModel` 的 `listRadius`。
- Python（`_compute_python_distribution`）只计算诊断分布，**不再写 `listRadius`**；场景初始化时的 `[0.1]*n` 只是占位，首个 animate 前不发生碰撞检测。
- 逐点核对结果（所有正式实验）：`max_abs_xpl_diff ≤ 5.7e-14`、`n_id_mismatch=0`、`max_abs_radius_diff=0`、`n_radius_mismatch=0`。单器械 n=602（J-tip）或 601（D2 10/mm），双器械 n=602。

### 1.2 更新校验与失败停止

C++ 在每次更新时检查并报告：

- profile 数组 `profileLength/profileStraight/profileRadius/profileRadiusTip` 长度一致且非空；
- `xtip` 长度 = 器械数；
- `_xPointList.size() == _idm_instrumentList.size()`；
- 器械 ID 在 `[0, n_instruments)`；
- 写入后逐 token 回读 `listRadius`，数量与数值必须逐点一致（安装版 `getR()` 返回标量 `radius`，不能用它回读逐球向量）；
- 失败时置 `updateOk=false`、填写 `updateError`、并把整个 `SphereCollisionModel` 的 `active` 置 0，禁止继续使用未知/过期半径。

Python `_after_substep` 在每子步后读取 `updateOk/updateError`；若失败：

- `_safety_stopped=True`；
- 记录 `radius_update_failed`、失败前后快照、子步号；
- 立即结束该 `step()`，不再继续使用半径。

本轮正式实验没有触发半径更新失败；机制已包含在 `integration.patch` 中。

> 子步级说明：安全函数在每个 substep 之后调用；成功完成的运行意味着所有 substep 的实体间隙均不低于 −0.02 mm（否则会触发停止并写入 `*_failure.npz`）。JSON 中每环境步的 `min_surface_gap` 是该步最后一个 substep 的真实快照；首次越界子步的 before/after 由停止点与 `*_failure.npz` 保存。

### 1.3 非活动重合球

安装版 `SphereCollisionModel` 只有整模型 `active`，没有逐球 `active`/`activeList`（运行时枚举 Data 字段确认：`active, moving, simulated, proximity, ... listRadius, radius`）。因此：

- C++ 导出 `nActivePoints / nInactivePoints / firstActiveIndex`，逐点激活规则与 v2 独立复算一致（`n_activation_rule_mismatch=0`、`n_active_mask_diff_vs_python=0`）；
- 正式场景把插入点放在导引通道内或血管口外 2 mm，非活动重合球不接触血管壁；记录中 `n_outside_wall=0`（双器械），导引通道有符号间隙为正；
- 没有把“半径置零”当作禁用；本轮没有发现非活动球产生管壁穿透。

**未解决：** 通用的逐球激活需要自定义碰撞模型（只对活动球生成叶子 cube）或独立子集状态 + `SubsetMapping`；安装版组件没有该能力。生产补丁目前只能做到“实际映射一致 + 几何隔离 + 运行时审计/停止”，不能声称已实现通用逐球禁用。

---

## 2. D2 连续碰撞（10 edges/mm）

### 2.1 配置

| 项 | 值 |
|---|---|
| 几何 | line 6 mm + arc R2.0 mm 90° + line 6 mm；管半径 0.6 mm；16 边；轴向 ds=2.0 mm |
| 器械 | 均匀 r=0.25 mm、长 60 mm；`num_edges_collis=600` → 601 点 |
| 动作 | 12 × 1.32 mm 送进（10 mm/s）+ 8 hold；dt=0.003 s（对照 0.0015 s） |
| 摩擦/接触 | μ=0.1；`LocalMinDistance contactDistance=0.02 mm`；LCP tol=1e-4，maxIt=3000 |
| 采样 | 10 edges/mm；实测最大活动点间距 0.09994 mm（dt=0.003）/ 0.10121 mm（dt=0.0015） |
| 安全 | 实际三角网格有符号距离（点 + 相邻点弦/样条细分），容差 −0.02 mm |

### 2.2 结果

| 运行 | 停止位置 | xtip (mm) | 点/弦网格最坏 (mm) | 样条最坏 (mm) | 低于 −0.02 采样 | 通道（失败帧） |
|---|---|---|---|---|---|---|
| dt=0.003 | `insert_8` | 11.68 | −0.021368 | **−0.021440** | 5 | tri_sphere=0, line_sphere=271, line_line=2 |
| dt=0.0015 | `hold_0` | 15.94 | −0.024127 | **−0.023856** | 9 | tri_sphere=0, line_sphere=223, line_line=12 |

- dt=0.003 失败点：`[6.0138, 0.3650, −0.0118]` mm，s=6.148 mm，位于弯道内角；活动碰撞点 117 个，半径全为 0.25 mm。
- dt=0.0015 的送进帧全部通过：`insert_8`（xtip=11.98）样条 −0.00552 mm；失败出现在尖端越过 15.14 mm 开口远端后的第一个 hold（尖端已成为自由端），随后 hold_1..7 衰减到 −0.001 mm 量级。
- 单步耗时：dt=0.003 约 0.055 s/子步（29 s / 528 子步）；dt=0.0015 约 0.094 s/子步（99 s / 1056 子步）。两者均单线程、单 worker。

### 2.3 解释与限制

- 10 edges/mm 消除了 2 edges/mm 时的“点间大跨距”弦穿透：送进阶段球心与样条均在容差内（dt=0.0015 最坏 −0.00552 mm）。
- 残差集中在 **16 边、ds=2.0 mm 粗网格弯道内角**：实际网格在该处是折线扫掠形成的凹折痕，连续梁表面与折痕的几何间隙约 −0.021 ~ −0.024 mm。dt 减半不能消除该几何/接触离散残差。
- 在线弦检查在该折痕处偏保守；本轮同时给出三次样条细分采样（0.01 mm），两者在失败帧一致（差 < 3 µm），因此不是“只靠弦误判”。
- 结论：按“实际网格 + 0.02 mm 容差 + 全过程最坏间隙”标准，**D2 FAIL**。未再提高密度或继续减 dt。

图：`results/fig_d2_continuous.png`（左：样条最小间隙 vs xtip；右：弯道网格 + 活动球心 + 最坏点）。

---

## 3. R3 无预弯对照构造与验证

### 3.1 修正

`WireRestShape::initRestConfig()` 执行 `newLength = straightLength + m_absOfGeometry`。原 v3 代码把 OBJ 写成 300 mm，导致总长 597.4867 mm。现改为：

- OBJ：`v 0 0 0` → `v 2.51327412287185 0 0`，一条直线段；
- `straightLength=297.48672587712815`，`length=300`，`keyPoints=(0, 297.48672587712815, 300)`；
- 其余分段、外径、E、机械梁/碰撞离散、质量密度与 J-tip 完全一致。

### 3.2 SOFA 真实 Data 核对（`verify_r3_shape.py`）

| Data | J-tip | 无预弯 |
|---|---|---|
| length | 300.0 | 300.0 |
| straightLength | 297.48672587712815 | 297.48672587712815 |
| keyPoints | [0, 297.4867, 300] | [0, 297.4867, 300] |
| numEdgesCollis | [595, 6] | [595, 6] |
| densityOfBeams | [179, 4] | [179, 4] |
| radius / radiusExtremity | 0.1525 / 0.1015 | 0.1525 / 0.1015 |
| youngModulus / Extremity | 83700 / 423600 | 83700 / 423600 |
| innerRadius / Extremity | 0 / 0 | 0 / 0 |
| isAProceduralShape | 1 | 0 |
| 自由尖端 3 mm 转角 | 62.7° | 0.0° |
| 碰撞点 n | 602 | 602 |

结论：除自然形状外一致，对照成立。60 mm 均匀直梁不再作为对照。

---

## 4. 入口离线重分类（v2 R2/R4）

输入：`device_collision_resolution_v2/results/r2_entrance_jtip*.npz`、`r4_tight_s*.npz` 与对应 JSON。几何按 v2 原始参数重建（R2：line 24，R0.8；R4：line 8 + arc R3 90° + line 5 + arc R3 −90° + line 10，R0.8）。只有同时满足 `0<s<s_total` 且 `d_centerline<tube_r` 的点才算管腔内；管壁穿透 = 管腔内且实际网格间隙 − radius < −0.02。

| 用例 | 真正穿过有效开口 | 首次 external_buckling | 首次 entrance_miss | wall_penetration | 失败状态尖端 |
|---|---|---|---|---|---|
| R2 J-tip | 否 | pulse_010 | pulse_012 | 无 | [0.054, −0.998, 0.858] mm，ρ=1.316 mm，x=0.054 |
| R4 紧 S | 否 | cat_2 | cat_2 | 无 | [−0.144, 0.974, 0.201] mm，ρ=0.995 mm，x<0 |

- R2/R4 的“大负间隙”来自旧判据 `s>0.05`：失败点位于入口平面附近、但在 0.8 mm 有效开口之外（ρ=1.31/1.00 mm），属于入口未捕获/入口外屈曲，不是从管腔内穿越管壁。
- 失败前后构型已保存于 v2 `*_failure.npz`，本报告的分类逐帧表：`results/entrance_classification.csv`；图：`results/fig_entrance_classification.png`。

---

## 5. 基础可控性：导引通道内单器械对照

### 5.1 场景

- 主血管：直管，R=0.8 mm（ID 1.6 mm），x∈[0,24] mm；
- 导引通道：直圆管，R=0.5 mm（ID 1.0 mm），长 6 mm，x∈[−4,2] mm，与主血管同轴，重叠 2 mm；32 边、0.25 mm 轴向；固定、不主动移动；
- 插入点 [−2,0,0] mm（位于导引通道内，尖端初始 x=−1.9）；未手动移动尖端、未固定远端姿态、未关闭碰撞；
- 动作：30 × 0.2 mm（6.0 mm 实际进给），J-tip 与无预弯完全相同；dt=0.003；μ=0.1；contactDistance=0.02 mm；
- 碰撞采样沿用器械原始 2 edges/mm（不是 D2 的 10/mm）；两组相同。

### 5.2 结果

| 器械 | 结束 xtip | 尖端 (mm) | 尖端 ρ (mm) | 血管实体最小间隙 | 导引间隙 | 安全停止 | 映射 |
|---|---|---|---|---|---|---|---|
| J-tip | 6.10 | (3.392, −0.513, 0.444) | 0.679 | **+0.01973** | +0.01974 | 无 | 602/602 精确 |
| 无预弯 | 6.10 | (3.797, 0, 0) | 0.000 | **+0.64707** | +0.34509 | 无 | 602/602 精确 |

- 两者都通过导引通道进入血管，未出现入口未捕获；J-tip 因自然 72° 弯钩贴向一侧管壁（间隙约 20 µm，仍为正），无预弯保持轴心。
- 这是“只改变自然形状”的单因素对照：几何、导引、材料、动作、进给、碰撞采样、半径分布均相同。
- 图：`results/fig_r3_guide_comparison.png`。

**单器械可控性：PASS。**

---

## 6. 短双器械基础验证

- 主血管：原始 S 形（line 6 + arc R6 90° + line 4 + arc R6 −90° + line 12），R=1.0 mm；
- 导引通道：R=0.6 mm（ID 1.2 mm），长 6 mm，x∈[−4,2]，32 边；两组共用；
- 器械：Marathon 导管 + Mirage 导丝（原配置）；导管 6 步（7.92 mm）→ 导丝 8 步（8.02 mm）→ 4 hold → 3 回撤（−5 mm/s）→ 3 post-hold；
- 结果：24 帧全部完成，`safety_stopped=false`；最终 xtips=[8.68, 7.92] mm；导管/导丝相对插入与回撤正常；最小实体间隙 **+0.01843 mm**（hold_2；全过程最小，结束帧 +0.02000 mm），导引间隙最小 +0.01168 mm（wire_0）；映射 602/602，半径集合 [0.1015, 0.25, 0.45]，`n_radius_mismatch=0`。
- 首次运行在 `wire_5` 以 −0.02505 mm 停止，原因是弦检查在“导管 0.25/0.45 → 导丝 0.1015”半径过渡处使用了首点半径（把大半径错误施加到整条弦）。已改为沿弦线性插值半径后重跑；这是安全检查实现的修正，不是降低容差。修正后的安全函数在 `run_case_v3.py::make_safety_mesh`。

**双器械基础可控性：PASS。**

---

## 7. 真实脑血管短场景

**NOT_EVALUATED。** 前置条件“连续碰撞通过”未满足（D2 FAIL），按任务要求不启动；没有使用真实脑血管网格运行，也没有给出导航成功率。

---

## 8. 空心截面

本轮未修改 EI/GJ。`WireRestShape` 已支持 `innerRadius / innerRadiusExtremity`，但 stEVE 的 `ProceduralShape`/`JShaped` 当前没有把内径传入 SOFA（实际 Data `innerRadius=0`）。后续独立力学版本的最小接口修改：在 `sofadevice` 增加内径字段，并在 adapter 创建 `WireRestShape` 时传 `innerRadius/innerRadiusExtremity`；本轮只记录，不改。

---

## 9. 预算、实验数量与运行成本

- 正式短仿真实验 **5 条**（D2、D2 dt 对照、导引 J-tip、导引无预弯、双器械），≤6；
- 形状核验 2 条（仅初始化 Data 核对，~10 s/条，不计正式实验）；
- 完成实验的模拟墙钟约 **26.5 min**；另有一次 96 边导引通道、60 pulse 的 J-tip 运行在 18.7 min 时中止（未产出 JSON），以及一次双器械首跑因旧弦半径误报在 3.0 min 停止（修正后重跑），三次均计入预算；总模拟墙钟约 **49 min**，≤60 min；
- 单 worker、单线程数值库；未运行 branch_37、SAC、未做参数搜索；未使用 sudo，未修改共享 SOFA，未覆盖生产代码/历史数据。

---

## 10. 交付物

| 文件 | 说明 |
|---|---|
| `final_report.md` | 本报告 |
| `integration.patch` | 候选生产补丁（`git apply --check` 通过，未应用），含 C++ 半径写入/校验/失败禁用 + Python 运行时安全停止 |
| `experiment_manifest.csv` | 各实验配置、墙钟、状态 |
| `validation_summary.csv` | 验收项、PASS/FAIL、最坏间隙 |
| `results/*.json` | 逐实验记录（D2、dt 对照、形状核验、入口、双器械、离线分类、样条检查） |
| `results/*.npz` | 逐帧碰撞点/半径/xtip/xpl/id、失败前后快照 |
| `results/*.csv` | 映射校验、入口逐帧分类 |
| `results/*.png` | D2 连续诊断、入口重分类、R3 导引对照 |
| `results/*.obj` | 实际使用/生成的血管、导引通道、无预弯 OBJ |
| `logs/*.log` | 原始运行日志 |
| `src/` | 实验、核验、分类、绘图、补丁生成脚本 |
| `cpp/` | 硬化后的 `DiagMultiAdaptiveBeamMapping.cpp`、`build_plugin.sh`、`libDiagBeamMapping.so` |

---

## 11. 尚未解决问题

1. **D2 弯道连续间隙残差**：16 边/ds=2.0 粗网格内角处 −0.021 ~ −0.024 mm，10 edges/mm + dt 减半仍超 0.02 mm。需要在“真实使用网格”上进一步分辨：是网格折痕几何、line-edge 接触通道主导，还是 LCP/接触软化的数值残差；本轮不再调密度/dt。
2. **逐球非活动碰撞球激活**：安装版 `SphereCollisionModel` 没有逐球 `active`；目前靠导引通道/口外插入 + 审计。通用方案需要自定义碰撞模型或子集状态映射，属于后续 C++ 工程。
3. **真实脑血管短场景未评估**：D2 未通过，未启动；真实网格的入口/分叉行为没有本轮证据。
4. **D2 的 16 边/ds=2.0 是 v2 合成测试几何**，不是真实血管网格；D2 的 FAIL 不能直接外推到真实脑血管，但也不能据此宣称真实网格通过。
5. **导引通道是测试工装**：尺寸（ID 1.0/1.2 mm、6 mm、2 mm 重叠）是工程选择，不是从某一型号导引导管测绘得到；真实使用前需按实际导引导管尺寸重新标定。
6. **生产补丁未应用**：`integration.patch` 只是候选；应用后仍需按 v3 的复验顺序重跑，并补齐逐球激活机制。

---

## 12. 复现命令

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
cd diagnostics/device_collision_resolution_v3

# D2 连续碰撞（FAIL）
python src/run_case_v3.py --mode continuous --case d2_continuous_10epmm \
  --tube-radius 0.6 --bend-radius 2.0 --n-circ 16 --ds 2.0 \
  --n-env-steps 12 --collis-per-mm 10 --mesh-safety

# D2 唯一 dt 对照（FAIL）
python src/run_case_v3.py --mode continuous --case d2_continuous_10epmm_dt00015 \
  --tube-radius 0.6 --bend-radius 2.0 --n-circ 16 --ds 2.0 \
  --n-env-steps 12 --collis-per-mm 10 --dt 0.0015 --mesh-safety

# R3 形状 Data 核验
python src/verify_r3_shape.py --shape jtip --case r3_shape_jtip
python src/verify_r3_shape.py --shape straight --case r3_shape_straight

# 导引通道内单器械对照（30 x 0.2 mm）
python src/run_case_v3.py --mode entrance --case r3_entrance_jtip_guide \
  --natural-shape jtip --guide --guide-radius 0.5 --guide-start -4 --guide-end 2 \
  --entrance-pulses 30 --mesh-safety
python src/run_case_v3.py --mode entrance --case r3_entrance_straight_guide \
  --natural-shape straight --guide --guide-radius 0.5 --guide-start -4 --guide-end 2 \
  --entrance-pulses 30 --mesh-safety

# 双器械基础验证
python src/run_case_v3.py --mode dual --case r3_dual_guide \
  --guide --guide-radius 0.6 --guide-start -4 --guide-end 2 \
  --cat-steps 6 --wire-steps 8 --mesh-safety

# 离线核验/绘图/补丁
python src/d2_spline_check.py --case d2_continuous_10epmm \
  --mesh results/tube_d2_continuous_10epmm.obj --all-frames
python src/d2_spline_check.py --case d2_continuous_10epmm_dt00015 \
  --mesh results/tube_d2_continuous_10epmm_dt00015.obj --all-frames
python src/classify_entrance.py
python src/make_figures.py
python src/make_patch_v3.py
```

