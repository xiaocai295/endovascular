# 简化脑血管双器械物理研究基线 — 实际 SOFA 验证报告

工程：`/data1/wangtao/lerobot_training/endovascular`
产物：`diagnostics/brain_navigation_physical_baseline/`
日期：2026-11-24
SOFA：v23.06.00（共享安装只读，未修改）
运行环境：`/data1/envs/rl_sim`，单 worker、单进程，`OMP/OPENBLAS/MKL/NUMEXPR_NUM_THREADS=1`，`DISPLAY=:99`

---

## 0. 六个问题的直接回答

| # | 问题 | 回答 |
|---|---|---|
| 1 | 简化单器械模型是否稳定可控？ | **是（限定 branch_1 入口 0–15 mm）**。T1 25 个环境步 / 1100 子步无安全停止、无 NaN；推进沿管腔弧长 +3.70/+6.00 mm，回撤 −0.30 mm，再推进 +0.20 mm，方向与动作符号一致。存在“停止推进后弹性前窜”1.8 mm 的附随响应（见 §5.2）。 |
| 2 | 简化双器械模型是否稳定可控？ | **是（同一入口、共享同轴梁、短距离）**。T2 21 步 / 924 子步：导管进入 4.22 mm、导丝相对伸出 4.32 mm、导丝回撤 −1.06 mm、导管再进 0.79 mm、双回撤 −1.32 mm；无安全停止，最小实体间隙 +0.01801 mm。注意：这是**共享同轴梁**，不是独立双器械接触。 |
| 3 | 基端旋转能否有效改变尖端方向？ | **能**。T3 中两次 +1.256 rad（72°）基端滚转后，两次相同推进（各 1.6 mm）的尖端位移方向夹角 **46.96°**；单次 72° 滚转在无力推进时已使尖端移动 0.7–1.1 mm。 |
| 4 | 是否满足真实脑血管中的实体安全要求？ | **满足本轮定义**：4 个实验共 **4312 个子步**，全部受检活动子步实体间隙 ≥ **+0.01782 mm**（判据 −0.02 mm），无穿壁、无 NaN/Inf、无异常安全停止；非活动重合球与壁面最小间隙 ≥ **1.679 mm**，未参与壁面接触；半径与真实材料坐标逐点一致（最大差 0）。 |
| 5 | 是否具备恢复规划路径执行及分叉算法研究的条件？ | **部分具备**。几何/安全/半径映射/基端控制链路已在真实脑血管入口打通；但 (a) 26 条 CA-DFR 路径中 **16 条完整最大曲率 >1.5/mm**，只能按“入口区间可用、全程未证”处理；(b) 本轮只在入口 ~15 mm 内验证，未到分叉；(c) 双器械是共享梁，不能独立控制两台器械的接触。 |
| 6 | 是否已经能够淘汰旧生产模型？ | **尚未执行淘汰**。新模型通过了本轮入口短场景验收，技术上已具备替换条件；但验收范围未覆盖中段曲率/分叉/独立双器械接触，旧 Point/Line 实现仍是历史回归的唯一入口，因此本轮**不切换生产、不删除旧配置**。详见 §9。 |

---

## 1. 本轮建立的唯一简化配置

全部参数只存在于 `config/device_profile.json`，由 `repositories/stEVE_bench/eve_bench/device_profile.py` 解析；未新增第二套配置系统。

### 1.1 device profile：`simplified_research_v1`

| 项 | 导丝 | 微导管 |
|---|---|---|
| 型号（来源） | Mirage 103-0608 | Marathon 105-5056 |
| 仿真长度 | 300 mm | 300 mm |
| 外径（全长固定） | 0.203 mm | 0.50 mm |
| 截面 | 等效实心圆（内径 0） | 等效实心圆（内径 0） |
| 等效 E（全长统一） | 423600 kPa | 79400 kPa |
| 自然形状 | J-tip 2.0 mm / 72° | J-tip 2.0 mm / 72°（保留前轮形状） |
| 碰撞采样 | 10 edges/mm（tip 与 straight 相同） | 10 edges/mm |
| FEM 梁密度 | 1.4/mm tip、0.6/mm straight | 1.4/mm tip、0.6/mm straight |
| 质量密度 | 6.45e-6 kg/mm³ | 2.0e-6 kg/mm³ |
| 状态 | `simplified_uncalibrated`（待验证简化参数，非实测材料属性） | 同左 |

300 mm × 10 edges/mm → 3002 个碰撞点（2975 straight + 26 tip + 1），实测活动点间距 **0.1000 mm**（中位数与最大值均为 0.1）。

### 1.2 physics profile：`simplified_sphere_line_v1`

| 项 | 值 |
|---|---|
| 碰撞模型 | `sphere_line`（SphereCollisionModel + LineCollisionModel 辅助） |
| contactDistance | 0.02 mm（数值裕量，不是器械半径） |
| alarmDistance | 0.5 mm |
| dt | 0.003 s |
| 摩擦 μ | 0.1 |
| LCP | build_lcp=False，maxIt=3000，tol=1e-4 |
| vessel_both_side | False |
| 球半径来源 | 裸导丝 0.1015 mm；导管覆盖区 0.25 mm（逐点外包络） |

生产 profile `production_point_line_v1` 与 `mirage_marathon_v1` **未改动**；默认解析仍是 Point/Line + 0.15 mm + 真实变径。

---

## 2. v3.2 安全硬化（本轮实际完成）

基线：`diagnostics/brain_model_consolidation/candidate/sofabeamadapter_v31.py`。
本轮修改后的唯一候选实现：`candidate_env/sofabeamadapter_v32.py`（源码快照 `src_snapshot/`）。

| # | 要求 | 实现 | 验证 |
|---|---|---|---|
| 1 | 删除 `radii_actual = radii_py` 回退 | 读 `instrument_spheres.listRadius` 失败 → `radii_read_failed` 锁存 | 源码静态检查（`tests/test_safety_hardening.py`） |
| 2 | updateOk 缺失/为空/不可读必须停止 | `updateOk_missing_or_unreadable`；`updateOk=False` → `radius_update_failed` | 静态检查 + 每次运行读取 |
| 3 | 半径/材料坐标/归属/活动点不完整禁止运行 | 长度一致性 + `xPointList` 有限 + `idInstrument∈[0,n_dev)` + `activated` 非空 + `radii>0` 有限 | 每次运行 `mapping_consistency` |
| 4 | 半径与材料坐标一致 | `envelope_radius_from_material()` 用 C++ 导出的真实 `xPointList/idInstrument/xtip` 独立复算，>1e-6 mm 即停止 | 4 个实验 `max_abs_radius_diff = 0.0` |
| 5 | 安全失败后禁止 animate | `step()` 入口 `if self._safety_stopped: return`；子步失败即 break | 源码 |
| 6 | NaN/Inf 不得自动 reset 掩盖 | `_update_properties` 检测到非有限 → 锁存 + `raise`，不调用 `reset_devices` | 源码静态检查 |
| 7 | reset 成功且真实半径映射+初始安全检查后才解锁存 | `_prime_mapping_and_initial_check()`：reset 后先 animate 一次（正常 dt，初速为 0）让 C++ 写入真实半径，校验+安全检查通过后才清锁存 | 4 个实验 `initial_safety.ok=true` |
| 8 | 生产场景必须接入真实 safety_fn | `SofaBeamAdapter(safety_fn=None)` 直接 raise；场景注入 `VesselSafety`（碰撞 OBJ 精确最近点） | 4 个实验均使用真实网格安全函数 |
| 9 | 禁用虚拟尖端引导 | 删除 `set_tip_guide` / `_apply_tip_guide` 与 `tip_guide_max`；`step()` 不再调用 | 源码静态检查 |
| 10 | 不再按 184/183 索引切分共享 DOF | 安全检查用 `activated` + 真实材料坐标 + 逐点半径 | 源码 |

离线单元测试：`tests/test_safety_hardening.py`，**31 项全部通过**（配置解析、负向配对、静态安全、法向/间隙、非活动球审计、双器械材料坐标复算、无 safety_fn 报错）。

### 2.1 一个必须记录的“检查误报”及其修正

首次 T2 在 `catheter_in_0` 以 `radius_mapping_mismatch: 1.485e-01 mm` 停止。定位结果：

- C++ 实际半径与**实际材料坐标**逐点一致（`maxdiff=0`）；
- 差异来自 Python 对碰撞点分布的再实现：双器械在“导丝尖端 0.1 mm / 导管尖端 0.096 mm”附近，控制器的碰撞点分布会把最后一个点的位置做量化调整（实际 xPointList 299.9/299.996 vs Python 重建 299.903336/300.0），导致 Python 重建把 2 个点判为活动、实际只有 1 个。
- **修正方式**：安全检查改用 C++ 导出的真实材料坐标独立复算半径（不依赖 Python 分布重建）；Python 重建仅保留为诊断量。
- 这不是降低容差，也没有改动任何物理参数。误报运行留档于 `results/aborted_T2_check_false_positive/`。

---

## 3. 参考路径复核（原 CA-DFR 工具）

工具来源（逐字复制，不在运行期 import `vascular_navigation`）：

- `estimate_R_kappa`：`vascular_navigation/src/vascular_navigation/core/ltto_costs.py`（三点外接圆半径）。
- `kappa_p95`：`vascular_navigation/src/vascular_navigation/core/infer_path.py::_kappa_p95`（Heron 面积法，原 `physical_validation` 的 p95 定义）。

输入：`data/ica_paths/brain_ca_dfr/manifest.json` 的 26 条 `ca_dfr_optimized=true` 路径（单位 m，转 mm）。
输出：`results/reference_path_revalidation.{csv,json}`。

### 3.1 结果

| 指标 | 结果 |
|---|---|
| kappa_max（原工具，1/mm） | 0.788 – **2.164**（branch_75） |
| kappa_max > 1.5 的路径 | **16 / 26**（与任务给出的 16 条一致） |
| kappa_p95（原 Heron 工具） | ≤ 1.355 |
| 碰撞网格有符号壁距最小值 | 0.329 mm（branch_126）– 0.886 mm（branch_1） |
| 起点误差 / 终点误差 | 全部 0.000 / 0.000 mm |
| 分支序列 | 全部从 1 出发、经过 155，与目标分支一致；无跳变 |
| 相邻段最大夹角 | 4.42° – 11.47°（无局部尖角） |
| 重复点 / 跳点 | 0 / 0 |

**结论**：26 条路径的“最大曲率 ≤1.5/mm”只有 10 条成立。其余 16 条（branch_0/4/5/12/17/32/33/37/49/51/65/74/75/116/123/137）只能标记为 `ENTRY_ONLY_KAPPA_EXCEEDED`：入口段可用，但**不能宣称全程满足完整曲率约束**。此前基于 `kappa_p95` 的“26 条全部 REUSE”结论不成立，本轮已纠正。

### 3.2 选定场景：branch_1 入口

branch_1 是唯一同时满足“起点=ICA 插入点、全长最大曲率 0.788<1.5、壁距 ≥0.886 mm、分支序列 1→155”的直达路径。
入口区间（弧长 0–30 mm）：`kappa_max=0.3405 /mm`、`kappa_p95=0.288`、碰撞网格壁距 1.674–1.955 mm；入口 0–20 mm 壁距 ≥1.733 mm。T1–T4 全部使用该入口区间，**未运行完整 branch_37、未运行完整路径、未启动 SAC**。

---

## 4. 实验设计（实际执行）

| 实验 | 场景 | 动作序列（环境步 × 速度） | 步数 |
|---|---|---|---|
| T1 | 单导丝，branch_1 入口 | 推进 8×5 mm/s → 6×10 → 保持 2 → 回撤 2×(−5) → 再推进 2×5 → 滚转 2×3.14 rad/s → 再推进 3×4 | 25 |
| T2 | 双器械，同入口 | 导管进 4×8 → 导丝伸出 8×8 → 保持 2 → 导丝回撤 2×(−4) → 导管再进 2×3 → 保持 1 → 双回撤 2×(−5) | 21 |
| T3 | 单导丝，入口中段 | 推进 10×8 → 保持 1 → 滚转 3×3.14 → 保持 1 → 推进 3×4 → 保持 1 → 滚转 3×3.14 → 保持 1 → 推进 3×4 → 保持 1 | 27 |
| T4 | T1 的冷启动重复（同配置、同 seed=0、新进程） | 同 T1 | 25 |

场景构造：`scene.py`（真实 `cerebral_collision.obj`、`branches.json`、manifest 插入点/方向；`FromMesh` + 生产同款 `JShaped` 参数；`VesselSafety` 注入）。插入点 `[57.28, 86.30, 5.91] mm`，方向 `[-0.325, 0.404, 0.837]`。

冒烟测试阶段的两次失败与修正（均如实留档）：

1. `root.dt` 为 SOFA Data 对象导致 reset 预热失败 → 修正读取方式；
2. 预热 dt=1e-6 使 EulerImplicit/BTD 的 Rayleigh 阻尼矩阵病态、第二步爆炸（tip 飞到 700 mm 外）→ 改为用正常 dt 预热（初速为 0，不推进物理），随后稳定。
3. T2 首次动作设计（导管 7 步 + 导丝 7 步）在结束时导丝也只能到 7.57 mm，仅比导管尖端多 0.18 mm，不构成“导丝伸出”验证 → 中止重跑，改为“导管 4 步 + 导丝 8 步”（伸出 4.32 mm）。中止日志：`logs/T2_aborted_short_protrusion.log`。

---

## 5. 结果

### 5.1 物理安全（逐子步）

| 实验 | 环境步 | 子步 | 安全停止 | 全过程最小实体间隙 (mm) | <−0.02 的子步 | 负间隙点数最大值 | 非活动球最小间隙 (mm) |
|---|---|---|---|---|---|---|---|
| T1 | 25 | 1100 | 否 | **+0.017822** | 0 | 0 | 1.8273 |
| T2 | 21 | 924 | 否 | **+0.018013** | 0 | 0 | 1.6788 |
| T3 | 27 | 1188 | 否 | **+0.018735** | 0 | 0 | 1.8273 |
| T4 | 25 | 1100 | 否 | **+0.017822** | 0 | 0 | 1.8273 |

- 最坏点（T1/T4）：`[55.278, 91.224, 16.599] mm`，子步 827，xtip=12.52 mm，半径 0.1015 mm，活动点 127。
- 最坏点（T2）：`[54.505, 90.043, 10.395] mm`，子步 622，xtips=[8.464, 4.224]。
- 最坏点（T3）：`[55.421, 92.064, 16.55] mm`，子步 1132，xtip=13.696 mm。
- 全部 4312 个子步的 `n_outside_wall=0`（没有任何活动球的实体间隙为负）。
- 半径/材料坐标一致性：4 个实验 `max_abs_radius_diff = 0.0`、`n_radius_mismatch=0`。
- 实际活动半径集合：单器械 `{0.1015}`；双器械 `{0.1015, 0.25}`（导丝裸露段 0.1015，导管覆盖段 0.25）。
- 接触通道（每环境步末）：`tri_sphere` 最大 38（T3）、`line_sphere` 最大 3（T2）、`tri_line=0`、`line_line=0`；接触在弯道内壁持续存在，间隙稳定在 +0.02 mm 接触裕量附近。
- 非活动重合球：3000 个球全部位于基端同一位置（`inactive_n_unique=1`），与壁面最小间隙 1.68–1.83 mm > 0.25 mm 半径 + 0.02 mm 裕量，**几何上不可能参与壁面接触**；`inactive_violation=false`（全部子步）。
- 无 NaN/Inf；无锁存；无 `mapping` 缺失。
- 未使用任何虚拟尖端引导（接口已删除）。

**间隙覆盖说明**：球心间距 0.1000 mm < 半径 0.1015/0.25 mm，相邻球重叠；两球之间的外包络最小半径分别为 0.0883 mm（导丝）与 0.2449 mm（导管），比名义半径更小，因此“球心处 半径”判据对球间区域是保守的（真实实体更细、间隙更大），无需额外弦扫描。这一点与 v3 D2 的弦穿透问题不同：D2 的球间距为 2 mm，弦才是控制因素。

### 5.2 可控性（按阶段）

`results/phase_response.csv` 给出全部阶段；下表为关键响应（弧长沿 branch_1 中心线）：

| 实验/阶段 | Δxtip (mm) | 尖端位移 (mm) | 沿中心线切向 (mm) | 弧长推进 (mm) |
|---|---|---|---|---|
| T1 推进（细） | +5.28 | 4.03 | +3.77 | +3.70 |
| T1 推进 | +7.92 | 7.10 | +7.01 | +6.00 |
| T1 保持 2 步 | 0 | 2.12 | +2.09 | +1.80 |
| T1 回撤 | −1.32 | 0.32 | −0.31 | −0.30 |
| T1 再推进 | +1.32 | 0.25 | +0.25 | +0.20 |
| T1 滚转 2 步 | 0 | 0.70 | +0.70 | +0.80 |
| T1 滚转后推进 | +1.58 | 1.68 | +1.67 | +1.00 |
| T2 导管进入 | 导管 +4.22 | 2.54 | +2.31 | +2.30 |
| T2 导丝伸出 | 导丝 +8.45 | 4.06 | +4.00 | +3.70 |
| T2 导丝回撤 | −1.06 | 0.16 | −0.15 | −0.20 |
| T2 导管再进 | 导管 +0.79 | 0.31 | −0.29 | −0.30 |
| T2 双回撤 | −1.32 | 0.62 | −0.61 | −0.60 |

- 推进/回撤方向与动作符号一致；回撤幅度小于基端回撤量（弯道内摩擦与弯曲储能），但可辨识。
- **保持阶段的弹性前窜**：T1 保持 2 步内尖端前移 2.12 mm（xtip 不变），T2 为 1.07 mm。这是 300 mm 柔性梁在弯道内被快速推送后的储能释放，单调衰减、无振荡；它意味着“停止基端进给”不等于“尖端立即静止”，后续闭环控制需要把这一滞后纳入模型。
- 双器械相对插入：导管进入 4.22 → 导丝伸出 4.32（相对导管尖端）→ 导丝回撤 −1.06 → 导管再进 0.79 → 双回撤 −1.32；过程稳定，无锁死、无安全停止。

### 5.3 基端旋转（T3）

| 阶段 | Δxtip | 尖端位移 | 位移向量 (mm) |
|---|---|---|---|
| rotate_a（3 步，+1.256 rad） | 0 | 1.108 | [0.499, 0.500, 0.854] |
| advance_a（3 步，+1.6 mm） | +1.58 | 0.918 | [-0.091, 0.525, 0.747] |
| rotate_b（3 步，+1.256 rad） | 0 | 0.914 | [0.126, 0.905, 0.028] |
| advance_b（3 步，+1.6 mm） | +1.58 | 1.245 | [0.814, 0.631, 0.700] |

两次相同推进的位移方向夹角 **46.96°**（`results/summary_metrics.json::rotation_effect`）。
结论：在真实脑血管入口，基端滚转能显著改变预弯 J-tip 的实际导向，满足“旋转 → 方向调整”的可控性要求。注意该角度是“方向变化”的度量，不是分叉选择成功率。

### 5.4 冷启动重复（T4 vs T1）

| 指标 | 结果 |
|---|---|
| 对比帧数 | 26（初始 + 25 步） |
| 尖端位置最大差 | **0.0 mm** |
| 尖端位置 RMS 差 | **0.0 mm** |
| xtip 最大差 | **0.0 mm** |
| 全过程最小间隙 | 两者均为 +0.01782182695184298 mm |
| 安全停止 | 两者均无 |

同配置、同 seed、独立进程冷启动的可重复性为**逐位一致**（在本机、单线程数值库、固定 SOFA 版本条件下）。

---

## 6. 验收判定

| 验收项 | 判据 | 结果 |
|---|---|---|
| 受检子步实体间隙 | ≥ −0.02 mm | **PASS**（最小 +0.01782 mm） |
| 异常穿壁 | 无 | **PASS**（`n_outside_wall=0` 全部子步） |
| NaN/Inf、严重求解异常 | 无 | **PASS** |
| 半径与材料坐标一致 | 逐点 | **PASS**（max diff 0） |
| 无异常安全停止 | 无 | **PASS** |
| 不使用虚拟尖端引导 | 禁止 | **PASS**（接口已删除） |
| 推进/回撤方向响应 | 可辨识、符号正确 | **PASS** |
| 基端旋转改变尖端方向 | 可辨识 | **PASS**（46.96°） |
| 双器械相对插入稳定 | 无锁死/异常 | **PASS**（共享同轴梁范围内） |
| 冷启动可复现 | 基本响应一致 | **PASS**（0.0 mm） |

**保留的历史记录**：`diagnostics/device_collision_resolution_v3/final_report.md` 中 D2 极端粗网格（16 边、ds=2.0 mm 弯道折痕）连续碰撞 FAIL（−0.0214 mm）仍然有效。本轮真实脑血管网格的通过**不构成**“Sphere/Line 碰撞模型通用完备”的结论；不同网格离散、尖角、狭窄段仍可能复现同类残差，后续必须逐场景做同样的实体间隙验收。

---

## 7. 计算性能（单独报告，不作为物理正确性判据）

| 项 | 值 |
|---|---|
| 每环境步 | 34.83 – 35.44 s（44 子步，dt=0.003 s） |
| 每子步 | ~0.79 s |
| 子步内分解 | SOFA animate ≈ 0.75 s；Python 分布重建 ≈ 12 ms；网格安全检查 ≈ 4–7 ms |
| 主耗时来源 | BeamAdapter `MultiAdaptiveBeamMapping` 的逐点 `getBeamAtCurvAbs`：3002 碰撞点 × 180 梁，约 O(N_points × N_beams)；与器械数量、接触数量基本无关（关闭碰撞子节点仍为 0.75 s/子步） |
| 场景构建 | 7.5 s（含 OBJ 读取、vtk 定位器构建、SOFA init 与 reset 预热） |
| 总仿真墙钟 | T1 871 s + T2 744 s + T3 946 s + T4 871 s = **3432 s ≈ 57.2 min**；含两次中止的 T2 约 +7 min，总计 **< 65 min**，在 90 min 预算内 |

说明：10 edges/mm 的碰撞采样把碰撞点数从 v3 的 601 提高到 3002，单子步成本约升至 0.75–0.79 s。**本轮没有做密度扫描**；该成本是候选配置的实测值。若后续需要长程训练，必须先解决映射 O(N×B) 成本（例如按梁局部化碰撞点搜索），而不是降低物理正确性标准。

---

## 8. 局限与仍然存在的风险

1. **场景范围**：只验证了 branch_1 入口 0–15 mm（xtip 最大 14.9 mm），未到达 branch_1 中段最大曲率处（0.788/mm @54.5 mm），更未到分叉（155→156/154 等）。
2. **路径资格**：16/26 条 CA-DFR 路径的完整最大曲率 >1.5/mm。它们不能作为“已满足完整曲率约束”的全程执行路径；需要按入口段复用或重新优化。
3. **双器械模型**：共享同轴梁 + 逐点外包络半径，不是独立双器械接触。导管对导丝的约束只通过共享梁的弯曲刚度与外包络体现；不能据此研究“导管内导丝独立推进/摩擦”。
4. **等效参数未标定**：0.203/0.50 mm、423600/79400 kPa、J-tip 2/72° 是简化研究参数；未与真实器械力学测量对齐。
5. **保持期弹性前窜**：1.8 mm 量级，说明基端动作与尖端响应之间有不可忽略的滞后；闭环/规划执行必须考虑。
6. **安全判据的边界**：安全检查只覆盖 `activated` 碰撞点（即插入段）；基端外部（未插入的 285 mm）在模型中不与血管碰撞，这是共享梁模型的固有限制，不能用于评估近端支撑/屈曲。
7. **未活动球的通用禁用**：安装版 `SphereCollisionModel` 没有逐球激活；本轮通过“基端几何隔离 + 审计”证明其不接触，但没有实现通用逐球禁用。换插入点（例如贴壁入口）时必须重新审计。

---

## 9. 生产集成状态

- **未切换生产**。`repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py` **本轮未改动**（当前 SHA256 `bab7a01f…`，与上一轮收口时一致），仍是 Point/Line + 0.15 mm。
- 生产默认配置解析验证：`mirage_marathon_v1`（0.203/0.305 与 0.50/0.90 变径）+ `production_point_line_v1`（point_line，0.15 mm）保持不变。
- 本轮对共享代码的唯一改动：`device_profile.py` 允许 `simplified_sphere_line_v1` 作为**非生产候选**（仍强制配对 `candidate_sphere_line`、状态 `candidate_not_in_production`），不改变生产分支行为。
- 候选实现只存在于 `diagnostics/brain_navigation_physical_baseline/candidate_env/`，通过显式路径导入；生产入口不会自动加载它，**不存在旧模型→新模型的自动回退/切换**。
- 未删除旧 Point/Line 配置、未删除变径参数实现、未改动训练/评估入口。

**是否具备替换条件**：本轮入口短场景验收全部通过，技术上可以进入替换评估。但在执行 §9 的删除动作前，建议至少补充两项验证：
1. branch_1 中段（xtip 30–60 mm，最大曲率 0.79/mm）与 155→156 分叉的有限推进；
2. 双器械在分叉口的相对插入（当前共享梁模型的适用边界）。

---

## 10. 复现命令

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
cd diagnostics/brain_navigation_physical_baseline/candidate_env

# T1 单导丝 / T2 双器械 / T3 基端旋转 / T4 冷启动重复
python run_baseline_case.py --case T1 --outdir ../results --seed 0
python run_baseline_case.py --case T2 --outdir ../results --seed 0
python run_baseline_case.py --case T3 --outdir ../results --seed 0
python run_baseline_case.py --case T4 --outdir ../results --seed 0

# 路径复核（原 CA-DFR 曲率工具）
cd .. && python scripts/validate_reference_paths.py

# 汇总与图
python scripts/analyze_baseline_results.py

# 安全/配置单元测试
python tests/test_safety_hardening.py
```

运行条件：`OMP_NUM_THREADS=1`、`OPENBLAS_NUM_THREADS=1`、`MKL_NUM_THREADS=1`、`NUMEXPR_NUM_THREADS=1`、`DISPLAY=:99`；SOFA 插件路径自动包含 `candidate_env`（`libDiagBeamMapping.so`）。

---

## 11. 交付文件

| 路径 | 内容 |
|---|---|
| `final_report.md` | 本报告 |
| `candidate_env/` | v3.2 适配器、`collision_radius.py`、`vessel_safety.py`、`scene.py`、`run_baseline_case.py`、C++ 插件源码与 `.so` |
| `src_snapshot/` | 实际使用的 `brain_assets.py`、`device_profile.py`、`device_profile.json`、`cerebrovascular.py`、`pathfinder.py`、场景/安全/适配器源码 |
| `config_snapshot/device_profile.json` | 运行时配置副本 |
| `results/T1..T4.{json,npz}` | 完整动作序列、dof/尖端轨迹、材料坐标、半径、碰撞点、接触、安全 trace |
| `results/action_sequence.csv` | 逐环境步的指令速度、执行前后 xtip/rotation、最小间隙、活动点数 |
| `results/T*_safety_trace.csv` | 逐子步实体间隙 |
| `results/phase_response.csv` | 逐阶段可控性指标 |
| `results/reference_path_revalidation.{csv,json}` | 26 条路径复核 |
| `results/summary_metrics.{json,csv}` | 汇总指标、旋转效果、重复性 |
| `results/aborted_T2_check_false_positive/` | 首次 T2 检查误报的失败快照（留档） |
| `logs/` | T1–T4 运行日志、中止日志、路径复核日志 |
| `tests/test_safety_hardening.py` | 31 项离线测试 |
| `run_manifest.json` | 命令、配置与结果文件哈希 |

---

## 12. 最终回答（简版）

1. **简化单器械稳定可控**：是（入口 15 mm 内，最小间隙 +0.0178 mm，推进/回撤方向正确）。
2. **简化双器械稳定可控**：是（共享同轴梁；导管进入 + 导丝伸出 4.32 mm + 相对回撤/再进 + 双回撤，最小间隙 +0.0180 mm）。
3. **基端旋转有效**：是（两次 72° 滚转后，相同推进方向变化 46.96°）。
4. **实体安全**：满足本轮 −0.02 mm 判据（4312 子步全部 ≥ +0.01782 mm，无非活动球接触，无 NaN/锁存）。
5. **恢复规划/分叉研究条件**：部分具备；16/26 条 CA-DFR 路径未通过完整最大曲率，且尚未到分叉，需要下一轮有限验证。
6. **淘汰旧生产模型**：尚未执行；技术上已具备条件，但验收范围不足以支撑删除历史回归实现，建议先补中段/分叉验证。
