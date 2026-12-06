# 器械模型一致性审计

审计对象：`/data1/wangtao/lerobot_training/endovascular`
起始 HEAD：`b9bc1e303c2bce2a262d0a9af0e81c3f4c86a946`（与远端 main 一致）
证据来源：源码、`config/device_profile.json`、成功 run 的 `run_nav.json`
`summary.meta.devices`、`preflight.json`、`versions.json`、`actions.csv`，
以及离线构造出的真实 `WireRestShape` 参数（`device_profile_history.csv`、
`canonical_device_snapshot.json`）。

结论等级：PASS / FAIL / UNVERIFIED / NOT_RUN。

---

## 1. 当前真实生效的器械参数（B 型研究基线）

由 `research_config.resolve_research_config()` +
`describe_research_devices()` 构造（不启动 SOFA），并与三条成功 run 的
`summary.meta.devices` 逐字段比较（`test_device_interface.py` T01，PASS）。

| 字段 | 导丝 micro_guidewire | 导管 micro_catheter |
|---|---|---|
| 型号 | Medtronic Mirage 0.008″（103-0608）简化等效 | Medtronic Marathon 1.5F（105-5056）简化等效 |
| 模拟长度 | 300 mm | 300 mm |
| 外径（远端/近端） | 0.203 / 0.203 mm | 0.500 / 0.500 mm |
| 内径（远端/近端） | 0 / 0 mm | 0 / 0 mm |
| 实际碰撞半径 | 0.1015 mm | 0.250 mm |
| 弯头半径（J-tip） | 1.0 mm | 2.0 mm |
| 弯头角度 | 72°（1.256637 rad） | 72°（1.256637 rad） |
| 实际 tip 长度（R·θ） | 1.256637 mm | 2.513274 mm |
| 直段长度（key point） | 298.743363 mm | 297.486726 mm |
| 杨氏模量（tip/straight） | 423600 / 423600 kPa | 79400 / 79400 kPa |
| 密度（tip/straight） | 6.45e-6 / 6.45e-6 kg·mm⁻³ | 2.0e-6 / 2.0e-6 kg·mm⁻³ |
| 泊松比 | 0.49 | 0.49 |
| 碰撞离散 | 10 /mm（绝对 13 tip + 2988 straight） | 10 /mm（26 + 2975） |
| 梁离散 | 1.4 /mm tip、0.6 /mm straight（绝对 2 + 180） | 1.4 /mm tip、0.6 /mm straight（4 + 179） |
| 速度上限 | 40 mm/s、3.14 rad/s | 40 mm/s、3.14 rad/s |

成功基线 `branch_131/run_goal`、`branch_75/C_branch_75`、
`branch_137/D2_goal` 的 `summary.meta.devices` **完全相同**（T01 PASS），
且 `preflight.effective_tip_geometry` 均为：

```text
straight_length_mm = 298.7433629385641
key_points_mm = [0, 298.7433629385641, 300]
num_edges_collis = [2988, 13]
tip_length_from_wire_rest_shape = 1.2566370614359244
tip_radius_mm = 1.0, tip_angle_deg = 72, rest_curvature = 1.0 /mm
```

三条成功基线的初始状态也完全相同：
`initial_xtips_mm=[0.1, 0.0]`、
`initial_rotations_rad=[4.002148315014479, 1.6951199159934145]`（seed=0）。

---

## 2. 历史器械配置矩阵

完整逐字段表见 `device_profile_history.csv`。摘要：

| 构型 | 导丝 OD 远/近 | 导管 OD 远/近 | 导管 ID 远/近 | 导丝 E tip/straight | 碰撞密度 | J-tip | 用途 |
|---|---|---|---|---|---|---|---|
| stEVE 初始 JShaped 默认 | 0.70 / 0.89 | — | 0 / 0 | 17 / 80 MPa | 2 / 0.1 /mm | R12.1 / 72° | 主动脉通用，未用于脑血管正式结果 |
| 脑血管分段直径模型 | 0.203 / 0.305 | 0.50 / 0.90 | 0.33 / 0.381 | 423.6 / 83.7 MPa | 2 / 2 /mm | R2.0 / 72° | 早期脑血管诊断（brain_geometry_baseline 快照） |
| 固定直径简化 A | 0.203 / 0.203 | 0.50 / 0.50 | 0 / 0 | 423.6 / 423.6 MPa | 10 / 10 /mm | R2.0 / 72° | 2026-11-24 研究基线 |
| 固定直径 + B 型 | 0.203 / 0.203 | 0.50 / 0.50 | 0 / 0 | 423.6 / 423.6 MPa | 10 / 10 /mm | **R1.0 / 72°** | 当前正式研究基线；branch_131/75/137 成功 |
| Mirage/Marathon 生产几何 | 0.203 / 0.305 | 0.50 / 0.90 | 0.33 / 0.381 | 423.6 / 83.7 MPa | 2 / 2 /mm | R2.0 / 72° | 历史训练 profile（Point/Line，已封锁） |

### 历史实验实际使用的构型

对全部 `run_nav.json` 的 `summary.tip` 统计：

| tip | device_profile | 运行数 | 说明 |
|---|---|---|---|
| B | simplified_research_v1 | 96 | 长程/TAL/恢复实验的绝对主体 |
| C（20 mm/2°） | simplified_research_v1 | 3 | `p3_straight_tip` 单因素对照 |
| A（2.0 mm/72°） | simplified_research_v1 | 1 | `long_range_dual_nav_v2/probe_A` 探针 |
| None（未记录） | simplified_research_v1 | 2 | `long_range_dual_nav_v1` 早期运行 |

因此：**历史脑血管实验并非一直使用同一构型**；但所有三条真实长程成功
（branch_131 / branch_75 / branch_137）以及 A2/A3/A4/B2 TAL 实验均使用
B 型（R1.0/72°）+ 固定直径 + Sphere/Line。

---

## 3. 参数依据分类

| 参数 | 数值 | 依据类型 | 证据 |
|---|---|---|---|
| 导丝远端外径 | 0.203 mm | 厂商标称 | Mirage 0.008″ 产品页；`device_profile.json` |
| 导丝近端外径 | 0.305 mm | 厂商标称 | Mirage 0.012″；仅在分段模型中使用 |
| 导管远端/近端外径 | 0.50 / 0.90 mm | 厂商标称 | Marathon 1.5F / 2.7F |
| 导管内腔 | 0.33 / 0.381 mm | 厂商标称 | Marathon 0.013″/0.015″；**未进入力学模型** |
| 导丝 E（远端） | 423.6 MPa | 等效换算 | 43 MPa × (0.36/0.2032)⁴，Robertshaw 2025 Synchro 14 |
| 导丝 E（近端） | 83.7 MPa | 等效换算 | 43 MPa × (0.36/0.3048)⁴；仅分段模型 |
| 导管 E | 79.4 MPa | 等效换算 | 47 MPa × (0.57/0.50)⁴，Robertshaw 2025 Echelon 10；近端同值 |
| 密度 | 6.45e-6 / 2.0e-6 kg·mm⁻³ | 材料假设 | NiTi 6450 kg/m³；聚合物复合 2000 kg/m³ |
| 泊松比 | 0.49 | 材料假设 | 不可压缩近似 |
| J-tip R1.0/72° | — | 工程假设 | 非厂商实测；历史选型依据见 run_goal `tip_variant_cfg` |
| 碰撞密度 10 /mm | — | 数值要求 | Sphere 包络连续性：10 × 0.203 > 1；2 /mm 会留 0.3 mm 空洞 |
| 梁密度 1.4 / 0.6 /mm | — | 数值离散 | stEVE 继承值，历史稳定 |
| 速度上限 40 mm/s / 3.14 rad/s | — | 仿真约束 | stEVE 脑血管配置 |

单位换算：stEVE/BeamAdapter 使用 mm-kg-s，`young_modulus` 数值 = MPa × 1000
（即 kPa）。`device_profile.json` 字段名 `_kpa` 与此一致。

---

## 4. 简化假设（已确认，不是缺陷修复项）

1. **固定直径**：正式基线把导丝 0.305 mm 近端、导管 0.90 mm 近端统一
   压成远端直径（0.203 / 0.50）。这丢弃了近端锥度/变径。
2. **统一刚度**：正式基线 `E_tip = E_straight`（423600/423600、
   79400/79400），**没有保留分段刚度**。分段模型的 83.7 MPa 近端值
   在正式基线中不再生效。`key_points` 仍分为 tip/straight 两段，但材料
   参数相同，属于"分段离散、均匀刚度"。
3. **实心梁近似**：`inner_radius/_extremity` 被写入 `SOFADevice`，但
   `SofaBeamAdapter._add_devices_combined` 构造 `WireRestShape` 时**没有
   传 inner radius**（`sofabeamadapter_v33.py:951-972`）。导管内径
   0.33/0.381 在正式基线中为 0，即使分段模型也不会进入力学计算。
4. **双器械共享单梁**：`_add_devices_combined` 所有器械共用一个
   `InstrumentCombined` 与一条 `m_ircontroller` DOF 链
   （`sofabeamadapter_v33.py:919-1045`）。没有导丝在导管内腔的显式接触/
   约束模型；导丝-导管耦合是共享梁近似。
5. **J-tip 近似**：Marathon 是 flow-directed 微导管，实际为直头软管；
   正式基线用小 J（R2.0/72°）作为支撑导管工程近似。
6. **配置字段未消费**：`straight_tip_length` 只用于 `Straight` 模式；
   `JShaped` 的实际 tip 长度由 `tip_radius × tip_angle` 决定。导管配置
   记录 15.0 mm，但实际 rest shape tip 长度是 2.5133 mm
   （`test_device_interface.py` T01b，PASS；已在 manifest 中同时记录
   `tip_length_config_mm` 与 `tip_length_from_rest_shape_mm`）。

---

## 5. 统一性与一致性结论

| 检查项 | 结果 | 证据 |
|---|---|---|
| 三条成功基线器械参数一致 | PASS | T01；三份 `run_nav` meta 完全相同 |
| 当前正式入口解析出同一构型 | PASS | `research_config` + `describe_research_devices` |
| J-tip 在所有正式入口生效 | PASS | runner_mp 默认 B、runner_v3 继承、runner_v5 本轮修正默认 B、research_entry variant B |
| 安全层半径与 SOFA 几何一致 | PASS | 安全层用 `device.sofa_device.radius/_extremity`；T05 |
| 固定直径后仍保留分段刚度 | NO（已确认简化） | E_tip == E_straight |
| 导管内径进入力学模型 | NO（已确认简化） | Adapter 不传 inner radius |
| 双器械显式管内接触 | NO（共享梁近似） | 单一 InstrumentCombined |
| 历史实验全部同一构型 | NO | 96 B / 3 C / 1 A / 2 未记录 |
| 当前正式入口全部统一 | PASS（代码级） | runner_v5 默认已修；历史 probe 保留 |
| 显式配置与历史 monkey patch 物理等价 | PASS（10 步前缀） | `PHYSICAL_PREFIX_RESULT.json`：所有逐项差 0.0 |

### 真实前缀回归（branch_137 D2_goal 前 10 步）

- 方式：读取历史 `actions.csv` 的 10 个动作，用当前显式研究配置
  （B 型 + VesselSafetyV4 + Sphere/Line 0.02）冷启动重放；
- 初始状态：`xtips=[0.1, 0.0]`、
  `rotations=[4.002148315014479, 1.6951199159934145]` 与历史完全一致；
- 逐步结果：`xtips`、导丝/导管尖端位置、切向、参考路径弧长、横向偏差、
  最小实体间隙的**最大差均为 0.0**（容差 1e-6 / 1e-3 mm）；
- 10/10 步 `match=True`，无安全锁存，总耗时 445.3 s（build 8.18 s）。

这证明：当前显式配置执行链与历史 runner（apply_tip + scene 级
VesselSafetyV2→V4 替换）在**前 10 步物理行为逐位一致**。更长前缀、控制器
闭环行为仍需下一阶段验证。

## 6. 最终结论

- 当前正式研究基线是**唯一、可解析、可复现**的：Mirage 0.203 mm 实心
  等效梁 + Marathon 0.50 mm 实心等效梁、固定直径、均匀刚度、B 型导丝
  R1.0/72°、Sphere+Line 10/mm。
- 该基线**不是**高保真器械模型：无锥度、无分段刚度、无内腔、无管内接触。
  这些是已声明的简化假设，本轮不放宽也不修改。
- 历史成功结果必须绑定"B 型 + simplified_research_v1 +
  simplified_sphere_line_v1"这一指纹；不能外推到 A/C 型或分段模型。
- 是否可正式冻结：见 `FINAL_ACCEPTANCE.md`（依赖真实前缀回归结果）。
