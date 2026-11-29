# 三角网格物理环境收口 + 一次完整双器械导航回归（结果记录）

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 运行目录：`diagnostics/engineering_audit_v1/collision_backend_comparison/runs/full_nav_branch131_run1/`
- 日期：2026-11-28
- 纪律：单 worker、单线程；未改物理/器械/路径/控制器参数；未启动 SAC；仅一条正式轨迹

---

## 1. 三项前置验收

### 1.1 面 / 棱 / 顶点接触（`chk1_edge_line_point.json`）

**上一轮棱用例无接触的原因已确认：T0 脚本只加了 `TriangleCollisionModel`，从未启用 `LineCollisionModel`。**
本轮按正式配置（Triangle + Line + Point）重测，用罚函数 + 恒定侧向载荷（自由位移 0.2 mm）：

| 用例 | 通道 | 最终实体间隙 | 位移 | 结论 |
|---|---|---|---|---|
| 面内 | T+L+P | **+0.01973 mm** | 0.030 | 被约束在接触皮上 |
| **共享棱中点** | T+L+P | **+0.01973 mm** | 0.030 | **被约束在接触皮上（与面内完全一致）** |
| 顶点 | T+L+P | **+0.01973 mm** | 0.030 | 被约束在接触皮上 |
| 共享棱中点 | 仅 Triangle | −0.13173 mm | 0.182 | 直接穿过（复现旧现象） |

→ 三类特征在完整配置下都产生真实机械约束，`Line` 通道对棱有效。`ContactListener` 在棱/顶点用例回报 0（监听器漏报），以机械位移为准。
→ 未修改任何网格或滤波参数。

### 1.2 真实运行入口（`chk2_entry_chain.json`，`ok: true`）

| 项 | 实际值 |
|---|---|
| 碰撞 OBJ | `repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj` |
| SHA256 | `14de5d49e13df1539feba9e489fa58426e689d4c5335e73d01f34db98eb985b7` |
| 面/顶点 | 181,848 / 90,926 |
| 血管通道 | Triangle(`vessel_triangles`) + Line(`vessel_lines`) + Point(`vessel_points`)，均 `moving=0, simulated=0, bothSide=0` |
| 器械通道 | Line(`instrument_lines`) + Sphere(`instrument_spheres`) |
| 末端覆盖 | `DiagMultiAdaptiveBeamMapping`，`enableRadiusUpdate=true`、**`enableBoundaryPoint=true`** |
| 碰撞点 | 3002 点；半径 min 0.1015 / max 0.25（导丝/导管两种半径均在） |
| 器械 | 导丝 Ø0.203 / E 423.6 MPa；导管 Ø0.50 / E 79.4 MPa；J-tip R2.0 / 72°；10 edges/mm |
| profile | `simplified_research_v1` + `simplified_sphere_line_v1`；**未加载 `production_point_line_v1`** |
| 数值 | dt 0.003 s，friction 0.1，LCP tol 1e-4 / maxIt 3000 / build_lcp=false |
| 安全 | tol −0.02 mm + 连续胶囊检查 |
| 资产 | `brain_assets.scene_paths(verify=True)` 每次构建均校验 SHA256，无回退 |

### 1.3 双器械烟测（`runs/chk3_smoke/`，13 环境步 / 528 子步）

- 0 次 LCP 不收敛、0 NaN、0 SimError；
- 回放 9 步与历史轨迹偏差 **0.000000 mm**；
- 双器械尖端、动态半径（`max|dR|=0`）、末端边界点均正常；
- 最小实体间隙 **+0.01451 mm**，最小连续胶囊间隙 +0.00496 mm；
- 单步墙钟 44.6 s。

→ 三项前置验收全部通过，未等待额外确认，直接进入正式导航。

---

## 2. 正式导航（branch_131 / CA-DFR，seed 0，冷启动）

- 复用 Round 5 Fix 场景与动作序列：回放 Round 4 动作 0–65，之后由 `DualRuleController` 接管；
- 回放段与历史轨迹偏差 0 mm（前 9 步实测），`match_round4=True`；
- 107 环境步 / **4664 子步**；`stop_reason=null`（由 `--max-entry-steps 40` 结束，非安全停止）；
- 墙钟 **6680.6 s = 111.3 min**（预算 120 min 内）；replay 3723 s；单步均值 63.0 s、p95 74.9 s。

### 2.1 轨迹与检查点（`checkpoints.json` / `traj_table.csv`）

| 检查点 | 步 | 路径弧长 |
|---|---|---|
| arc_25mm | 21 | 25.81 mm |
| arc_40mm | 33 | 41.34 mm |
| arc_55mm | 41 | 55.96 mm |
| arc_62mm | 60 | 62.06 mm |
| arc_64mm | 64 | 64.07 mm |
| **round4_latch_recheck** | 67 | **64.53 mm（未锁存，通过）** |
| junction_approach | 76 | 65.97 mm |
| **最终** | 106 | **73.97 mm** |

- **通过安全检查的最大路径进度：73.97 mm**
- **包含失败子步的最大路径进度：73.97 mm（无失败子步）**
- 参考路径全长 99.70 mm，分叉位于 66.69 mm → 已越过分叉 7.28 mm。

### 2.2 安全与求解

| 指标 | 值 |
|---|---|
| `n_below_tol > 0` 的子步数 | **0 / 4664** |
| 最小球–壁实体间隙（全程） | **+0.001537 mm（始终为正，无实体重叠）** |
| 连续胶囊保守下界最小值 | −0.8522 mm（高曲率处保守界过松，沿用历史已知现象） |
| 胶囊 < −0.02 的子步 | 101 |
| 局部精化 | **101 / 101 全部通过**，精化后边界 −0.0112 … +0.3375 mm（均在容差内） |
| LCP 不收敛告警 | **0** |
| NaN / SimError | **0** |
| 激活碰撞点峰值 | 847 |

### 2.3 双器械真实尖端响应（末步）

| 器械 | 材料插入 xtip | 路径弧长 | 尖端坐标 (mm) | 尖端切向 |
|---|---|---|---|---|
| 导丝 | 84.58 mm | 73.97 mm | [75.3385, 109.5467, 40.8858] | [−0.1421, 0.8349, 0.5318] |
| 导管 | 65.08 mm（保持） | 56.25 mm | [77.9769, 115.5422, 26.9082] | — |

导丝横向偏差 0.817 mm；导管弧长峰值 56.90 mm；导管末端未再出现原 64.432–64.807 mm 锁存。

### 2.4 目标分支 155 进入

| 判据 | 要求 | 实测 |
|---|---|---|
| 真实几何归属 | 最近分支为目标 | **target**（margin 4.90 mm，目标比另一支近 4.90 mm） |
| 方向一致性 | travel_dot ≥ 0.5 | **0.988** |
| 持续推进 | ≥ 2.0 mm | **5.4699 mm**（= branch_155 附着段全长 5.4699 mm） |
| 横向 | ≤ 0.65 mm（runner 严格口径） | **0.692 ~ 2.378 mm → 未满足** |
| 保持 | 连续 3 步满足 | 未成立 |

→ **按任务书的三条判据（归属 / 方向 / ≥2 mm）已进入；按 runner 的严格 `entry_success` 口径为 false**，唯一未满足项是横向误差最小 0.692 mm（差 0.042 mm）且随后 5.47 mm 处饱和、横向转为增大。未降低任何判据。

### 2.5 失败机制

- **无底层失败**：无穿透、无发散、无映射失效、无求解异常，未触发安全停止。
- 唯一未达成项是**控制层横向误差**：导丝沿分支 155 的一侧进入（横向 0.69–0.72 mm），推进 5.47 mm 抵达附着段末端后 `d_target_arc → 0`（饱和），横向继续增大到 2.38 mm。属"控制/构型/路径执行"问题，不构成底层环境缺陷。

---

## 3. 与历史关键现象的对照

| 历史现象 | 本轮结果 |
|---|---|
| Round 5：67.188 mm 处导丝尖端球实体间隙 −0.0283 mm（顶点接触盲区） | **未复现**；全程最小间隙 +0.00154 mm，越过后同位置继续推进到 73.97 mm |
| 导管末端 64.432–64.807 mm 锁存 | **未出现**；64.53 mm 处 recheck 通过 |
| 61–64 mm 历史受阻区 | **通过**（62.06 / 64.07 mm 检查点均到达） |
| 首个分叉到达 | **到达**（66.69 mm 分叉，65.97 mm 记录 junction_approach） |
| 连续保守界在强弯处过松 | 仍存在（−0.852），但 101/101 局部精化通过，与 Round 5 Fix 结论一致 |

---

## 4. 是否具备冻结研究基线的条件

**具备。** 依据：
1. 三类接触（面/棱/顶点）在完整通道配置下均产生真实机械约束；
2. 4664 子步零实体重叠、零超容差、零不收敛、零 NaN；
3. 三角网格 + `PointCollisionModel` 修复在真实长程运行中把历史顶点接触异常区（67.19 mm）安全通过；
4. 入口链路唯一、SHA256 校验、无隐式回退、未启用已封锁的旧模型；
5. 未达成目标分支严格进入判据的成因定位在控制层横向误差（0.042 mm 差），不是物理环境缺陷。

**建议**：冻结当前物理基线（含 Point 通道），停止底层修改，进入"推进反馈双器械协同 + 目标分支引导"算法研究。若后续要提升分叉进入质量，应作为控制器/横向误差抑制课题，不再改动物理参数或碰撞架构。

---

## 5. 产物与校验

```
runs/full_nav_branch131_run1/
├── preflight.json, run_round5.json (逐环境步记录 + 4664 子步 safety_trace)
├── run_round5.npz, safety_trace.csv, entry_records.csv, dual_actions.csv
├── checkpoints.json, timing.json
├── post_analysis.json, traj_table.csv          （本轮后处理）
runs/chk3_smoke/                                 （烟测 13 步）
results/chk1_edge_line_point.json                （面/棱/顶点接触）
results/chk2_entry_chain.json                    （入口链路）
scripts/{chk1_edge_line_point,chk2_entry_chain,post_analyze_run}.py
results/SHA256SUMS.txt
```

无 failure_frames.npz：本轮未触发任何安全停止，故无失败帧。
