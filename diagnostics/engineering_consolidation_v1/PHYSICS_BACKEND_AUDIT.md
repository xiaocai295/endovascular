# 物理后端审计

## 1. 两个 Adapter 的定位

| 项 | 旧 Adapter | 新研究 Adapter |
|---|---|---|
| 文件 | `repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py` | `diagnostics/brain_first_bifurcation_navigation/candidate_env/sofabeamadapter_v33.py` |
| 碰撞 | 上游 Point/Line（0.15 mm 皮肤，无器械半径） | Sphere+Line（逐点球半径 + 0.02 mm 数值裕量） |
| 半径映射 | 无 | `DiagMultiAdaptiveBeamMapping` + C++ 真实半径同步 |
| 虚拟尖端引导 | **有**：`set_tip_guide()` 直接修改前 3 个 DOF 速度（≤3 mm/s） | **无**（源码明确"不存在 set_tip_guide"） |
| 安全层 | 无 | `VesselSafetyV4`，逐子步检查、失败锁存 |
| 异常 reset | 内部 reset 可掩盖异常 | reset 失败保持 `_safety_stopped=True` 并抛出 |
| 失败状态 | 无统一语义 | `_safety_stopped` / `_safety_info` / `_safety_trace` |
| 尖端重建 | 共享 DOF 折线累计空间长度 | `InstrumentKinematics` + BeamInterpolation 真实材料坐标 |

结论：新研究执行链**不得**调用旧 Adapter；旧 Adapter 仅保留给历史训练/回归。
`T05` 用 AST 检查确认新入口没有 `VesselSafetyV2 =`、`resolve_devices =` 或
`apply_tip()` 调用；历史 runner 原样保留。

## 2. 新旧 SOFA Adapter 的关键差异（逐项核对）

| 审计项 | 旧 Adapter | v3.3 | 影响 |
|---|---|---|---|
| `step()` 子步数 | `int(duration/dt)` | 同 | 44 子步、0.132 s，未改 |
| `reset()` | 按几何是否变化重建；器械状态处理不完整 | 每次 reset 都重播种 + 重置器械 + 初始安全检查 | 修复跨 episode 状态复用 |
| `reset_devices()` | 重置器械 + Sofa reset | 额外 `_prime_mapping_and_initial_check()` | 初始半径映射与安全检查 |
| 插入量/旋转 | 直接写 controller | 同（合法基端控制） | 无 |
| 非有限 action | 未显式检查 | 锁存 `nan_inf_action` 并抛异常 | fail-safe |
| 安全锁存生命周期 | 无 | 仅成功 reset 解锁；step 锁存后直接返回 | 不允许异常后继续推进 |
| 半径映射一致性 | 无 | `_mapping_snapshots` + Python 重建对比 | 可审计 |
| 碰撞通道 | Triangle/Line/Point（上游） | Triangle+Line+Point；Sphere+Line | 器械端必须 Sphere+Line |
| 物理步长 | 0.003 | 0.003 | 不变 |

## 3. 安全层演进

```text
VesselSafetyV2（1120 行）
  ├─ 离散球心间距 ≠ 材料间距 → 增加空间间距统计
  ├─ 相邻活动点连续梁包络（Bezier 控制点偏移上界）
  ├─ 空活动点 / 零插入审计
  └─ 棱/顶点符号不可判定 → fail-safe
VesselSafetyV3（298 行）
  ├─ 闭合网格内外语义：角度加权伪法向
  ├─ |ratio|<0.5 → 稳健射线奇偶（≥4 票一致）
  └─ 不可判定 → ambiguous → 锁存
VesselSafetyV4（175 行）
  ├─ 采样预算 = min(45015, max(4000, 15·K))，K=段数
  ├─ 棱边伪法向改为 Bærentzen & Aanæs 等权和
  └─ 不改距离/半径/连续界/容差/局部精化
```

安全语义：`safety_ok=False` 在分支评价中是 `OBSERVATION_INVALID`，不是
"已退出"；在到达判据中直接拒绝（T10/T11）。这是"安全失败优先于目标成功"的
代码证据。

## 4. 冻结基线核查（`FROZEN_BASELINE_CHECK.json`，20/20 通过）

| 字段 | 值 |
|---|---|
| 碰撞网格面数 | 181848 |
| 碰撞网格 SHA256 | `14de5d49e13df1539feba9e489fa58426e689d4c5335e73d01f34db98eb985b7` |
| dt | 0.003 s |
| contactDistance | 0.02 mm |
| alarmDistance | 0.5 mm |
| friction | 0.1 |
| LCP tolerance / maxIt / build_lcp | 1e-4 / 3000 / False |
| LMD angleCone | 0.02 |
| 导丝/导管外径 | 0.203 / 0.50 mm |
| 导丝/导管碰撞半径 | 0.1015 / 0.25 mm |
| B 型导丝 | R1.0 mm / 72° |
| 实体安全容差 | −0.02 mm |
| 请求/实际动作时长 | 1/7.5 s / 0.132 s（44 子步） |

历史产物：7 个关键文件（含 6 个 `run_nav.json`）存在且 `modified_by_this_round=false`。

## 5. 本轮改了/没改什么

改了：

- `scene.build_scene` 增加 `device_variant` / `safety_cls` 参数（默认行为不变）。
- 新增 `research_config.py` / `research_entry.py`，显式解析与记录配置。
- `MechanicalThrombectomy` 增加 point_line fail-fast 守卫。
- `Env.step` 在 MP 失效时抛 `SimulationInvalidError`，不再计算观测/奖励。

没改：

- 物理积分、碰撞检测、LCP 参数、映射算法、器械几何、安全判据、阈值。
- `SofaBeamAdapter v3.3` 本体、`VesselSafetyV2/V3/V4` 本体、历史 runner。
- 任何历史资产与运行产物。

## 6. 未验证 / 风险

1. 显式配置与历史 monkey patch 的真实物理逐位等价：`UNVERIFIED`。
2. 旧 Adapter 的虚拟尖端引导仍存在于上游文件；新研究入口不调用，但没有
   在导入层禁止（无法在不破坏历史训练的前提下移除）。`PARTIALLY_VERIFIED`。
3. V4 采样预算在超长构型下的行为：仅离线推导 + 历史运行日志，`PARTIALLY_VERIFIED`。
4. 训练 env 与研究工作后端仍是两套物理：`UNVERIFIED`。
