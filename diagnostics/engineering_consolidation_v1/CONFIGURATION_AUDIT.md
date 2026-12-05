# 配置与器械来源审计

## 1. 配置单一入口

`config/device_profile.json`（`schema_version=device_profile_v1`）是器械几何、
等效力学、离散参数、碰撞配对、物理 profile 的唯一来源，由
`repositories/stEVE_bench/eve_bench/device_profile.py` 解析。

现有 profile：

| 名称 | 状态 | 碰撞/接触 | 用途 |
|---|---|---|---|
| `simplified_research_v1` | research_baseline_unvalidated | 由 physics profile 决定 | 研究器械基线（导丝尖端历史记录 R2.0） |
| `simplified_research_v1` + variant `wire_tip_b_v1` | research_baseline_unvalidated | 同上 | 本轮新增：B 型导丝 R1.0/72° 静态变体 |
| `mirage_marathon_v1` | production_geometry | 只允许 point_line | 历史训练几何 |
| `historical_point_line` | regression_only | Point+Line，0.15/0.5 | 历史回归专用 |
| `candidate_sphere_line` | candidate_not_in_production | Sphere+Line，0.02/0.5 | 半径感知候选 |
| `production_point_line_v1` | production（默认被禁止） | point_line | 旧训练 |
| `simplified_sphere_line_v1` | research_baseline_unvalidated | sphere_line | 研究物理基线 |

## 2. 历史运行时覆盖（本轮核实）

`runner_mp.py` / `runner_v5.py` 的真实生效配置由两处 monkey patch 拼出：

```python
_scene.VesselSafetyV2 = VesselSafetyV4                 # runner_mp.py:59
_scene.resolve_devices = _patched  # apply_tip("B")    # runner_mp.py:76-91
```

`apply_tip("B")` 的实际覆盖：

| 字段 | profile 记录值 | 运行时覆盖值 |
|---|---|---|
| `micro_guidewire.tip_radius` | 2.0 mm | 1.0 mm |
| `micro_guidewire.tip_angle_rad` | 1.256637… (72°) | 1.256637… (72°，不变) |
| `micro_guidewire.tip_length` | 2.513274… mm | 1.256637… mm |
| `micro_guidewire.straight_tip_length` | 2.513274… mm | 1.256637… mm |
| `micro_catheter.*` | 2.0 mm / 72° | **不变** |

这解释了"仅查看 profile 名称不能确定真实配置"。

## 3. 本轮显式化方案

新增 `simplified_research_v1.variants.wire_tip_b_v1`：

- 只覆盖 `micro_guidewire.simulation_geometry.tip_radius_mm=1.0`、
  `tip_angle_deg=72.0`；`tip_length_mm` 由代码按弧长公式重算；
- 变体不得新增 profile 中不存在的字段（`_apply_variant` 直接报错）；
- 深拷贝基础 profile，**不修改历史 profile 语义**；
- `device_profile_meta()` 记录 name/variant/status/note/profile SHA256。

`research_config.resolve_research_config()` 在建场景前输出完整 resolved config，
并计算 `config_hash`；`research_entry.py` 默认只解析、不启动物理。输出还包含：

- `sources`：本轮参与 hash 的 8 个源码/配置文件 SHA256；
- `plugins`：SOFA 根目录、版本（23.06.00）、`libBeamAdapter.so` 与
  `libDiagBeamMapping.so` 的路径/存在性/SHA256。

Plugin 信息只读文件系统，不加载 .so；因此配置解析仍然完全离线。

## 4. 历史生效配置 vs 新显式配置（等价表）

来源：`practical_long_range_navigation_v3/runs/D2_goal/task_used.json` + `run_meta.json`
+ `runner_mp.py` 默认参数，与新 `resolve_research_config()` 对比。

| 字段 | 历史生效值 | 新显式值 | 等价 |
|---|---|---|---|
| device profile | `simplified_research_v1` | `simplified_research_v1` | ✅ |
| 导丝尖端 | `apply_tip("B")` → R1.0/72° | `variant=wire_tip_b_v1` → R1.0/72° | ✅（T04b 逐字段） |
| 导管尖端 | R2.0/72° | R2.0/72° | ✅ |
| 外径 | 0.203 / 0.50 mm | 0.203 / 0.50 mm | ✅ |
| physics profile | `simplified_sphere_line_v1` | 同 | ✅ |
| 碰撞模型 | Sphere+Line | Sphere+Line | ✅ |
| contactDistance | 0.02 mm | 0.02 mm | ✅ |
| alarmDistance | 0.5 mm | 0.5 mm | ✅ |
| dt | 0.003 s | 0.003 s | ✅ |
| friction | 0.1 | 0.1 | ✅ |
| LCP tolerance | 1e-4（Adapter 硬编码） | 1e-4（同一 Adapter） | ✅ |
| LCP maxIt / build_lcp | 3000 / False | 3000 / False | ✅ |
| 安全层 | `VesselSafetyV2` 被 patch 为 `VesselSafetyV4` | 显式 `safety_cls=VesselSafetyV4` | ✅（类相同） |
| 安全容差 | `--tol 0.02`（实体 −0.02 mm） | `tol_mm=0.02` | ✅ |
| 安全采样步长 | `--safety-step-mm 0.02` | `safety_step_mm=0.02`（本轮对齐） | ✅ |
| 请求动作时长 | `1/7.5 = 0.13333… s` | 同 | ✅ |
| 子步数 | `int(0.13333/0.003)=44` | 44 | ✅ |
| 实际物理时长 | 0.132 s | 0.132 s | ✅ |
| 控制器记账步长 | `--step-dt 44*0.003=0.132` | `controller_step_dt_s=0.132` | ✅ |

**重要说明**

1. 本轮发现并修正了新配置入口的安全采样步长默认值（0.04 → 0.02），
   与历史成功 runner 的 `--safety-step-mm` 默认一致；`scene.build_scene`
   自身默认值保持 0.04，因为其他历史脚本依赖该默认。
2. `1/7.5` 与 44×0.003 的差异保持历史语义：适配器 `int(duration/dt)` 向下取整；
   控制器记账用 0.132。本轮不改取整方式、不改物理时间步长。
3. 等价性仅为**配置层**（T04/T04b），真实物理等价性 `UNVERIFIED`。

## 5. `runner_mp.py` 之外的配置来源

| 文件 | 角色 | 状态 |
|---|---|---|
| `repositories/stEVE_bench/eve_bench/cerebrovascular.py` | 训练 env 解析 profile | 只支持 point_line；本轮加 fail-fast |
| `diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py` | 研究场景构造 | 新增 `device_variant`/`safety_cls` |
| `diagnostics/multi_path_long_range_validation_v1/runner_mp.py` | 长程任务入口 | 保留 monkey patch（历史复现） |
| `diagnostics/long_range_dual_nav_v5/runner_v5.py` | branch_131 入口 | 保留 monkey patch（历史复现） |
| `diagnostics/brain_first_bifurcation_navigation/candidate_env/research_config.py` | 新研究唯一入口 | 本轮新增 |

## 6. 仍未统一的部分

- 训练链（`MechanicalThrombectomy`）没有接入 `research_config`，也不允许
  直接换成 sphere_line（守卫会拒绝）。
- `scene.build_scene` 的 `require_curve_bound`、`safety_step_mm` 等参数在
  不同历史 runner 中仍各自传值；新入口已固定为 0.02。
- `lcp tolerance` 仍硬编码在 Adapter 中，未进入 profile；已纳入冻结基线
  静态核查（`FROZEN_BASELINE_CHECK.json`）。
