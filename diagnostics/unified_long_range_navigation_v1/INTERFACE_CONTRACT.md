# 统一导航执行接口契约（unified_long_range_navigation_v1）

## 1. 任务接口

任务 JSON（schema `multi_path_long_range_task_v1`）必须包含：

- `task_id`、`role`、`branch_set`、`route`；
- `reference_path`：`file`、`units`（只允许 `mm`/`m`）、`sha256`、`length_mm`、
  `start_mm`、`end_mm`、`goal_mm`；
- `junctions`：`name`、`arc_on_reference_mm`、`point_mm`、`incoming_branch`、
  `outgoing_branch`、`competitors`；
- `junction_checks`：`name`、`arc`、`target`、`sibling`、`competitors`；
- `arrival`：`radius_mm=2.0`、`arc_back_mm=2.0`、`lateral_max_mm=1.0`、
  `target_branch`、`topology_required`；
- `budget`：`max_nav_steps`、`max_wall_min`、`checkpoint_arcs_mm`。

加载时校验 schema、SHA256、形状、有限性、单位、长度、起终点与重复点；
任一失败直接拒绝运行。

## 2. 观测接口

controller 每步只读以下真实量（详见 `interface.observation_contract()`）：

`s_w`、`lateral_w`、`s_c`、`xtip_w`、`xtip_c`、`tip_w`、`tip_c`、`axis`、
`bend`、`attribution`、`safety_ok`、`vessel_clearance_at`、`spatial`、
`pure_roll_budget`。

禁止写入 DOF、尖端坐标、血管网格或重置构型；恢复只能通过基端动作与真实
物理推进实现。

## 3. 动作接口

```
action = [[v_w, omega_w],
          [v_c, omega_c]]
```

- 单位：mm/s、rad/s；
- 形状必须为 `(2, 2)`，全部有限；
- 限幅：推进 `|v| <= 40 mm/s`，滚转 `|omega| <= 3.14 rad/s`；
- `duration = 1/7.5 s`，物理层 `int(duration/dt)=44` 子步，实际 0.132 s；
- `validate_action()` 返回独立副本，防止物理层/控制器共享数组被原地修改；
- 非法动作在进入 `sim.step()` 前抛 `ActionValidationError`，不产生物理步。

## 4. 终止接口

`interface.classify_stop()` 固定映射：

| 分类 | 触发 |
|---|---|
| `PASS` | `goal_reached` 且到达判据成立 |
| `SAFETY_STOP` | 安全锁存 / 初始安全无效 |
| `SIMULATION_ERROR` | `simulation_error` / 求解异常 |
| `CANCELLED` | SIGINT/SIGTERM/STOP 通道 |
| `LIMIT` | 最大步数、最大墙钟、无净推进、超时 |
| `FAIL` | 其他失败（分叉进入失败等） |

安全锁存后控制器不再下发动作；runner 立即停止并保留证据。

## 5. 运行产物

每次运行目录必须包含：

- `task_used.json`、`preflight.json`、`run_meta.json`、`versions.json`；
- `run_nav.json`（逐步记录、controller 日志、安全、拓扑、到达、停止原因）；
- `actions.csv`（逐步控制动作）；
- `safety_trace.csv`（逐物理子步安全记录）；
- `health.jsonl`、`progress.json`/`progress.npz`、`checkpoints.json`。

## 6. 场景与配置

正式运行统一：

```python
cfg = resolve_research_config(seed=0, verify_assets=True)
scene = build_research_scene(cfg, seed=0)
```

不使用运行时尖端几何覆盖、不替换安全类、不读取 `task["controller"]`
的路径专用参数。所有运行共享 `UNIFIED_CONTROLLER_DEFAULTS`。
