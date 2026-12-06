# 接口缺陷审计

原则：每项先有失败复现，再做最小修复；不修改物理参数、不放宽判据。

| 编号 | 缺陷 | 严重度 | 状态 | 复现/验证 |
|---|---|---|---|---|
| D01 | `runner_v5 --tip` 默认 A，与 branch_131 成功基线 B 不一致 | P1 | 已修复 | T02；run_goal args tip=B |
| D02 | device profile 变体接受拼写错误的新字段 | P2 | 已修复 | T03 |
| D03 | 参考路径入口不拒绝 NaN/重复点 | P1 | 已修复 | T06/T07 |
| D04 | `SimulationMP.close()` 后 step/reset 静默空转/重开 | P1 | 已修复 | T08 |
| D05 | `research_entry` 初始化失败不写 manifest；缺控制器/动作哈希 | P1 | 已修复 | T11/T12 |
| D06 | `straight_tip_length` 配置字段对 JShaped 不生效 | P2 | 已记录，未改物理 | T01b |
| D07 | 测试总入口不聚合 FAIL/NOT_RUN 退出码 | P2 | 已修复 | T13 |
| D08 | `runner_v5` 默认 `--mode replay`（可能回放非成功前缀） | P3 | 已记录 | 代码审查 |
| D09 | 上一轮 TAL 预算/控制权/守卫/缓存/Env 修复 | — | 复核仍有效 | 全量离线套件 |

---

## D01 `runner_v5` 默认尖端与成功基线不一致

- 文件：`diagnostics/long_range_dual_nav_v5/runner_v5.py:1253`
- 修复前：`--tip default="A"`（R2.0/72°）；branch_131 成功 run
  `run_goal` 的 `summary.tip == "B"`、`tip_cfg` 为 R1.0/72°。
  不带 `--tip` 重跑会静默退回 A 型，改变预弯几何与碰撞包络。
- 最小复现：`python runner_v5.py --help` 显示默认 A；历史 run_goal
  `args.tip == "B"`。
- 根因：默认值未随成功基线更新。
- 修改：默认改为 `"B"`，并注释说明成功基线；`--tip A/C` 仍可显式选择。
- 验证：T02 三个 tip 配置兼容；代码审查。
- 物理行为影响：仅在用户省略 `--tip` 时由 A 变 B（与成功基线一致）；
  显式传参行为不变。

---

## D02 变体未知字段被静默接受

- 文件：`repositories/stEVE_bench/eve_bench/device_profile.py:59-107`
- 修复前：`_apply_variant` 只检查一级 section 存在，section 内部任意新 key
  会被 `_deep_merge` 写入；拼写错误（如 `tip_radiuss_mm`）不会报错，
  但也没有任何消费者，形成"配置看起来生效、实际无效"。
- 最小复现：T03 构造含 `tip_radiuss_mm` 的变体，修复前不抛错。
- 根因：override 缺少递归 key 校验。
- 修改：新增 `_validate_override_keys()`，递归要求 override key 已存在于
  基础 profile，且类型匹配。
- 验证：T03 PASS；T01/T04 既有变体仍通过。
- 物理行为影响：无（非法配置从"静默接受"变为"显式拒绝"）。

---

## D03 参考路径 NaN/重复点未拒绝

- 文件：
  - `diagnostics/multi_path_long_range_validation_v1/runner_mp.py:110-122`
  - `diagnostics/brain_first_bifurcation_navigation/candidate_env/reference_path.py:83-97`
  - `repositories/stEVE_bench/eve_bench/pathfinder.py:96-108, 366-370`
- 修复前：只校验 shape/单位/SHA/终点/总长；NaN 或重复点会进入
  `_arc_lengths/_tangents`，产生 NaN 弧长/切向，随后污染控制器与安全层。
  `ReferencePathSet` 已有重复点检查但无 NaN 检查；单路径
  `ReferencePathFinder` 两者都没有。
- 最小复现：T06 用 NaN/重复点/错误 SHA/错误长度/错误起点构造任务，
  修复前 NaN/重复点会被接受；T07 单路径与集合同样。
- 根因：路径加载边界校验缺失。
- 修改：四处入口统一增加 `isfinite`、点数 ≥2、相邻段长 >1e-9 检查；
  全部在单位换算之后执行。
- 验证：T06 六种输入（valid/nan/dup/bad_sha/bad_len/bad_start）符合预期；
  T07 单路径与集合拒绝 NaN/重复点；扫描现有 72 条路径资产，0 条含
  NaN/重复点，因此不影响历史路径。
- 物理行为影响：无（合法路径不变；非法路径从"带病运行"变为"显式失败"）。

---

## D04 `SimulationMP.close()` 语义

- 文件：`repositories/stEVE/eve/intervention/simulation/simulationmp.py:62-160`
- 修复前：
  - `close()` 重复调用会再次访问 `_shutdown_event`（可能为空）；
  - `close()` 后 `step()` 在 `_task_queue is None` 时静默执行
    `_update_properties()` 并返回，看起来"正常运行"；
  - `close()` 后 `reset()` 会重新创建 SOFA 进程，静默重开。
- 最小复现：T08 构造 fake worker/queue，close 后 step/reset。
- 根因：缺少 closed 状态与终态语义。
- 修改：新增 `_closed`；`close()` 幂等；`step/reset_devices/reset` 在关闭后
  抛 `RuntimeError`，禁止静默空转或重开。
- 验证：T08 PASS（step/reset 均显式失败，close 两次无异常）。
- 物理行为影响：无（正常训练/评估在 close 后不再 reset）。

---

## D05 `research_entry` 失败 manifest 与产物哈希

- 文件：`diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py`
- 修复前：只有 `--write-manifest` 且配置解析成功后才写；初始化异常、构建
  失败没有 manifest；manifest 缺实际器械参数、任务/路径哈希、控制器/动作
  哈希、初始状态、终止原因与成功/安全状态。
- 最小复现：T11 用不存在的 device profile；修复前无 manifest。
- 根因：manifest 写入点在配置解析之后，且字段集合不完整。
- 修改：
  - 解析参数后立即创建 `status=initializing` manifest；
  - 配置解析、场景构建、运行阶段逐步更新；
  - 任何异常写 `status=failed / stop_reason=exception:* / success=false /
    error{traceback_tail}`；
  - 成功写 `status=ok / stop_reason=config_only|steps_completed|
    safety_latch / safety_stopped`；
  - 记录 `device_actual`（真实 WireRestShape 字段）、`task`（含参考路径
    记录 SHA 与实际 SHA）、`assets.sha256`、`controller_sources`、
    `controller_config`、`action_sequence`、`initial_state`、
    `initial_rotation`、`result_paths`；
  - 所有 JSON 原子写入（tmp + os.replace）。
- 验证：T11（失败 manifest）、T12（成功 manifest 含任务/路径/器械/哈希）；
  实机失败复现命令返回 4 且 manifest 完整。
- 物理行为影响：无。

---

## D06 `straight_tip_length` 对 JShaped 不生效

- 文件：`config/device_profile.json`、`scene.py:52-75`、
  `eve/intervention/device/jshaped.py:55-85`。
- 事实：`JShaped.__post_init__` 用 `tip_radius × tip_angle` 计算
  tip 长度；`straight_tip_length` 仅 `Straight` 模式使用。导管配置记录
  15.0 mm，实际 rest shape tip 长度 2.5133 mm。
- 处理：不修改配置（改 15.0 不影响物理，改 JShaped 会改变历史几何构造
  路径）；在 `describe_research_devices()` 中同时输出
  `tip_length_config_mm` 与 `tip_length_from_rest_shape_mm`，manifest 可核验。
- 验证：T01b PASS。
- 物理行为影响：无（字段本就不参与 JShaped 力学/几何）。

---

## D07 测试总入口退出码

- 文件：`diagnostics/device_interface_final_audit/tools/run_all_tests.py`
- 修复前：只有逐个脚本，没有统一聚合；shell 版以最后一个命令退出码为准。
- 修改：新增统一入口，解析各套件 PASS/FAIL/NOT_RUN；任一 FAIL 或必需
  套件 NOT_RUN → 返回 1；离线/Mock PASS 明确不等于真实物理验收；
  真实物理默认 NOT_RUN，需 `--include-physics`。
- 验证：T13；实际运行输出见 `regression_results.json`。
- 物理行为影响：无。

---

## D08 `runner_v5` 默认 replay 模式

- 文件：`diagnostics/long_range_dual_nav_v5/runner_v5.py:1254`
- 事实：默认 `--mode replay`，`--replay-from` 指向 Round4 结果；branch_131
  成功 run 使用 `--mode cold`。
- 处理：本轮不改默认（replay 是该历史入口的设计用途）；在
  `FINAL_ACCEPTANCE.md` 与 `GIT_STATE` 中记录：复现 branch_131 必须显式
  `--mode cold --tip B`。
- 物理行为影响：未改。

---

## D09 上一轮修复复核

- TAL 单段/总回撤预算（v3.2/v3.3）：T32-F1c/F1d、T12/T13/T14 通过。
- 控制权重复计数：T17/T17b 通过。
- v3.3 `err_pause` 污染：T33-F/F2 通过。
- 投影缓存方向键：T06 通过。
- Env 无效 transition：T25/T25b 通过。
- 训练入口 fail-fast：T01/T01b（consolidation）通过。
结论：仍有效，无回归。
