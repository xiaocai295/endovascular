# 残余接口缺陷登记（interface_residual_closure_v1）

基线：`e719e0a6636df061342c8a1adecfd182dc72f8f3`（本轮开始前 HEAD = 远端 main）。
本轮只修接口/校验/记录语义，不改变任何物理参数、控制策略、TAL 阈值与成功判据。

- 修复前复现日志：`logs/pre_fix_repro.log`（5/5 复现成功）
- 离线回归汇总：`REGRESSION_RESULTS.json`
- 物理指纹：`PHYSICAL_FINGERPRINT.json`
- 历史产物完整性：`ARTIFACT_INTEGRITY.json`
- Git 状态与 diff 统计：`GIT_DIFF_SUMMARY.txt`

---

## F01 SimulationMP 属性读取超时（P0）

**修复前最小复现**（HEAD 源码 AST 提取 + 真实队列语义模拟）

```
[F01] 旧实现按预期抛 AttributeError 掩盖真实超时: 'NoneType' object has no attribute 'put'
[F01] 此时 simulation_error=True，属性=OLD/OLD/OLD
```

**根因**（HEAD 行号）

- `simulationmp.py:191-209 _update_properties()`：第一个属性读取失败后
  `_get_result()` 已调用 `_kill_sofa_process()`，后者把 `_task_queue` 置为
  `None`；旧实现仍继续 `self._task_queue.put(["inserted_lengths"...])`，
  抛 `AttributeError`，把真正的超时/worker 死亡原因覆盖。
- `simulationmp.py:238-249 _get_result()`：先 kill 再置 `simulation_error`，
  清理过程中的二次异常会抢先抛出。
- `simulationmp.py:251-266 _kill_sofa_process()/_cleanup_sofa_process()`
  未判空，任何一次清理失败都会再次抛异常。

**修复**（`simulationmp.py:197-226, 255-330`）

- 三个属性先收集到局部变量，**全部成功后才统一提交**；
- 任一 `_get_result()` 失败立即 `_invalidate_properties()` 并返回，不再访问失效队列；
- 先记录 `simulation_error/_error_reason/_error_detail`，再做 kill；kill 失败只告警；
- `_kill/_close/_cleanup` 全部判空且幂等，`close()` 不遗留子进程；
- `reset()` 在队列不可用时显式抛 `RuntimeError`，不静默空转；
- `Env.step()` 原有 `simulation_error → SimulationInvalidError` 传播保持不变
  （`env.py:80-82, 165-167`），属性失效后 fluoroscopy/reward 无法消费旧状态。

**修复后测试**（`tests/test_f01_mp_properties.py`，8/8 PASS）

- 第 1/2/3 个属性读取阶段分别超时（真实子进程存活但不回复）；
- 第 1/2/3 个属性读取阶段分别 worker 异常退出（`os._exit`）；
- 结果队列失效注入：只 put 一次，之后立即中止；
- 三属性全部成功时统一提交；`close()` 两次幂等且子进程不存活。

**物理行为影响**：无。该文件只服务 `SimulationMP` 后端，研究基线与 D2 前缀
使用 `SofaBeamAdapter` 直接执行；本轮未改任何 step/子步/安全检查逻辑。

---

## F02 research_entry 默认 manifest（P0）

**修复前最小复现**

```
[F02] 未提供 manifest 路径时 Path(None) 复现: expected str, bytes or os.PathLike object, not NoneType
[F02] 旧入口 rc=4 outdir_files=[]
```

**根因**（HEAD 行号）

- `research_entry.py:198`：`manifest_path = Path(args.write_manifest) if ... else None`；
- `research_entry.py:208`：`write_run_manifest(None, manifest)` → `Path(None)`；
- 异常分支 `if manifest_path is not None` 直接跳过，导致**没有 manifest**、
  退出码 4，失败原因只留在 stderr。

**修复**（`research_entry.py:403-407, 424-450`）

- 未给 `--write-manifest` 时默认写到 `outdir/run_manifest.json`；
- 目标 manifest 或 `outdir/run_manifest.json` 已存在时拒绝运行（退出码 3），
  不覆盖历史运行目录/manifest；
- 失败状态写入自身失败时只告警，不掩盖原始异常。

**修复后测试**（`tests/test_f02_f03_research_entry.py`）

- `F02-default-manifest`：默认路径生成 manifest，`status=config_checked`；
- `F02-refuse-overwrite`：第二次运行 rc=3 且原 manifest 字节不变。

**物理行为影响**：无（仅入口文件系统语义）。

---

## F03 安全终止退出语义（P0）

**修复前最小复现**

```
[F03] 安全锁存后旧入口 rc=0 status=ok stop_reason=safety_latch
```

**根因**（HEAD 行号）

- `research_entry.py:283-288`：安全锁存后仍 `_write(status="ok", ...)`；
- `research_entry.py:296`：无条件 `return 0`；
- 配置错误、初始化失败、仿真异常全部落到同一个 `return 4`，无法区分。

**修复**（`research_entry.py:70-103, 433-610`）

固定 outcome → 退出码映射：

| 退出码 | outcome | 含义 |
|---|---|---|
| 0 | `config_checked` | 配置解析 + 资产校验完成（未建场景） |
| 0 | `scene_smoke_completed` | 场景建成且初始安全检查有效（0 步） |
| 0 | `target_reached` | 闭环控制器判定的目标到达（保留；本入口不产生） |
| 3 | `configuration_error` / `refused_without_confirm_physics` / `output_already_exists` | 配置、任务、路径、资产或输出冲突 |
| 5 | `not_reached` | 正常结束但到达判据为假（保留；本入口不产生） |
| 6 | `safety_stopped` | 初始安全无效或运行中锁存 |
| 7 | `simulation_error` | 物理后端故障 |
| 8 | `infrastructure_error` | 场景构建/进程/文件系统异常 |
| 9 | `steps_completed_arrival_unverified` | 完成指定步数但未做到达评估 |
| 130 | `cancelled` | KeyboardInterrupt |

安全锁存路径 `_finish("safety_stopped", status="safety_stopped", success=False, code=6)`，
不再出现 `status="ok"`。

**修复后测试**（11/11 PASS）：默认 manifest、拒绝覆盖、错误配置(3)、
初始化失败(8)、初始安全无效(6)、运行锁存(6)、仿真异常(7)、
完成步数未评估到达(9)、场景冒烟(0)、人工取消(130)、退出码映射完整性。

**物理行为影响**：无（不改变步进、检查或锁存逻辑；只改变退出语义）。

---

## F04 physical_prefix_regression 严格验收（P0）

**修复前最小复现**

```
[F04] 请求 10 步但只有 3 个动作：旧工具 rc=0 steps_requested=3 status=ok pass=4 fail=0
```

**根因**（HEAD 行号）

- `physical_prefix_regression.py:180`：`result["steps_requested"] = len(todo)`，
  用可用动作数覆盖请求步数；
- `:147-156`：`init_ok` 不含初始安全检查；
- `:209`、`:239`：只检查 `_safety_trace[-1]`，不检查全部子步；
- `:224-233`：`tip_pos_diff_mm/tangent_abs_diff` 用 `None` 表示缺失，
  `_max_known` 把缺失当 0 误差；
- `:249-265`：`step_ok` 不含 `safety_ok`、不含 `simulation_error`、不含锁存；
- `:277-284`：单步超时在 `sim.step()` 返回后按墙钟判断，进程卡死时永远走不到。

**修复**（新工具 `tools/physical_prefix_regression.py`）

- `_prepare_plan()`：保留 `steps_requested`；动作不足显式
  `insufficient_actions`；动作/期望字段缺失或形状/有限性非法显式失败；
- `_physical_baseline()`：运行前对比 preflight 物理、B 型尖端几何、任务哈希；
- `_initial_check()`：初始状态逐位 + 初始 `_initial_safety_info.ok` + 无锁存；
- `_step_once()`：每步同时校验数值容差、**全部子步** `ok`、无锁存、无
  `simulation_error`，并记录 `n_substeps/n_substeps_safety_ok/first_bad_substep`；
- `run_guarded()`：父进程外部守护，`--init-timeout-s/--max-step-s/
  --max-total-min`；超时直接 `kill` 子进程并记录 `step_timeout`；
- 最终 PASS 条件：完成步数 == 请求步数、全部步骤 match、`status=ok`、
  `fail=0`、无 stop_reason；
- `validate_existing()`：只读复核历史结果；缺 v2 字段标 `UNVERIFIED`，
  不冒充当前版本 PASS。

**修复后测试**（`tests/test_f04_physical_prefix_strict.py`，13/13 PASS）

合格前缀、单子步不安全、锁存、仿真异常、NaN、初始安全无效、完成步数不足、
外部超时（子进程被 kill，`/proc/<pid>` 消失）、动作不足、缺字段、
物理基线不一致、当前 v2 结果复核、上一轮 v1 结果 UNVERIFIED。

**物理行为影响**：无。本轮默认不重跑 SOFA；新工具的 mock 模式不导入/不启动
SOFA，物理模式与历史前缀使用同一 `build_research_scene`/`sim.step` 参数。

---

## F05 测试总入口（P0）

**修复前最小复现**

```
[F05] 无法解析时旧 _parse={'pass': 0, 'fail': 0, 'not_run': 0}；0/0/0 时旧 aggregate=0
```

**根因**（HEAD 行号）

- `run_all_tests.py:39-48`：解析失败返回 0/0/0；
- `:67-68`：仅当 rc!=0 且 fail==0 时补 1，0/0/0 + rc=0 仍通过；
- `:100-114`：已有物理结果只判 `status/fail`，不校验配置/实现/路径/动作哈希。

**修复**（`run_all_tests.py:39-320`）

- 优先读取结构化 JSON；缺文件、解析失败、计数不一致、零测试、超时、
  实际数≠预期数均显式失败；
- 每个套件校验 returncode、预期/实际测试数、checks 汇总一致性；
- 3 项 NOT_RUN（T15/T18/T19）按检查 ID 逐一验证被 tal_v32/tal_v3_regression/
  tal_v33 的 PASS 覆盖；
- 已有物理证据走 `validate-existing`，UNVERIFIED/STALE 不计入当前 PASS；
- 历史物理证据与本轮新执行物理运行分字段统计（`class=physics`）。

**修复后测试**（`tests/test_f05_regression_entry.py`，9/9 PASS）

无法解析、零测试、计数不符、缺 JSON、超时、JSON 计数不一致、物理证据聚合、
NOT_RUN 覆盖、历史 v1 物理产物 UNVERIFIED。

**物理行为影响**：无（测试编排与证据判定）。

---

## P1.1 参考路径校验

- `reference_path.py:84-90`、`runner_mp.py:110-117`：单位只允许 `mm`/`m`，
  其它值显式 `ValueError`；已有形状、有限性、点数、重复点、长度、起终点、
  SHA256 校验保持不变。
- `research_entry.py:145-264`：正式入口新增任务级严格校验（单位、坐标有限、
  形状、重复点/零长度段、长度、起终点、goal、SHA256、branch_set/route 顺序与重复）。
- `pathfinder.py` 的 manifest 单位/坐标系一致性校验原本已存在（`units`
  仅允许 m/mm，`path_unit` 必须一致），本轮未改。
- 合法历史路径数值不变：`brain_branch_137` 长度 119.0842232882729 mm，
  SHA256 `4881773e...`。

**测试**：`P1-reference-units`、`P1-task-guards`（PASS）。

## P1.2 器械配置递归校验

- `device_profile.py:61-174`：新增允许字段集合、`_number/_integer/_boolean`、
  dict↔scalar 互换拒绝、NaN/Inf/布尔/负值/非整数拒绝；
- `:226-299`：器械几何、力学、离散参数逐项数值校验；
- `:317-377`：physics/collision 数值、布尔、列表形状与未知字段校验；
- `research_config.py:197-210`：正式研究默认只允许 `simplified_research_v1 +
  wire_tip_b_v1`；A/C 历史诊断需显式 `allow_diagnostic_devices=True`。
- B 型解析值完全不变（长度 300、R1.0/72°、E 423600/79400 kPa、
  外径 0.203/0.5 mm、密度/泊松比/离散参数不变）。

**测试**：`P1-device-baseline`、`P1-device-guards`、`P1-unknown-names`、
`P1-diagnostic-devices`（PASS）。

## P1.3 配置指纹

`research_config.py:93-140, 321-367`：

- `physical_config_hash`：器械/物理/安全/离散，不含 seed、控制器、绝对路径；
- `implementation_hash`：实际执行源码（含 `reference_path.py`）与插件内容哈希；
- `run_config_hash`：seed + 控制器/模式/步数（入口侧补充）；
- `task_hash`：任务/路径/分支配置（`task_config_hash`）；
- `config_hash` 保持历史字段集合与计算语义（仍排除 assets、仍包含
  sources/seed）：基线 `e719e0a` 的 seed=0 值为 `26de2901...`，本轮因
  `device_profile.py` 内容变化按设计变为 `ae197576...`；物理构型是否一致的
  判断改用不含源码/种子的 `physical_config_hash`。
- `--verify-assets` 不改变 `config_hash`；不同 seed 不改变 `physical_config_hash`
  （均已在测试中逐项断言）。

**测试**：`P1-fingerprints`（PASS）。

## P1.4 research_entry 真实能力标注

manifest 新增 `execution_scope`：`physics_scene_built/physics_steps_executed/
closed_loop_controller_executed/controller_class_recorded_only/
action_sequence_executed/action_source/arrival_evaluated`；
`controller_class/controller_config/action_csv` 只记录哈希，不宣称已执行。
`--steps>0` 的零动作冒烟返回 outcome 9（未做到达评估），不冒充任务成功。

**测试**：`F03-arrival-unverified`（PASS）。

## P1.5 历史产物完整性

- `artifact_consistency.py:146-275`：`git status --porcelain`（暂存+未暂存）、
  tracked 文件与 `HEAD` blob 对比、记录 SHA256 对比、run 目录必需/可选文件、
  `OK/MODIFIED/MISSING/UNVERIFIED/NOT_RECORDED` 状态；输出
  `ARTIFACT_INTEGRITY.json`。
- `frozen_baseline_check.py:114-225`：同样改为 porcelain + HEAD blob +
  记录 SHA256；缺失/修改直接返回非零；不可取得原始文件标 UNVERIFIED。
- 三条成功基线：`physics_equal_across_success=True`、
  `initial_state_equal_across_success=True`、`device_meta_equal_across_success=True`。
- D2 四个关键文件用上一轮 `PHYSICAL_PREFIX_RESULT.json` 的
  `artifact_hashes` 作为记录 SHA256，当前逐位一致；branch_75 五个文件与
  D2 `run_meta.json` 无历史记录 SHA256，标 UNVERIFIED（未修改，但不可证明）。

**测试**：`frozen_baseline` 20/20 PASS；`ARTIFACT_INTEGRITY.json` 中
`all_required_present=PASS`、`historical_artifacts_untouched=PASS`、
`historical_artifacts_verifiable=UNVERIFIED`。

---

## 物理影响总述

- `physical_config_hash = f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e`
  与 `PHYSICAL_FINGERPRINT.json` 中三条成功基线逐项一致；
- `device_profile_values_unchanged_vs_round1_snapshot = true`；
- 未改 dt=0.003、44 子步、0.132 s、contact 0.02、alarm 0.5、摩擦 0.1、
  LCP、安全容差/采样 0.02、181848 面网格与路径资产；
- 因此本轮默认不重跑 10 步 SOFA；上一轮 v1 结果保留为历史证据并标 UNVERIFIED。
