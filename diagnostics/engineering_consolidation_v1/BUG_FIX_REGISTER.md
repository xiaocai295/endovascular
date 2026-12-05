# 缺陷修复登记

严重等级：P0=会导致错误结论/掩盖失败；P1=确定性行为错误；P2=语义/统计缺陷；
P3=可维护性。所有修复均有离线回归；真实物理复验需求单独标注。

---

## B01 单段回撤预算未裁剪（累计预算与单段预算未同时生效）

- 严重等级：P1（会改变退出动作的真实材料用量）
- 文件：`diagnostics/dual_device_bifurcation_mechanism_v3/controllers/tal_controller_v32.py:776-789`、
  `tal_controller_v33.py:808-821`
- 修复前行为：

```python
remain = exit_material_max_mm - cum_material_mm   # 只看总预算
if abs(v_w)*step_dt > remain: v_w = -remain/step_dt
```

  单段 `exit_seg_material_mm=2.5` 没有被动作裁剪约束，只在段末评价时检查
  `seg_material >= 2.5`，导致一段实际发出 9×0.33 = 2.97 mm。
- 最小复现：A4 归档 `runs/A_shallow_exit_b137_v32/actions.csv`
  第 197–205 步每步 `d_xtip_w=-0.33`，段首前 xtip 83.8408 → 段末 80.8708，
  实际 2.97 mm；第二段同样 2.97 mm。
- 根因：约束写成 `remaining = total - used`，缺少
  `segment_limit - segment_used`。
- 修改内容：

```python
remain_total = total - used_total
remain_seg   = seg_limit - used_seg
if remain_total <= 1e-6: fail
if remain_seg   <= 1e-6: phase = s1_seg_eval; return zero-action
remain = min(remain_total, remain_seg)
v_w = -min(|release_v|, remain/step_dt)
```

- 修复后测试：
  - T12：三段实际 0.66/0.66/0.66（≤2.5）；
  - T13：总预算 0.5 mm 时 total=0.5000，达限后 `last_action=None`；
  - T14：预算 0.33 mm 时只发 1 个回撤动作；
  - T32-F1c/F1d：v3.2 每段 2 步、每段 ≤0.66；
- 是否改变物理行为：**是**（仅在触发单段/总预算上限时裁剪动作）。
- 是否需要真实物理复验：**是**（A4 重跑的动作序列与退出结果应重新记录）。

---

## B02 控制权重复计数

- 严重等级：P2
- 文件：`tal_controller_v32.py:426-438, 1083-1120`、
  `tal_controller_v33.py:458-470, 1194-1229`
- 修复前行为：`_prac_step()->_act()` 已 `_count_owner()`，外层 `step()`
  再计一次；正常 PRAC 动作每个计 2 次，`step_budget` 失败动作也会计数。
- 最小复现：`ctrl.step(st)` 驱动 12 个动作，`owner_counts` 总和为 24。
- 根因：统计点重复 + 未区分"函数调用"与"真正下发动作"。
- 修改内容：`_act` 在预算检查之后计数；`_prac_step` 仅在
  `action is not None` 时计数；`step()` 仅在 log 无 `owner` 字段时补记。
- 修复后测试：T17（15/15）、T17b（12/12）。
- 是否改变物理行为：否（只影响统计）。
- 是否需要真实物理复验：否。

---

## B03 v3.3 `err_pause=1e9` 永久污染

- 严重等级：P1（静默禁用 pause_realign）
- 文件：`tal_controller_v33.py:1176-1193`
- 修复前行为：仅当 `guard=True 且 prac 存在且 arc 非空` 时设置
  `err_pause`；`prac=None`、守卫关闭、异常或提前返回时 1e9 永久保留。
- 最小复现：设置 `guide_pause_guard=True`，把 `c.prac=None`，调用
  `_prac_step`；修复前 `err_pause` 仍为 1e9。
- 根因：把临时守卫写到长期对象状态，没有作用域恢复。
- 修改内容：局部计算 `suppress`，调用期设置，`try/finally` 恢复
  `_err_pause_base`；守卫关闭/`prac` 缺失也恢复。
- 修复后测试：T33-F（调用期 near=1e9、调用后 0.9）、T33-F2。
- 是否改变物理行为：仅恢复被污染后的后续分叉行为；正常路径不变。
- 是否需要真实物理复验：否（但 v3.3 真实运行本就没有通过）。

---

## B04 `V3Controller.__init__(j2=...)` 是死参数

- 严重等级：P2（配置静默失效）
- 文件：`diagnostics/practical_long_range_navigation_v3/controller_v3.py:100-116`
- 修复前行为：签名有 `j2`，函数体只读 `jx`；`j2={"names": ()}` 不生效。
- 最小复现：构造 `V3Controller(..., j2={"names": ("J2",)})`，`j2_names`
  仍来自 `J2_DEFAULTS`。
- 根因：历史形参未接线。
- 修改内容：`j2` 显式合并进 `jx["J2"]`；冲突值 `ValueError`。
- 修复后测试：既有 T1/T2（构造后断言 `j2_names==()`、`plan=="off"`），
  TAL 仍传 `j2={}` 行为不变。
- 是否改变物理行为：否（现有调用均传空 dict）。
- 是否需要真实物理复验：否。

---

## B05 双器械投影缓存不随方向更新

- 严重等级：P2（观测/奖励滞后）
- 文件：`repositories/stEVE_bench/eve_bench/pathfollowing.py:106-130`
- 修复前行为：缓存键只有 `positions`；纯基端滚转使尖端位置几乎不变但
  首段方向改变时，`alignment/off_n/off_b` 不重算。
- 最小复现：T06：同一 tip、方向从切向改为法向，第二次调用仍返回旧
  alignment（修复前）。
- 根因：缓存键缺少方向。
- 修改内容：缓存键加入 `directions`；命中条件同时比较位置与方向。
- 修复后测试：T06（align 1.000 → 变化 >0.5）；T07（reset 清缓存）。
- 是否改变物理行为：训练观测/奖励会变化（方向特征更及时）。
- 是否需要真实物理复验：训练侧需要（本轮不训练）。

---

## B06 训练 env 的 sphere_line "假迁移"

- 严重等级：P0（会把错误结论带入训练）
- 文件：`repositories/stEVE_bench/eve_bench/cerebrovascular.py:67-83, 143-145`
- 修复前行为：`physics_profile=simplified_sphere_line_v1` 会被接受并设置
  `contactDistance=0.02`，但 Adapter 仍是 Point/Line，无球半径。
- 最小复现：T01b：`require_legacy_point_line_backend({"collision_model":
  "sphere_line"}, ...)` 修复前不抛错。
- 根因：配置层与 Adapter 实现层未绑定。
- 修改内容：新增 `require_legacy_point_line_backend()`，在构造几何前
  fail-fast。
- 修复后测试：T01b、T02。
- 是否改变物理行为：阻止非法配置启动；合法 point_line 不变。
- 是否需要真实物理复验：否。

---

## B07 训练启动器默认旧物理环境

- 严重等级：P0（误启动被禁止的 Point/Line 大规模训练）
- 文件：`launch_rl_train.sh:8-26`
- 修复前行为：默认 `mirage_marathon_v1 + production_point_line_v1`，
  仅靠 device_profile 的 env 开关拦截。
- 修改内容：默认 `exit 9`，要求 `EVE_ALLOW_LEGACY_TRAINING=1`（另外仍需
  `EVE_ALLOW_LEGACY_POINT_LINE=1`）。
- 修复后测试：`bash -n`；代码审查；无实际启动。
- 是否改变物理行为：否（只是拒绝启动）。
- 是否需要真实物理复验：否。

---

## B08 MP 失效后仍在无效物理状态计算观测/奖励

- 严重等级：P0（错误 transition / 崩溃）
- 文件：`repositories/stEVE/eve/env.py:28-34, 72-89, 157-171`、
  `repositories/stEVE_rl/eve_rl/agent/single.py:122-151`、
  `replaybuffer/replaybuffer.py:27-34`
- 修复前行为：`Env.step` 先 `observation.step()/reward.step()/terminal.step()`
  再 `truncation.step()`；`SimulationMP` 失效后属性为 None，观测会崩或在
  无效状态上计算。
- 最小复现：T25：stub intervention 置 `simulation_error=True`，修复前
  observation/reward 仍被调用。
- 修改内容：新增 `SimulationInvalidError`；非有限动作或 `simulation_error`
  时抛出；`_play_episode` 捕获后保留有效前缀、中止 episode。
- 修复后测试：T25/T25b；`Episode.aborted_reason` 记录原因。
- 是否改变物理行为：失败 transition 不再进入 replay（有效前缀保留）。
- 是否需要真实物理复验：训练侧需要（本轮不训练）。

---

## B09 run manifest porcelain 首行解析错误

- 严重等级：P3（本轮新增模块内）
- 文件：`repositories/stEVE_bench/eve_bench/run_manifest.py:46-67`
- 修复前行为：对 `git status --porcelain` 整体 `.strip()`，第一行
  `" M a.py"` 变成 `"M a.py"`，`ln[3:]` 得到 `".py"`。
- 最小复现：T24：修改文件后 `dirty_files` 出现 `".py"`。
- 修改内容：`_git(..., strip=False)`，只 `rstrip("\n")`。
- 修复后测试：T24（`dirty=['a.py']`）。
- 是否改变物理行为：否。
- 是否需要真实物理复验：否。

---

## B10 A4/A2/A3 历史回撤量口径

- 严重等级：P2（历史报告结论）
- 文件/数据：`runs/A_shallow_exit_b137_v32/actions.csv`、`run_nav.json`
- 事实：
  - A4 单段实际材料位移 2.97 mm（段前 83.8408 → 段末 80.8708），
    两段均 2.97 mm；不是 2.5 mm。原因是 B01。
  - A2/A3 的"4.29 vs 3.96"：现有归档 `V2_TAL3` / `V2_WRONG2` 的
    `actions.csv` 逐条负向位移累加为 **3.96 mm**（12 步 × 0.33）；
    本仓库现有产物中未找到 4.29 mm 的记录。此前"4.29 而非 3.96"的结论
    应标为**待核实**，不得直接写入正式报告。若 4.29 来自其他 A2/A3 产物，
    需要提供具体 run 目录后再复算。
  - 指令积分 `cum_cmd_mm` 与实际材料 `cum_material_mm` 必须分列，不得互相代替。
- 处理：不覆盖原始数据；本文件与 `REPORT.md` 记录该勘误/待核实项。
- 是否需要真实物理复验：是（B01 修复后的 A4 重跑）。

---

## B11 历史 manifest 不可用与 smoothed 副本

- 严重等级：P2（数据语义）
- 数据：`data/ica_paths/*`
- 事实：`brain` 旧 list 格式 + 绝对路径 → 当前加载器拒绝；29 ok 文件存在且
  非占位值（更正旧结论）；`brain_stitched`/`wire_only` 共 65 条 smoothed 为
  逐字节副本；`brain_ca_dfr` 16/26 `kappa_max>1.5`。
- 处理：不改原始 manifest；写入 `PATH_ASSET_AUDIT.md`，建议新增 PATH_INDEX。
- 是否需要真实物理复验：路径可用性需下一阶段统一筛查。

---

## B12 训练步数预算风险

- 严重等级：P2（训练设计）
- 文件：`MechanicalThrombectomy_train.py:38-45, 399-411`
- 事实：默认 200 步 < 历史长程成功 258–405 步。
- 处理：保留默认值；新增显式 CLI 入口说明与启动警告；不在本轮决定正式值。
- 是否需要真实物理复验：训练试点阶段决定。
