# 离线测试报告

执行方式：`bash diagnostics/engineering_consolidation_v1/tools/run_offline_tests.sh`
环境：`/data1/wangtao/envs/rl_sim/bin/python`（Python 3.8.20、numpy 1.23.5），
未设置 SOFA 运行时、未创建物理 worker、未启动 SAC/PPO。

结果汇总：**94 PASS / 0 FAIL / 3 NOT_RUN**（NOT_RUN 均为已被其他套件覆盖或
本轮禁止执行的项，未计为 PASS）。机器可读结果见 `OFFLINE_TEST_RESULTS.json`。

| 套件 | PASS | FAIL | NOT_RUN | 证据等级 |
|---|---|---|---|---|
| `test_consolidation.py`（本轮新增） | 28 | 0 | 3 | VERIFIED_OFFLINE |
| `test_v31_exit_adjust.py` | 7 | 0 | 0 | VERIFIED_OFFLINE |
| `test_v32_accounting.py` | 8 | 0 | 0 | VERIFIED_OFFLINE |
| `test_v33_guide.py` | 8 | 0 | 0 | VERIFIED_OFFLINE |
| `test_v3_regression.py` | 23 | 0 | 0 | VERIFIED_OFFLINE |
| `frozen_baseline_check.py` | 20 | 0 | 0 | VERIFIED_OFFLINE |

## 1. 本轮新增用例与计划书编号对应

| 计划编号 | 覆盖 | 结果 | 关键证据 |
|---|---|---|---|
| T01 | 旧 Point/Line 不可用于新研究 | PASS | `load_physics_profile` 抛错；env 拒绝 sphere_line |
| T02 | 非法器械/物理配对拒绝 | PASS | mirage + sphere_line 抛错；B 变体合法 |
| T03 | B 型导丝显式解析 | PASS | R1.0/72°，导管 R2.0 不变 |
| T03b | JShaped 构造器消费变体 | PASS | wire=1.0 / cath=2.0 / base_wire=2.0 |
| T04 | resolved config 不依赖隐式覆盖 | PASS | 两次解析 hash 相同；44 子步/0.132 s/step 0.02 |
| T04b | 与 `apply_tip("B")` 逐字段等价 | PASS | diff=[] |
| T04c | 记录 SOFA/BeamAdapter/诊断插件路径与版本 | PASS | SOFA 23.06.00、两个 .so SHA256 非空 |
| T05 | 新旧 Adapter/安全层入口隔离 | PASS | AST 无 monkey patch；历史 runner 原样 |
| T06 | 尖端同位置、切向变化时缓存更新 | PASS | align 1.000 → 变化 >0.5 |
| T07 | reset 后投影缓存清除 | PASS | `_pathfollow_projection is None` |
| T08 | 缺失/未知/安全失败不伪造归属 | PASS | 4 种输入均 OBSERVATION_INVALID |
| T09 | MP 超时后不访问失效队列 | PASS | simulation_error、属性 None、只 put 一次 |
| T10 | 无效物理状态不得判成功 | PASS | 7 种无效输入全 False |
| T11 | 安全失败优先于目标成功 | PASS | safety_ok=False → False |
| T12 | 单段回撤预算严格 | PASS | deltas [0.66,0.66,0.66] |
| T13 | 累计回撤预算严格 | PASS | total=0.5000，之后 action=None |
| T14 | 达预算后不多发动作 | PASS | 1 action / 1 retract |
| T15 | 分段计数重置 | NOT_RUN→覆盖 | `test_v32_accounting` T32-F1/F1c/F1d |
| T16 | 请求动作与实际动作统计分离 | PASS | material=2.310 vs cmd=0.990 |
| T17 | 控制权不重复 | PASS | 15/15 |
| T17b | `ctrl.step()` 真实入口不重复 | PASS | 12/12 |
| T18 | 历史恢复控制权隔离 | NOT_RUN→覆盖 | `test_v3_regression` T1/T2/T13 |
| T19 | 分叉切换后守卫参数恢复 | NOT_RUN→覆盖 | `test_v33_guide` T33-F/F2 |
| T20 | 共享端点等距不得确认进入 | PASS | JUNCTION_UNKNOWN / shared_carina_ambiguous |
| T21 | 竞争支观测缺失不得伪造 | PASS | OBSERVATION_INVALID（T08 子项） |
| T22 | 路径单位转换与来源标识 | PASS | m→mm 10.0000；非法单位拒绝 |
| T23 | 历史成功评价离线复算 | PASS | D2_goal step 404、gd 1.974、arc 117.223 |
| T24 | run manifest 记录真实源码版本 | PASS | HEAD 一致、dirty=['a.py']、stop_reason |
| T25 | 无效 transition 语义 | PASS | 抛错且 obs/reward/terminal 未调用 |
| T25b | 非有限动作不进入物理步 | PASS | intervention 调用次数不增加 |

## 2. 既有套件结果

### `test_v31_exit_adjust.py`（7/7）

覆盖 v3.1 回撤调整：动作逐位一致、无响应证据、导管支撑上限 1.8 mm、
协同回撤、材料预算只计导丝、退出判据未放宽。

### `test_v32_accounting.py`（8/8）

本轮增强：

- `drive_x(..., action_consistent=True)`：零动作步不移动材料，避免用伪造
  位移耗尽单段预算；
- 新增 `T32-F1d`：每段实际材料位移 ≤ `exit_seg_material_mm`。

结果：v3.2 三段各 0.66 mm，v3.1 仍为 4 个回撤步（历史差异保留）。

### `test_v33_guide.py`（8/8）

本轮增强：

- `T33-F` 改为在 `_prac_step` 调用期间捕获 `err_pause`，并断言调用后恢复；
- 新增 `T33-F2`：`prac=None` 时也恢复初始阈值。

### `test_v3_regression.py`（23/23）

真实历史轨迹复评 + 状态机用例全部通过，包括竞争支归一化方向、缺失观测
fail-safe、共享交汇点、退出证据、四事件链、预算硬上限、安全优先级。

## 3. 冻结基线核查

`frozen_baseline_check.py`：20/20 字段通过（网格 181848 面 + SHA、dt、contact、
alarm、friction、LCP、直径/半径、B 型尖端、−0.02 mm、44 子步/0.132 s）。
6 个历史 `run_nav.json` 均存在且 `modified_by_this_round=false`。

## 4. 明确未运行

| 项 | 原因 |
|---|---|
| 真实 SOFA 场景构建/短步进 | 本轮纪律禁止启动真实物理 |
| 新旧执行链真实物理逐位对照 | 同上 |
| SAC/PPO 训练 | 本轮禁止 |
| 固定多路径通行筛查 | 下一阶段 |
| branch_131/75/137 物理复跑 | 下一阶段 |

## 5. 证据等级声明

- 所有 PASS 均为 `VERIFIED_OFFLINE`：静态检查、纯计算、mock worker、
  历史数据复算。
- `T23` 为 `VERIFIED_HISTORICAL`（原始记录复算）。
- 未将任何跳过项标记为 PASS。
- 真实物理等价性、训练迁移、通行率均为 `UNVERIFIED` / `NOT_RUN`。
