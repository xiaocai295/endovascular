# R1 源码丢失与重建说明（审计证据）

## 1. 关键事实

2026-12-20 01:18，R1 研究目录
`diagnostics/branch_recovery_research_r1/` 下启动了 2 个长程物理实验，并启动了
守护进程（scheduler / watchdog / status）。这些进程至今仍以**内存中的 v1 代码**
正常运行、心跳健康。

2026-12-20 01:50 前后，目录内 R1 专属源码文件从磁盘消失，`controller/`、
`tools/`、`launch/`、`tests/`、`prefixes/` 均被清空（目录 mtime = 01:50）。
丢失文件包括（运行中进程仍引用这些路径）：

- `controller/r1_controller.py`
- `controller/r1_policy_hash.py`
- `runner_r1.py`
- `tools/sched_r1.py`、`tools/watch_r1.py`、`tools/r1_status.py`
- `tests/*`（21 条离线规范测试）
- `launch/*`（启动脚本）

## 2. 丢失 v1 的原始哈希（来源：ledger/queue.json，唯一留存证据）

| 文件 | SHA256（丢失 v1，运行中） |
|------|--------------------------|
| controller/r1_controller.py | `f8e1fb704e4325b94a241155aa7a242ca69aab31b7e349c151885792431f39ac` |
| controller/r1_policy_hash.py | `6804a0aad5a96753806a779c4a79766607c4fb933f9164dc3b011d7d79c34334` |
| runner_r1.py | `964dd653d28265187bf5e8d00a4937794d28f96413ce78aa6df3b1ea45ebdf5e` |

运行中实验 r1b 的 `versions.json`/`heartbeat.jsonl` 记录的 `policy_hash` 为
`3b2aabcbb740396e72cf2405b441d11a23b4b5217f3ba9a845510675d09a833a`（该指纹
由丢失 v1 源码计算得到，无法仅凭指纹反推源码）。

## 3. 重建（r1cand_v1r）

本目录下的以下文件为**语义重建版**，依据：

1. 冻结基线 `V5Controller`（C1，`branch_recovery_research_c1/controller/v5_controller.py`）；
2. 21 条离线行为规范（`summary/r1_offline_tests.json` 的 R1T04..R1T21）；
3. `ledger/queue.json` 中记录的源码清单（R1 三文件 + C1 三个控制器文件）。

重建文件及其 SHA256（与丢失 v1 **不同**，标记为 `r1cand_v1r`）：

| 文件 | SHA256（重建 r1cand_v1r） |
|------|---------------------------|
| controller/r1_controller.py | `8af6d4d460a6e001a92c5c17282c7ba929cfa142aea682909c0a6ed90ad0e924` |
| controller/r1_policy_hash.py | `22462b97737a4a9e09261e75f5702720e9471e0195c0bf850dd95c77f51fec73` |
| runner_r1.py | `12d73aa48165865259438f3ecf3207b9f6aac58624dd6dc2c88024c2fe554317` |

重建版已通过 `py_compile` 与导入链验证（`R1Controller(V5Controller)`、
`make_controller_class("R1")` 返回 `R1Controller`、`R1_DEFAULTS` 6 个新参数）。
离线规范中无法唯一确定的内部常量已标注“重建”，并保守取值或与 C1 阈值一致，
不改变任何 C1 已冻结的安全/预算语义。

## 4. R1 与 C1 的策略差异（重建版语义，与 v1 规范一致）

- R1A：REAPPROACH 复用低效推进检测（支口附近持续推送无进展 → 进入同周期阶梯）。
- R1B：同周期恢复阶梯 = 导管支撑微调(m4_support) → 短卸载+一次有界滚转 → 显式停止。
- R1C：远分岔发散趋势（预对齐后连续再次捕获同一竞争支且距分岔点远）→ 一次有界滚转。
- 保护：b137 渐进进展/b22 渐进接近不触发；首发散 None 时 C1/R1 一致；预对齐触发语义一致。

## 5. 影响与处置

- 运行中的 r1a/r1b 实验与守护进程**不受影响**（代码已在内存中，冻结为 v1）。
- 重建文件为后续修订（v2 / r1cand_v1r）的基线；**不得**被当作 v1 复用。
  后续启动新实验时，必须新建队列条目并记录重建文件的真实 SHA256 与
  `revision: r1cand_v1r`（或后续修订号），不得沿用 v1 的哈希。
- 丢失的 tools/tests/launch 将在需要启动新实验时按同样方式重建，并以
  `summary/watchdog_fault_tests.json` 的 11 条故障规范复验守护语义。
