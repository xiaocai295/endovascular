# Debug Session: worker-timeout
- **Status**: [OPEN]
- **Issue**: A 组 path_v1 基线复跑中 worker timeout 重启累计超过 500 次，并反复出现持久孤儿 SOFA worker；需区分采样收尾、SOFA 仿真、资源竞争和关闭生命周期问题。
- **Debug Server**: http://127.0.0.1:7777/event
- **Log File**: .dbg/trae-debug-log-worker-timeout.ndjson

## Reproduction Steps
1. 运行 `mt_cerebral_path_v1_dirA_base`，PID 2710311，80 workers，从 checkpoint714288 恢复并 refill 50000 步。
2. 观察 heatup、100-episode explore 批次收尾和 98-seed eval 阶段的 `Restaring Agent ... because of Timeout`。
3. 将主日志时间戳与新 worker 的 task/SOFA 事件及 ppid=1 孤儿进程对应。
4. 首轮运行时标记 `runId=pre-fix`；关闭判空修复后使用 `runId=post-fix`。

## Hypotheses & Verification
| ID | Hypothesis | Likelihood | Effort | Evidence |
|----|------------|------------|--------|----------|
| A | 批次/episode 上限后的 180 秒收尾不足，长 episode 被集中重启 | High | Low | Pending：重启是否集中在上限后且 task=heatup/explore |
| B | SOFA reset/step 本身阻塞或数值发散 | High | Medium | Pending：SimulationMP 是否先出现 step_timeout、对应 task/reset_count |
| C | 关闭与 queue 生命周期缺陷导致清理失败和孤儿 | High | Low | Pending：close 时 process/event 状态及后续异常 |
| D | 80 个 SOFA 实例线程超额订阅导致资源竞争 | Medium | Medium | Pending：超时峰值与线程数、CPU/内存的对应关系 |
| E | replay/network update 阻塞导致 worker 被误重启 | Low | Medium | Pending：超时 worker task 是否为 update 而非 explore/evaluate |

## Existing Evidence
- heatup 在 2026-10-30 11:36:41 达到步数上限并设置 180 秒收尾；11:39:42 起出现集中 worker timeout，11:46:05 heatup 完成。
- explore 每批目标 100 episodes；主日志在批次间出现集中重启，但已完成批次的 exploration/update 持续推进。
- 首轮 98-seed eval：768306 探索步，success=0.2347（23/98），结果待与历史 checkpoint714288 对比。
- `SimulationMP._close_sofa_process()` 无条件执行 `_shutdown_event.set()`；用户提供的 traceback 已确认未初始化 eval 环境会在 close 时抛 AttributeError。

## Instrumentation Plan
- A/E：在新启动的 SingleAgentProcess 上报告 task 开始/结束与异常，区分 explore/evaluate/update。
- B：在 SimulationMP 获取结果超时时报告 reset_count、step_timeout 和 SOFA 进程状态。
- C：在 worker close 前报告 train/eval SOFA process 与 shutdown_event 是否初始化。
- D：结合主监控的 SOFA 进程数、总线程数、内存与 timeout 时间窗判断，不在高频 step 路径逐条上报。

## Instrumentation Applied
- `singelagentprocess.py`：task 开始上报 worker/task（A/E）；close 前上报 train/eval 的 SOFA process 与 shutdown_event 初始化状态（C）。
- `simulationmp.py`：仅在 `_get_result` 超时时上报 reset_count、step_timeout、process_alive（B），不在正常 step 高频路径上报。
- 所有事件使用 `runId=pre-fix`，通过 `.dbg/worker-timeout.env` 发送到 Debug Server；网络上报带 0.2 秒超时和异常保护，不改变业务逻辑。
- 新重启的 worker 会通过 spawn 自动加载埋点；当前主 trainer 不重启。

## A Eval vs Historical Best
- A 首轮 768306：success=23.5%、path_ratio=0.489、arc=0.578、dev_mean=8.667mm、reward=-2.858。
- 历史 714288：success=35.7%、path_ratio=0.581、arc=0.675、dev_mean=4.144mm、reward=+1.453。
- A 第二轮 816139：success=27.6%、path_ratio=0.488、arc=0.576、dev_mean=3.943mm、reward=-1.642；相对首轮回升 4.1pp，但仍低于历史 success/arc/reward。
- A 未开启 direction/future，故这些结果只是基线复跑表现；B 尚未运行，不能据此评价 direction/future。
- 已增加 `worker-close-error` 事件：新 worker 若 close 再抛异常，将上报完整 traceback、worker 名称和 train/eval process/event 状态；独立 watcher 只监听新增事件并立即退出报警。

## Root-cause Evidence
| ID | Status | Evidence Summary |
|----|--------|------------------|
| A | Confirmed（主因） | 主日志在全局 step/episode 上限到达后设置 180s 收尾，随后集中重启 pending workers；`synchron.py` 在该路径不等待单个 SOFA step 失败，直接重启所有未返回结果的 worker。 |
| B | Rejected（作为批量重启主因） | A run 全部 worker 日志未出现 `Killing sofa because of timeout` 或 SimError；heatup/explore/eval 均持续完成 episode，排除环境初始化失败作为主导机制。 |
| C | Confirmed（关闭缺陷，次因） | `.dbg` pre-fix lines 1–2：process/event 均为 None，未初始化 close 可稳定复现 AttributeError；会中断干净关闭，但不修改 replay transition。 |
| D | Rejected（作为直接触发） | 128 CPU cores，采样时 SOFA 合计约 77 cores，内存长期有数百 GiB 可用；无线程/内存耗尽触发证据。高线程数可能影响速度，但不是 180s 强制重启的来源。 |
| E | Rejected | 集中重启发生在 heatup/explore/evaluate 的采样结果等待路径，不是 network/replay update；更新/探索比仍约 0.5。 |

根因结论：主要是**批次采样同步与 180 秒收尾策略**。当全局 100-episode 目标达成时，仍在长 episode 中的 worker 只有 180 秒返回；一个 200 步 SOFA episode 在该负载下可远超 180 秒，于是健康但较慢的 worker 被强制重启，未完成 episode 被丢弃。关闭判空缺陷进一步造成清理异常和孤儿，但不是采样超时的起点。

## Close Fix and Post-fix Verification
- 最小修复：`_close_sofa_process()` 在 `_sofa_process is None` 时直接 return；活跃 SOFA 的 event/join/kill/cleanup 流程不变。
- Pre-fix：独立复现中 process=None、event=None，首次 close 稳定抛 `AttributeError`（原 pre-fix log lines 1–2，已在上文记录）。
- Post-fix：同一独立复现连续调用 close 两次均通过，`.dbg/trae-debug-log-worker-timeout.ndjson` line 1 记录 `error=null`；Python 编译与 diff check 通过。
- 新 spawn 的 worker 会自动加载判空保护；当前主 trainer 无需因此重启。保留其他埋点与 Debug Server，等待用户确认，不提前清理。

## Verification Conclusion
关闭判空缺陷已完成最小修复和 post-fix 单元验证。采样 180 秒策略是批量 worker 重启主因，本轮只定位，未在 A 运行中修改；是否调整该策略需另行 A/B，避免改变当前基线口径。
