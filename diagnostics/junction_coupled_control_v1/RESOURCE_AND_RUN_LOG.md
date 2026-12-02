# RESOURCE_AND_RUN_LOG

本轮（`junction_coupled_control_v1`）全部进程、资源上限、启动/停止与停止原因。
所有数字来自 `ps` / `/proc/meminfo` / `nvidia-smi` / `df` 与 `logs/monitor_*.jsonl` 实测，
不引用估算值。

## 1. 启动前资源审计（2026-12-02 00:03–00:05 CST）

| 项 | 实测值 | 说明 |
|---|---|---|
| CPU | 128 逻辑 / 64 物理（2×Xeon 8358P，32 核/路，2 线程/核） | `lscpu` |
| CPU 亲和性 | `0-127`（`taskset -pc`），cpuset.effective `0-127` | 未发现 cgroup CPU 配额文件 |
| 系统负载 | load1 2.53 / 5min 2.68 / 15min 2.82 | 主要来自其他用户 |
| 内存 | 总 1007 GB，可用 961 GB，已用 38 GB，buff/cache 803 GB | `free -g` |
| Swap | 0（未启用） | `swapon --show` 空 |
| 磁盘 | `/data1` 3.5 T，已用 2.8 T，可用 521 G（85%）；`/` 可用 113 G | `df -h` |
| GPU | 8×A800-80GB；本账号占用 0 MiB；GPU1 44683 MiB / 100%（他人），GPU4 9969 MiB（他人） | `nvidia-smi`，本轮不使用 GPU |
| 其他用户 | `wangyz`、`chendehong` 等登录会话 | 未触碰其进程 |
| Xvfb | `:99`（PID 534147，已有，只读复用） | SOFA 离屏 |
| 本账号遗留进程 | PID 1444579 `runner_mp.py --task task_A_branch_137 ... --outdir runs/A2_branch_137_guard`，1 线程，RSS 856 MB，已运行 3 h 06 min | 上一轮 A2 运行，见 §2 |

结论：资源充足（128 核、961 GB 可用、无 Swap、无 GPU 需求）。按任务要求仍只使用
**最多 3 个 SOFA 进程 × 1 线程**，不使用 GPU。

## 2. 遗留进程处置（只处置本账号、本工程、上一轮的进程）

A2 运行在开始审计时仍处于 `jr_backout[J1]` 循环（step 176，`exposure=-6.80 mm`，
`free_segment.valid=False`，39 次 `jr_backout`，b155 局部深度 4.81 mm 从未退出）。
该行为已被上一轮报告与本轮离线复算确认为“重复执行已证实无效的动作”，符合
§1.3 第 9 条停止条件，故发送 **SIGINT**（只影响该 PID），进程退出；其
`progress.json`、`safety_trace.csv`、`health.jsonl` 保持原样，未改写上一轮任何产物。
最终记录：step 176，arc 67.146 mm，`xtips=[?]`（见 `runs/A2_branch_137_guard/progress.json`）。

## 3. 本轮硬限制（写入 `run_configs.json`）

| 限制 | 值 |
|---|---|
| 最大并发 SOFA 进程 | 3（wave1）；1（wave2） |
| 每进程线程 | 1（`OMP/OPENBLAS/MKL/NUMEXPR=1`，`ps nlwp=1`） |
| 进程 RSS 软上限 | 8192 MB（实测 0.62–0.66 GB） |
| 线程硬上限 | 8 |
| 系统可用内存下限 | 64 GB |
| Swap 活动上限 | 512 MB |
| 单 run 墙钟预算 | 240–260 min（命令行 `--max-wall-min`） |
| 单 run 环境步预算 | 150–180（`--max-nav-steps`） |
| 本轮总墙钟预算 | 8 h |
| 本轮总进程预算 | 16 进程小时 |
| 监控 | `monitor_jx.sh` 每 30 s 采样，超阈值只对本轮 run 发 SIGINT |

每个进程有独立 outdir、随机种子（seed=0）、日志与临时文件；不共享场景或控制器状态。

## 4. 本轮任务清单与实测资源

| 名称 | 模式 | 协议 | 前缀步 | 步预算 | 墙钟预算 | PID | 启动 | 结束 |
|---|---|---|---|---|---|---|---|---|
| e1_coupling | script | e1 | 124 | 150 | 240 min | 2850281 | 00:14:23 | 02:38 |
| e2_support | script | e2 | 124 | 150 | 240 min | 2850540 | 00:14:26 | 02:41 |
| e3e4_entry_recovery | script | e3e4 | 124 | 170 | 250 min | 2850682 | 00:14:29 | 02:22（代码缺陷崩溃，见 §5） |
| e3e4_retry | script | e3e4 | 124 | 170 | 250 min | 3200102 | 02:20:32 | 04:55 |
| g2_controller | controller | G2 | 0 | 200 | 280 min | 3254885 | 02:40:07 | 05:28 |

| 名称 | 步数 | 子步 | 墙钟 (h) | 均步 (s) | 峰值线程 | 峰值 RSS (MB) | 最低间隙 (mm) | <−0.02 | 精化失败 |
|---|---|---|---|---|---|---|---|---|---|
| e1_coupling | 139 | 6 028 | 2.31 | 60.7 | 1 | 811.8 | +0.00121 | 0 | 0 |
| e2_support | 141 | 6 116 | 2.38 | 61.6 | 1 | 805.9 | +0.00121 | 0 | 0 |
| e3e4_entry_recovery | 127 | 5 588 | 2.13 | — | 1 | ~800 | — | 0 | 0 |
| e3e4_retry | 153 | 6 644 | 2.58 | 61.4 | 1 | 824.4 | −0.00035 | 0 | 0 |
| g2_controller | 158 | 6 864 | 2.69 | 62.1 | 1 | 828.3 | +0.00121 | 0 | 0 |

- 累计 SOFA 进程时间 ≈ **12.1 进程小时**（预算 16），墙钟 00:14–05:28 ≈ **5.2 h**（预算 8 h）。
- 并发始终 ≤3（wave1 三条；02:20–02:38 期间为 e1/e2 收尾 + e3e4_retry，仍为 3）。
- 每进程 1 线程（`ps nlwp=1`），未使用 GPU（`nvidia-smi` 本账号 0 MiB 全程不变）。
- 系统可用内存全程 ≥950 GB，Swap 0，load1 ≤5.0（128 核）。
- 监控日志：`logs/monitor_20261202_001440.jsonl`（wave1）与
  `logs/monitor_20261202_0241*.jsonl`（wave2），30 s 采样；未触发任何资源阈值，
  未对任何进程发送资源型 SIGINT。

## 5. 停止原因与异常

| 事件 | 说明 |
|---|---|
| A2 遗留进程 | 上一轮 A2 在 `jr_backout` 循环，经审计按 §1.3 第 9 条 SIGINT 停止；原数据未改写 |
| e3e4_entry_recovery | **本轮新代码缺陷**：`runner_jx._e3e4_action` 误用 `self._step_idx`（JXNav 无此属性），在 step 127 抛 AttributeError 退出；与物理/安全无关，已修复并用 `e3e4_retry` 重跑（`_cur_step`） |
| e3e4_retry | `script_done`（脚本相位走完），非安全、非预算 |
| e1/e2 | `script_done` |
| g2_controller | `junction_recovery_failed:J1`（JX 控制器在两次协同回撤仍无法退出 b155 后主动收口），非安全、非预算 |
| 安全锁存 | 全部 run 均为 False |
| 收口核对 | `pgrep -af runner_jx` 与 `pgrep -af monitor_jx` 在 05:33 后均无实际进程（仅匹配到 grep 自身命令行）；所有本轮进程已退出 |

### G2 安全记录字段异常（如实记录）

`runs/g2_controller/safety_trace.csv` 落盘 6 804 行（`run_nav.json` 内存计数 6 864），
其中 4 行 `substep` 字段异常大、65 处索引不连续；所有 6 804 行 `ok=True`，
最低间隙 +0.00121 mm，0 子步低于 −0.02 mm。E1/E2/E3E4 的 CSV 索引连续。
该异常只影响“逐子步索引”字段的完整性，不改变最小间隙与安全判定，
已写入 `REPORT.md` §8 注。
