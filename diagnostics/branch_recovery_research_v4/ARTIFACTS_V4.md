# V4 产物清单（ARTIFACTS_V4）

所有路径相对 `diagnostics/branch_recovery_research_v4/`。

## 1. 目录结构

```
audit/        第一阶段审计（源码/归档/首次分歧/候选起点）
controller/   V4 控制器与观测层
tests/        离线正负向测试
tools/        指纹/前缀/一致性/候选/分析/守护/资源采样/状态
launch/       单次启动、批次启动、批次 spec
prefixes/     真实动作前缀（b137_s188 等）
results/      每组真实物理运行（原始归档 + V4 事件 + 分析）
summary/      汇总产物（离线测试、缺陷状态、候选、对照）
logs/         运行日志/守护日志/资源日志
```

## 2. 文档

| 文件 | 内容 |
|---|---|
| `audit/AUDIT_REPORT.md` | 第一阶段完整审计（Git/入口/继承/指纹/归档/首次分歧/17 项缺陷摘要） |
| `audit/b137_causal_report.md` | b137 因果定位（首次分歧、v9 成功机制、V3.1 失败链、Q1） |
| `audit/b137_first_divergence.json` | 三组运行首次分歧的结构化证据 |
| `audit/b137_aligned_trace.csv` | 逐控制步对齐轨迹（424 步 × 3 组） |
| `audit/reapproach_candidate_starts.csv` | v3 五场景 35 个候选的起点空间状态（§7.2/Q3） |
| `audit/gate1_failure_rev1.md` | 批次 1 rev1 失败分析（回撤预算截断）与 rev2 修复依据 |
| `audit/gate1_result.md` | 批次 1 rev2 结论：C1 完整到达、C3 真实捕获+预算耗尽 |
| `audit/gate3_failure_rev2.md` | 批次 3 rev2 失败：b116-B 未重接近即滚转、b22-B REALIGN 递归 SIGABRT 与 rev3 修复 |
| `REPORT_V4.md` | 最终报告：批次 1–4 结果、失败链、9 项缺陷、Q1–Q7、四级验收、批次 5 未执行声明 |
| `STATE_MACHINE_CONTRACT.md` | 状态、进入/退出条件、唯一控制权、确认帧、预算 |
| `ACTION_PERMISSION_CONTRACT.md` | 三值逻辑与六类动作权限 |
| `CODE_CLEANUP.md` | 清理/替代关系与依赖审计 |
| `EXPERIMENT_PROTOCOL.md` | 批次顺序、闸门、停止条件、资源与验收 |
| `METHOD_V4.md` | 方法定义、参数、证据映射 |
| `ARTIFACTS_V4.md` | 本文件 |

## 3. 控制器与入口

| 文件 | 作用 |
|---|---|
| `controller/v4_controller.py` | `V4Controller` + `ActionPermission` + 三值 `Obs` |
| `controller/v4_monitor.py` | 只读观测包装（完整性、深度可信度、快速穿越累计） |
| `runner_v4.py` | 运行入口（替换控制器符号、注入真实旋转反馈、写 `v4_versions.json`） |

## 4. 工具

| 文件 | 作用 |
|---|---|
| `tools/make_prefix_v4.py` | 从真实归档构建前缀（显式 pre/post 接管状态） |
| `tools/fingerprints_v4.py` | 静态策略指纹（C0–C3 各不相同；跨任务算法哈希一致） |
| `tools/check_consistency_v4.py` | 运行一致性（前缀、指纹、动作、候选生命周期、账本） |
| `tools/candidate_summary_v4.py` | 候选生命周期与响应汇总 |
| `tools/analyze_v4.py` | 单运行分析 + 严格持续恢复认证（20 步窗口） |
| `tools/compare_methods_v4.py` | C0（v9）与 V4 各干预对照 |
| `tools/check_gate_v4.py` | 批次 1 闸门（G1–G6） |
| `tools/status_v4.py` | 运行状态一览 |
| `tools/finalize_v4.py` | 批量收口（分析/一致性/候选汇总） |
| `tools/watch_v4.py` | PID/心跳/STOP 守护 |
| `tools/resource_monitor_v4.py` | 按 PID/进程树采样资源 |

## 5. 测试与汇总

| 文件 | 状态 |
|---|---|
| `tests/test_v4_offline.py` | 37 项离线测试 |
| `summary/offline_tests.json` | 37/37 PASS（含负向测试与真实前缀观测回放） |
| `summary/defect_status.json` | 17 项源码缺陷状态与证据 |
| `summary/candidates_v4.json/.csv` | 待真实运行生成 |
| `summary/analysis_index_v4.json` | 待真实运行生成 |
| `summary/compare_methods.csv/.json` | 待真实运行生成 |
| `summary/fingerprints.json` | 各干预/任务/前缀的策略指纹 |

## 6. 真实运行归档

每组运行目录包含：
`run_nav.json`、`actions.csv`、`safety_trace.csv`、`entry_states.jsonl`、
`heartbeat.jsonl`、`health.jsonl`、`run_meta.json`、`versions.json`、
`v4_events.jsonl`、`v4_manifest.json`、`v4_versions.json`、
`consistency_v4.json`、`analysis_v4.json`、`gate_batch1.json`（批次 1）。

批次 1（b137 前缀 188）：
- rev1（预算 6.0 mm）：`b1f_c1_b137_s188`、`b1f_c3_b137_s188` — 均已
  `v4_retract_budget:J2` 提前停止，作为失败证据保留（`audit/gate1_failure_rev1.md`）；
- rev2（预算 24.0 mm）：`b1g_c1_b137_s188` — **完整到达**（433 步，G0–G7 全过）；
  `b1g_c3_b137_s188` — b48 真实捕获后预算耗尽停止（`audit/gate1_result.md`）。

批次 2（完整冷启动，C1）：
- `b2_c1_b137_full`（436 步到达）、`b2_c1_b75_full`（444 步到达）。

批次 3（已知局部成功，C1）：
- rev2：`b3_c1_b116_B`（搜索耗尽）、`b3_c1_b22_B`（递归 SIGABRT，失败证据保留）；
- rev3：`b3b_c1_b116_B` — **局部成功保持**（238 退出、297 三帧确认、20 步
  strict sustained CERTIFIED，`max_nav_steps` 371 与 v3.1 一致）；
  `b3b_c1_b22_B` — 310 退出后在 341 被合计预算误停；
- rev4：`b3c_c1_b22_B` — 310/353 两次退出，353 重新接近被 24mm 界误停（记账混用）；
- rev5：`b3d_c1_b22_B` — 捕获记账修复后仍失败（退出后直线重接近反复进入 b41，
  4 次捕获/3 次退出，441 步上限）；失败链见 `audit/gate3_failure_rev2.md` §5。

批次 4（困难状态，C1）：
- `b4_c1_b116_A` — **真实恢复**（303 三帧确认，持续认证 CERTIFIED）；
- `b4_c1_b22_A`、`b4_c1_b49_B`、`b4_c1_b131_J` — 未突破，均到步数上限；
  `b4_c1_b22_A` 存在前缀接管后帧失配（post_tip_err 0.176 mm），一致性 FAIL。

批次 5（六路径统一完整导航）：**未执行**（按用户决定收口；见 `REPORT_V4.md` §10）。

早期冒烟/中止运行（`_smoke*`、`b1_*`、`b1b_*`、`b1c_*`、`b1d_*`、`b1e_*`）保留为过程证据；
它们用于验证启动/前缀/归档链路，不作为方法结论。

批次 spec 与启动器：`launch/spec_batch2.txt` … `launch/spec_batch5.txt`、
`launch/batch_v4.sh`（逐个启动 + 存活校验 + 最多 1 次重试）。

## 7. 复现

```bash
cd diagnostics/branch_recovery_research_v4
source ../../activate.sh
python tests/test_v4_offline.py
python tools/make_prefix_v4.py --run-dir ../unified_long_range_navigation_v1/results/final_b137_b3_v9 \
    --steps 188 --out prefixes/b137_s188.json
bash launch/start_run_v4.sh C3 <task> prefixes/b137_s188.json results/<tag> 450 720 <tag>
python tools/check_consistency_v4.py --run-dir results/<tag>
python tools/analyze_v4.py --root results/<tag>
python tools/check_gate_v4.py --run-dir results/<tag>
```
