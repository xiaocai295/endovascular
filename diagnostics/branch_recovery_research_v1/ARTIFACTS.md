# 原始产物归档说明（artifacts_v1.tar.gz）

仓库根目录的 `.gitignore` 忽略 `results/` 与 `logs/`，因此原始逐行 CSV/JSONL
不直接进入 Git 历史；全部原始产物打包在本目录的：

- `artifacts_v1.tar.gz`（26 MB，819 个条目）
- SHA256：`19442a2785e0e85235eaf9321be898c11261ce3e3d725d89c8147381f03dd4c0`

内容：

| 目录 | 说明 |
|---|---|
| `results/m1_*`、`results/m2_*` | 第一轮 8 个 M1/M2 实验完整运行目录 |
| `results/m2flip_b116_B_s208` | 第二轮 M2 方向敏感度对照 |
| `results/m3_b22_B_s280` | 第二轮 M3 支撑调整 |
| `results/_aborted_prefix_v1/` | 因接管缺陷主动停止的第一批运行（保留，未删除） |
| `results/_aborted_budget_v2/` | 因预算修正主动停止的第二批运行（保留，未删除） |
| `results/smoke_*` | 前缀回放冒烟运行 |
| `results/compare_*.json` | M1/M2 同初始状态对照 |
| `results/resource_samples*.csv` | 两轮资源采样 |
| `results/status_timeline*.log` | 状态时间线 |
| `results/offline_research_tests.json` | 18/18 离线测试结果 |
| `logs/` | 每个运行的 stdout、watchdog、pid 记录 |

每个运行目录包含：`run_nav.json`、`actions.csv`、`safety_trace.csv`、
`entry_states.jsonl`、`entry_eval.json`、`research_events.jsonl`、
`research_manifest.json`、`research_versions.json`、`analysis.json`、
`code_snapshot.tar.gz`、`heartbeat.jsonl`、`versions.json` 等。

解压：

```bash
cd diagnostics/branch_recovery_research_v1
tar -xzf artifacts_v1.tar.gz
```

解压后即可按 `REPORT.md` §9 的索引复核；`artifacts_v1.tar.gz` 与工作区原始
`results/`、`logs/` 内容一致（仅排除 `__pycache__`/`*.pyc`）。
