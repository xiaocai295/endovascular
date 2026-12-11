# 原始产物归档（artifacts_v2.tar.gz）

仓库 `.gitignore` 忽略 `results/` 与 `logs/`，因此 8 组真实 SOFA 运行的
逐行 CSV/JSONL 不直接进入 Git 历史，全部原始产物打包为：

- `artifacts_v2.tar.gz`（22 MB）
- SHA256：`ece97fb9dcfd9f759bb7045608b230e525a23ef12d1f5bf25b853ffed7eb40d7`

内容：

| 目录 | 说明 |
|---|---|
| `results/v2_b116_M2R` | b116-B / M2-R |
| `results/v2_b116_M2R_FLIP` | b116-B / M2-R-flip |
| `results/v2_b116_M2R_GEOMETRY` | b116-B / M2-R-geometry |
| `results/v2_b116_M2R_SUPPORT` | b116-B / M2-R-support |
| `results/v2_b22_*` | b22-B 四变体 |
| `results/smoke_m2r_s6` | 6 步前缀 + 2 步真实接管冒烟 |
| `results/_aborted_v2_prelaunch/` | 因源码指纹修正主动停止的早期批次（保留，未删除） |
| `results/resource_samples_v2.csv` | 8 进程资源采样 |
| `results/status_timeline_v2.log` | 运行状态时间线 |
| `results/offline_v2_tests.json` | 13/13 离线测试结果 |
| `logs/` | 每个运行的 stdout、watchdog、pid |

每个运行目录含：`run_nav.json`、`actions.csv`、`safety_trace.csv`、
`entry_states.jsonl`、`entry_eval.json`、`research_events.jsonl`、
`research_manifest.json`、`research_versions.json`、`analysis.json`、
`consistency.json`、`code_snapshot.tar.gz`、`heartbeat.jsonl`、`versions.json`。

解压：

```bash
cd diagnostics/branch_recovery_research_v2
tar -xzf artifacts_v2.tar.gz
```

小型可审查文件已直接放在 `summary/`，无需解压全部轨迹。
