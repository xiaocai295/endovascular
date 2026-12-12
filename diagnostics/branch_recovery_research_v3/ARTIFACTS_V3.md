# V3 产物索引

## 小型可审查文件（summary/）

- `failure_causal_trace_b22.csv`、`failure_causal_trace_b116.csv`：
  b22 365–412 / b116 268–298 逐决策步因果表；
- `failure_causal_b22.json`、`failure_causal_b116.json`：负弧长来源分解；
- `entry_eval_v3_b22_M2R.json`、`entry_eval_v3_b116_M2R.json`：
  V3 重评价（含 `sustained_progress`，原 `entry_eval.json` 未覆盖）；
- `offline_v3_tests.json`：24 项离线测试；
- `analysis_v3_*.json`：每组七项局部指标；
- `compare_interventions.json/.csv`：E0–E5 对比；
- `candidate_actions.csv`、`candidate_summary.json`：候选分项统计；
- `consistency_v3_*.json`：每组一致性检查；
- `fingerprints.json`：源码/前缀/冻结物理指纹；
- `resource_samples_v3.csv`：资源采样。

## 原始运行（results/）

每个 `v3_*` 目录含：`run_nav.json`、`actions.csv`、`safety_trace.csv`、
`entry_states.jsonl`、`entry_eval.json`、`research_events.jsonl`、
`research_manifest.json`、`research_versions.json`、`consistency.json`、
`heartbeat.jsonl`、`health.jsonl`、`timing.json`、`code_snapshot.tar.gz`。

- `v3_b22_E0` / `v3_b22_E0R`：V2 兼容对照（重复）；
- `v3_b22_E1` / `v3_b22_E1R`：状态机修复（重复）；
- `v3_b22_E2`：低速持续推进；
- `v3_b22_E3`：固定导管轴向位置 + 低速推进；
- `v3_b116_E0`：b116 V2 兼容对照；
- `v3_b116_E1`：b116 修复回归；
- 回归批次：`v3_reg_b116_A`、`v3_reg_b22_A`、`v3_reg_b49_B`、
  `v3_reg_b131_J`、`v3_full_b137`、`v3_full_b75`、`v3_full_b22`、
  `v3_full_b116`（全部 E1；结果见 REPORT_V3 第 8 节）；
- `smoke_v3_s6`：真实短程烟测；
- `_aborted_v3_prelaunch`：因源码证据字段在启动后修改而主动停止的
  早期批次，不作为科学结果。

## 报告

- `REPORT_V3.md`：最终报告（D31–D38、方法、结果、建议）；
- `REPORT_CAUSAL_V3.md`：b22/b116 逐步因果报告；
- `README_V3.md`：目录与运行说明。
