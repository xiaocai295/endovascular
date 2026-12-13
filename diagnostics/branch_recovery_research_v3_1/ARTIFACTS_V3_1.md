# V3.1 / E1b 产物索引

研究目录：`diagnostics/branch_recovery_research_v3_1`
冻结参照：V3 `diagnostics/branch_recovery_research_v3`（未改动）
远端归档包：`artifacts_v3_1.tar.gz`（`results/` 与 `logs/`，8.9 MB）

## 小型可审查文件（summary/）

- `e1b_vs_e1.json`：四组 E1b 与对应 E1 归档的逐项对比
  （停止原因、步数、弧长、目标距离、release/denied/entry 事件、候选计数、动作序列哈希）；
- `candidates_v3_1_e1b.json` / `.csv`：候选计划、开始、评价、接受、拒绝、
  仅运输、中断、裁剪、未执行、开始未评价的分项统计。

## 原始运行（results/v31_e1b_*）

每个目录含：`run_nav.json`、`actions.csv`、`safety_trace.csv`、
`entry_states.jsonl`、`entry_eval.json`、`research_events.jsonl`、
`research_manifest.json`、`research_versions.json`、`consistency.json`、
`heartbeat.jsonl`、`health.jsonl`、`timing.json`、`code_snapshot.tar.gz`、
`progress.json/.npz`、`run_nav.npz`。

- `v31_e1b_b137`：无前缀全程；验证 J2 第 189 步不再 `push_not_clear` 误回撤；
- `v31_e1b_b49_B`：前缀 `b49_B_s140`；J1 第 142 步为真实竞争支捕获（b155 深度 2.232、d 0.182、inside=True）；
- `v31_e1b_b22_B`：前缀 `b22_B_s280`；第 409 步目标支进入确认，目标距离 5.145；
- `v31_e1b_b116_B`：前缀 `b116_B_s208`；第 296 步进入确认，296→316 弧长 +1.193 mm；
- `resource_samples_v3_1_e1b.csv`：资源采样（仅监控进程自身行）；
- `offline_v3_1_tests.json`：离线测试 26/26。

## 代码与测试

- `research_controller.py`：`E1B` 干预项与 `_v3_push_step`（[L966-L1008]）；
- `tests/test_research_v3_offline.py`：T01–T40b（含 b137 正例与真实捕获负例）；
- `launch/start_run.sh`、`launch/batch_v3_1_e1b.sh`：批次启动（M2R / E1B，wall 720 min）。

## 报告

- `REPORT_V3_1.md`：本轮收口报告（唯一改动、结果、b137 因果链、b49 捕获证据、
  b22/b116 零回归、候选统计、安全与指纹、最终最小方法建议）。

## 冻结指纹

| 项 | 值 |
|---|---|
| 冻结 v9 controller | `8f77603a497d…` |
| 冻结 v9 runner | `2f6f17a16fd6…` |
| 研究控制器 | `a61ffcf7ee56…` |
| 策略哈希 b137 / b49_B / b22_B / b116_B | `cbdeab61e2d6` / `cfa9efcc16f6` / `d89262f5be66` / `bfb70cb45236` |
| 前缀 sha b49_B / b22_B / b116_B | `36cca027ea28…` / `11902ff67c8f…` / `c27e8c7e288e…` |

## 与 V3 的关系

- V3 目录、V3 原始产物、v1/v2 归档均未修改、未覆盖；
- 本轮只新增 `E1B`（push 相位使用与 approach2 相同的前向权限）；
- `roll` 的严格门控保留（决策：不新增机制），b137 记为几何/机械失败。
