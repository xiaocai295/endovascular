# GIT_STATE — 本轮 Git 状态与源码快照

## 1. 起始状态（本轮第一次写入前采集）

```text
HEAD    : dacc8323b8c706137bdd452df437e00fd84c52ed
branch  : main
git diff: 空（无已跟踪文件修改）
status  : 仅未跟踪目录 diagnostics/dual_device_bifurcation_mechanism_v1/
```

`dacc832` = `feat(nav): branch_137 固定目标到达 — J1/J2/J3 全通过，117.223/119.084 mm，距目标 1.974 mm`

## 2. 本轮写入范围

只写本轮目录 `diagnostics/dual_device_bifurcation_mechanism_v1/`：

| 类别 | 文件 |
|---|---|
| 冻结任务 | `tasks/task_A_branch_137.json`（与 v3 逐字节相同，md5 `94e0c87541145dd49af444899a7e9eaf`） |
| 控制器 | `controllers/mech_controller.py`（脚本化局部协议）、`controllers/fsm_controller.py`（统一状态机） |
| 入口 | `runner_mech.py`（复用 runner_v3/runner_mp 的物理与归档，仅换控制器） |
| 启动 | `launch_mech.sh`、`launch_fsm.sh` |
| 监控 | `monitor_mech.sh` |
| 配置 | `configs/plan_support_ladder.json`、`configs/plan_ablation.json`、`configs/plan_ablation2.json` |
| 分析 | `analysis/{geometry_audit,entry_eval,mech_metrics,phase_decomp,summarize_mech}.py` |
| 脚本 | `scripts/{freeze_baseline,prefix_fullcheck}.py` |
| 测试 | `tests/test_fsm_offline.py` |
| 产物 | `frozen_baseline.json`、`runs/`、`logs/`、`analysis/*.json/md/png`、`code_snapshot/`、`SHA256SUMS.txt` |

**未修改**任何已跟踪文件；未修改 `practical_long_range_navigation_v1/v2/v3`、
`multi_path_long_range_validation_v1`、`long_range_dual_nav_v3/v5`、
`brain_first_bifurcation_navigation/candidate_env` 的任何字节。

## 3. 未推送

按任务要求**不自动提交、不推送** GitHub。`git status --short` 应只有本轮目录
（及历史上已存在的未跟踪项）。

## 4. 冻结源码指纹（与 `frozen_baseline.json` 一致）

见 `frozen_baseline.json` 的 `sources`（16 个源文件 SHA256 + git blob）与
`assets`（碰撞网格 / 可视化网格 / branches.json / 参考路径 / manifest）。
