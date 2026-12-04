# GIT_STATE — v2 Git 状态与写入范围

## 1. 起始状态

```text
HEAD    : 97ffd47d0d93f82e6c1eb036d598d9b3aba3ce59   (main)
说明    : v1 产物已由用户提交（feat(mech): 双器械分叉机制 v1 ...）
工作区  : 干净（仅本轮新增目录未跟踪）
```

## 2. 本轮写入范围

仅 `diagnostics/dual_device_bifurcation_mechanism_v2/`：

| 类别 | 文件 |
|---|---|
| 控制器 | `controllers/{branch_state,tal_controller,ablation_controller}.py` |
| 入口 | `runner_mech_v2.py`、`launch_v2.sh` |
| 监控 | `scripts/monitor_v2.py` |
| 配置 | `configs/{plan_B_smallretract,plan_D_smallretract_roll,tal_J2,tal_wrongbranch}.json` |
| 任务 | `tasks/task_A_branch_137.json`（与 v1 逐字节相同）、`tasks/task_C_branch_75.json`（未使用） |
| 分析 | `analysis/{rebuild_mech_summary,analyze_tal,analyze_ablation_v2}.py` |
| 测试 | `tests/test_v2_regression.py`（19 项） |
| 报告 | `REPORT.md` 等 12 份 |

**未修改**任何已跟踪文件；v1 及更早目录未改动一个字节。

## 3. 未推送

按计划书 §2.3：不自动提交、不推送。

## 4. 指纹

`code_snapshot/`（本轮源码副本）+ `code_snapshot/INHERITED_SHA256.txt`（13 个继承模块）
+ `SHA256SUMS.txt`（57 项）；每 run 另有 `runs/*/versions_v2.json`。
