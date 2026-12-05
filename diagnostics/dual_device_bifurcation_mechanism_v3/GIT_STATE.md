# GIT_STATE — 版本与工作区状态

## 1. 起始状态（2026-12-04 22:52）

```text
HEAD    = 7e7e0467268cb4f61bd9039615823a55e40763d3
branch  = main
worktree= clean（git status --short 无输出）
```

历史提交（最近 8 条）：

```text
7e7e046 chore(diag): 归档 v2 四个正式 run 的 run 级证据（含 tal_events/versions_v2）
e555e23 feat(tal): 双器械分叉 v2 — 历史恢复隔离修复、19 项离线回归、2x2 小回撤消融、修复版 TAL 真实闭环
97ffd47 feat(mech): 双器械分叉机制 v1 — 支撑/回撤/滚转消融
dacc832 feat(nav): branch_137 固定目标到达 — J1/J2/J3 全通过
c06269f feat(nav): 长程导航 v2 — J2 首次真实通过
d366c42 feat(nav): 实用长程导航 v1 — J1 首次真实通过
d221f15 chore(diag): 归档多路径长程导航 v1 的冒烟与资源快照产物
d42645f feat(nav): 分叉耦合控制 v1 — J1 失效机制定位、确定性修复与受控物理实验
```

## 2. 本轮改动范围

- **只新增** `diagnostics/dual_device_bifurcation_mechanism_v3/` 下的文件；
- 未修改任何历史目录（v1/v2/v3 practical）源码、任务、物理配置与产物；
- 未修改冻结物理：`simplified_sphere_line_v1`、dt=0.003×44、LCP 1e-4/3000、
  contact 0.02 / alarm 0.5、B 型 R1.0/72°、−0.02 mm 安全容差、181 848 面网格；
- 未执行 `git reset --hard` / 强制 checkout / `git clean`；
- **未提交、未推送**（按要求）。

## 3. as-run 源码快照

正式 run 启动时 `versions_v3.json` 记录自有模块与 13 个继承模块的 SHA256。
另外把 A/B 两轮实际运行的源码复制到：

```text
code_snapshot/asrun_A_B/
├── tal_controller_v3.py   83e479dbadd1e1ca…  (= A/B versions_v3.json 记录值)
├── branch_state_v3.py     6f0199b77f8f9d4d…
├── runner_mech_v3.py      8c4530406d58d4db…
├── monitor_v3.py          1790d6f0653bbf06…
├── tal_b137_full.json     17fa3f1782133a59…
├── tal_wrong_exit.json    6657f63ac1c4a692…
└── task_A_branch_137.json 897e4f6e2c80a3b6…
```

说明：A/B 启动后对 `runner_mech_v3.py` 做了一次**只影响后续 run** 的补丁
（handoff 模式也写 `tal_cfg`/`legacy_isolation` 到 `versions_v3.json`）。
A/B 的 as-run 版本以 `code_snapshot/asrun_A_B/` 与各自的 `versions_v3.json` 为准；
后续 run（Slot 3 等）使用工作区当前版本，其 SHA 由各自的 `versions_v3.json` 记录。

## 4. 未跟踪文件

`diagnostics/dual_device_bifurcation_mechanism_v3/**` 全部为新增未跟踪文件
（与 v1/v2 的做法一致：先产出证据，再由用户决定是否提交）。

## 5. 最终状态（2026-12-05 11:1x，本轮结束）

```text
HEAD            7e7e0467268cb4f61bd9039615823a55e40763d3（与起始相同，未提交）
git status -s   ?? diagnostics/dual_device_bifurcation_mechanism_v3/
其他改动        无（冻结公共模块未改；物理/器械/碰撞/dt/LCP/安全容差/参考路径/目标未改）
```

- 本轮所有新代码与产物均在 `diagnostics/dual_device_bifurcation_mechanism_v3/`：
  - `controllers/tal_controller_v3.py`（v3，A2/B2 as-run `8b1458e2`）
  - `controllers/tal_controller_v31.py`（v3.1 单因素，A3 as-run `59be35a2`）
  - `runner_mech_v3.py` / `runner_mech_v31.py`、`launch_v3.sh` / `launch_v31.sh`
  - `tests/test_v3_regression.py`（23 项）、`tests/test_v31_exit_adjust.py`（7 项）
  - `scripts/monitor_v3.py`（F-11 修复：`runner_mech_v3` 前缀匹配）
- as-run 快照：`code_snapshot/asrun_A_B/`（A1/B1，`83e479db`）、
  `code_snapshot/asrun_B2/`（B2，`8b1458e2`）、
  `code_snapshot/asrun_A3_v31/`（A3，`59be35a2`）。
- 未清理的保留证据：`runs/A_wrong_exit_b137`（A1）、`runs/B_full_b137`（B1）、
  `runs/_aborted/A_v31_monitor_pid_bug_41steps`（F-11 误停）。
- 已清理：`runs/_t20`（T20 版本记录测试的临时产物，16 KB；测试断言在
  `OFFLINE_REGRESSION_REPORT.md`）。
- 无遗留 SOFA / monitor 进程（最终 `ps` 检查为空）。

## 6. 第二轮新增（研究范围修正后，2026-12-05 下午）

```text
controllers/tal_controller_v32.py   v3.2：S1_EXIT 记账/顺序修复（F1–F4）
controllers/tal_controller_v33.py   v3.3：接近段早期偏离/过冲识别 + 可选 pause 守卫
runner_mech_v32.py / runner_mech_v33.py
launch_v32.sh / launch_v33.sh
configs/tal_shallow_exit_v32.json
tests/test_v32_accounting.py        7 项（含 v3.1 对照）
tests/test_v33_guide.py             7 项（B2/D2_goal 记录重放）
analysis/j3_approach_compare_v32.py + .json   J3 接近段对比
ROUND2_REPORT.md                    本轮 P0/P1 执行记录
```

- 运行：`runs/A_shallow_exit_b137_v32`（v3.2 浅层真实退出，见 `ROUND2_REPORT.md` §4）。
- 新增代码均不改冻结物理/器械/安全容差/参考路径/目标，且
  `guide_pause_guard` 默认关闭（未真实验证前不改变已验证行为）。
