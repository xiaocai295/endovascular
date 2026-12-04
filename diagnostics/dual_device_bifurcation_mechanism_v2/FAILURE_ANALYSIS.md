# FAILURE_ANALYSIS — v2 失败案例与根因

---

## F-1（严重，已修复）TAL 状态机入口 `_begin` 与父类 PRAC 方法重名

| 项 | 内容 |
|---|---|
| 现象 | `V2_TAL` 在 step 106（arc 59.35，J1 邻域）抛 `TypeError: _begin() takes 4 positional arguments but 5 were given`，run 以 `exception:TypeError` 终止 |
| 根因 | `TALController._begin(self, st, js, reason)` 覆盖了 `PracticalController._begin(self, name, arc, s_w, st)`；PRAC 在 J1 前 8 mm 启动准备协议时调用父类 `_begin` → 参数个数不匹配 |
| 为什么离线测试没发现 | 19 项测试只驱动 `_trigger/_confirm/_tal_step` 与 `_j2_start`，**没有走 S0 的 PRAC 路径**（v1 也踩过同一坑：`_begin` → `_fsm_begin`） |
| 修复 | 重命名为 `_tal_begin`；新增 **T17**：连续 5 步调用 `ctrl.step()`（真实 S0 链）必须返回合法 action |
| 证据 | `tests/test_v2_regression.py` T17；`logs/V2_TAL.log` traceback |
| 残留 | 该 run 的 106 步记录保留为失败样本，不作为 TAL 验证结果 |

## F-2（严重，已修复）监控脚本用 `(mode, step)` 判重复动作，误杀正常运行

| 项 | 内容 |
|---|---|
| 现象 | `V2_B` / `V2_D` 在 step 121（arc 62.73，J1 creep）被写 STOP，`stop_reason=interrupted` |
| 根因 | v2 monitor 的"重复无效动作"签名取 `(mode, step)`，而 `progress.json` **每 5 步才落盘一次**；J1 creep 单步约 50–100 s，6 分钟内 step 可能不更新 → 12 次采样即误判 |
| 修复 | 签名改为 `(mode, step, arc)`；阈值 12 → **40 次采样**；心跳改为 `max(progress step 变化时间, progress.json mtime)`；且"无心跳 >1200 s"才允许判重复 |
| 证据 | `runs/V2_B/STOP` 内容 `repeated_action_sig=('prac[J1]:creep', 116)`；`logs/monitor_v2.log` |
| 残留 | 两个 run 的 123 步记录保留为失败样本 |

## F-3（数据口径，已修正）v1 试验标签错位与增量不闭合

见 `DATA_CORRECTION_REPORT.md`：
- 标签整体错位一组（`jam_baseline` 实为 C 组滚转+推进）；
- 支撑曲线横坐标误用段末露出量；
- 整窗与分项差 0.298 mm → 实为零动作步 0.4966 mm + 采样边界差（逐步归属后残差 1.7e-5）；
- `steps=0`、安全窗口用弧长筛选 → 已改为真实环境步号与时间窗口。

## F-4（设计缺陷，已修复）v1 的历史恢复隔离从未生效

| 项 | 内容 |
|---|---|
| 现象 | v1 `FSM_b137` 声称已关闭历史 J2/J3 恢复，实际 `j2_names=('J2','J3')` |
| 根因 | `controller_v3.py:100-120` 的 `j2` 形参**从未被读取**；恢复配置只由 `J2_DEFAULTS + jx["J2"]` 决定；v1 的 `setdefault("j2", ...)` 又被 runner 的显式传参覆盖 |
| 修复 | `jx["J2"]={"names": (), "plan": "off"}` + 三重断言 + `_j2_start` 抛错 |
| 证据 | `CONTROL_OWNERSHIP_AUDIT.md` §2；T1/T1b |

## F-5（v1 遗留，本轮未修）SOFA 单步耗时随接触规模上升

- 实测：前 100 步约 44–50 s/步，J1/J2 段 74–100 s/步，末段可达 118 s。
- 影响：300 步 run 需 4.5–5.5 h；本轮据此设定 `max_wall_min=300/320`。
- 未优化（计划书禁止未经等价性验证的性能改动）。

## F-6（已记录，未修复）监控的"全部结束即退出"判定被残留目录卡住

- 现象：`V2_WRONG`（启动即死）与 `V2_TAL2` 目录只有 `launch.pid`、无 `run_nav.json`，
  `monitor_v2.py` 的"全部 run 已归档"条件因此永远不满足，监控不自动退出。
- 影响：仅多一个 30 s 采样的 python 进程（<20 MB），不影响物理运行。
- 修复建议：把"启动即死"的 run 目录写入 `ABORTED` 标记，或按 `launch.pid` 的
  starttime 判定进程已消失超过 N 分钟即视为结束。
- 本轮处置：在全部正式 run 结束后手动停止监控（PID 精确匹配，未按名称 kill）。

---

## 本轮运行清单（含失败样本）

| run | stop_reason | 步 | arc | 用途 |
|---|---|---|---|---|
| `V2_smoke` | `max_nav_steps` | 6 | 4.06 | 入口/版本记录冒烟（通过） |
| `V2_B` | `interrupted`（F-2 误杀） | 123 | 62.73 | 失败样本，不采用 |
| `V2_D` | `interrupted`（F-2 误杀） | 123 | 62.73 | 失败样本，不采用 |
| `V2_TAL` | `exception:TypeError`（F-1） | 106 | 59.35 | 失败样本，不采用 |
| `V2_B2` | 见 `MECHANISM_ABLATION_REPORT.md` | — | — | 正式 B 组 |
| `V2_D2` | 同上 | — | — | 正式 D 组 |
| `V2_TAL2` | 见 `FSM_PHYSICAL_VALIDATION.md` | — | — | 修复版 TAL 验证 |
