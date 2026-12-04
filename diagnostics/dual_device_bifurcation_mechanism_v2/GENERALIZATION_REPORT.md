# GENERALIZATION_REPORT — 跨分叉与跨路径迁移验证

状态：**NOT_RUN**

## 原因

1. 计划书 §8.2 要求"正式独立验证任务必须在控制器及全局参数冻结之后确定，且未参与参数选择"。
   本轮控制器参数（psi=1.32、push=0.9、回撤 2.5 mm/8 步、确认 4 帧/0.20 mm）是在
   branch_137 J2 上开发/校准的，冻结时间晚于预算分配的临界点。
2. 迁移到 branch_75 / branch_37 需要先解决**任务特定参数**：
   `launch_v2.sh` 硬编码 `--endgame-from 111.0842232882729`（只适用 branch_137，L=119.084），
   以及 `v_open_max_s=57`、`endgame_from_s=80` 等历史绝对弧长参数。
   本轮未完成"L−8 规则"替换与回归，直接换任务 JSON 会构成"未验证迁移"（计划书禁止）。
3. 预算：branch_75 全程 101.46 mm（约 360 步 ≈ 5.5 h）、branch_37 全程 127.7 mm（约 486 步 ≈ 7.5 h），
   均无法在剩余墙钟内完成并与 B/D/TAL 并行。

## 已完成的迁移准备工作（可续跑）

| 项 | 状态 |
|---|---|
| 任务 JSON 复制（`tasks/task_C_branch_75.json`） | 已完成 |
| `branch_state.JunctionStateEvaluator` 与分叉无关（仅用 monitor 几何） | 已实现，无身份分支 |
| 参数只依赖 `R_T / θ_branch / 当前响应` | 已实现；`l_e*` 公式为候选、默认关闭 |
| 待办 | 用 `L−8` 生成 `endgame_from`；`v_open_max_s` 改为相对量；跑 1 条回归确认前缀 |

## 结论

**NOT_RUN**。不得将本轮 branch_137 的结果表述为"跨分叉通用能力"。
