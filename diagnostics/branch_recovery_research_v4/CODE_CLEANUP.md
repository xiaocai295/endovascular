# V4 代码清理与替代关系（CODE_CLEANUP）

原则：V4 是独立研究目录；不修改、不删除任何历史归档或冻结代码。
“删除”指**不进入 V4 正式运行主线**，历史版本仍保留用于复现。

## 1. 依赖审计（删除/移出前完成）

| 被清理对象 | 调用方 | V4 是否依赖 | 处理 |
|---|---|---|---|
| `research_controller.ResearchController` | v3.1 runner/tests/tools | 否 | 保留在 v3.1；V4 不继承 |
| `M2RController` / `M2RGeometry` / `M2RSupport` | v3.1 runner | 否 | 保留为历史；Support 仅保留为独立诊断方向 |
| `V3_INTERVENTIONS` E0–E5 | v3/v3.1 launch | 否 | V4 用 C0–C3 四个显式配置替代 |
| `_entry_confirm` 双计数器 | v3.1 控制器 | 否 | V4 单一 `_entry_count` |
| `compat_v2` 分支 | v3.1 控制器 | 否 | V4 无兼容分支；C0 用直通实现 |
| 候选动作记忆 `_m2_mem` | v3.1 控制器 | 否 | V4 无动作记忆；候选只按真实执行记录 |
| `_m2r_make_cath_plan`（支撑/轴向调整混入推进） | v3.1 控制器 | 否 | V4 主控制器不含轴向支撑计划 |
| `check_consistency.py`（null PASS） | v3.1 tools | 否 | 由 `tools/check_consistency_v4.py` 替代 |
| 资源监控按目录前缀采集 | v3.1 tools | 否 | 由 `tools/resource_monitor_v4.py`（PID/pgid）替代 |
| `_entry_sustained`（M2R 路径不可达） | v3.1 控制器 | 否 | V4 用严格持续恢复认证（analyze_v4）替代 |

## 2. 被移除的失效/重复逻辑（相对 v3.1 主线）

1. **E0/E1/E1b/E2/E3/E4/E5 兼容分支**：从未全部使用（E4/E5 无 launch），
   且策略哈希相同（§10.1 缺陷）。V4 改为单一控制器 + 4 个显式消融配置：
   - C0：冻结 v9 直通（`passthrough=True`，用于回归对照）；
   - C1：统一状态 + 动作权限（释放/退出语义修复），保留 v9 恢复行为；
   - C2：C1 + 重新接近/选支阶段分离；
   - C3：C2 + 有界连续评价 + 粗到细细化（最终方法）。
2. **重复进入确认计数**：父类 `entry_ok` 与研究层 `_entry_frames` 并存 →
   V4 只保留 `entry_frames/entry_obs`，以 `control_step` 为观测编号。
3. **重复前向权限**：`push`（capture 门控）与 `approach2`（strict clear）
   → V4 只有 `ActionPermission.forward`。
4. **重复滚转增益计算**：v3.1 同时维护 `err0`、`post_roll_err`、`g_local`
   与命令积分相位 → V4 只用“滚转前后真实方向误差差 / 有符号真实旋转量”。
5. **候选记忆**：v3.1 `_m2_mem` 依赖近似状态，语义不可审计 → V4 删除。
6. **短窗循环过早拒绝**：固定 3 步 + 0.15 mm 门槛 → V4 有界连续评价
   （最多 4 窗口 / 1.2 mm 试探进给 / 2 个无改善窗口）。
7. **无前缀相位用命令积分**：V4 首个控制步绑定真实旋转参考。
8. **无过度回撤保护**：V4 增加 `max_over_retract_mm=0.60`（无捕获历史）。
9. **8 rad 只约束单轮**：V4 统一账本按分岔累计，动作前预检。
10. **前缀接管误差 null PASS**：V4 manifest 显式 `pre_action/post_action`；
    缺失即 FAIL；无前缀显式 NOT_APPLICABLE。

## 3. 保留（不删除）的历史资产

- 冻结 v9：`unified_long_range_navigation_v1`（反向对照基线）；
- v1/v2/v3/v3.1 全部原始归档、前缀、报告；
- 冻结物理/安全/器械/接口源码；
- `entry_eval.py` 的正式离线到达判据（V4 不修改）；
- `JunctionEntryMonitor`（V4 只做只读包装）。

## 4. 静态检查与测试

| 检查 | 结果 |
|---|---|
| 导入检查（V4 controller/monitor/runner/tools） | 通过 |
| 语法/未定义名（py_compile + 离线实例化） | 通过 |
| 离线正负向测试 | `summary/offline_tests.json`（32/32 PASS） |
| 冻结链源码未被修改 | `git status` 仅新增 V4 目录；冻结链 SHA 由 runner 归档 |
| 历史归档只读 | 未写入任何 v1/v2/v3/v3.1 目录 |

## 5. 替代关系总结

| 旧机制 | 新机制 | 证据 |
|---|---|---|
| `_competitors_clear` 作为 push 门控 | `ActionPermission.forward`（capture 判据） | b137 189 步 |
| 无捕获历史的严格退出 | `RELEASE` 按真实材料卸载完成；严格退出仅用于捕获历史 | b137 195–236 步 |
| 深回撤 40 步 | 有限 8+10 步 + 过度回撤保护 | v31 材料回撤 11.88 mm 但位移 0.24 mm |
| 回撤后立即相位搜索 | `REAPPROACH` → 选支区 → `PROBE` → `REALIGN` | 35/35 候选在选支区外 |
| 3 步固定门槛 | 有界连续多窗口 | v31 0° 候选 +0.034 mm/3 步 |
| 命令积分相位 | 真实旋转参考 | v31 无前缀 21/21 command |
| 单轮 8 rad | 单分岔统一硬预算 | v3.1 候选重建归零 |
