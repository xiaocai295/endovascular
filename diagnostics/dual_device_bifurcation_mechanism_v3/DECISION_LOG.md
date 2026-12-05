# DECISION_LOG — v3 决策记录

| # | 时间 | 决策 | 依据 | 影响 |
|---|---|---|---|---|
| D1 | 2026-12-04 22:5x | 不复用 v2 控制器，全部重写为 v3 独立文件 | as-run SHA 与提交态不一致（`ASRUN_REPRODUCIBILITY_AUDIT.md` §1/§2） | v3 可完整复现；v2 结论只作物理证据 |
| D2 | 23:0x | 竞争支判据改为"绝对+归一化双证据同向" | v2 符号写反；A_phase 11 帧真实误入被漏判 | COMPETITOR 可识别；冲突→UNKNOWN |
| D3 | 23:0x | 缺失观测一律 INVALID | v2 `lead is None → TARGET` 旁路 | fail-safe |
| D4 | 23:1x | 退出阶段锁定 `C*`，不再用"最近竞争支" | 多竞争支场景会替换身份（T10） | 退出证据与进入身份一致 |
| D5 | 23:1x | 四事件链乱序 → 直接失败 | v2 `ordered=False` 仍 `ok=True` | 成功认证无旁路 |
| D6 | 23:2x | 拓扑进度独立维护（不依赖 tal_done） | 正常通过的分叉从未进入 TAL | 前序未通过禁止认证 |
| D7 | 23:2x | 恢复成功后只冷却 40 步，不永久关闭 | 计划书 §4.6 | 再次误入可重新检测 |
| D8 | 23:2x | `_begin` → `_tal_begin` | 与父类 `PracticalController._begin(name,arc,s_w,st)` 签名冲突（T2） | 避免 PRAC 启动即 TypeError |
| D9 | 23:2x | 禁用 legacy L1–L4，改为 TAL 自有 S1_UNLOAD+S2_REALIGN | 历史"成功"run 实际含 16 步 legacy L1；计划书要求无历史恢复旁路 | 动作序列与 L1 逐项对齐以减少行为漂移 |
| D10 | 23:3x | 通用受阻不升级 L2–L4；同区域重复无响应即停止 | 计划书 §11.3（禁止只提高步数上限） | 有界恢复 |
| D11 | 23:3x | Task A 采用 **A_phase 实际动作回放 → 评价器自动交接** | 历史 A_phase 在 194–204 真实进入 b48；回放是可验证的确定性路径 | 交接点由几何证据决定（≤step 201 / depth 2.51） |
| D12 | 23:3x | 交接深度阈值 2.0 mm（3 帧持续） | 浅口接触（<1 mm）不构成真实误入；2 mm≈2.5×管腔半径 | 交接发生在 step 201，退出难度真实 |
| D13 | 23:3x | S1_EXIT 预算 4×2.5 mm=10 mm，2 次构型调整 | 计划书建议 7.5–10 mm；A_phase 的 2.64 mm 回撤无深度响应，需要调整而非盲目加长 | 有界、可解释 |
| D14 | 23:4x | Task B 预算 550 步 / 650 min | 历史 405 步≈8.56 h；550 步留出余量 | 覆盖完整 119.084 mm |
| D15 | 23:4x | 监控用 `heartbeat.json`（每控制步）为主心跳 | v2 因 progress 5 步落盘误杀 4.4 进程小时 | 不再用"采样 step 不变"判死 |
| D16 | 23:4x | `legacy_calls.wrong_branch` 与 `legacy_effective_total` 分开报告 | 前者是父类询问被拒（正常），后者才表示 legacy 真正接管 | 控制权审计口径清晰 |

| D17 | 01:05 | B 第一版在 step 92 后与冻结 S0 分叉（推进锚未清空）→ 优雅停止并重跑 `B_full_b137_r2` | F-4；动作序列正确但副作用状态未对齐 | 重跑后 B2 与 D2_goal 逐位一致 |
| D18 | 01:17 | A 第一版（83e479db）停止，用 8b1458e2 全量重跑 | 满足"同一控制器版本"验收 | A1 保留为回放等价性证据（112 步） |
| D19 | 01:20 | 回放循环内加入 STOP/中断检查 | F-8（A1 不响应 STOP） | 后续 run 可优雅停止 |
| D20 | 04:5x | A2 交接点由 v3 评价器判定，不按固定 step/坐标 | 连续 3 帧 COMPETITOR 且 b48 深度≥2.0（`comp_frames=3`,`err_enter_depth_mm=2.0`） | `competitor_entered` step=201（窗口 199–201）、b48 depth 2.511、回放偏差 0.0000 mm；`controller_handoff` 同进程 |
| D21 | 04:5x | B2 J2 判为 `local_recovery` 而非错误分支恢复 | 评价器全程未出现 COMPETITOR（b48 depth=0、d=2.41），属方向偏离/受阻 | `tal_success kind=local_recovery` trials=2 depth 5.181；链 `t_enter_target=179 ≤ 208` |
| D22 | 07:5x | 第三槽位用于 A3（v3.1 `cath_support`）而非 branch_75 跨路径 | A2 已实证退出无响应（F-10）；本轮最高优先级是真实错误支退出 | 用同一 A_phase 回放、同一交接判据，仅改退出调整动作 |
| D23 | 08:0x | B2 的 J3 失败不做"换参重跑" | 与 A2 同型（F-12），重跑 v3 只会重复同一物理失效 | 保留 B2 为 `PARTIALLY_VERIFIED`，将结论用于 v3.1 的机制对照 |
| D24 | 11:0x | 不再追加 v3.2/第四槽位；本轮结论冻结 | A3 已证明三种动作机制均无法使尖端离开 b48（材料动 1.3–1.6 mm、尖端 <0.25 mm）；继续调 `exit_*` 属参数搜索 | 如实记录 FAILED；剩余时间用于归档、交叉核对与报告 |
