# 方法 V5：证据触发的退出后方向决策（最小差异修复）

## 1. 一句话

V4 rev5 的统一状态机保持不动；只在两处**证据触发的调度点**增加有限新动作：
（F1）同分岔"捕获→认证退出→再次捕获同一竞争支"成立后，下一次退出认证完成时
执行一次 ≤1.32 rad 的有界预对齐滚转再重新接近；（F2）支口浅停滞循环无深度进展时
第 2 轮升级深卸载、第 3 轮显式停机。其余观察、权限、预算、安全、到达判据与 V4 rev5 一致。

## 2. 与 V4 rev5 / v3.1 的关系

| 维度 | V4 rev5 | v3.1 E1b | V5 |
|---|---|---|---|
| 退出后 | 一律 REAPPROACH（REALIGN 不可达） | 每次 exit 后 roll 4 步（1.32 rad）再 approach2 | 无重复再入证据→REAPPROACH（同 rev5）；有证据→预对齐 1.32 rad→REAPPROACH |
| 预对齐触发 | — | 无条件（tdep≤0.25） | 同竞争支重复再入证据（≥1 次捕获→退出→再捕获） |
| 预对齐预算 | — | 父类 roll 相位，无独立账本 | 单分岔滚转账本（8 rad）内，≤2 轮（累计 ≤2.64 rad） |
| 支口浅停滞 | mouth_no_gain 短释放无限循环 | 父类 no_progress 计数 | 1 短卸载（不变）/ 2 深卸载 / 3 显式 STOP；有深度进展豁免 |
| probe 记账 | feed_mm 含未执行步（0.2772） | 3 步推送 | 只计实际执行步（0.1848），物理 2 步不变 |
| 接管观测 | 前缀末步 _cur_entry + 当前 tip 混用 | 当前观测重建 | 当前观测重建（F4） |
| C2/C3 搜索 | search 永不创建 | — | 选支区无改善时创建（F5） |

## 3. 新增状态与事件

- 状态 `PREALIGN`：进入条件 = `_post_release` 且 `_prealign_due()`；
  每步经 `perm.roll`（安全/捕获/预算三值权限）；捕获或安全失效立即取消；
  结束 → 记录 `v4_prealign_done`（请求转角、实测基端转角、前后方向误差、g_local、
  深度/距离前后值）→ REAPPROACH。
- 事件：`v4_prealign_begin / v4_prealign_roll / v4_prealign_done /
  v4_prealign_denied / v4_repeat_loop_stop / v4_mouth_no_gain /
  v4_mouth_no_gain_escalate / v4_shallow_stall_stop`。
- `capture_log`：每分岔捕获序列（competitor、capture_step、exit_step、source），
  是 F1 证据的唯一来源。

## 4. 参数（新增 5 项，其余全部沿用 V4 rev5）

| 参数 | 值 | 依据 |
|---|---|---|
| prealign_rad | 1.32 | v3.1 b22-B 313–316/354–357 实测滚转量级 |
| prealign_omega | 2.50 | 与 roll_omega 一致（4 步 × 0.33 rad） |
| prealign_max_rounds | 2 | v3.1 两次滚转后 0° 推进入 b24；第三轮禁止原样重试（§5 止损） |
| mouth_no_gain_max_cycles | 3 | 1 短卸载保护 b137；2 深卸载（v3.1 force_deep 先例）；3 停止 |
| mouth_seq_gain_mm | 0.15 | b137 序列 max_depth 单调上升（0.86→2.25），b131 持平（0.497→0.490） |

## 5. 保护的不变量

- b116-A/B（单次捕获→自然进入）不触发 F1/F2 → 与 rev5 逐位一致；
- b137 的 5 次卸载式恢复有深度进展豁免 → 不升级、不停止；
- b75 全程无接管；
- 物理动作数量不变：probe 2 步、捕获退出 7 次回撤（F3 只修日志语义）；
- 前缀回放、预算账本、权限入口、安全层、到达判据全部不动。

## 6. 未验证 / 限制

- 1.32 rad 是历史量级，不宣称普适；方向沿用 roll_sign（v3.1 约定）。
- 细化（15°/7.5°）仍未获物理证据（C1 不启用 refinement）。
- 反事实回放中，恢复结束后的冻结正常导航动作无法离线重建（父类内部状态），
  该段不作为 V5 策略差异证据（b116-B _cf 298 步起差异属此范畴，已记录）。
