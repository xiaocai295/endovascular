# V4 动作权限契约（ACTION_PERMISSION_CONTRACT）

实现：`controller/v4_controller.py::ActionPermission`
所有相位（含父类继承路径）不得复制判据；动作返回前必须经过本入口。

## 1. 三值逻辑

| 值 | 含义 |
|---|---|
| `TRUE` | 证据充分，条件成立 |
| `FALSE` | 证据充分，条件不成立 |
| `UNKNOWN` | 观测不足（缺失 / NaN / Inf / 分岔身份不匹配 / 非完整竞争支集合） |

UNKNOWN 不得解释为“未捕获 / 已退出 / 安全可推进”。

观测完整性（`Obs.complete`）要求：
- 当前分岔身份与恢复分岔一致；
- 目标支深度、目标支距离、半径均有限；
- 所有**预期**竞争支出现，深度与距离均有限；
- 当前帧安全反馈可用。

## 2. 竞争支捕获（唯一判据）

```
capture = TRUE  ⇔  complete
                  ∧ depth_b ≥ 0.50 mm
                  ∧ d_b < d_target − 0.05 mm      （b 为某竞争支）
                  ∧ safety_ok
```
- 仅“投影深度≥阈值”不是捕获（b22 384：b41 深度 0.45、dS≫dT）；
- 距离趋势（dS/dT 的相对变化）不是捕获（b137 192：d_s=-0.130、dS≫dT）；
- 捕获一旦为 TRUE，写入 `rec_state.capture_pending`，直到严格退出认证。

## 3. 严格退出认证（只用于捕获历史）

```
exit_certified ⇔  complete ∧ safety_ok
                  ∧ 全部竞争支 depth < 0.40 mm
                  ∧ nearest_branch ∉ competitors
                  ∧ 连续 3 个不同 obs_id
```
- 仅当 `capture_pending == TRUE` 时参与 `RELEASE` 完成判定；
- 不得用于普通 `push` / `approach` / `roll` 的门控。

## 4. 前向推进权限

```
forward ⇔  safety_ok ∧ complete
           ∧ capture != TRUE
           ∧ ¬capture_pending          （退出未认证时不得恢复性前推）
```
- 目标支深度为 0、竞争支投影深度 >0.40、dS<dT 等均**不**单独阻断前推；
- 观测不完整/捕获 UNKNOWN：零动作保持（不自动回撤）；
- 安全异常：显式停止。

## 5. 回撤权限

```
retract ⇔ safety_ok ∧ ledger_can(retract_mm = |v|·dt)
```
- 动作前预检；超预算显式停止；
- 无捕获历史时，`s_w < arc − 0.60 mm` 立即结束回撤（过度回撤保护）；
- 有捕获历史时，必须满足严格退出认证 + 材料真实回撤 ≥0.55 mm。

## 6. 滚转权限

```
roll ⇔ safety_ok ∧ complete
        ∧ capture == FALSE
        ∧ ¬capture_pending
        ∧ (C2/C3: in_selection_region == TRUE
           C1  : in_mouth != TRUE)
        ∧ ledger_can(roll_rad = |ω|·dt)
```
- 捕获或退出未认证：禁止滚转；
- 不在有效选支区：禁止滚转（回退到 REAPPROACH）；
- 单分岔累计滚转硬上限 8.0 rad，动作前裁剪/拒绝。

## 7. 导管与支撑

- 导管跟随：委托冻结 `_cath_gate`（安全、露出量、前向间距），不另设判据；
- 支撑调整：`safety_ok` 且支撑预算未超限；V4 主控制器默认不启用，
  仅保留独立诊断入口（本轮不进入正式方法）。

## 8. 控制权交接

- 冻结恢复层（`jr` / `script` / `ego`）活动时，V4 让出控制权；
- 接管条件：真实受阻（jam）或真实捕获，或前缀接管时已捕获；
- 接管必须写 `v4_begin`（含 junction、reason、s_w、depth、d_target、
  竞争支观测、tip→junction 距离）；
- 禁止影子控制器修改正式状态；禁止正常导航成功后被恢复机制再次接管。

## 9. 动作语义

四维动作 `[[v_w, ω_w], [v_c, ω_c]]`：
- `actuator="both"` 时 `ω_c = ω_w`（保持冻结双器械语义）；
- 滚转命令按 `roll_sign` 换算（`ω_cmd = ω_phys / roll_sign`）；
- 纯滚转不推进；回撤时露出量 ≤3.2 mm 才同步回撤导管；
- 任何动作仍由冻结 `validate_action()` 校验，不允许绕过。
