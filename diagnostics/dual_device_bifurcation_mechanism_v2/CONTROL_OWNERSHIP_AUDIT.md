# CONTROL_OWNERSHIP_AUDIT — 控制权归属审计与历史专用恢复隔离

- 审计范围（真实调用链）：`TALController → V3Controller → PracticalController → MPController → LongRangeController`
- 依据：服务器实际源码 + 运行期实测（不是报告描述）
- 结论：**v1 的隔离写错，历史 J2/J3 专用恢复从未真正关闭**；v2 已修复并有运行期断言

---

## 1. 继承链与各层职责

| 层 | 文件 | 提供的恢复/导航能力 | v2 处置 |
|---|---|---|---|
| `TALController` | `v2/controllers/tal_controller.py` | S0 触发 + S1 回撤 + S2 滚转/推进 + 唯一确认 + 错误分支四事件链 | **新增**（唯一恢复决策者） |
| `V3Controller` | `practical_long_range_navigation_v3/controller_v3.py` | **J2/J3 逐分叉专用恢复**（`_j2_start`/`_j2_step`/deep_retry/enter_timeout） | **强制关闭**（见 §2） |
| `PracticalController` | `..._v1/controller_practical.py` | 分叉前准备协议 PRAC（settle/probe/align/creep） | **保留**（S0 正常导航，非分叉专用） |
| `MPController` | `multi_path_long_range_validation_v1/controller_mp.py` | 错误分支 `jr` 状态机、`_wrong_branch`、`OnStall` 级别恢复 | `jr` **禁用**；`_on_stall` 保留并计数 |
| `LongRangeController` | `long_range_dual_nav_v3/controller_v4.py` | 基础推进/导管跟随/stall 恢复 | **保留**（正常导航） |

---

## 2. 缺陷（v1 隔离无效）——证据

`controller_v3.py:100-120`：

```python
def __init__(self, *args, j2: Optional[Dict] = None, jx: Optional[Dict] = None, **kw):
    super().__init__(*args, **kw)
    jx = jx or {}
    base = dict(J2_DEFAULTS)              # ← J2_DEFAULTS["names"] == ("J2", "J3")
    for k, v in (jx.get("J2") or {}).items():
        base[k] = v
    ...
    self.j2_names = tuple(p["names"])     # ← 只由 jx 决定
```

- **`j2` 形参在函数体内从未被读取**；
- 恢复配置 = `J2_DEFAULTS` + `jx["J2"]`；
- v1 `fsm_controller.py:70-71` 写的是 `kw.setdefault("j2", {"names": ()})`，
  且 `runner_mech.py:59` 已经传入 `j2=dict(runner_v3.J2_CFG)` → **setdefault 不生效**；
- 即使生效，也改不到 `j2_names`。

**运行期实测**（v2 测试 T1，修复前）：

```text
AssertionError: legacy j2_names=('J2', 'J3')
```

即 v1 的 `FSM_b137` 运行中，**历史 J2/J3 专用恢复始终处于启用状态**。
它没有被观察到，只是因为 FSM 在 J1 就接管并一直持有控制权到失败，从未进入 J2 邻域
——属于"侥幸未被触发"，不是"已隔离"。

---

## 3. 修复（v2）

```python
kw["j2"] = {}
kw["jx"] = {"J2": {"names": (), "plan": "off"}}   # ← 唯一有效入口
super().__init__(*args, **kw)
assert getattr(self, "j2_names", None) == ()
assert str(self.j2p.get("plan")) == "off"
for n, c in self.jx_cfg.items():
    assert tuple(c.get("names") or ()) == ()
```

运行期实测（v2 测试 T1）：

```text
[PASS] T1: j2_names=() plan=off jx_names={'J2': []}
```

---

## 4. 各历史入口的处置与证据

| 入口 | 处置 | 证据 |
|---|---|---|
| `_j2_start` | **覆盖为 `raise RuntimeError`** + 计数 `legacy_calls["j2_start"]` | T1b：调用即抛错，`legacy_calls={'j2_start': 1}` |
| `_j2_step` | **覆盖**：不调用 `super()`，记录 `legacy_blocked` 并停止 | 代码路径唯一 |
| `_wrong_branch` | 覆盖为 `None`（不启动 jr）+ 计数 | T1b 计数 |
| `_start_jr` | 覆盖为空实现 + 计数 + 事件 | 同上 |
| `_jr_step` | 覆盖为零动作 + `owner=SAFETY_GUARD` | 同上 |
| `_on_stall` | **保留**（属正常导航 stall 恢复），计数 `legacy_calls["stall"]` | 正常运行 |
| `script` | runner 探针后置 `[]`（空列表，无动作） | `runner_v3.navigate` |
| `ego` | `endgame_from=111.08`，J3 之后才可能触发；本轮 J2 实验不进入 | 参数记录在 `versions_v2.json` |
| PRAC | **保留**为 S0 正常导航（对所有分叉同参数，无分叉身份） | 前缀逐位一致（见 §5） |

**验收口径**：任何历史恢复模块一旦被调用，`legacy_calls` 计数 > 0 且写入
`tal_events.jsonl` 的 `legacy_blocked` 事件；该 run 必须标注为"混合控制"，
不得计入纯 TAL 成功。

---

## 5. 控制权记录（每个环境步）

由 `TALController._act()` / `_praj()` / `_prac_step()` 统一写入 `controller` 字段：

```text
action_owner         NORMAL_NAV / TAL_SUPPORT / TAL_RELEASE / TAL_ROLL /
                     TAL_PROBE / TAL_CONFIRM / SAFETY_GUARD / PERTURBATION
controller_class     TALController（运行期类名）
active_junction      当前评价的分叉（S0 为最近分叉，S1/S2 为接管分叉）
fsm_state            S0 / s1_release / s2_roll / s2_push / s2_eval / FAILED
fsm_substate         retract / roll / push / eval / confirm / ...
trigger_reason       jam / direction_divergence / competitor_entry / declared_perturbation
action_reason        phase/substate
legacy_recovery_active  恒为 False（历史恢复未介入）；若介入则该 run 作废
```

## 6. 前缀保真（S0 未被破坏的证据）

- v1 已实测：`FSM_b137` 与 `D2_goal` 在前 130 步 42 字段逐位一致（`max_abs_diff=0`）。
- v2 只改构造参数与判据，不改 PRAC/父类逻辑；正式运行后由
  `scripts/prefix_check_v2.py` 对 0–130 步做同样比对（见 `FSM_PHYSICAL_VALIDATION.md`）。

## 7. 结论

1. v1 声称的"FSM 无历史恢复旁路"**不成立**；真实原因不是 setdefault，而是
   `V3Controller` 根本不读 `j2`。
2. v2 通过 `jx` 关闭并加运行期断言，测试 T1/T1b 实测通过。
3. 控制来源逐环境步可审计；历史模块介入会被记录并使该 run 失去"纯 TAL"资格。
