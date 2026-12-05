# 控制权与控制器职责审计

## 1. 继承链（实测）

```text
LongRangeController (controller_v4.py)
└─ MPController (controller_mp.py)
   └─ PracticalController (controller_practical.py)
      └─ V3Controller (controller_v3.py)
         ├─ TALControllerV3
         ├─ TALControllerV31
         ├─ TALControllerV32
         └─ TALControllerV33   ← 直接继承 V3Controller，不是 V32
```

`TALControllerV33` 与 `TALControllerV32` 行相似度 0.952：v3.3 是 v3.2 的
源码副本 + 接近观测/暂停守卫/过冲事件。本轮不合并（会改变历史动作序列）。

## 2. 历史缺陷与处理

### 2.1 `j2` 形参是死参数（已修复）

修复前：

```python
def __init__(self, *args, j2: Optional[Dict] = None, jx: Optional[Dict] = None, **kw):
    super().__init__(*args, **kw)
    jx = jx or {}
    base = dict(J2_DEFAULTS)
    for k, v in (jx.get("J2") or {}).items(): ...   # j2 从未被读取
```

后果：`V3Controller(..., j2={"names": ()})` 静默无效；只有
`jx={"J2":{"names":(),"plan":"off"}}` 能关闭历史 J2 恢复。

修复：把 `j2` 显式合并进 `jx["J2"]`；同一 key 在 `j2` 与 `jx["J2"]` 中给出
不同非 None 值时直接 `ValueError`，禁止静默覆盖。

### 2.2 `setdefault()` 无法覆盖调用者值

- `TALControllerV32/V33.__init__` 中 `kw["j2"]={}`、`kw["jx"]={...}` 是
  显式赋值，不是 `setdefault`，因此关闭入口有效。
- 运行期 `tal.setdefault("support_total_mm", 0.0)` 只用于初始化缺失字段，
  不存在覆盖调用者配置的问题。
- 结论：本轮未发现新的 `setdefault` 配置覆盖缺陷；已保留构造后断言
  （`j2_names == ()`、`plan == "off"`）。

### 2.3 父类回退路径重新获得控制权

`V3Controller._prac_step` 在 TAL/PRAC 都未接管时调用
`PracticalController._prac_step`；`PracticalController.step` 在 PRAC 返回
`None` 时回退到 `LongRangeController.step`。这是设计行为，但会造成
"每个动作到底由谁产生"不明确。本轮：

- 每个动作日志显式带 `owner` / `controller_class` / `fsm_state` /
  `fsm_substate` / `action_reason`。
- TAL 的 `_act()` 统一写 owner；`_fail()` 写 `OWNER_SAFETY`。
- 新增 T17b：经真实 `ctrl.step()` 入口，12 个动作 = 12 次控制权计数。

### 2.4 控制权重复累计（已修复）

修复前 `TALControllerV32/V33.step()` 在 `_prac_step()` 已统计 owner 之后
再次统计；正常 PRAC 路径每个动作被计 2 次。

修复：

- `_act()` 只在真正返回动作时计数（`step_budget` 失败不计数）。
- `_prac_step()` 只在 `out["action"] is not None` 时计数。
- `step()` 用 `"owner" in log` 判断是否已被内部统计，未统计才补记。

证据：T17（15/15）、T17b（12/12）。

### 2.5 v3.3 `err_pause=1e9` 永久污染（已修复）

修复前：

```python
if guard and p is not None and p.get("arc") is not None:
    self.err_pause = 1e9 if near else base
```

若 `prac` 为 None、`arc` 缺失、守卫被关闭或 `super()._prac_step` 抛异常，
`err_pause` 会永久停留在 1e9，后续所有分叉的 `pause_realign` 都被静默禁用。

修复：调用期局部覆盖 + `finally` 恢复调用前阈值（若调用前已被写成 1e9，
则回退到 `_err_pause_base` 清理污染）；`prac` 缺失/守卫关闭时也恢复。
证据：T33-F（调用期间 near=1e9、调用后 0.9）、T33-F2
（`prac` 缺失后恢复）。

注意：禁止 `pause_realign` ≠ 禁止所有滚转；`guide_lateral_min_mm=0.55`
仍只是诊断特征，未升级为通用引导判据。

### 2.6 死参数 / 不可达分支

- `j2`：已修复为有效入口（见 2.1）。
- `guard` 分支：修复后不再依赖对象状态。
- `TALControllerV33` 的 `guide_*`：默认 `guide_enable=True` 只发观测事件，
  不改动作；`guide_pause_guard=False` 默认不影响行为。
- 未发现新增的不可达分支；历史 `legacy_calls` 计数保留用于审计。

## 3. 职责边界

| 层 | 职责 | 不应承担 |
|---|---|---|
| `LongRangeController` | 普通推进、速度/滚转指令 | 分叉身份特化恢复 |
| `MPController` | 长程任务、分叉进入监视、重试预算 | 物理执行、安全判定 |
| `PracticalController` | 分叉前低速/对准/PRAC | 分支归属最终判定 |
| `V3Controller` | 历史 J2 恢复（默认关闭） | 通用基础推进 |
| `TALControllerV3.2/3.3` | 受阻/错误分支的有限恢复 | 普通推进必需逻辑 |
| `branch_state_v3` | 分支归属六状态评价 | 动作决策 |
| `SofaBeamAdapter v3.3` | 合法基端动作执行、物理步进、安全锁存 | 路径/任务决策 |
| `VesselSafetyV4` | 几何安全认证 | 控制策略 |

## 4. 统计口径

- `owner_counts`：只统计真正下发的动作。
- `legacy_calls`：函数调用次数，不代表实际动作执行；仅用于证明历史恢复
  未被调用。
- `cum_retract_mm`：累计**指令**回撤量（v·dt 积分）。
- `cum_material_mm`：累计**实际**材料位移（`xtip` 变化）。
- `seg_material`：当前段实际材料位移。
- 三者不得混用；T16 断言 `cum_material(2.31) != cum_cmd(0.99)`。
