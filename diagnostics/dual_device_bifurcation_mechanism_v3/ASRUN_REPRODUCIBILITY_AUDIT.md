# ASRUN_REPRODUCIBILITY_AUDIT — 实际运行版本可复现性审计（v3 P0-1）

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 审计时刻 HEAD：`7e7e0467268cb4f61bd9039615823a55e40763d3`（`main`，工作区起始干净）
- 审计方法：以 `runs/*/versions_v2.json` 记录的 SHA256 为 as-run 证据，与当前源码、
  `code_snapshot/` 逐文件比对；并用**运行期日志与代码路径的矛盾**做交叉验证。
- 结论摘要：**v2 的 `tal_controller.py` 与 `runner_mech_v2.py` 不是 as-run 版本**
  （`ASRUN_SOURCE_UNAVAILABLE`）；`branch_state.py`、`ablation_controller.py` 与 as-run 一致。
  因此 v2 报告中的"TAL 闭环"不能按其当前源码复现，但**运行期证据（versions_v2、
  tal_events、run_nav）仍可作为物理证据**使用；v3 不继承 v2 控制器的任何判定语义。

---

## 1. 版本比对表

| 模块 | as-run（versions_v2.json） | 当前源码 | code_snapshot/ | 判定 |
|---|---|---|---|---|
| `controllers/tal_controller.py` | `dd769029…dca157` | `9014410e…c47259` | `9014410e…c47259` | **DRIFT** |
| `controllers/branch_state.py` | `af39c253…3123cc` | `af39c253…3123cc` | 同 | 一致 |
| `controllers/ablation_controller.py` | `05c2e706…4938ba` | `05c2e706…4938ba` | 同 | 一致 |
| `runner_mech_v2.py` | `fd7b64c6…9be20` | `7de9fe51…eb3bd8` | `7de9fe51…eb3bd8` | **DRIFT** |

`code_snapshot/` 与**当前源码逐字节相同**，因此它是"提交态快照"，**不是 as-run 快照**。
v2 报告中"code_snapshot 即实际运行版本"的说法不成立。

---

## 2. 漂移的语义证据（不依赖丢失的字节）

### 2.1 `j2/jx` 隔离参数

- 当前（提交态）源码：

```python
kw["j2"] = {"names": (), "plan": "off"}
kw["jx"] = {}
```

- `V3Controller.__init__`（`controller_v3.py:100-118`）**只读 `jx`**：`j2` 形参在函数体内
  从未被使用；`self.j2_names = tuple(base["names"])`，`base = J2_DEFAULTS + jx["J2"]`，
  而 `J2_DEFAULTS["names"] == ("J2","J3")`。
- 因此按提交态源码构造 `TALController` 会得到 `j2_names=('J2','J3')`，
  紧接着的 `assert j2_names == ()` 必然失败 → **进程无法启动**。
- 但 `V2_TAL3`/`V2_WRONG2` 的 `versions_v2.json` 记录为
  `j2_names=[]`、`jx_names={"J2": []}`、`plan="off"`，且两次 run 都完成了 228–279 步。
- **结论**：as-run 的 `tal_controller.py` 使用的是
  `kw["j2"] = {}` + `kw["jx"] = {"J2": {"names": (), "plan": "off"}}`
  （与 v2 `CONTROL_OWNERSHIP_AUDIT.md` §3 的描述一致），提交态源码是**更早/被回退的版本**。

### 2.2 `_begin` 方法名

- 提交态 `tal_controller.py:206` 定义 `def _begin(self, st, js, reason)`。
- 父类 `PracticalController` 在同一方法名上定义 `_begin(self, name, arc, s_w, st)`，
  并在 `_prac_step()` 中以 `self._begin(name, arc, s_w, st)` 调用
  （`controller_practical.py:268`）。
- 若 as-run 源码与提交态相同，**J1 准备协议一开始（step≈107）就会 TypeError**；
  而 `V2_TAL3` 的 `run_nav.json` 中存在完整的
  `prac[J1]:settle → probe_pos → probe_neg → align → creep` 序列。
- **结论**：as-run 版本必须使用 `_tal_begin`（与 v2 报告 §4.1 的描述一致），
  提交态源码的 `_begin` 是**未同步的旧版本**，且是一个会立即崩溃的潜在缺陷。

### 2.3 `runner_mech_v2.py`

- as-run SHA `fd7b64c6…` 与当前/快照 `7de9fe51…` 不同，但 `versions_v2.json` 的
  schema、`own_modules`、`ie. legacy_isolation`、`resolved_config` 字段全部存在，
  说明差异**不影响记录口径**（可能为日志/注释级差异）。
- 无法恢复确切字节 → 标记 `ASRUN_SOURCE_UNAVAILABLE`（语义影响：未知）。

---

## 3. 实际运行期缺陷（由 as-run 产物直接证明）

### 3.1 legacy L1 受阻恢复在"成功 run"中真实接管过

v2 报告称"`legacy_calls` 全 0"。该字段来自**启动时**写入的 `versions_v2.json`，
不是运行结束快照。逐环境步动作日志显示：

| run | `stall_detected_L1` | `recover_L1:*` 步数 | 位置 |
|---|---|---|---|
| `D2_goal`（真实到达） | 1 | 16 | step 75–91，arc 55.52→55.09 |
| `V2_TAL3` | 1 | 16 | step 75–91（与 D2_goal 逐位相同） |
| `V2_WRONG2` | 1 | 16 | 同上 |
| `A_phase` | 1 | 16 | 同上 |

- 即：**所有历史"成功/可用"run 都包含 legacy `recover_L1` 的 16 个控制步**；
  v2 的"纯 TAL、无历史恢复"结论不成立。
- v3 处置：`_on_stall` 不再调用 legacy 脚本，改为 TAL 自有
  `S1_UNLOAD + S2_REALIGN`（动作序列与 L1 逐项对齐，但控制权归 TAL 并逐步记账）。

### 3.2 竞争支判据符号错误导致历史错误进入不可见

- 提交态 `branch_state.py` 用 `q_C - q_T >= rel_lead`（`q=d/max(R,floor)`）判竞争支，
  该方向表示"竞争支更远"。真实错误进入时 `q_C < q_T`，永远不成立。
- 用 v3 评价器离线重评 `A_phase`/`C_ratchet`：J2 在 step 194–204 连续 11 帧
  真实处于 b48 走廊内（深度 1.46→3.16 mm，`d_C≈0.36–0.74 < R_C≈0.80`，
  `adv_norm≈-0.92…-3.25`），而 v2 评价器在这些帧输出 `JUNCTION_UNKNOWN`（0 帧 COMPETITOR）。
- 结论：v2 的"竞争支 0 帧"不能作为"没有误入"的证据；v3 已用同一批真实轨迹验证修复。

### 3.3 缺失观测被认证为 TARGET

- 提交态 `branch_state.py:126,155,164`：`lead = None` 时
  `(lead is None or lead >= lead_mm)` 直接放行；`known` 为空（竞争支几何缺失）也会
  进入 TARGET 分支。v3 已改为 `OBSERVATION_INVALID`（T9 覆盖）。

### 3.4 四事件链在乱序时仍 `ok=True`

- 提交态 `tal_controller.py:326-333`：`ordered=False` 仍写入
  `tal_done[name] = {"ok": True, ...}`。v3 已改为乱序即
  `tal_failed:four_event_chain_not_ordered`（T12 覆盖）。

---

## 4. 无法恢复的历史 as-run 源码清单

| 模块 | 状态 | 处理 |
|---|---|---|
| `dual_device_bifurcation_mechanism_v2/controllers/tal_controller.py` | `ASRUN_SOURCE_UNAVAILABLE` | 不伪称、不复用；v3 全部重写为 `tal_controller_v3.py` |
| `dual_device_bifurcation_mechanism_v2/runner_mech_v2.py` | `ASRUN_SOURCE_UNAVAILABLE` | v3 独立 `runner_mech_v3.py` |
| `scripts/monitor_v2.py`、`tests/test_v2_regression.py` | 未记录 SHA → 无法判定 | v3 独立 `monitor_v3.py` / `test_v3_regression.py` |
| `practical_long_range_navigation_v2` 的 A_phase/C_ratchet | 未写 `versions.json`；`controller_v2.py` 在当前源码树可读但与 as-run 无法哈希比对 | 只使用其 `run_nav.json` 的**实际动作序列**做确定性回放（物理等价性由回放偏差验证保证，见 §5） |

---

## 5. 历史动作回放的等价性验证方案（Task A 采用）

- 回放对象：`A_phase/run_nav.json` 中每个环境步的**实际下发动作**
  （`[v_w, w_w, v_c, w_c]`，已含 runner 的裁剪/门控结果），不是控制器指令。
- 等价判据：每步比较回放后的 `tip_pos_mm` 与历史记录，阈值 `V3_REPLAY_TOL_MM=0.05`；
  首次超差立即停止并记录 `replay_divergence`（不机械回放剩余步）。
- 冷启动一致性旁证：v3 冒烟 `V3_smoke` 的 step 1 为
  `arc=0.288898 / goal=52.469`，与 `A_phase`、`D2_goal` 的 step 1 逐位相同
  （场景构建与 seed 一致）。

---

## 6. 结论

1. v2 的两份自有模块与 as-run 不一致，**不能用当前源码复现 v2 结论**；
   `code_snapshot/` 不是 as-run 快照。
2. v2 的运行期原始产物（`run_nav.json`、`actions.csv`、`tal_events.json`、
   `safety_trace.csv`）仍是有效的**物理证据**，v3 用统一评价器重新处理（见
   `OFFLINE_REEVALUATION.md`）。
3. v3 的全部控制器/运行器/监控/测试为独立新文件，SHA256 在启动时写入
   `versions_v3.json`，运行结束再写 `versions_final_v3.json`（含最终 legacy 计数）。
4. 未经完整等价性验证的 checkpoint / 源码重建**未被使用**。
