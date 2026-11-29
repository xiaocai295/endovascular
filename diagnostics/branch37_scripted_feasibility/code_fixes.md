# 软件修复与验证（本轮）

日期：2026-11-22
范围：只修复“初始条件不可复现 / episode 间状态污染 / 超时状态被当成有效结果”这类确定软件缺陷。
**未修改**血管几何、器械直径/刚度/密度/摩擦/接触距离、LMD、LCP、dt 或动作限幅。

改动文件（3 个）：

- `repositories/stEVE/eve/intervention/monoplanestatic.py`
- `repositories/stEVE/eve/intervention/simulation/simulationmp.py`
- `repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py`

---

## 1. `MonoPlaneStatic.reset()` 未把 seed 传给仿真层

### 根因

```python
vessel_seed = ... self.vessel_tree.reset(episode_number, vessel_seed)
...
self.simulation.reset(... )          # ← 没有 seed=
target_seed = ... self.target.reset(... target_seed)
```

`SofaBeamAdapter.__init__` 里 `self._rng = np.random.default_rng()` 未播种；
`_add_devices_combined()` 用它在首次建场景时生成 `rotationInstrument`。因此
`env.reset(seed=...)` 只控制血管/目标，**器械初始滚转不受控**。

### 修改

在 `reset()` 中按与 vessel/target 相同的方式派生 `simulation_seed`，并显式传入：

```python
simulation_seed = None if seed is None else self._np_random.integers(0, 2**31)
self.simulation.reset(..., seed=simulation_seed)
```

### 验证

- G0-A：同 seed、同动作、3 次独立冷启动，初始 `rot0=[2.7058211435299104, 2.86007090069875]`
  三次完全一致。
- 修复前：同一实现重复运行初始滚转不同（`[3.9668,0.6921]` vs `[6.0375,5.5831]`，见
  `diagnostics/branch37_20261122/audit.md`）。

---

## 2. `SimulationMP.reset()` 几何不变时跳过 worker reset

### 根因

原实现只有插入点/方向/mesh 变化时才向 worker 发 `reset`；几何不变时直接
`_reset_count += 1`。worker 内的器械插入量、滚转、DOF 形变、接触/约束历史全部
跨 episode 保留，造成状态污染。

### 修改

每个 episode 都向 worker 下发 `reset`（把 `coords_high/coords_low/vessel_visual_path`
也一并转发，和 non-MP 参数一致）；worker 内部几何不变时只重置器械状态、不重建场景。
超时后不更新 `_insertion_point` 等缓存，保证下次 reset 会重建进程。

### 验证

- G0-B：MP 与 non-MP 在 seed=0、固定动作、55 步下，`dof / ins / rot / tip /
  actions / path_s / path_dist` 的最大绝对差为 **0.0**（逐位相同）。
- MP 的 `contacts_point` 代理值为 -1：MP 主进程不持有 `ContactListener`，属于
  **不可观测**，不是物理差异。

---

## 3. `SofaBeamAdapter.reset()` 只重播种 RNG，不等于重新初始化器械

### 根因

```python
if seed is not None:
    self._rng = np.random.default_rng(seed)
...
if 几何不变:
    pass          # ← 器械状态完全没动
```

### 修改

抽出唯一的器械初始状态定义，并在几何不变时显式执行
`_apply_initial_device_state()` + `Sofa.Simulation.reset(root)`：

```python
def _initial_xtip_rotations(self, n_devices):
    xtip = np.zeros(n_devices); xtip[0] = 0.1
    rotations = np.array([self._rng.random()*2*pi for _ in range(n_devices)])
    return xtip, rotations

def _apply_initial_device_state(self):
    ctrl = self._instruments_combined.m_ircontroller
    xtip, rotations = self._initial_xtip_rotations(len(ctrl.xtip.value))
    ctrl.xtip.value = xtip.tolist()
    ctrl.rotationInstrument.value = rotations.tolist()
    ctrl.indexFirstNode.value = 0
```

`reset_devices()` 也改为调用同一个函数（见第 4 条）。

### 验证

- 连续两次 `reset(seed=0)`（同一进程）与冷启动得到相同初始器械状态；
  G0-A 三次冷启动逐位一致。
- `reset_devices()` 之后 `xtip` 与首次建场景一致（`[0.1, 0.0]`），不再是 `[0,0]`。

---

## 4. `reset_devices()` 与首次场景创建的初始插入状态不同

### 根因

- 首次建场景：`x_tip=[0,0]`，随后 `x_tip[0] += 0.1`。
- `reset_devices()`：`ctrl.xtip.value = x * 0.0`（全部 0）。

而 `eve.Env.reset()` 在 `intervention.reset()` 之后还会调用
`Start.reset() -> intervention.reset_devices()`，所以每个 episode 实际使用的是
`reset_devices()` 的初值。两者不一致会让“首次 episode”和“后续 episode”不同。

### 修改

统一为 `_initial_xtip_rotations()`：导丝 0.1mm、其余 0；滚转按设备顺序从
`self._rng` 抽取。首次建场景、episode reset、NaN 恢复三条路径共用。

### 验证

G0-A 三次冷启动与 `reset_devices()` 后的 `ins0=[0.1, 0.0]` 一致。

---

## 5. MP 超时后的默认值/旧状态可能被当成成功轨迹

### 根因

`_get_result()` 超时后 `kill` 进程并返回 `default_value`；`_update_properties()`
仍然把上一次的 `dof_positions / inserted_lengths / rotations` 留在属性上，后续
代码可以“正常”读取旧状态；`step()` 在 `_task_queue is None` 时静默什么都不做。

### 修改

```python
def _get_result(...):
    except (queue.Empty, EOFError, OSError) as exc:
        kill; self.simulation_error = True
        self._error_reason = f"mp_worker_failure:{type(exc).__name__}"
        return default_value

def _update_properties(...):
    ...
    if self.simulation_error:
        self._invalidate_properties()   # dof/ins/rot -> None

def step(...):
    if self.simulation_error: return       # 不再用旧状态假装推进
```

诊断脚本每次 step 后都检查 `simulation_error` 与 `None`，一旦出现立即终止并
写入 `stopped_by=sim_error`，不参与成功判定。

### 验证

- 本轮所有 G0 运行 `sim_error=false`，未出现 worker 超时。
- 代码层面：出错后 `dof_positions is None`，任何下游读取会显式失败而不是静默使用旧值。

---

## 附：本轮没有修改的东西

- `MonoPlaneStatic` 的动作限幅、`SofaBeamAdapter.step` 的 44×3ms 子步逻辑、
  IRController 的防超车逻辑：未改。
- `set_tip_guide()` 仍存在，但本轮所有实验都不调用它（`guide_speed=0` 且新
  runner 不含该调用）。
- LMD（0.15/0.5）、LCP（1e-4/3000/False/0.1）、摩擦 0.1、dt 0.003、
  器械几何/材料全部不变（见 `config_frozen.json`）。
