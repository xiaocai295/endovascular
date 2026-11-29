# 仪表化审计：速度记录与接触观测修复

日期：2026-11-22  
范围：只修复只读观测与新增侧车数据；不改变 SOFA 场景、血管/器械几何、材料、摩擦、接触距离、LCP 阈值或动作。旧轨迹/NPZ 未覆盖。

## 1. 已确认的缺陷

### 1.1 旧 NPZ 的速度帧全部相同

对 `diagnostics/branch37_junction51_prerotation/trajectories/er_a87.npz` 检查：

- `vel` 形状 `(126, 367, 6)`；
- 任意相邻帧最大绝对差 `0.0`；
- 时间维平均标准差 `2.29e-16`；
- 唯一帧数 `1`。

因此旧 `vel` 时间序列不是有效观测，不能用于任何动力学或松弛判断。

### 1.2 根因

1. **共享缓冲区视图**：`diag_lib.read_state()` 原先执行
   ```python
   out["vel"] = np.asarray(sim._instruments_combined.DOFs.velocity.value,
                           dtype=np.float64)
   ```
   `np.asarray` 没有 copy；SOFA `velocity.value` 是复用的底层缓冲区，`run_case.py` 又把同一个视图逐 step 追加到列表，最终所有帧指向最后一步的缓冲区。
2. **节点顺序不一致**：`SofaBeamAdapter._update_properties()` 对位置执行
   ```python
   tracking = self._instruments_combined.DOFs.position.value[:, 0:3][::-1]
   self._dof_positions = deepcopy(tracking)
   ```
   即 `dof_positions` 是 tip→base；但旧 `read_state` 直接读取未反转的 `velocity`，是 base→tip。两者不能逐节点比较。
3. **动作/位置未受污染**：同一旧 NPZ 中 `dof` 有 126 个唯一帧，`actions_requested`/`actions_executed` 有 71 个唯一帧，说明它们没有该别名问题；缺陷集中在 `vel`。

## 2. 修复

新增 `instrumented.py`（只读包装，不改原文件）：

```python
raw = np.array(sim._instruments_combined.DOFs.velocity.value,
               dtype=np.float64, copy=True)
out["vel_raw"] = raw
out["vel"] = raw[::-1].copy()   # 与 _update_properties 的 position[::-1] 同序
```

- 每一步返回新的 `dof`、`vel`、`ins`、`rot` 数组副本；`run_case` 的列表追加独立快照。
- 侧车 `*.mechanics.npz` 同时保存 `dof`、`vel_raw`、`vel_corr`，便于审计。
- 不复制/改写旧 NPZ；所有新数据写入 `diagnostics/branch37_postentry_final_validation/`。

## 3. 节点顺序与动态重映射

在 4 步短程探测中：

- `dof_positions[0]` 的路径投影 s≈5.0 mm（导丝尖端）；`dof_positions[10+]` 全在 s≈0（插入点）。
- 367 个 DOF 中 `indexFirstNode=356`，有效节点数 = `367-356=11`；有效段累计弧长 5.699 mm，之后段长全为 0。
- 因此 `dof_positions` 的排列是 **tip→base**，有效节点为前 `n - indexFirstNode` 个；其余节点折叠在基端。

**限制**：BeamAdapter 的自适应节点会随插入/回撤重映射；同一数组下标在不同 step 不保证是同一材料点。因此：

- 速度一致性检查只做同一帧的“速度 vs 端点位移差分”方向核对，不做跨帧材料点追踪；
- 梁形态只使用有效节点（`n_active = n - indexFirstNode`）；
- 如果 10–20 mm 范围没有有效节点，则 `shape_10_20_available=False`，不把折叠的基端节点当作近端梁形态。

## 4. 速度一致性回归

10 步验证重放（`smoke_val`）与原始 `er_a87` 前 10 步的 tip/dir/path_s/ins 逐位相同（全部 `0.00e+00`），说明仪表化不改变轨迹。

对修正后的 `vel_corr` 与同一帧端点位置差分 `(dof[t]-dof[t-1])/0.132`：

| t | cos(方向) | |v|/|Δp/Δt| |
|---|---|---|
| 1 | 0.999 | 1.27 |
| 2 | 0.947 | 1.09 |
| 3 | 0.685 | 1.22 |
| 4 | 0.997 | 0.85 |
| 9 | 0.978 | 1.53 |

方向一致性高；比值在 0.85–1.53 之间，符合“瞬时速度 vs 0.132 s 外层平均”的差异，单位按 mm/s 使用。

交叉校验：

- 未反转的 `vel_raw[0]` 为 0（基端非活动节点）；
- `vel_raw[-1]` 与 `vel_corr[0]` 完全相同（如 `[-1.45, 2.88, 7.98]`），证明反转顺序正确；
- `vel_corr` 的时间维平均标准差约 `0.0299`，不再是常数帧。

## 5. 接触观测

SOFA v23.06 场景已包含两个 `ContactListener`：

- `vessel_contact_listener`：vessel triangles × instrument_points；
- `vessel_line_contact_listener`：vessel triangles × instrument_lines。

可用接口：`getContactPoints()`、`getContactElements()`、`getDistances()`、`getNumberOfContacts()`。

返回结构（实测）：

- `getContactPoints()`：`(id1, Vec3d, id2, Vec3d)`；
- `getContactElements()`：`(id1, elem1, id2, elem2)`，本场景 id1=血管、id2=器械；
- `getDistances()`：每个接触一个接近 0 的距离（m 或 mm 的 SOFA 内部单位按场景 mm 使用；实测为 `-9e-06` 量级）。

新增侧车逐 step 记录：

- 点/线接触数量；
- 每个接触的原始血管单元号、器械碰撞元素号；
- 器械侧/血管侧接触点三维坐标；
- 器械接触点投影到有效梁的弧长、节点号、梁中心线距离；
- 器械归属：从尖端向后 `ins[0]-ins[1]` mm 内为导丝，之后为导管；
- 是否位于尖端 1 mm 内（`contact_at_tip`）。

首批 10 步验证共记录 19 个点接触，全部映射到导丝；其中 8 个位于尖端 1 mm 内。

## 6. 尖端 signed≈0.15 mm 与 LMD 的关系

冻结配置 `lmd_contact=0.15 mm`（`contactDistance`），`lmd_alarm=0.5 mm`。

在 51 入口窗口观察到：

- 尖端到碰撞网格的 signed clearance 稳定在 0.149–0.150 mm；
- ContactListener 在该处报告点接触，器械侧接触点投影到尖端（`arc_from_tip≈0`），距离约 `-9e-06`；
- 因此 0.15 mm 不是“还有 0.05 mm 自由间隙”的证据，而是 **LMD 接触壳层/接触约束已激活** 的几何标志。BeamAdapter 的点碰撞模型位于梁中心线，`contactDistance` 是检测/约束壳层；不能用“signed − 尖端半径”再解释为自由间隙。

旧报告中“表面间隙约 0.05 mm”的解释已被本条修正。

## 7. 不能伪造的量

- `ContactListener` 没有可靠的接触反力、约束乘子或梁内力接口；
- `LCPConstraintSolver` 只暴露 `tolerance`、`maxIt`、`build_lcp`、`mu` 等配置，未暴露逐接触乘子；`constraintForces` 长度仅作诊断记录，不解释为 N；
- 因此本报告不使用“接触数量”或“弯曲角”伪造接触力/弹性能。`bend_deg` 与 `jtip_geo_deg` 明确是 **几何代理**，不是材料应变或弹性势能。

## 8. 回归与复现

- 短程验证：`smoke/smoke_val`，10 步，tip/dir/path_s/ins 与 `er_a87` 前 10 步差异 0.0。
- 复现：
  ```bash
  cd /data1/wangtao/lerobot_training/endovascular
  source activate.sh
  export DISPLAY=:99
  D=diagnostics/branch37_postentry_final_validation
  python -u $D/run_validated.py --case-id smoke_val --impl nonmp --seed 2 \
    --policy replay --replay /tmp/replay10.json --steps 10 \
    --out-dir $D/smoke --markers
  ```
- 旧 NPZ 未改写；新数据在 `diagnostics/branch37_postentry_final_validation/`。
