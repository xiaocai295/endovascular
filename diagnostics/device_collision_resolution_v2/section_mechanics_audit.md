# 截面力学与内径审计（阶段六）

日期：2026-11-24
工程：`/data1/wangtao/lerobot_training/endovascular`

---

## 1. 结论

**微导管的内径没有进入实际截面力学计算。当前导丝和微导管都按实心圆截面计算。**

- `jshaped.py` 保存了 `inner_radius` / `inner_radius_extremity`；
- `cerebrovascular.py` 把 Marathon 的 0.33/0.381 mm 内径传给 `SOFADevice`；
- 但 `sofabeamadapter.py` 构造 `WireRestShape` 时只传 `radius` / `radiusExtremity`，
  **没有传 `innerRadius` / `innerRadiusExtremity`**；
- `WireRestShape` 的这两个 Data 默认值为 0.0，因此截面按实心圆计算。

## 2. 实际 EI/GJ 计算路径

### 2.1 WireRestShape 截面

`WireRestShape.inl:250-266`：

```
beamSection1._Iz = π*(r^4 - rInner^4)/4
beamSection1._Iy = beamSection1._Iz
beamSection1._J  = beamSection1._Iz + beamSection1._Iy
beamSection2._Iz = π*(r_tip^4 - rInner_tip^4)/4
```

- `beamSection1` 对应 `x_curv <= straightLength`（直段，r=radius）；
- `beamSection2` 对应 `x_curv > straightLength`（tip 段，r=radiusExtremity）；
- `rInner` / `rInner_tip` 目前都是 0（未传）。

### 2.2 力学参数选择

`WireRestShape::getInterpolationParam(x_curv, ...)`（`WireRestShape.inl:465-508`）
按 `x_curv` 选择 `beamSection1` 或 `beamSection2`，输出 `_A/_Iy/_Iz/_J` 等。

`AdaptiveBeamForceFieldAndMass`（`AdaptiveBeamForceFieldAndMass.inl:118-138`）：

```
EIy = E * _Iy
EIz = E * _Iz
K[0][0] = E * _A / L
K[3][3] = G * _J / L
```

其中 `G = E / (2*(1+ν))`。所以：

- 弯曲刚度 `EI = E * π*(r^4 - rInner^4)/4`；
- 扭转刚度 `GJ = G * π*(r^4 - rInner^4)/2`；
- 轴向刚度 `EA = E * π*(r^2 - rInner^2)`。

### 2.3 当前数值（实心）

| 器械/截面 | r (mm) | rInner (mm) | 当前 Iz (mm^4) | 当前 J (mm^4) | 若用内径 Iz (mm^4) | 实心/空心 EI 比 |
|---|---|---|---|---|---|---|
| 导丝远端 | 0.1015 | 0（实心，正确） | 8.34e-5 | 1.67e-4 | 8.34e-5 | 1.000 |
| 导丝近端 | 0.1525 | 0（实心，正确） | 4.25e-4 | 8.50e-4 | 4.25e-4 | 1.000 |
| 微导管远端 | 0.250 | 0.165 | 3.07e-3 | 6.13e-3 | 2.49e-3 | **1.234** |
| 微导管近端 | 0.450 | 0.1905 | 1.610e-2 | 3.22e-2 | 1.559e-2 | **1.033** |

当前 E 值：导丝 423.6 MPa（tip）/83.7 MPa（straight）；微导管 79.4 MPa（tip/straight），
这些 E 值本身也是由其他器械 E·d⁴ 推算的，不是 Mirage/Marathon 实测。
所以当前微导管远端 EI 同时存在两个偏差：

1. 截面按实心：EI 高估约 **23%**；
2. E 值不是 Marathon 实测：偏差未知。

近端内径影响较小（约 3.3%），但仍不是真实空心截面。

## 3. 这是已确认的模型限制

- 导丝是实心丝，内径 0 是合理的；
- 微导管是空心管，内径 0.33/0.381 mm 未进入 `WireRestShape`；
- 当前微导管弯曲/扭转刚度偏高，远端尤其明显；
- 本轮**没有**修改生产刚度（按任务约束），只记录限制和最小修复方案。

## 4. 最小修复方案（下一阶段，未实施）

在 `sofabeamadapter.py` 的 `WireRestShape` 构造中补两行：

```python
innerRadius=sofa_device.inner_radius,
innerRadiusExtremity=sofa_device.inner_radius_extremity,
```

- 这会同时改变 `_A/_Iy/_Iz/_J`，进而改变 `EI/GJ/EA`；
- 必须重新标定/验证，不能直接当作“更真实”就上线；
- 本轮不改，因为任务明确要求“不改 EI/GJ、本轮不要未经标定就修改生产刚度”。

## 5. 证据

- `sofabeamadapter.py` `WireRestShape` 参数表（无 `innerRadius`）；
- `jshaped.py` `inner_radius`/`inner_radius_extremity`；
- `cerebrovascular.py` Marathon 参数（0.33/0.381）；
- `WireRestShape.inl:250-266, 465-508`；
- `AdaptiveBeamForceFieldAndMass.inl:118-138`。
