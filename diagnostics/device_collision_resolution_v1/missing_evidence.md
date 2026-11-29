# 缺失证据清单（missing evidence）

日期：2026-11-24

以下内容无法从当前工程、公开网页或本机 SOFA 安装中可靠获得。
在补齐之前，相关数值不得写成“实测”或“已验证”。

---

## 1. 器械力学参数

| 缺失项 | 具体路径/来源 | 用途 |
|---|---|---|
| Mirage 0.008″（103-0608）的 EI(s)、GJ(s) 沿长度分布 | Medtronic 官方 IFU/技术数据表；或厂商/第三方台架测试 | 替代当前由 Synchro 14 推算的 423.6/83.7 MPa |
| Marathon 1.5F（105-5056）的 EI(s)、GJ(s) 沿长度分布 | Medtronic 官方 IFU/技术数据表；或台架测试 | 替代当前由 Echelon 10 推算的 79.4 MPa |
| 两种器械的真实 taper 长度/剖面 | 厂商图纸或显微测量 | 替代“距远端 2.513 mm 单步变径”的假设 |
| Mirage 100 mm coil 的柔顺段力学 | 厂商图纸/台架 | 当前模型只把 2.513 mm tip 作为软段，100 mm coil 未建模 |
| Marathon 250 mm 涂层的力学作用 | 厂商图纸/台架 | 当前模型不区分涂层段 |
| Marathon 近端真实模量 | 厂商/台架 | 当前近端 = 远端 = 79.4 MPa 是假设 |
| 两种器械的真实自然形状（Mirage 预弯、Marathon flow-directed 直头） | 厂商图纸/显微 CT | 当前 2 mm/72° J-tip 是工程假设 |

## 2. 插件/版本能力

| 缺失项 | 证据 | 影响 |
|---|---|---|
| SOFA v23.06 的 TightInclusion CCD | 本机安装无该组件；官方文档说明 v25.12+ | 连续碰撞只能靠球+Line/Line 离散覆盖，非数学完备 |
| Triangle/Line 在 `LocalMinDistance` 中生效 | `LocalMinDistance.h:37-56` 明确列为 ignored | 不能把 Triangle-Line 当作有效通道 |
| 约束乘子 Python 绑定 | `LCP.constraintForces` 步后为空；无 `getConstraintForce` 绑定 | 只能报告检测接触数和 LCP 约束数，不能报告真实接触力 |
| 独立双器械 DOF/内部接触插件 | 当前 BeamAdapter 只提供共享梁 + MultiAdaptiveBeamMapping | 无法在本轮建立真实导丝-导管内部接触 |

## 3. 未完成的验证

| 缺失项 | 说明 |
|---|---|
| branch_37 全路径双器械验证 | 本轮按约束未跑；需在新碰撞模型通过真实脑血管网格短验收后再评估 |
| 真实脑血管网格上的新碰撞模型 A/B | 本轮只在独立圆管几何上验证；未在 `cerebral_collision.obj` 上跑新模型 |
| 分叉薄隔/极薄管腔的连续碰撞 | D2 只覆盖粗圆管；分叉/薄隔/极小半径未穷尽 |
| 0.05 mm margin 对照 | 本轮 0.02 已满足验收；0.05 只会把 standoff 增加 0.03 mm，不改变半径归属。若需要可运行 `run_radius_case.py --margin 0.05` 补一条，不计入本轮 8 条正式实验 |
| J-tip 在 0.8 mm 入口的卡住修复 | debug 观测到，但本轮禁止修改 J-tip；需单独的自然形状/入口几何研究 |

## 4. 建议补齐顺序

1. 先补 Mirage/Marathon 的 EI/GJ 与 taper（决定力学可信度）；
2. 再补真实自然形状（决定 J-tip/flow-directed 入口行为）；
3. 在真实脑血管网格上跑新碰撞模型的 wire-only + 短双器械 A/B；
4. 若仍需连续碰撞保证，评估升级 SOFA 或实现 CCD；
5. 最后才评估 branch_37/SAC。
