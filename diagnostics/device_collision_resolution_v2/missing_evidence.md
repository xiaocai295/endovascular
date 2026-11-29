# device_collision_resolution_v2 缺失证据

日期：2026-11-24

---

## 1. 无预弯单因素对照（R3）BLOCKED

**尝试**：用与真实 J-tip 完全相同的长度（300 mm）、key_points
（0 / 297.4867 / 300）、`num_edges_collis=(595,6)`、`density_of_beams=(179,4)`、
半径（0.1525 / 0.1015）、E（83700 / 423600）构造非程序化直线 rest shape，只改变自然形状。

**结果**：`WireRestShape::getCollisionSampling` 报错
`x_curv 596.387 is not between keyPoints 0 297.487 300`。非程序化 WireRestShape
的局部弧长计算不能保持 J-tip 的分段采样；按任务要求停止，未用 60 mm 均匀直梁替代。

**需要补的证据**：
- 一个能在程序化/非程序化 rest shape 中都显式使用相同 `key_points` 和
  `num_edges_collis` 的 no-precurve 构造；或
- 对 `WireRestShape` 的非程序化采样做最小诊断修补（只在本地副本，不改共享安装），
  使直线 mesh 的局部弧长与 key_points 对齐。
- 在该对照完成前，J-tip 入口失败只能确认“存在”，不能 100% 归因于自然形状。

## 2. 真实脑血管网格短场景

本轮所有新实验都在独立圆管几何上完成；未在 `cerebral_collision.obj` 上跑 v2 模型。

**需要补的证据**：
- wire-only 在真实脑血管网格上的准静态碰撞（1 条短 run）；
- 短双器械（导管 + 导丝）在真实网格上的静态/准静态碰撞；
- 使用实际网格 signed distance + chord 安全检查；
- 记录碰撞通道、实际映射、半径、最小实体间隙。

## 3. 连续梁段三角面内碰撞

D2 修正 ds=2.0 mm 后，球心安全但球间弦穿透实际三角面 **−0.0232 mm**（运行时安全停止），
离线最坏 −0.0617 mm。当前球 + Line/Line 不足以保证面内覆盖。

**需要补的证据/方案**：
- 加密碰撞点（例如 4 条/mm）后的对照 run；
- 加密 vessel 碰撞网格后的对照 run；
- 或连续碰撞/CCD（SOFA v23.06 不具备 TightInclusion CCD，需要升级或自实现）。

## 4. 双器械 Python 映射 fallback

实际 C++ 映射在导管领先阶段与 Python 重建不一致（xpl 13.1 mm，595/602 id 不一致）。
物理模型已使用 C++ 实际映射；Python fallback 不可用于双器械导管领先状态。

**需要补的证据**：
- 如果生产环境不能加载本地 C++ 组件，需要修正 Python 重建的“step instrument”规则：
  当前用最低 id 覆盖器械，而实际 C++ 在导管领先时用导管；
- 修正后必须再次用实际 `xPointList/idInstrument` 做独立逐点对照；
- 不能再用同一个 Python 函数自证。

## 5. 微导管内径与真实 EI/GJ

- 内径 0.33/0.381 mm 没有传入 `WireRestShape`，当前按实心截面；
- Mirage/Marathon 的真实 EI(s)/GJ(s)、taper 剖面仍缺；
- 需要厂家/台架数据或明确的标定实验，不能编造。

## 6. 约束乘子

Python 端 `LCP.constraintForces` 在步后为空，无法读取真实约束乘子/接触力。
当前只报告检测接触数、LCP 约束数和实体间隙。若需要真实接触力，需要 C++ 导出或
SOFA 绑定扩展。

## 7. J-tip / 自然形状

真实 Mirage 的 100 mm coil 与预弯形状、Marathon 的 flow-directed 形状未建模；
当前 2 mm/72° J-tip 是工程假设。R2 入口失败与 J-tip 横向占用一致，但缺少 R3 对照，
不能完全排除入口几何/离散/摩擦的贡献。
