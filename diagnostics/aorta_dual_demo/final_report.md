# 腹主动脉双器械（导丝 + 微导管）真实运行

日期：2026-11-23
目录：`endovascular/diagnostics/aorta_dual_demo/`
性质：stEVE `FromMesh` + `SofaBeamAdapter` 真实物理；**无训练、无 SAC、无 `tip_guide`**；一条参考路径；脚本路径跟随。

## 1. 做了什么

- 把腹主动脉 STL（`vascular_navigation/data/raw/abdominal_aorta/...stl`）按毫米接入 stEVE 的
  `FromMesh` 血管树；中心线用 `centerline_graph.json` 的 31 条分支（`BranchWithRadii`）。
- 双器械：导丝 Mirage 0.008"（远端 0.203 / 近端 0.305 mm，tip 2 mm/72°，E=423.6/83.7 MPa）
  + 微导管 Marathon 1.5F 等效（0.50/0.90 mm，tip 2 mm/72°，E=79.4 MPa）。直径未改。
- 物理：friction 0.1、dt=0.003、44 子步、LMD 0.15/0.5、LCP tol 1e-4/maxIt 3000、build_lcp=False。
- 唯一新增的几何处理：原始 STL 法向朝外，单面碰撞会穿壁；生成了一份**仅翻转三角面绕向**
  的毫米制碰撞网格 `aorta_collision_flipped.stl`（尺寸未变，中心线 3092/3101 点在管内）。
- 参考路径：主动脉主干 `branch_7`（206 mm）→ 目标髂支 `branch_8`（22.6 mm）→ `branch_29`
  （44.6 mm），全长 **273.4 mm**；插入点在 `branch_7` 近端，方向沿主干切线。
- 控制器：只做基端平移的路径跟随；导丝 15 mm/s（偏离>12 mm 降到 8），微导管跟随到导丝后方 40 mm。
  没有旋转搜索、没有目标停止、没有回撤。

## 2. 运行结果（320 步，seed=0，墙钟 54 min）

| 指标 | 数值 |
|---|---|
| 步数 / 停止 | 320 / max_steps |
| 路径进度 | 最大 arc **211 mm / 273 mm（77%）**，最终投影卡在 206 mm |
| 沿路径正常段 | 到 arc≈188 mm（69%）时偏差约 7.8 mm，仍在管内 |
| 分叉后 | 在主动脉分叉（arc≈206，z≈−236）进入**更直的错误髂支**，继续到 z≈−455 |
| 最终尖端 | (24.3, 35.9, −454.7) mm；距目标 **257 mm** |
| 偏差 | 均值 79.6 mm，最终 227 mm |
| 管内/穿壁 | **321/321 步在网格内**，无穿壁 |
| 导丝插入 | 最终 443.4 mm |
| 导管插入 | 最终 402.3 mm；滞后 **41.1 mm** |
| 数值 | 无 NaN；max 单步位移 6.4 mm；LCP 未见异常爆发 |

**结论：这是一条真实的“参考路径存在、但导丝在分叉处进入更直的错误支并继续深入”的失败运行。**
与前面几何分析一致：目标支需转 77.8°，错误支只需 13.5°（直 64.3°）；纯正向推进的控制器
在这个分叉必然被错误支带走。

## 3. 产物

- `scene_aorta.py`：腹主动脉 FromMesh + 双器械场景
- `controller_aorta.py`：路径跟随控制器
- `run_aorta_dual.py`：运行器（记录每步 tip / ins / rot / 完整 DOF）
- `aorta_path.npy`、`aorta_insertion.npy`：路径与插入点
- `aorta_collision_flipped.stl`：法向朝内的碰撞网格（尺寸不变）
- `run_full/full.json`、`run_full/full.npz`：320 步完整轨迹（含 547×3 DOF）
- `run_full/analysis.json`：进度/偏差/管内统计
- `render_dual.py` + `video_frames/`：渲染脚本与帧
- 视频：`deliverables/aorta_wrong_branch/aorta_dual_instrument_run.mp4`（1500×800，24 fps，10 s）

## 4. 如果要“成功到达目标”

当前控制器没有目标前停止、没有分叉转向/回撤，也没有利用导管支撑主动改向；因此只能验证
“双器械能在腹主动脉里真实跑起来”，不能保证到达。要得到成功运行，至少需要：
1. 目标前减速/停止（避免 443 mm 过送）；
2. 分叉前用导管推进到分叉口并提供支撑；
3. 导丝/导管的旋转或预弯对齐目标支（类似脑血管 49→51 的预旋转）。
每条 320 步运行约 54 min；建议先做短程（分叉前 120 步）验证转向，再做全程。
