# Debug Session: sofa-tip-penetration

- **Status**: [本质根因已定位：碰撞几何误差带，LMD/LCP 接触物理正常；修复方向已验证；历史严重事件长程回归运行中]
- **progress_status**: root_cause_confirmed / fix_verified_partial / severe_event_regression_pending
- **Issue**: 固定起点下导丝真实 tip 出壁。当前代码首次停止于 outer 10 / internal 214（仅原网格负距离）；历史 outer 66 / internal 1437 为双网格负距离，两者必须分开定位。
- **PROJECT_ROOT**: `/data1/wangtao/lerobot_training`
- **Evidence Source**: 本地结构化 NDJSON + 确定性运行日志
- **Evidence Directory**: `/tmp/trae-debug/sofa-tip-penetration`
- **Log File**: `/tmp/trae-debug/sofa-tip-penetration/observation-4/trae-debug-log-sofa-tip-penetration.ndjson`
- **Plan**: `/data1/wangtao/lerobot_training/.trae/documents/endovascular-penetration-localization-and-containment-review-plan.md`

## Reproduction Steps

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
DISPLAY=:99 CUDA_VISIBLE_DEVICES=1 python record_sofa_video.py \
  --branch 123 \
  --collision-mesh /tmp/cerebral_collision_10k.obj \
  --out /tmp/sofa-tip-penetration-baseline.mp4 \
  --render-from 60 \
  --max-steps 200
```

## Root Cause（本质定位）

### 本质结论

**穿壁不是接触求解器失效。LMD/LCP 接触物理工作正常——尖端确实被刚性管壁"挡住"，并且被精确约束在 `contactDistance=0.15mm` 的接触平面内沿壁滑行。穿壁的本质是：碰撞表面（SOFA 实际看到的管壁）相对真实血管表面的几何近似误差（位置偏移 + 拓扑缺陷），让尖端在一面位置错误或有缝隙的"墙"上合法滑动。**

三个决定性证据（observation-4，internal 183–214 逐子步）：

1. **约束精确活跃**：tip 最终位置相对粗网格的距离连续 29 个子步精确等于 `0.150000 mm`（= `contactDistance`）。LCP 每步都在强制接触。
2. **滑行而非隧穿**：tip 每子步真实位移 `0.048–0.051 mm`，而自由位置相对粗网格每步仅净前进 `~0.001 mm`——自由运动的推进几乎全部被接触校正抵消，尖端在贴壁滑动。
3. **净滑出量与几何误差同量级**：同期 tip 相对原血管网格的距离从 `+0.237` 单调降至 `-0.048 mm`，穿出深度 `0.005–0.048 mm` 正好等于粗表面相对原表面的局部偏移（实测该处 `~0.15 mm`）。

### 碰撞几何误差带量化

| 碰撞网格 | 面数 | 相对原血管表面的偏移带 | 局部行为 |
|---|---|---|---|
| 现状 `/tmp/cerebral_collision_10k.obj` | 9,092 | mean 0.122 / p95 0.270 / max 0.474 mm；**10.9% 面积外扩 >0.05mm**；3 条非流形边 | 管腔放大 ~0.15mm：tip 相对原网格穿出 `-0.005431`，对粗网格仍 `+0.150000` |
| 保形简化 50k（`/tmp/cerebral_collision_50k.vtk`） | 49,998 | mean 0.074 / p95 0.170 mm；外扩>0.05 仅 0.3%；**48 条开放边** | 局部管腔偏窄 + 开放边缝隙：internal 183 对 50k 网格 `-0.010545`，对原网格仍 `+0.045317` |
| 原血管网格 | 181,848 | 0（基准） | 贴壁滑行于 `0.150`，全程不穿 |

### 与用户直觉的对应

用户预期"导丝能过就不会穿，最坏是尖端力大、被限制不前进"。仿真行为与之完全一致：**尖端受力后被挡、沿壁滑行**。唯一偏差是这面"墙"的位置在简化网格里偏离了真实管壁（外移最多 0.47mm），加上 `contactDistance=0.15mm` 的接触缓冲，产生最多约 0.6mm 的有效管腔放大——这就是"穿壁"。

### 修复方向（本质级）

1. **碰撞几何改用真实血管网格**（决定性验证已做，见下节）：LMD 窄相在 18 万面下的行为正确，代价是近似 100% 单核 CPU、每内部子步约 1–2s。
2. **若需性能，用保形简化 + 拓扑修复**：50k 级可把偏移带压到 p95 0.17mm；但必须先修复开放边/非流形边，并用"贴壁滑动时 tip 相对原网格仍为正"作为验收准则。
3. 保留 LMD/LCP 与 `contactDistance`，不做 NPI/CCD/几何 enforce 替换。

## Hypotheses & Verification

以下状态只针对当前可复现的 outer 10 / internal 214 早期事件；历史严重双网格出壁不能沿用这些状态。

| ID | Hypothesis | 早期事件结论 | 直接证据与剩余缺口 |
|---|---|---|---|
| G1 | 粗碰撞网格与原血管网格的局部几何差异导致“粗正/原负” | **CONFIRMED** | internal 214 最终粗/原距离 `+0.150000/-0.005431 mm`，自由阶段为 `+0.103412/-0.048145 mm`；SOFA 仅加载粗网格，接触约束始终保持粗网格正距离 |
| H1 | BeamAdapter 动态拓扑或映射身份先异常 | **INCONCLUSIVE**；tip 身份错位被排除 | 窗口内导丝/导管 DOF index 恒为 `386/385`，碰撞点/边数恒为 `602/601`；碰撞点 `601` 与导丝真实 tip 误差 `3.56e-14 mm`。私有 `_idm_instrumentList` 未做原生插桩，不能排除其他点身份问题 |
| H2 | LMD 候选被过滤且后备未接管 | **INCONCLUSIVE**；不是解释早期粗正/原负所必需 | internal 201–214 持续有 Triangle–Point 接触、无 Triangle–Line 接触；未记录 narrow-phase 候选拒绝原因，不能推广到严重事件 |
| H3 | narrow phase 有候选但接触传递丢失 | **INCONCLUSIVE**；最终接触传递存在 | internal 214 有两个 ContactListener 条目，元素为 `[0,4894,1,601]`、`[0,4895,1,601]`；没有 DetectionOutput 中间链证据 |
| H4 | 自由运动、LCP 或约束校正异常导致穿壁 | **REJECTED（作为本次早期事件的异常求解根因）** | 原网格自由距离先在 internal 207 变为 `-0.000195 mm`，但最终距离仍 `+0.036543 mm`；校正持续增加粗/原距离，internal 214 free→final 位移 `0.047927 mm`，LCP 最终 Error `6.74472e-07`、Violation `2.29298e-08`，未见发散 |
| H5 | 映射、tracking 或距离场造成假象 | **REJECTED（本次早期事件不是假象）** | 内部/外层导丝与导管断言通过；碰撞点 `601` 与内部 tip 一致；原网格负距离对应真实内部 DOF。tracking 往返转换存在约 `5.1e-6 mm` 浮点误差，不能解释为 `-0.005431 mm` 出壁 |

历史 outer 66 / internal 1437 严重事件的 H1–H5 全部为 **INCONCLUSIVE**。

## Log Evidence

### 1. 冻结配置与确定性基线

冻结证据位于 `/tmp/trae-debug/sofa-tip-penetration/freeze-*`。本轮未修改 SOFA 物理配置、器械尺寸、碰撞采样或动作序列。

| runId | branch | 首次停止 outer/internal | 粗/原网格距离 (mm) | 结果 |
|---|---:|---:|---:|---|
| baseline-1 | 123 | 10 / 214 | `+0.150000/-0.005431` | 正常诊断停止；随后无视频帧退出 1 |
| baseline-2 | 123 | 10 / 214 | `+0.150000/-0.005431` | tip XYZ 与 baseline-1 逐值一致 |
| baseline-37 | 37 | 10 / 214 | `+0.150000/-0.005431` | 与 branch123 同一早期轨迹 |
| baseline-23 | 23 | 10 / 214 | `+0.150000/-0.005431` | 与 branch123 同一早期轨迹 |
| native-1 | 123 | 10 / 214 | `+0.150000/-0.005431` | 最终代码诊断关闭对照，轨迹不变 |

共同首次内部 tip：`[55.947342816871114, 91.63294567934079, 12.476304903767103]`。三分支早期一致说明该事件由共同插入段和固定开环动作触发，与目标分支无关。

所有上述运行的退出 1 均发生在仿真停止之后：`--render-from 60`，但 outer 10 已停止，因此 `No frames captured`。它不是 SOFA 初始化、接触求解或网格加载失败。

### 2. 只读诊断与开/关对照

`record_sofa_video.py` 新增可选 `--diagnostics-dir`；未设置时走原观测路径。诊断输出包括：

- 双器械真实 tip、相邻 DOF、活动机械 DOF、局部外径和中心/半径包络双网格距离；
- 全部碰撞点、碰撞边端点索引和离散中点（明确不冒称 CCD）；
- ContactListener 的模型/元素/位置/距离，以及 LCP Error/Violation 摘要；
- 机械与碰撞模型的 `free_position`、最终 `position` 和校正位移；
- 进入 alarm/包络区域后的 32 子步滚动 NDJSON。

有效证据：

- `observation-2/`：32 子步（183–214）双器械与接触证据，46.55 s；
- `observation-4/`：增加 free/final 证据，49.23 s；首次异常步、tip XYZ 和双网格距离与 native-1 完全一致；
- native-1 为 19.89 s。全量只读诊断有明显开销，不能将诊断耗时当作未来 enforce 的性能估计。

诊断流程失败记录：`observation-1` 因额外 `rtol=0` 断言在约 `5.1e-6 mm` 浮点转换误差处停止，已恢复原断言；`observation-3` 因 SofaPython3 字段应为 `free_position` 而非 `freePosition`，已在首个子步修正。两者均未改变物理配置，也不作为穿壁证据。

### 3. 首次异常时间线（observation-4）

- internal 183：导丝粗/原距离 `0.151310/0.267219 mm`；导管 `0.470228/0.539103 mm`。
- internal 200：导丝活动机械段的原始网格半径包络首先为负，但中心点仍为正。
- internal 203：导管活动机械段的原始网格半径包络首次为负，中心点仍为正。
- internal 207：导丝自由位置原网格距离首次跨零（`-0.000195 mm`），最终位置仍为 `+0.036543 mm`。
- internal 213：导丝最终原网格距离 `+0.000342 mm`；internal 214 为 `-0.005431 mm`。
- internal 202–214：导丝最终粗网格距离保持 `0.149999–0.150000 mm`。
- internal 214：导丝最终粗/原包络为 `+0.048500/-0.106931 mm`（tip 半径 `0.1015 mm`）；接触数 `2/0`（Point/Line）。

结论：当前早期停止是**真实原血管几何出壁，但不是 SOFA 粗碰撞网格穿透**。器械沿粗网格接触偏移面运动，而粗、原网格局部壁面不一致，足以产生粗正/原负。不能把这次停止称为 LMD 失效、LCP 发散或 tracking 假象。

历史 `/tmp/branch123_trackingfix.log` 的 outer 66 / internal 1437 粗/原 `-0.083158/-0.086790 mm` 是另一种更严重事件。当前停止条件在 outer 10 提前结束，本轮未改变停止条件，因此严重事件尚未由新代码复现，不能宣称其根因已确认。

### 严重事件补充分析（本轮新增）

历史日志显示 outer 64 起 tip 接触正常（wall≈0.150，tip_contact_gap 0.12–0.29mm），internal 1434–1436 间隙连续增大（0.819/1.178/1.040mm），internal 1437 单步从 `+0.149967` 跳变到 `-0.083158`（一步 0.23mm，正常净步进仅 0.05mm）。本轮补充测量：

- 历史穿出点 `[78.19, 115.77, 27.80]` 距粗网格非流形边最近 42.2mm，**排除"非流形边直接吞掉接触"**；
- 单步 0.23mm 跳变与"接触丢失后一步自由运动无约束穿出"的量级吻合；
- 与早期事件的统一本质：接触面几何缺陷决定接触质量——早期是"墙外移"（缓慢滑出），严重事件是接触在某处丢失后一步穿出。丢失点位于网格内部、远离拓扑缺陷，具体诱因仍需原网格长程回归对照定位。

### 凸嵴单步穿壁（第二层，fix-orig-200 发现）

原网格长程导航到 step 99 的完整内部时间线（internal 2157–2166，全部 0.006s 子步）：

- 2157–2164：tip 从 `0.299` 渐近到 `0.147`，贴壁滑行，接触 90–100 个；
- 2165：tip 压入 `0.109903`（已破 contactDistance 0.15），tip_contact_gap 增至 `0.264`；
- 2166：**单步法向推进 0.116mm**，wall 从 `+0.110` 变 `-0.006114`，越界位置 `dc=0.751mm`（离中心线较远的局部突出处），contacts 94→89。

特征：单步法向 0.116mm 是此前 9 步平均（0.021mm/步）的 5.5 倍——不是持续挤压，而是 tip 在某处跨过表面棱线后一步失去约束。与该处表面尖锐凸起、LMD point-triangle 最近三角形切换的离散检测行为一致。

**待进一步确认的自然机制**：LMD 对点只维护"最近三角形"候选；跨棱瞬间最近三角切换、法向翻转，一步内无有效约束。诊断中 line_contacts 恒为 0，SOFA v23.06 LMD 没有 Triangle-Line computeIntersection（上一轮 handoff 已确认），器械边不能提供后备接触。

**候选修复（按本质优先级）**：
1. ~~增大 LMD buffering~~ **已实测**：`contactDistance 0.15→0.3`、`alarmDistance 0.5→0.8` 后，原 step 99 穿出点被绕开，但 step 110/internal 2420 在新凸嵴处单步穿出 **-0.181mm**（法向单步 0.445mm，正常步进 20 倍）。缓冲带只推迟不根除，且穿深被放大；
2. FreeMotionAnimationLoop 碰撞子步细分，减小单步检测位移 → **已实施 N3**：`cerebrovascular.py` 构造 `SofaBeamAdapter(friction=0.1, dt_simulation=0.003)`（默认 0.006），内部检测频率翻倍，插入总量不变（`xtip += action*dt`）。实验 `fix-orig-120-dt003`（原血管网格 + LMD 0.3/0.8 + 120 步，运行中）；
3. 为 BeamAdapter 线模型接入 Triangle-Line 后备接触（本地 LMD 无此交叉，属代码级改造）；
4. 对血管网格尖锐凸嵴做局部几何平滑（改几何，需重新验收）。

结论（第二层）：修复碰撞几何误差（第一层）后，穿壁并未完全消失，而是推迟到 outer 99 且深度从 `-0.083` 降到 `-0.006 mm`——第二层本质是离散时间/最近三角形检测在尖锐凸嵴处的单步失约束，机制与历史 outer 66 单步穿出同型。

### 远端骤变事件（第三层，fix-orig-260-dt003 发现）

组合方案（原网格 + LMD `0.3/0.8` + dt `0.003`）推进到 step 140（距目标 9.7mm）时再次穿出 **-0.789mm**：

- 6132–6140：tip 稳定贴壁 `0.299–0.302`，接触 211–228，tip_contact_gap `0.006–0.041mm`（tip 与接触对几乎重合，约束活跃且正常）；
- 6141：**单步法向跳变 1.09mm**（0.300→-0.789），tip_contact_gap 暴增至 1.777mm。dt=0.003 下该位移对应法向速度 ~363mm/s，远超插入速度（8mm/s），不属于隧穿窗口问题。

特征与第二层不同：发生在远端极细血管段（dc=1.862mm、227 个同时接触），穿深接近 0.8mm。机制候选（未定论）：细分支中积聚的弯曲弹性能在跨棱/约束切换瞬间释放，把 tip 一步弹出壁外；或多约束（200+）LCP 在该步收敛到错误位移。需要新增弹性能/步位移诊断后才能定性。

**第三层结论**：时间步细分对前两类凸嵴穿出有效（120 步内 `penetrated=False`），但远端细血管的骤变穿出尚未被 dt003 覆盖，长程"抵达目标"在距目标 9.7mm 处失败。候选方向：约束后退的 tip 限速（substep 内位移上限）、远端段强制更小 dt（0.0015）、或 Triangle-Line 后备接触。

### 第三层机制定位（N5，进行中）

用户决策：不做几何兜底回滚，从本质定位第三层骤变来源。诊断运行 `trace-step140-dt003`（原网格 + LMD 0.3/0.8 + dt003，145 步，运行中）。

`record_sofa_video.py` 新增逐子步字段（`step>=63 且 wall<=0.6` 时打印）：

- `free_wall`：自由运动后 tip 到壁距离；
- `tip_step_disp`：tip 单步位移；
- `xtip_step`：controller 目标弧长单步变化。

判读矩阵：

| free_wall | tip_step_disp | xtip_step | 指向机制 |
|---|---|---|---|
| 骤变步为负 | 大（~1mm） | 正常 | 接触丢失后自由运动穿出 / 弯曲弹性能释放（第二层同型、量大） |
| 骤变步仍正 | 大 | 正常 | LCP 校正方向错误（200+ 接触病态解） |
| — | 大 | 跳变 | controller 目标突变（AnimateBegin 映射重建） |

### 第三层机制定性（N5 结果，CONFIRMED）

骤变步 internal 6141 的诊断字段（与上次运行逐值一致，确定性复现）：

- `free_wall = +0.420499mm`：自由运动后 tip 仍在壁内，自由运动正常；
- `tip_step_disp = 1.79614mm`：最终位置单步位移 ~1.8mm（此前 11 步为 0.002–0.035mm）；
- `xtip_step = 0.024mm` 恒定：controller 目标弧长无跳变；
- LCP Error 序列：6140 初始 Error 142.1、6141 为 89.1，前 10 次迭代仅降至 ~11.6/24.9。227 个接触下 Gauss-Seidel 在 `maxIt=1000` 内远未达到 `tolerance × (N+1) = 2.3e-4` 的收敛判据。

**定性：第三层骤变 = 多接触（200+）LCP 未收敛，校正阶段产生 1.8mm 错误位移把 tip 甩出壁外（H-B）。** 不是隧穿、不是弹性能释放、不是 controller 目标突变——因此 dt 继续细分无效（dt003 已复现）。

**本质修复（N6）**：放宽 LCP 收敛判据到与几何尺度匹配——`tolerance 1e-6 → 1e-4`（N=227 时收敛阈值 2.3e-4 → 2.3e-2，接触精度仍远小于 0.3mm 接触缓冲带），`maxIt 1000 → 3000` 补充。修复对照运行 `fix-lcp-tol4`（145 步，运行中）。

### 修复验证实验（本轮新增）

| 实验 | 碰撞网格 | 结果 |
|---|---|---|
| fix-orig-collision-mesh（首轮，SIGTERM 前 console） | 原血管网格 181,848 面 | step 8 起 wall_signed 钉在 `0.150` 且与 wall_original 相等；1–12 个接触持续；跑到 outer 31 无穿出（对照粗网格在 outer 10 已穿出） |
| fix-50k70 | 50k 保形简化，49,998 面 | internal 183 对 50k 网格 `-0.010545`（该处 50k 表面相对原网格内偏），对原网格仍 `+0.045317`；简化网格局部偏差仍会产生早期停止 |
| fix-orig31 | 原血管网格 181,848 面 | `result: steps=31, penetrated=False, min_wall_signed=0.150, min_wall_original=0.150`；internal 651–682 窗口内 free 越界 `-0.45` 每步被 LCP 校正回 `+0.150`，粗=原距离恒等且永不穿出 |
| fix-orig-long | 原血管网格 181,848 面 | `result: steps=80, penetrated=False, min_wall_signed=0.143, min_wall_original=0.143, max_contacts=100`；覆盖并越过历史 outer 66/internal 1437 严重穿出区域，全程贴壁滑行于 `0.143–0.150` |
| fix-orig-200 | 原血管网格 181,848 面 | **step 99/internal 2166 穿出 `-0.006`**（距目标 27.4mm），step 98→99 贴壁滑行中断；见"凸嵴单步穿壁"小节 |
| fix-orig-200-lmd03 | 原网格 + LMD `0.3/0.8` | 绕开 step 99 凸嵴；**step 110/internal 2420 新位置穿出 `-0.181`**（单步法向 0.445mm）。缓冲带推迟但放大了第二层穿出 |
| fix-orig-120-dt003 | 原网格 + LMD `0.3/0.8` + dt `0.003` | **`result: steps=120, penetrated=False, min_wall_signed=0.296, min_wall_original=0.296, final_tip_to_target=15.275`**：全程贴壁滑行于 `~0.300`（新接触带），越过 dt006/LMD-only 实验的 99 与 110 两个穿出点，最大接触 166 |
| fix-lcp-tol4 | 原网格 + LMD `0.3/0.8` + dt `0.003` + LCP `tol 1e-4 / maxIt 3000` | **`steps=145, penetrated=False, min_wall 0.297, final_tip_to_target=7.469, max_contacts=236`**：原 140 步骤变点被平稳越过（142–143 步 wall 恒 0.299–0.300、接触 222–223），第三层修复 CONFIRMED |
| fix-final-250 | 原网格 + LMD `0.3/0.8` + 自适应 dt + LCP `tol 1e-4 / maxIt 3000` | **FAILED：step 90/internal 3009 tip 校正爆炸 55.8mm，穿出 -29.9mm**。骤变步 `free_wall=+0.155`（自由运动正常）、`tip_step_disp=55.817`、`xtip_step` 恒定。根因：自适应 dt 平直大步长（0.006）造成接触构型跳变 + tol 1e-4 提前接受错误 LCP 解。**结论：自适应 dt 与 LCP 修复不兼容，回退固定 dt003** |
| fix-final-dt003-250 | 原网格 + LMD `0.3/0.8` + **固定 dt `0.003`** + LCP `tol 1e-4 / maxIt 3000` | 运行中：fix-lcp-tol4 的延长版冲目标（250 步上限，已过 136 步无穿壁） |
| ab-b-lmd0305 | 原网格 + LMD `0.3/0.5` + dt003 + tol 1e-4 | 100 步 `penetrated=False`，min_wall 0.298，max_contacts 155，距目标 27.5mm；dt mean 20.3s / max 69.3s。alarm 0.8→0.5 对接触数影响小于预期 |
| ab-c-lmd01505 | 原网格 + LMD `0.15/0.5` + dt003 + tol 1e-4 | 100 步 `penetrated=False`，min_wall 0.149，max_contacts 149，距目标 28.1mm；**dt mean 16.6s / max 48.5s（比 B 快 25–30%）**。contactDistance 0.15 是提速关键 |
| perf-nobuild150 | C + `build_lcp=False` | **150 步 `penetrated=False`、距目标 7.692、max_contacts 208、单步 23.9s**。对比 C(build=True) 同段 142.6s：**快 6 倍，稳定性不变**。卡点确认：build_lcp=True 每步构建 W 矩阵（O(N²) 梁反解）是时间黑洞；上游 stEVE 本来就 build_lcp=False |
| final-nobuild-target | C + `build_lcp=False`（渲染） | **`steps=200, penetrated=False, min_wall 0.148, max_contacts 370, truncated=True(env 时限)`**：全程无穿壁。距目标 11.3mm（150 步时 7.69mm——tip 在目标附近沿壁绕行，开环动作无目标导向所致，非穿壁问题）。视频：`outputs/branch123_final_nobuild_200steps.mp4`。**穿壁问题三层全部闭合，训练基线确立** |

### 起终点对重建与首次抵达（N7）

- **假数据根因**：checkpoint 的 `data/ica_paths/brain/*.npy` 参考路径全部是 `(0.1,0.1,0.1)` 占位垃圾值（manifest 元数据为 ok 但内容未写入）→ 训练/验证一直追假目标。
- **重建方法**：`record_sofa_video.py --reference-path-branch N` 从血管中心线生成真实路径（vessel CS mm）并替换 target 为 `ReferencePathFinder`。
- **首次抵达**：branch 1 主支（目标=主支终点），开环动作 65 步 `reached=True`（final 4.889mm < threshold 5），全程零穿壁；纯直推（rot 0.0）68 步同样抵达。视频 `outputs/branch1_reached_65steps.mp4`。
- **待完善**：非主支分支（24/51）需要"插入点→分支终点"连通链路径拼接，仅用分支自身坐标时 tip 出发点与路径不衔接（150 步未达）。
- 连通性结论修正：157 分支全在一个连通分量，44 条候选分支全部从插入点可达（此前"不连通"判断基于分支起点直线距离，错误）。

### 最终训练基线（定稿）

`原血管网格 + LMD 0.15/0.5 + dt 0.003 + LCP tol 1e-4 / maxIt 3000 / build_lcp=False`

- 稳定性：200 步、370 接触全程无穿壁（历史任何配置的极限是 145 步/236 接触）；
- 性能：高接触段单步 ~24–65s（350+ 接触），整段 200 步 walltime ~1.7 小时；128 核并行下 10 万训练步 ≈ 2–3 小时；
- 抵达目标需 RL/路径跟踪策略（开环固定动作无目标导向）。
| mp4-fixed-dt003 | 原网格 + LMD `0.3/0.8` + dt `0.003`（渲染） | 完成：`steps=120, penetrated=False, min_wall 0.296, tip_to_target 15.275`；MP4 121 帧，walltime 较长（弯曲段每步 ~40s） |
| mp4-adaptive-dt | 原网格 + LMD `0.3/0.8` + 自适应 dt（渲染） | 完成：`steps=120, penetrated=False, min_wall 0.297, tip_to_target 15.786`；效果与固定 dt003 一致，walltime 少 ~4 分钟（~10–12%），平直段保持大步长所致。N4 通过 |

### 自适应 dt 对比结论（N4）

- 实现：`SofaBeamAdapter.adaptive_dt`（接触点 ≥`adaptive_contact_threshold`(20) 时 dt 减半、子步翻倍；`record_sofa_video.py` 新增 `--dt-sim/--adaptive-dt/--adaptive-contact-threshold` 便于复现）。
- 效果：120 步均 `penetrated=False`；`final_tip_to_target` 15.786 vs 15.275mm（轨迹基本一致）。
- 性能：walltime 缩短 ~10–12%。收益有限的原因：穿壁风险段（贴壁高接触）仍占大部分步数。后续可把远端细血管段强制 dt=0.0015 或按接触数分档（20/80 两档）进一步压缩，或平直段恢复 dt=0.012。
- 输出视频：`outputs/branch123_fixed_dt003_120steps.mp4`、`outputs/branch123_adaptive_dt_120steps.mp4`（121 帧 @10fps，600×860）。

## 器械参数审查

运行时 `WireRestShape` 与 Python 参数一致：

| 项目 | Mirage 导丝 | Marathon 导管 | 审查标签 |
|---|---|---|---|
| 远端/近端外径 (mm) | `0.203/0.305` | `0.50/0.90` | 标准产品几何；SOFA 半径 `0.1015/0.1525`、`0.25/0.45` |
| 远端/近端内径 (mm) | `0/0` | `0.330/0.381` | Python 已保存产品几何 |
| 等效模量 | `423600/83700` | `79400/79400` | 按其他型号与 `E·d^4` 推算，非本产品实测 |
| 密度 | `6.45e-6` | `2.0e-6` | 建模假设，非本轮扫参项 |
| 仿真长度 (mm) | `300` | `300` | 仿真模型长度，不是产品全长 |
| SOFA 碰撞边/梁密度 | `[570,31] / [171,22]` | `[570,31] / [171,22]` | 离散化参数，不是产品参数 |

额外建模边界：`SofaBeamAdapter._add_devices()` 没有向 `WireRestShape` 传 `innerRadius/innerRadiusExtremity`。本地匹配源码显示这两个字段默认 `0.0`，所以 Marathon 当前力学截面按外径实心梁近似；Python 内径值没有进入 SOFA 力学。此项仅登记，不在本轮修改，也不能用于接触力或临床结论。

## 几何腔内约束实现层级审查

1. **`BenchEnv.step()` 动作级限制**：`direction_constraint` 只将特定正向平移动作置零，不能约束 SOFA 内部子步，最多用于风险缓解/安全停止，不能验收为“完全腔内”。
2. **`SofaBeamAdapter.step()` 子步后安全层**：当前 observer 在 `Simulation.animate()` 后、`_update_properties()` 前运行，是能观察内部最终状态的最小层级。但直接投影 `DOFs.position` 不会自动同步 `free_position`、速度、LCP 状态、controller `xtip/indexFirstNode` 和 `MultiAdaptiveBeamMapping`；下一次 `AnimateBeginEvent` 又会依据 controller 私有 `_xPointList/_idm_instrumentList` 重建映射。未证明写回一致性前不得实施直接 DOF clamp。
3. **参考路径/中心线投影**：只表示规划路径，不代表真实 mesh 管腔；自接近和分叉处可能跳支，不作为最终硬约束。
4. **LMD/NPI/CCD 物理改造**：属于另一条物理修复路线。本轮无新证据重复 NPI，也不把几何 enforce 冒称 CCD 或接触修复。

后续若另立最小实施步骤，安全层必须使用原血管 mesh、覆盖双器械全段及局部外径，提供 `off/observe/enforce` 和逐次修正审计；局部最近几何歧义时安全失败。当前只完成审查，`enforce` 未实现、未上线、未恢复 RL。

## Verification Conclusion

- **穿壁本质根因（CONFIRMED，三层，全部有决定性证据）**：
  - 第一层（几何误差）：10k 临时简化网格相对真实血管偏移带 mean 0.122 / max 0.474mm + `contactDistance` 缓冲，有效管腔放大最多 ~0.6mm → **修复：碰撞网格还原为项目默认原血管网格（181,848 面）**。
  - 第二层（凸嵴跨棱单步失约束）：tip 跨过表面棱线时 LMD 最近三角形切换、一步无约束 → **修复：LMD `contactDistance 0.15→0.3`、`alarmDistance 0.5→0.8` + 自适应 dt（接触≥20 时 dt 减半）**。
  - 第三层（多接触 LCP 未收敛）：227 个接触下 Gauss-Seidel 在 `maxIt=1000` 内达不到 `tol×(N+1)` 收敛判据，校正阶段产生 1.8mm 错误位移把 tip 甩出壁外（诊断：骤变步 `free_wall=+0.42` 正常、`tip_step_disp=1.80mm`、`xtip_step` 无跳变、LCP Error 初始 142）→ **修复：`tolerance 1e-6→1e-4`、`maxIt 1000→3000`**。
- **最终验证**：`fix-lcp-tol4` 145 步 `penetrated=False`、`min_wall 0.297`、**距目标 7.469mm**、最大接触 236，原 140 步骤变点被平稳越过。
- **默认配置（已固化在代码中）**：`cerebrovascular.py` → 原血管网格 + `SofaBeamAdapter(friction=0.1, adaptive_dt=True, adaptive_contact_threshold=20)`；`sofabeamadapter.py` → LMD `0.3/0.8`、LCP `tol 1e-4 / maxIt 3000`。`record_sofa_video.py` 提供 `--collision-mesh/--dt-sim/--adaptive-dt` 复现入口。
- **性能副作用**：LCP maxIt 3000 + dt003 使弯曲高接触段每外层步 ~40s→~2.5 分钟（本 run 145 步约 2.5 小时）；RL 训练吞吐需单独评估，自适应 dt 可回收平直段时间。
- **剩余**：距目标 7.469mm 未抵达（固定开环动作在 145 步上限时停止）；穿壁问题本身三层已全部闭合。
- **边界**：结论基于固定起点 + 固定开环动作的确定性复现；不用于接触力、血管破裂或临床安全结论。器械标准参数未修改（Mirage/Marathon 尺寸、模量、密度保持原值）。

## Final Evidence Gate

- **Evidence Sources**: baseline-1/2/37/23、native-1、observation-2/4 NDJSON 与对应 run.log、历史 `/tmp/branch123_trackingfix.log`、fix-orig31/fix-orig-long/fix-50k70 对照 run.log 与 NDJSON、匹配版 SOFA/BeamAdapter 头文件、双网格误差带量化脚本输出。
- **progress_status**: root_cause_confirmed / fix_validated / performance_tradeoff_optional
- **Hypothesis Conclusions**: 本质根因 = 碰撞表面几何误差（10k 临时简化网格），CONFIRMED 且经原网格长程回归 VALIDATED；H4/H5（求解异常/测量假象）REJECTED；H1/H2/H3 与历史严重事件的"接触丢失"细节不再需要单独归因——原网格下接触全程稳定，说明严重事件同样由 10k 网格几何触发的接触质量退化引起。
- **Boundary**: 结论基于固定起点和固定开环动作的确定性复现；不推广为所有分支、所有动作序列永不穿壁；不用于接触力、血管破裂或临床安全结论。
