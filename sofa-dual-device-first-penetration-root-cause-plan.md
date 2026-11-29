# SOFA 双器械穿壁：首次失效根因定位计划

日期：2026-11-09  
调试会话 ID：`sofa-tip-penetration`  
状态：`PLANNED`，尚未执行；当前穿壁根因仍未确认。

## 1. 任务目标与边界

### 目标

只处理根因定位：在固定 branch123 起点和开环动作下，找到真实导丝 tip 穿壁之前的**第一条异常证据**，形成：

> 首次异常 → 接触或运动失效 → 粗、原网格同时穿壁

的完整因果链，并明确对应源码位置和运行时证据。

### 本计划不做的事

- 根因确认前不修改任何物理参数、碰撞算法或器械尺寸；
- 不实施 TipAware LMD、PR #203、Triangle–Line、NPI、CCD 或求解器修复；
- 不重复 `maxIt=10000`、接触距离、刚度、密度或采样密度扫参；
- 不把推迟穿壁、改变失败形式或安全停止称为根治；
- 不在本计划中展开修复方案和三分支修复回归，后续根据根因另定最小修复；
- 不恢复全量 RL。

导丝 Mirage 0.008″ 和导管 Marathon 1.5F 的真实尺寸保持不动，血管保持 `flipNormals=False`。

## 2. 已确认事实与历史记录

### 2.1 当前基线

- SOFA v23.06、BeamAdapter、stEVE、SofaPython3。
- LMD：`contactDistance=0.15`、`alarmDistance=0.5`、`angleCone=0.02`。
- LCP：`mu=0.1`、`tolerance=1e-6`、`maxIt=1000`、`build_lcp=True`；`initial_guess` 默认已为 1。
- `dt=0.006 s`，每个外层动作 22 个 SOFA 子步。
- 开环动作：导丝 8.0 mm/s、0.6 rad/s；导管 6.0 mm/s、0.4 rad/s；导管 tip 处路径半径 `<0.45 mm` 时停止导管。
- 固定插入点 `[57.28, 86.30, 5.91]`、方向 `[-0.33, 0.41, 0.85]`、初始旋转 `[0.25744424357926954, 0.10384619671527331]`。
- branch123 使用 seed 2；SOFA RNG 单独固定为 `np.random.default_rng(0)`。

### 2.2 已有直接证据

来自 `/tmp/branch123_trackingfix.log`：

- 真实 tip off-by-one 已修复，内部/外层 tip 有 `1e-6` 一致性断言；
- outer 64 多数子步真实 tip 粗网格距离约 `0.149–0.151 mm`，Point–Triangle 接触曾正常工作；
- outer 66 的 internal 1434–1436，tip 附近已有点接触的位置连续性丢失；
- internal 1437 首次越界：粗网格 `-0.083158 mm`、原网格 `-0.086790 mm`；
- 越界时 `tip_segment_gap=0`，说明 tip 仍位于至少一条碰撞线段上，但不能证明 point ID、设备归属和 submapping 稳定；
- `tip_contact_gap` 是到已有接触对位置的距离，不是壁面 clearance，不能单独证明漏检原因。

目前只能得出“接触输出先失去连续性，随后真实 tip 出壁”，不能进一步指定根因。

### 2.3 不再盲目的重复尝试

| 历史尝试 | 真实结果 | 本次处理 |
|---|---|---|
| 只固定目标 seed | 初始旋转仍变化 | 已修复，不再是未知变量 |
| tracking off-by-one | 测点落后一个 DOF | 已修复，不是物理根因 |
| `contactDistance=0.3` | 第 64 步附近仍穿出 | 不继续扫接触距离 |
| `maxIt=10000` | internal 1405 严重失控，粗/原网格约 `-18.664/-18.551 mm` | 禁止重复 |
| 把 `initial_guess` 当新方案 | 默认已为 1 | 不重复 |
| 只看粗网格 | 会漏掉原网格小幅穿出 | 保留双网格任一非正即失败 |
| NPI 三种组合 | 均在首步/首个外层动作卡住，涉及 Line–Line 响应或 NLCP | 无新证据不重复 |
| 回退 LMD | 恢复可运行基线 | 仅用于取证，不代表修复 |
| TipAware Triangle–Point | 未证明边界后备未接管，也未解决重复约束 | 只保留为待证假设，不实施 |
| PR #203 | 本地确有旧容量逻辑，但 tip-first 采样削弱其与本 tip 失效的因果 | 只有拓扑证据支持时才考虑 |

## 3. 可证伪假设

| ID | 假设 | 确认信号 | 排除信号 |
|---|---|---|---|
| H1：动态拓扑/映射身份异常 | tip point/edge、设备归属、submapping 或 edge removal 在穿壁前突变 | 失效窗口内身份连续、映射一致，tip 对应局部碰撞元素稳定 |
| H2：LMD 候选被过滤 | broad phase 有模型对；Triangle–Point 被 alpha/beta 或 `testValidity()` 拒绝，且 Line–Point/Point–Point 未接管 | Triangle–Point 有最终输出，或边界接触已由其他类型正常接管 |
| H3：接触在传递中丢失 | narrow phase 有候选，DefaultContactManager/ContactListener 最终无对应接触 | narrow phase 与最终输出一致，无中间丢失 |
| H4：自由运动/约束校正异常 | freePos、corrected/final pos 显示某阶段跨壁或异常校正，且此前接触链完整 | 各运动阶段连续，最终异常可由更早的候选空洞解释 |
| H5：映射、tracking 或距离场假象 | 内部 DOF、映射 tip、tracking tip 不一致，或局部最近几何与距离场矛盾 | 内外 tip 一致，粗/原网格和局部几何共同证明真实出壁 |

每个假设最终必须标记 `CONFIRMED / REJECTED / INCONCLUSIVE`；证据不足时不能按先验选择根因。

### 独立问题，不混入本次根因

1. 导丝—导管接触因共享 Node/group 被过滤；
2. 当前 Line/Point 未完整表达真实器械半径；
3. 临时粗网格有几何误差和 3 条非流形边。

这些需要另行处理，但不能用来解释或掩盖当前 tip 中心双网格出壁。

## 4. 根因定位任务

### 任务 A：冻结并验证确定性基线

1. 记录代码 diff、运行环境、命令、网格路径/哈希、固定 seed/旋转/动作和器械尺寸，不修改配置。
2. 用当前 LMD 基线至少完成两次 branch123 复现。
3. 对照首次越界的 outer/internal、tip 坐标、双网格距离和接触数；坐标沿用 `atol=1e-6, rtol=0`。
4. 若首次异常步不一致，先记录并定位非确定性，不比较后续实验；若 `/tmp` 网格或日志缺失，不静默替换。

复现命令：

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

### 任务 B：建立可查询的调试记录

1. 修改代码前创建 `/data1/wangtao/lerobot_training/debug-sofa-tip-penetration.md`，状态 `[OPEN]`，写入假设、复现步骤和证据位置。
2. 高频证据放在工作区外：`/tmp/trae-debug/sofa-tip-penetration`。
3. 每条结构化事件至少包含：`runId`、`hypothesisId`、`outerStep`、`internalStep`、`device`、`eventType` 和对应数值。
4. 优先使用调试 Skill 的 Debug Server；不可用时只复用现有日志路径，不反复重启或另造收集系统。
5. 本计划作为长期查询文档，后续只回填真实执行结果，不把计划写成已发生事实。

### 任务 C：Python 只读插桩与滚动快照

修改入口：`/data1/wangtao/lerobot_training/endovascular/record_sofa_video.py`

只在现有 `observe_internal()` 增加观测，不改变动作、animate 顺序、停止条件或 SOFA 参数：

1. 复用当前真实 tip 和双网格距离算法，不另写 tip 选择逻辑。
2. tip 进入 `alarmDistance=0.5 mm` 区域后开始记录，保留固定长度 32 的子步滚动窗口；越界时转储异常前状态。
3. 每个子步记录：
   - 真实 DOF index、tip XYZ、相邻 DOF、单步三维位移；
   - 粗/原网格距离；
   - 碰撞点/边数量、最近 point ID、最近 edge ID、边端点和距离；
   - point/line ContactListener 原始条目、位置、法线、gap、数量和身份变化；
   - `xtip`、旋转、插入长度、LCP graph 摘要及接触数；
   - 最近血管三角形/边/顶点和最近点重心坐标。
4. 先在安全子步检查 ContactListener 条目结构和 SofaPython3 字段；无法获取的 ID 写 `unavailable`，不得猜测数组位置含义。
5. 做诊断开/关对照：首次异常步和 tip 轨迹必须一致；若插桩改变物理结果，该轮证据作废。

`/data1/wangtao/lerobot_training/endovascular/repositories/stEVE/eve/intervention/simulation/sofabeamadapter.py` 仅在确需传递诊断元数据时修改 `_step_observer` 周边；不得改动 `_basic_setup()`、碰撞 group、接触和求解配置。

### 任务 D：按证据缺口补充原生只读观测

当前 Python observer 只能看到完整 `Simulation.animate()` 后的状态。本地安装包只有相关头文件，没有 LMD 和 FreeMotionAnimationLoop 的 `.cpp`，因此不能只修改安装 include 或臆造 Python API。

只有 Python 证据不足时，才使用严格匹配运行库的源码/诊断构建，且只加日志、不改算法：

| 缺口 | 观测位置 | 必记字段 |
|---|---|---|
| H1 拓扑身份不明确 | `MultiAdaptiveBeamMapping::assignSubMappingFromControllerInfo()`、`InterventionalRadiologyController::interventionalRadiologyCollisionControls()` | `_xPointList`、`_idm_instrumentList`、tip 设备归属、submapping、`removeEdgeAtPoint`、映射前后 tip |
| H2/H3 候选或拒绝原因不明确 | LMD Triangle–Point、Line–Point、Point–Point、BVHNarrowPhase、DefaultContactManager | broad phase 模型对、alpha/beta、两侧 `testValidity()`、边界后备、DetectionOutput、最终接触 |
| H4 运动阶段不明确 | `FreeMotionAnimationLoop::step/computeFreeMotion`、LCP、constraint correction 前后 | `pos/freePos/freeVel`、corrected/final tip、各阶段位移、LCP 接触数和 Error |

原生日志只覆盖 tip 附近、alarm 区域和失效窗口。若源码或构建版本与运行库不匹配，该轮证据无效；若 Python 已能回答对应问题，不启动原生构建。

### 任务 E：提取局部最小重放

从首次异常快照提取 tip、相邻碰撞边、最近三角形和前后若干子步状态，在 `/tmp/trae-debug/sofa-tip-penetration` 下做临时重放，不新增业务工具文件。

按假设选择以下检查：

1. Triangle–Point 面内、边、顶点投影；
2. 点/三角形两侧的 `testValidity()`；
3. Line–Point、Point–Point 是否接管同一边界；
4. narrow phase 候选经 ContactManager 后是否保留；
5. 若有运动阶段数据，freePos 是否单步跨壁、校正是否将 tip 推出；
6. 粗/原网格距离是否与局部最近几何一致。

最小重放用于验证观测解释，不用于提前试修复参数。

## 5. 根因分流规则

| 第一条异常 | 根因结论 |
|---|---|
| tip 身份、设备归属、edge removal 或 submapping 先突变 | H1：BeamAdapter 动态拓扑/映射 |
| 拓扑稳定，Triangle–Point 被明确拒绝，且边界后备未接管 | H2：LMD 检测覆盖或有效性过滤 |
| narrow phase 有候选，ContactManager/Listener 后消失 | H3：接触传递或响应创建 |
| 接触链完整，free/corrected/final 中某阶段先跨壁或异常位移 | H4：时间积分、求解或约束校正 |
| SOFA 内部安全而外部失败，或局部几何证明距离场错误 | H5：映射、测量或网格 |

若多层均有异常，以时间最早者为主根因，后续异常记为后果。若无法获得决定性数据，保持 `INCONCLUSIVE`，只补充缺失观测，不试补丁。

## 6. 根因确认门槛

必须同时满足：

1. **确定性**：同一基线重复出现同一首次异常；
2. **首次性**：有异常前正常子步和首次异常子步的连续记录；
3. **完整性**：相关拓扑、候选、最终接触和位置阶段有直接数据；
4. **因果性**：能解释该异常为何使真实 tip 最终出壁；
5. **可证伪性**：至少一个主要竞争假设被直接证据排除；
6. **最小复现**：局部状态能重现失效，或记录为何必须整场景复现；
7. **测量可信**：双网格与内外 tip 一致性仍成立；
8. **记录完整**：H1–H5 都有状态和证据来源。

最终根因表述必须类似：

> 在固定 branch123 的某内部子步，首先发生【具体事件】；【日志字段和源码位置】证明其导致【接触/运动后果】，最终使真实 tip 在粗、原网格同时出壁；【竞争假设】被【反证】排除。

不能接受“可能是 LMD，所以先改一下试试”。

## 7. 实验记录模板

每次运行都记录，禁止只写“有效/无效”：

| 字段 | 内容 |
|---|---|
| `runId` | `baseline-N / observation-N / native-N / replay-N` |
| `hypothesisId` | H1–H5 |
| 代码与配置 | diff/哈希、网格哈希、命令、seed/旋转 |
| 唯一变化 | 纯观测写 `observation-only`；不得夹带物理修改 |
| 预期信号 | 运行前写明支持或反驳什么 |
| 首次异常 | outer/internal、事件、tip XYZ、双网格距离 |
| 拓扑证据 | point/edge、设备归属、submapping、edge removal |
| 接触证据 | 候选、拒绝原因、最终输出、point/line 接触身份 |
| 运动证据 | free/corrected/final 位移；不可得时写未知 |
| 求解与性能 | LCP 接触数/Error、物理耗时、是否卡住 |
| 结论 | CONFIRMED / REJECTED / INCONCLUSIVE |
| 下一步 | 由证据决定的下一项观测，不写盲目修复 |

### 执行结果回填区

尚未执行。后续在此追加每次运行的真实摘要和证据路径。

## 8. 停止条件与最终交付

### 停止条件

- 基线不确定或诊断改变轨迹：停止对比，先解决实验有效性；
- 原生构建与运行库版本不一致：不采信证据；
- 关键数据不可得：标记 `INCONCLUSIVE`，不以猜测收尾；
- 出现任何想修改物理参数的动作：先检查是否已满足根因确认门槛，未满足则禁止；
- 本计划只定位根因，不因找到候选机制就宣称穿壁已修复。

### 最终交付

1. 首次失效的精确子步、事件、源码位置和运行时证据；
2. H1–H5 的证实/排除/证据不足表；
3. 可复现的局部几何或状态快照；
4. 完整根因因果链及至少一个竞争假设的反证；
5. 本计划中的真实执行记录和证据路径；
6. 根因确认后，再单独制定唯一最小修复及验证计划。
