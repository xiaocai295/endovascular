# Debug Session: path-stall
- **Status**: [OPEN]
- **Issue**: path_v1 长验证路径在约 30–35% 弧长处失去有效推进；200 步理论可达 100%，需区分分支投影、接触阻塞、奖励梯度和局部几何原因。
- **Debug Server**: http://127.0.0.1:7777/event
- **Log File**: .dbg/trae-debug-log-path-stall.ndjson

## Reproduction Steps
1. 使用 checkpoint `results/mt_cerebral/2026-10-28_112312_mt_cerebral_path_v1/checkpoints/checkpoint714288.everl`。
2. GPU 回放失败 seeds：126（branch_123）、68/141/152（branch_23）。
3. 对照回放同 checkpoint 下短路径成功 seeds，记录逐步位置、动作、接触状态、分项奖励与局部几何。
4. runId=`pre-fix`，sessionId=`path-stall`。

## Hypotheses & Verification
| ID | Hypothesis | Likelihood | Effort | Evidence |
|----|------------|------------|--------|----------|
| A | 错误分支或最近点投影跳变导致弧长振荡、推进失效 | High | Low | Pending |
| B | 分支口/高曲率处接触阻塞，指令前进但 tip 位移接近零 | High | Medium | Pending |
| C | progress 归零且其他惩罚盖过前进收益，奖励失去有效梯度 | Medium | Low | Pending |
| D | 停滞点曲率、分支夹角、半径突变显著强于成功路径 | Medium | Medium | Pending |

## Instrumentation
- `verify_direction.py`：A 逐步位置/投影/偏差，B LCP 全约束诊断量/动作/位移/插入量，C 分项奖励，D 10mm 窗口曲率/切向转角/半径。
- 无独立尖端接触力传感器；LCP 约束力仅作诊断代理，不能解释为纯血管壁接触力。
- 初始诊断阶段不修改动作、奖励或环境推进逻辑；GPU 权限未获准时使用 CPU 定性回放。2026-10-30 新增的方向动作约束仅用于下文明确定义的 A/B 实验。

## Log Evidence
- 离线几何：branch_23 在 33% 弧长处 10mm 切向转角约 116.33°；branch_123 同位置约 72.81°。
- 成功 branch_153 在 33% 处约 78.30°，与 branch_123 接近，故 D 不能由单一转角阈值解释。
- 六条路径全路径最大 10mm 转角均约 139–149°，且停滞点并非最大几何突变点。
- CPU seed 126 本轮最大弧长进度 31.305%（第 65 步）；因 FEM 混沌敏感性，与 GPU 的 34.9% 不混作同一轨迹。
- 第 64–70 步 wire 弧长仅从 31.23% 到 31.31%，但 PathProgress 累计约 +0.732；第 66/70 步分别出现 +0.3698/+0.3186 尖峰。
- 由奖励公式及已记录 alignment/弧长反推：导管最近点投影在约 53mm 相隔的位置间跳转；第 66 步 inferred Δs_c=+52.87mm，而实际导管插入量为 -4.91mm，第 70 步为 +53.07mm 对 -1.83mm。
- 同区 PathDeviation 约 -0.065 至 -0.077，绝大多数步总奖励为负；虚假 PathProgress 尖峰会间歇性给出正总奖励。
- wire 超半径代理在停滞前约 40–43mm 且缓慢上升；tip 每步仍振荡约 0.1–2.3mm，不符合单纯刚性卡死。LCP 约束力未出现同步尖峰，但其不是独立尖端接触力，B 不能完全排除。

## Minimal Fix
- `pathfinder.py` 新增 `closest_index_continuous`：从上一步投影的 ±6mm 弧长窗口内选最近点；episode reset 清空投影缓存。
- `pathfollowing.py` 新增双器械共享投影缓存：observation 先更新，PathProgress/PathDeviation/PathFollowError 复用同一步结果，避免组件间状态不一致。
- 不只裁剪奖励，观测 alignment/deviation 与奖励使用同一局部投影；原始全局 `closest_index` 保留给非时序查询。
- 合成自接近路径测试通过，投影弧长跳变不超过 6mm；post-fix 使用相同 checkpoint/seed 回放。

## Post-fix Evidence
- 同一 checkpoint/CPU seed 126：修复前最大弧长 31.305%、最终约 31.1%、最终目标距离 120.27mm；修复后最大弧长 **37.452%（第57步）**、最终 **34.841%**、最终目标距离 **84.18mm**。
- 单步弧长跳变：修复前导管反推约 **53mm**；修复后导丝/导管最大绝对跳变分别 **5.919/5.919mm**，均受 ±6mm 窗口约束。
- PathProgress：修复前停滞区尖峰 +0.3698/+0.3186；修复后全回合最大 +0.09586、最小 -0.04973，`|progress|>0.102` 次数为 **0**。
- 第64–70步 PathProgress 累计由修复前约 **+0.732** 变为 **-0.0929**，不再产生无推进的累计正奖励。
- 同区 wire 超半径代理由约 **40–43mm** 降至 **0.45–4.60mm**。
- 修复后第57步以后仍未继续创新高，第100/150/200步弧长均停在34.841%，故投影缺陷已修复，但停滞根因尚有其他部分，调试保持 OPEN。

## Post-fix Step 57 and Later Stall
- 第57步 `at_tree_end=False`：导丝动作 +37.1mm/s、实际插入 +4.90mm、tip 位移 1.18mm，仍在真实推进，不是硬卡阻。LCP L2=2.86e-4，随后回落；局部曲率0.920、10mm最大1.433、切向转角114.11°、半径0.694mm（窗口最小0.509mm），属于紧弯窄腔但有通过空间。
- 修复前第57步同样在实际推进：动作 +38.8mm/s、插入 +5.12mm、tip 位移2.066mm、LCP L2=1.16e-4；位置为30.9%弧长，曲率1.043、10mm最大1.169、转角95.87°。修复后57步几何更急、LCP峰值更高，但两者都不是持续力上升或零位移。
- 修复后第57步附近 alignment 从0.60降至0.05，随后动作反复正反向；第58步导丝立即转为反向，故该阶段主要是策略/方向失稳，而非持续前进仍被血管壁阻挡。
- 使用保存的tracking位置逆变换并直接重放 `at_tree_end`：第124步首次为True，第174步后持续为True；最近分支均为 `brain_branch_47`。这证明后段进入开放分支末端。
- 第141步 LCP L2=3.53e-3，但 `last_action` 的导丝平移已被安全逻辑清零；第180–200步连续正向前指令下弧长零增长，也由于开放末端安全锁，而非单纯血管壁接触力。第180步 LCP已回落到2.06e-4，锁仍存在。
- 结论：不能认定该分支结构物理不可通过。当前证据链为急弯处方向失稳→误入开放细分支末端→`stop_device_at_tree_end`串行安全锁阻止领先导丝继续前进。

## Batch Open-end and Direction Evidence
- 本轮9条CPU轨迹按实际结局分为4成功/5失败。排除前5步后，开放末端进入率：成功 **0/4**、失败 **2/5（40%）**；只计弧长>5%的中途误入则为失败 **1/5（20%）**。seed 8 在第188步弧长已回到0%，属于退回入口开放端，不与中途分支误入混算。
- 失败样本并不全由开放末端解释：seed 3/13/68 未进入开放末端仍失败；样本量小，频率只作趋势证据，不能当作98-seed总体比例。
- seed 126 中途首次进入前：曲率约1.333、10mm转角38.7°、半径0.785mm，并非极端转角。对齐约34%弧长时，其转角43.8°低于多条未误入轨迹（约60–90°），但半径0.694mm偏小；未见“转角越大越容易误入”的单一阈值。
- seed 126 第50–63步 alignment 从+0.33降至-0.04，方向误差由约71°增至>90°；旋转动作多次打到±3.14rad/s，但平移仍常为+15～+39mm/s，说明失向后没有减速/停止前进的约束。
- 当前路径前看量5mm小于单步最大推进5.33mm，且观测只有近点切向alignment、没有future切向alignment或开放端距离，存在急弯/分支处预判不足。
- `dual_human_play.py` 已增加可选 `--path-file`，保留默认场景，并实时显示arc/target distance/open_end，供人工验证主分支通过性；目前尚无预录成功动作轨迹，不能把失败动作回放当作可通过性证明。

## Checkpoint Degradation Evidence (970075–1016811)
- 默认日志未保存逐 update 的 q1/q2/policy loss、log_pi 或 replay buffer，且 checkpoint 间隔约5万步；无法真实重建“最近2万步 loss/训练熵曲线”，只能用相邻 checkpoint 和固定输入代理判断。
- `alpha=exp(log_alpha)`：970075 为0.003555，1016811 为0.003293，仅下降约7.4%，未趋零。固定随机输入策略熵由-0.672升至-0.155，零输入熵由-0.857升至-0.495，均不支持熵坍缩。
- 相邻权重相对变化：865293→919912 policy/q1约0.214/0.214，919912→970075约0.179/0.182，970075→1016811约0.192/0.203；最后一段没有异常幅度突变。
- eval reward：865293 +2.422、919912 +2.248、970075 **-1.651**、1016811 **-1.192**。扣除 goal 与固定 step 惩罚后，其余 shaping 净额约为 +2.921、+2.888、**-0.944、-0.260**，说明核心变化是 shaping 收益由正转负。
- 同期 path_dev_mean/path_dev_max未恶化，step惩罚变化很小；arc、速度、轨迹长度和成功率同步下降。最可疑的是PathProgress/分支相关奖励与行为分布退化，但没有逐组件训练日志，不能唯一归因于某一个奖励项。

## Controlled Checkpoint Replay (post-fix projection)
- 说明：以下是970075/1016811在同一局部投影修复、相同seed下的新回放，不是旧run原始逐组件历史；用于比较策略行为，不回填旧训练奖励。
- seed 126 全回合：970075 的 PathProgress=+0.752、PathDeviation=-1.394、Step=-1.000、总奖励=-1.683；1016811 为 PathProgress=+1.033、PathDeviation=-2.383、Step=-1.000、总奖励=-2.398。DeviceSeparation/Bend均接近0。
- 因此1016811奖励更负并非PathProgress累计转负，而是更大的负偏差惩罚及固定步惩罚；PathProgress反而略高。
- 行为分布：1016811平均alignment 0.077（970075为0.354），`前进且alignment<0` 为49/200步（15/200），`前进且alignment<0.5` 为89/200步（76/200），支持更多失向/错误方向动作。
- 两条回放均未进入开放末端，说明退化还可通过偏航/路径偏差通道发生，开放末端不是必要条件。
- seed 68 全回合：970075 PathProgress=+0.325、PathDeviation≈0、Step=-1.000、总奖励=-0.714；1016811 PathProgress=+0.122、PathDeviation=-3.050、Step=-1.000、总奖励=-3.983。1016811失向前进（alignment<0）11步，970075为0步。
- 分支附近 PathDeviation/PathProgress 比值：seed126 约 -2.383/+0.202，seed68 约 -0.520/+0.057；累计负奖励由偏差和step主导，而非PathProgress累计为负。
- 梯度方向核验：`PathDeviation=-0.001*(excess_w+excess_c)` 与日志逐点完全一致，超半径时始终为负，惩罚方向是引导回路径而非远离目标分支；`Step` 每步恒为-0.005，没有方向梯度。
- 真正缺陷是 PathDeviation 只有超过血管半径才产生非零信号，对即将进入错误分支但尚未超半径的状态缺乏预防梯度；Step可能鼓励尽快完成，但不能解释特定错误方向。

## Verification Conclusion
| ID | Status | Evidence Summary |
|----|--------|------------------|
| A | Confirmed（两类机制） | 修复前存在导管投影约53mm跳变；修复后第124步起又确认误入brain_branch_47开放末端。 |
| B | Rejected（作为57步主因） | 57步仍真实推进且LCP随后回落；后段零推进主要由开放末端安全锁造成，不是持续血管壁力阻塞。 |
| C | Confirmed（机制层面） | 投影跳变产生非物理 PathProgress 正负奖励，停滞区出现间歇性正总奖励。 |
| D | 几何是风险因素，非不可通过证据 | 57步转角/窄腔增加阻力，但实际仍前进；最终锁点由开放分支状态而非曲率决定。 |

下一步应在更多成功/失败轨迹统计开放末端进入率，并用前向引导或人工轨迹验证目标主分支可通过性；暂不修改 `stop_device_at_tree_end` 安全逻辑。

## Projection-fix Resume Validation (2026-10-30)
- run：`results/mt_cerebral/2026-10-29_231118_mt_cerebral_path_v1_projfix`；从历史最佳 `checkpoint714288.everl` 恢复，`refill=50000`，每 50000 探索步做 98-seed eval。
- 结果：历史 714288 为 **35.7%（35/98）**；短验证 775801/818970/875494 分别为 **19.4%/32.7%/11.2%**，奖励分别为 **-2.772/-0.775/-0.705**。
- 818970 的中间回升没有持续，仍低于历史最佳；875494 奖励略升但成功率大幅下降，说明不能用总奖励单独判断导航能力改善。本次 run 最佳对应 818970，最终 875494 不作为后续续训起点。
- 结论：局部投影修复已消除非物理跳变，但单独应用该修复不能稳定恢复成功率；不支持原配置直接延长训练。该结果不否定投影修复本身，剩余主要问题是方向失稳和错误分支进入。
- 终端 `InterventionalRadiologyController Case 1` 为已应用 BeamAdapter 补丁保留的 warning；补丁会 fall-through 到插值/尖端外推。当轮未伴随 timeout、Traceback 或 LCP 数值错误，无需额外处理。
- 主进程在最终 eval 后退出并保存 checkpoint，GPU 2 显存降为 0 MiB。曾检测到 13 个孤儿 SOFA worker，执行清理前已全部自然退出，复查 orphan=0，系统可用内存约 972 GiB。

## Direction/Future Alignment A/B (2026-10-30)
### Motivation
- 第 57 步附近 alignment 持续下降甚至转负后，策略仍发出高速正向前进动作；退化 checkpoint 回放也显示更多 `alignment<0` 的前进步。
- 原前看距离 5mm 小于单步理论最大推进 5.33mm，且原观测只含当前最近点切向 alignment，无法提前暴露急弯后的方向变化。
- 目标是在不修改 `stop_device_at_tree_end`、不新增 PathDeviation 奖励项的前提下，测试“提前暴露未来方向 + 失向停止前进”能否减少错误分支进入和后续退化。

### Implementation
- `ReferencePathFinder/ReferencePathSet` 新增 `lookahead_mm`，默认 5mm；`MechanicalThrombectomy` 和训练 CLI 增加 `--lookahead-mm`。
- `PathTrackingObs` 新增 `future_tangent_alignment`。启用时，原 `align_w/align_c` 通道改为 `min(当前切向对齐, future切向对齐)`；path 观测仍严格为 13 维，因此可直接加载 714288 网络权重，不扩展输入层。
- `BenchEnv` 新增方向动作约束：`alignment < direction_alignment_threshold` 时仅将对应器械的正向平移清零；旋转和后撤不变。B 组阈值取 0.0，且约束使用同一套当前/future 对齐度。
- PathProgress 仍使用原始当前 alignment，不新增奖励 shaping 项，避免把奖励修改与观测/动作修改混为一个变量。
- A 组：5mm、当前 alignment、无方向动作约束，行为与 projfix 基线一致；B 组：12.5mm、future tangent alignment、方向约束开启。
- 静态编译、CLI 和合成路径测试通过：12.5mm future 索引正确，A/B path 观测均为 13 维，失向正向前进被清零，旋转和后撤保持不变。

### Short A/B Commands
两组顺序运行，均从同一历史最佳 checkpoint 恢复；A 结束并确认无孤儿 worker 后再启动 B，避免 160 个仿真 worker 争抢资源。

A（projfix 基线复跑）：
```bash
source activate.sh && CUDA_VISIBLE_DEVICES=2 DISPLAY=:99 python \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  -d cuda:0 -nw 80 \
  --name mt_cerebral_path_v1_dirA_base \
  --path-manifest data/ica_paths/brain/manifest.json \
  --lookahead-mm 5.0 \
  --eval-every 5e4 --eval-seeds 98 \
  --train-steps 864288 --patience 0 \
  --resume results/mt_cerebral/2026-10-28_112312_mt_cerebral_path_v1/checkpoints/checkpoint714288.everl \
  --refill-steps 5e4
```

B（12.5mm + future alignment + 方向约束）：
```bash
source activate.sh && CUDA_VISIBLE_DEVICES=2 DISPLAY=:99 python \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  -d cuda:0 -nw 80 \
  --name mt_cerebral_path_v1_dirB_future \
  --path-manifest data/ica_paths/brain/manifest.json \
  --lookahead-mm 12.5 \
  --future-tangent-alignment \
  --direction-constraint --direction-alignment-threshold 0.0 \
  --eval-every 5e4 --eval-seeds 98 \
  --train-steps 864288 --patience 0 \
  --resume results/mt_cerebral/2026-10-28_112312_mt_cerebral_path_v1/checkpoints/checkpoint714288.everl \
  --refill-steps 5e4
```

### Evaluation Criteria and Results
- 按相近探索步数比较 success、arc progress、path deviation、reward 和失向前进频率，不只比较单次最高 success。
- 预注册判据：B 至少恢复到 37% 以上，且下一轮不明显退化，才考虑延长；若继续退化，则停止该方向并检查门控过严或观测分布偏移。
- A 已于 2026-10-30 启动并完成三轮 eval；B 随后于 18:41 启动，目前也已完成三轮 eval 并退出。
- A 配置明确为 `lookahead=5mm`、`future_tangent_alignment=False`、`direction_constraint=False`，因此 A 与历史的差异不能归因于 B 的方向新特性。

| 指标 | 历史最佳 714288 | A 首轮 768306 | A 第二轮 816139 | A 最终轮 869264 |
|--------|----------------:|--------------:|----------------:|----------------:|
| success | 35.7% | 23.5% | 27.6% | **34.7%** |
| path_ratio | 0.581 | 0.489 | 0.488 | 0.548 |
| path_arc_progress | 0.675 | 0.578 | 0.576 | 0.555 |
| path_dev_mean (mm) | 4.144 | 8.667 | 3.943 | 3.133 |
| path_dev_max (mm) | 12.988 | 16.192 | 10.719 | 9.371 |
| average translation speed | 22.037 | 20.506 | 17.928 | 21.098 |
| trajectory length | 365.017 | 202.307 | 191.765 | 214.285 |
| episode steps | 154.490 | 162.255 | 158.949 | 150.388 |
| reward | +1.453 | -2.858 | -1.642 | -0.616 |

- A 最终轮 success 恢复到34.7%，仅低于历史0.8pp；speed 回升到21.098，说明第二轮速度下降不是持续性环境退化。path_dev、episode steps 也优于历史，但 arc/path_ratio/reward 仍未完全恢复。
- A 已完成并退出，checkpoint869264 和 best_checkpoint 已保存；B 仍在运行。direction/future 是否有效必须与 A 的同阶段 eval 对比，当前不能提前宣称新特性有提升。
- A 运行期间出现大量 worker timeout 和孤儿 SOFA 进程，独立调试记录见 `debug-worker-timeout.md`；评估 A/B 时需同时记录该运行稳定性混杂因素。

## A Speed Change Analysis and B Launch (2026-10-30)
### A 第一轮到第二轮
- success：23.47%→27.55%（+4.08pp）；average translation speed：20.506→17.928（-12.6%）。
- path_dev_mean：8.667→3.943mm（-54.5%）；path_dev_max：16.192→10.719mm（-33.8%）；trajectory length：202.307→191.765（-5.2%）；episode steps：162.255→158.949（-2.0%）。
- arc 仅 0.578→0.576，说明成功率改善并没有转化为更高的总体路径推进比例。
- 两轮 checkpoint 均含完整 98 个唯一 eval seeds；worker 日志未见 SimError/SOFA result timeout。
- eval 墙钟时间 2513.5→2381.5s，仿真吞吐 6.3→6.5 steps/s。环境计算速度没有下降，因此 average translation speed 下降不是环境初始化或仿真变慢导致。
- 最符合证据的解释是策略行为变得更保守：更少无效运动/路径偏差换来更高 success，但平均实际移动速度更低。采样 180s 强制重启会丢弃未完成长 episode，可能通过 replay 筛选间接鼓励较短行为；但两轮 eval 本身均完整且无重启，所以它不是 eval 指标的直接测量错误。checkpoint 未保存逐 seed speed，无法进一步拆分成功样本构成效应的精确比例。

### B 实际启动配置
- run：`results/mt_cerebral/2026-10-30_184102_mt_cerebral_path_v1_dirB_future`，PID 267382；与 A 同一 checkpoint714288、refill=50000、98-seed eval。
- `lookahead=12.5mm`、`future_tangent_alignment=True`、`direction_constraint=True`、threshold=0.0；物理 GPU 5。
- 为与 A 并发并给其他人保留 CPU：B 使用 **24 workers**（A 为80），并设置 `OMP_NUM_THREADS=1`、`OPENBLAS_NUM_THREADS=1`、`MKL_NUM_THREADS=1`。因此 wall-clock 不与 A 直接比较，主要按探索步数和相同 eval seeds 对比。
- B 初始化时 24 个 SOFA worker 总线程约 248；A+B 稳态快照为 122 个 SOFA、约95.8 CPU cores、余量约32.2 cores、可用内存约878 GiB、orphan=0。
- A 的孤儿峰值曾达 76，但执行清理前已自然回收；联合监控持续检查 CPU 余量、线程、内存和 B 首轮 eval，CPU 余量低于 8 cores 或资源持续超限时报警。

## B Direction/Future Evaluation Results (2026-10-31)
- B 三轮 eval 均完成并核对为完整 98 个唯一 seeds：776372/818494/869292 的 success 分别为 **0%/0%/1.02%（1/98）**。主训练已自然退出，孤儿 worker 为0。
- B 没有达到预设的37%门槛，也未出现后续恢复趋势；不建议沿用该组合配置续训。

### 1. B 首轮 vs A 首轮（主要消融对照）
| 指标 | A 首轮 768306 | B 首轮 776372 | B-A |
|--------|--------------:|--------------:|----:|
| success | 23.5% | **0%** | -23.5pp |
| path_ratio | 0.489 | 0.237 | -0.252 |
| path_arc_progress | 0.578 | 0.277 | -0.301 |
| path_dev_mean (mm) | 8.667 | 0.715 | 数值更低，但无成功导航，不能视为能力提升 |
| average translation speed | 20.506 | 10.800 | -47.3% |
| episode steps | 162.255 | 200.000 | 全部达到上限 |
| trajectory length | 202.307 | 200.899 | -1.408 |
| reward | -2.858 | -0.696 | 奖励更高但success为0，再次证明奖励与成功不一致 |

### 2. B 首轮 vs 历史最佳 714288
- success：0% vs35.7%；path_ratio：0.237 vs0.581；arc：0.277 vs0.675；speed：10.800 vs22.037；steps：200 vs154.490；reward：-0.696 vs+1.453。所有关键任务指标均明显退化。

### 3. B 后续 vs A 后续
- A success 为23.5%→27.6%→34.7%，B 为0%→0%→1.0%，没有相当的恢复趋势。
- B 最终轮仍只有1/98成功，arc=0.322、path_ratio=0.283、speed=9.829、steps=199.265、reward=-0.721；前两轮全部 episode 均达到200步上限，符合推进受阻/停滞而非快速导航。

### 结论与边界
- 本轮证据**否定的是 B 这组组合配置**：12.5mm lookahead + future alignment观测 + alignment<0正向平移门控，在24 workers下并未带来提升，反而使策略几乎完全失去推进能力。
- 低 path_dev 和较高 reward 不代表成功，主要因为器械移动和路径推进都显著减少。
- 可能的机制包括：12.5mm future切向在急弯前过早触发门控，造成双器械停滞；以及原alignment通道语义改变导致714288策略观测分布偏移。当前结果不能区分两者各自贡献。
- B=24 workers、A=80 workers 也会改变训练采样分布，因此不能把0%严格归因于某一个单独feature；但差异幅度已足以证明该组合配置不值得继续。若重新研究，应做单因素消融：future观测无门控、仅当前alignment门控、仅调整lookahead，不能再次把三项同时改变。

## C Future-observation-only Design (2026-10-31)
- 目的：在保持 A 的全部配置不变时，只改变 alignment 观测语义，隔离 future tangent alignment 本身的影响。
- A：`lookahead=5mm`、当前alignment、无门控、80 workers；C：`lookahead=5mm`、`min(current,future)` alignment、**无门控**、80 workers。
- C 不设置 `--direction-constraint`，也不使用 B 的12.5mm lookahead、24 workers或OMP/BLAS单线程限制；checkpoint、refill、训练步数、batch、buffer、学习率、manifest和98-seed eval均与A一致。
- C 与 A 的差异可用于判断future观测本身是否有帮助；C 与 B 仍存在lookahead和worker数差异，不能直接当作纯门控对照。

### 判读逻辑
- C 接近或超过A：future观测本身不是B崩溃的充分原因，应优先怀疑门控或12.5mm lookahead。
- C 也接近0%：即使无门控仍失败，说明future观测造成的策略输入分布偏移本身就可能破坏旧策略。
- C 低于A但明显高于B：future观测和门控/lookahead可能共同作用，需要下一轮单独测试门控。
- 主要指标仍为success、arc和speed；deviation与reward只作辅助，不能用低推进造成的低偏差解释为改善。

### 启动命令（已于2026-10-31 15:14执行）
- 首次 run：`results/mt_cerebral/2026-10-31_151400_mt_cerebral_path_v1_future_only`，PID 1099971。沙箱内SOFA采样可运行，但trainer初始化CUDA时触发Error 304并退出，随后close发生UnboundLocalError；该run不能用于C训练/eval结论。经用户确认已停止，children/grandchildren/orphans均为0。需在正常终端用同一命令重新启动，后续以新timestamp run为准。
- 第二次 run：`results/mt_cerebral/2026-11-01_232250_mt_cerebral_path_v1_future_only`，PID 1808885，仅初始化约1分58秒即由用户要求停止；main.log为空，未生成CSV/checkpoint，未开始refill或eval。停止主进程后清理65个孤儿SOFA worker，最终active_trainers=0、orphan=0，可用内存约975 GiB。后续启动不得使用物理GPU0；命令中的`-d cuda:0`仅是`CUDA_VISIBLE_DEVICES`映射后的逻辑编号，可映射到物理GPU2/5等正常设备。

```bash
source activate.sh && CUDA_VISIBLE_DEVICES=2 DISPLAY=:99 python \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  -d cuda:0 -nw 80 \
  --name mt_cerebral_path_v1_future_only \
  --path-manifest data/ica_paths/brain/manifest.json \
  --lookahead-mm 5.0 \
  --future-tangent-alignment \
  --eval-every 5e4 --eval-seeds 98 \
  --train-steps 864288 --patience 0 \
  --resume results/mt_cerebral/2026-10-28_112312_mt_cerebral_path_v1/checkpoints/checkpoint714288.everl \
  --refill-steps 5e4
```

## C GPU5 Restart Plan (2026-11-01)
- 两次C启动均未产生有效训练数据，因此不改变实验假设或超参数，仍执行future-only单因素消融。
- 仅将物理设备改为GPU5：`CUDA_VISIBLE_DEVICES=5 -d cuda:0`。这里的`cuda:0`是映射后的逻辑设备，不是物理GPU0。
- 保持A对照配置：80 workers、5mm lookahead、future alignment开启、方向门控关闭、无OMP/BLAS限制、checkpoint714288、refill50000、每50000探索步98-seed eval。
- 为避免沙箱CUDA Error 304，应在正常终端执行；启动前先检查`nvidia-smi -i 5`，并确认无旧trainer/孤儿worker。
- 首轮主要比较C vs A；C vs B只作背景，因为B还同时改变了门控、lookahead和worker数。

```bash
source activate.sh && CUDA_VISIBLE_DEVICES=5 DISPLAY=:99 python \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  -d cuda:0 -nw 80 \
  --name mt_cerebral_path_v1_future_only_gpu5 \
  --path-manifest data/ica_paths/brain/manifest.json \
  --lookahead-mm 5.0 \
  --future-tangent-alignment \
  --eval-every 5e4 --eval-seeds 98 \
  --train-steps 864288 --patience 0 \
  --resume results/mt_cerebral/2026-10-28_112312_mt_cerebral_path_v1/checkpoints/checkpoint714288.everl \
  --refill-steps 5e4
```

## Sampling-bias and Reward-alignment Experiment Plan (2026-11-01)
### 1. 第一轮只修采样收尾，不改奖励/观测
- 当前机制：`SynchronEvalOnly._get_worker_results` 在全局step/episode上限到达后启动统一180秒倒计时；截止时所有pending worker被重启，当前未完成episode不会push到replay。
- 最小代码改动：给`BenchAgentSynchron`增加`worker_finish_timeout`构造参数并传给`timeout_worker_after_reaching_limit`；训练CLI增加`--worker-finish-timeout`（默认180），写入runner.yml。第一轮不改动态调度、不改奖励。
- S0对照：180秒、A最终checkpoint869264、当前path reward、5mm/current alignment、无门控、80 workers。
- S1处理：仅将收尾上限改为2400秒，其他与S0完全一致。2400秒覆盖200步/0.1 steps/s的慢episode并留余量，同时保留有界等待，避免真正卡死时无限等待。
- 两组使用相同checkpoint、refill、训练预算和98-seed eval，顺序使用物理GPU5；`--train-steps`必须按869264加新增预算设置。
- 主要判据：每100 episode强制重启数、pending worker数、长episode完成率、探索步数/小时、按路径长度分层的success与speed。目标是先显著减少强制丢弃，再观察success是否改善；不能只看总训练速度。
- 若2400秒仍有集中重启，再检查真实SOFA挂起；后续才考虑基于episode墙钟时间或worker心跳的动态deadline，不在第一轮直接重写调度。

### 2. 当前奖励 vs Robertshaw 2025 R1
论文R1（Eq.1）：`R = -0.005 - 0.001 * Δpathlength + 1.0(target reached)`，其中pathlength是**导丝tip到目标的欧氏距离**，距离减少时Δpathlength<0，因此获得正奖励。
当前共有：`TargetReached(+1)`、`Step(-0.005)`、`PathProgress(0.017*平均弧长增量*平均当前alignment)`、`PathDeviation(-0.001*超半径偏差)`、`DeviceSeparation(>60mm时-0.0001*sep)`、`BendEnergyShaping`。
- 相同点：成功阈值5mm、终点奖励+1、固定step惩罚-0.005一致。
- 核心差异：论文稠密项直接奖励tip→目标距离缩短；当前奖励路径弧长推进及多个路径/器械shaping，没有直接tip→目标距离增量项。
- 尺度差异：R1单步最大距离奖励约0.00533，接近step惩罚；当前PathProgress在满速对齐时约0.09，更强调快速推进。
- 对齐优势：R1的稠密目标与success判定（tip距目标<5mm）完全一致，避免“弧长/偏差奖励变好但success不升”。风险是急弯处欧氏距离可能暂时增加，纯R1可能鼓励抄近路、穿墙或错误分支，因此必须先做纯R1对照，而不是直接认定全面优于path reward。
- 代码上可用`TipToTargetDistDelta(factor=0.001)+TargetReached(1.0)+Step(-0.005)`复现R1；后续CLI可设计`--reward-mode path|target_delta`，默认path保持现有实验。
- 实验顺序：先在S实验确定采样收尾，再从同一A checkpoint分别跑当前path reward与纯R1，其他观测、训练参数和采样配置一致。若R1出现错误分支/穿壁，再单独添加小幅PathDeviation或真实尖端力惩罚，而不是一次恢复全部shaping。

### 3. A备份与后续微调准备
- A已结束，备份时保留checkpoint869264、best_checkpoint、env_train.yml、env_eval.yml、runner.yml、A结果CSV，并记录SHA256。
- 同时保存manifest、局部投影/方向相关源码版本或diff、BeamAdapter补丁版本；否则checkpoint虽可加载，也无法保证环境行为完全复现。
- 新一轮resume必须`--refill-steps 5e4`，train-steps使用绝对步数预算；不得复用已经退化或失败的B checkpoint。
- C结束前不要并发启动下一轮，以免争抢GPU/worker并混淆对照。若C显著优于A，应优先评估是否改用C最佳checkpoint，而不是机械地固定从A开始。
- 启动前确认物理GPU5健康、旧trainer和orphan为0；所有新一轮只改一个主要变量，并保留逐轮eval、timeout数和按路径长度分层指标。
