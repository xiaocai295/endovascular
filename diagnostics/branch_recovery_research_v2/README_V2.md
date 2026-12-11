# branch_recovery_research_v2：M2-R 最小修复与并行物理验证

基线：冻结 v9 `926936d4`（物理指纹 `f86a9af3…`）；上一轮研究
`branch_recovery_research_v1`（提交 `b574b8a`）。本目录独立，不修改
`unified_long_range_navigation_v1` 与 v1 已归档产物。

## 1. 本轮目标

不增加机械自由度，先修复现有 M2 搜索机制的实际执行缺陷，再评价四维基端
接口内成熟方法的真实上限。M2-R 继承 M1 的阈值滞回、多帧确认、口部受阻、
预算与快速穿越修复。

## 2. F01–F08 修复对照

| ID | 缺陷 | v2 修复 | 证据 |
|---|---|---|---|
| F01 | 动作记忆键缺少角度/步数/相位，候选被错误跳过 | **关闭候选记忆**；候选只因相位零变化或预算而被记录，不会标记为“已验证无效” | `research_controller.py` M2R；T01 |
| F02 | 相对增量滚转，相位覆盖不足 | 绝对参考相位候选 `0/±30/±60/±90°`；每步计算到目标相位的有符号增量，最后一步执行剩余角度；记录指令/实际基端旋转 | `_m2r_prepare_roll/_m2r_step`；T02 |
| F03 | `m2_push_steps=3` 实际只执行 2 步 | 先发动作再递减，第 4 次调用才转 eval | `_m2r_step` push；T03 |
| F04 | M3 8/6 步实际执行 7/5 步 | 先发动作再递减；支撑位置由真实 `expo` 反馈定义并校验达成量 | `_m2r_support_step`；T04 |
| F05 | 滚转增益混入历史累计/推进误差 | 只在纯滚转结束、推进开始前记录 `err0→post_roll_err` 与本次有符号 roll；`g_local=Δerr/Δroll`；复用 PracticalController 的 `g/cal_sgn` 作为主标定 | `_m2r_step` roll 结束分支；T05 |
| F06 | 候选接受只看弧长 | 先检查 safety/observation_complete/竞争支捕获；区分 `enter / approach / transport_only / competitor / reject`；弧长仅作辅助证据，不能单独接受 | `_m2r_eval`；T06 |
| F07 | 预算不统一/单帧重复计数/滚转预算未生效 | 所有恢复动作入 `_rec_cum`；同一 `_step_idx` 只计一次进入帧；`m2r_max_roll_rad` 动作前裁剪；回撤/步数动作前裁剪；停止保留原因 | `_entry_confirm/_release_step/_m2r_step`；T07/T08 |
| F08 | 重进入无退出证据、快速穿越振荡虚增、影子决策、flip 未入指纹、事件无步号、双器械一致性 | 重进入必须晚于 `exit_confirmed`；快速穿越只用深度前沿；前缀只做观测不跑决策；variant/flip 入 manifest/policy hash；事件带 decision_step/observation_id；新增 `check_consistency.py` | T09–T13；`tools/check_consistency.py` |

## 3. M2-R 变体

| 变体 | 候选顺序 | 额外机制 |
|---|---|---|
| `M2R` | `0,+30,-30,+60,-60,+90,-90` | 无 |
| `M2R_FLIP` | `0,-30,+30,-60,+60,-90,+90` | 仅改变遍历顺序；其余完全相同 |
| `M2R_GEOMETRY` | 按目标方向预测角排序 | 目标支前瞻点 2 mm + `d_target−d_sib` 优势；不新增控制器层级 |
| `M2R_SUPPORT` | 同 M2R | 完整搜索失败后：导管回撤 2.0 mm（8 步）→ 前进 1.5 mm（6 步），按真实 `expo` 验证达成量，再试 2 个候选 |

关键参数见 `research_controller.py` 的 `M2R_DEFAULTS`：
`m2r_roll_omega=2.5 rad/s`、`m2r_push_v=0.7 mm/s`、`m2r_push_steps=3`、
`m2r_max_roll_rad=8 rad/分岔`、候选 7 个、一轮。

## 4. 实验配置

| 实验组 | 前缀 | 接管步 | 实验段预算 | 总步预算 |
|---|---|---|---:|---:|
| b116-B × 4 变体 | `b116_B_s208.json` | 209 | 160 | 368 |
| b22-B × 4 变体 | `b22_B_s280.json` | 281 | 160 | 440 |

- 同一 `seed=0` 冷启动 + 真实历史动作前缀；
- 每步核对 `arc≤0.05 mm`、`xtip≤0.10 mm`、`tip≤0.10 mm`；
- 8 个独立进程、独立目录/进程组/STOP/日志/watchdog；
- 第三方数值库单线程；资源采样 `results/resource_samples_v2.csv`。

## 5. 离线与短程验收

- 离线：`tests/test_research_v2_offline.py` **13/13 PASS**；
- 真实 SOFA 短程：`results/smoke_m2r_s6`（6 步前缀 + 2 步接管，
  `consistency.pass=true`）；
- 通过后才启动 8 组长程。

## 6. 产物

- `summary/`：小型可审查文件（analysis、对比 JSON/CSV、候选动作 CSV、
  离线测试结果、指纹、最终报告）；
- `results/`：原始运行目录（仓库 `.gitignore` 忽略，按需压缩归档）；
- `ARTIFACTS_V2.md`：归档说明与 SHA256（结果完成后生成）。

## 7. 复现

```bash
source /data1/wangtao/lerobot_training/endovascular/activate.sh
cd diagnostics/branch_recovery_research_v2
export RESEARCH_MODE=M2R RESEARCH_VARIANT=M2R
export RESEARCH_PREFIX=$PWD/prefixes/b116_B_s208.json
python runner_research.py \
  --task ../unified_long_range_navigation_v1/tasks/task_branch_116.json \
  --outdir results/v2_b116_M2R --seed 0 --max-nav-steps 368 --max-wall-min 480
```

本文件只描述修复；结果、失败原因与最终推荐见 `REPORT_V2.md`。
