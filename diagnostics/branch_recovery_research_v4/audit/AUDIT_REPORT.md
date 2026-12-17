# 第一阶段审计报告（V4）

生成时间：2026-12-13
审计对象：`/data1/wangtao/lerobot_training/endovascular`
远端：`https://github.com/xiaocai295/endovascular`
最高目标：形成状态语义统一、动作权限明确、正常导航不受破坏、能处理真实分岔异常的统一控制方法。

本报告只记录**可从源码和真实归档验证**的事实；无法验证的内容明确标注为
UNVERIFIED，不补造数据。

---

## 1. 工作区与版本

| 项目 | 实际值 |
|---|---|
| Git HEAD | `ea483db35e8823e9e0df52aeed66e051fd8946ff` |
| 分支 | `main`（与 `origin/main` 同步；本轮禁止自动推送） |
| 工作区 | 干净；仅有 2 个历史误创建的空文件（`h origin main`、`pace=cr-at-eol diff --check - env.py 是 CRLF 文件，需用该参数`），本轮未修改/未删除 |
| 冻结统一导航基线 | `unified_long_range_navigation_v1`（v9 归档） |
| 研究版 | `branch_recovery_research_v1/v2/v3/v3_1`（只读复用，不覆盖） |
| 本轮独立版本 | `branch_recovery_research_v4` |

用户已有未提交修改未被覆盖；历史 v1/v2/v3/v3.1 归档未被修改。

## 2. 正式入口与控制器继承关系

```
runner_v4.py（V4 入口，只替换 runner_unified 的控制器符号）
  └─ runner_unified.py（冻结：场景/物理/安全/动作校验/归档/守护）
       └─ controller_unified.py  UnifiedController      （v9 冻结基线）
            └─ controller_v3.py  V3Controller           （J2 局部恢复 + 预处理接管）
                 └─ controller_practical.py  PracticalController（分叉前准备协议）
                      └─ controller_mp.py  MPController （连续投影进入判定 + 重试预算）
                           └─ controller_v4.py  LongRangeController（正常导航/速度调制/滚转/导管/末段）
```

V4（本轮）：
```
V4Controller(UnifiedController)
  ├─ ActionPermission          单一动作权限入口
  ├─ Obs / build_obs           三值观测
  └─ V4EntryMonitor            观测完整性 + 深度可信度（只读包装 JunctionEntryMonitor）
```
V3.1 研究链路（只读对照）：
`ResearchController(UnifiedController) → M2RController → M2RGeometry / M2RSupport`。

## 3. 物理配置指纹（从真实归档重新核实）

来自 `results/final_b137_b3_v9/run_nav.json.summary.research_fingerprints` 与
`research_config_summary`：

| 配置 | 值 |
|---|---|
| 器械变体 | `simplified_research_v1` + `wire_tip_b_v1` |
| 物理变体 | `simplified_sphere_line_v1`（sphere_line 碰撞） |
| 接触距离 | 0.02 mm |
| 物理步长 | 0.003 s |
| 每控制步子步数 | 44 |
| 控制周期 | 0.132 s |
| 安全层 | VesselSafetyV4，容差 0.02 mm |
| config_hash | `ae197576a0c28cf6a15957800ecf934cd9c250d383214ac5f3f75891b3c1428b` |
| physical_config_hash | `f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e` |
| implementation_hash | `b9c20d55bb5a37730cf153ca59739072d5d5e61edbe61ca442b5b9d52445c302` |
| run_config_hash | `bd0488843468e63c62bb6d1df790f0a83de90616c0906e9dbd3275d3b4100d97` |
| 导丝/导管运动学 | 由 `run_nav.json` 全部子步记录闭环验证（44 子步/步，无 >0.02mm 越界） |

V4 未修改以上任何物理、安全、器械、几何或动作接口参数；`runner_v4.py` 只替换
控制器类并注入只读真实旋转反馈。

## 4. 原始归档可读性

| 归档 | 记录数 | 最后控制步 | 结果 | 可验证性 |
|---|---:|---:|---|---|
| `final_b137_b3_v9` | 425 | 423 | `goal_reached`，1.999 mm | 完整；**缺少 trial_eval verdict 与 j2_trace**，188–192 步竞争支深度未落盘 |
| `v3_full_b137` | 316 | 314 | `m2r_search_exhausted:J2` | 完整（含 research_events） |
| `v31_e1b_b137` | 286 | 284 | `m2r_search_exhausted:J2` | 完整（含 research_events） |
| `v31_e1b_b22_B` / `b116_B` / `b49_B` | — | — | 局部恢复/耗尽 | 完整（含 research_events 与候选 CSV） |
| v2 八组 | — | — | 见归档 | 完整（含候选 CSV） |

不可验证项（不得补造）：
1. v9 没有 `j2_trace.jsonl` / `research_events.jsonl`，192 步的 verdict 只能由
   `mode=release_begin` 与后续 `release_state` 推断；
2. v9 没有逐帧真实基端旋转反馈（`rot_w_actual` 只由 V3.1 runner 注入）；
3. 所有运行的 `tip_angle_vs_path_deg` 是路径切向夹角，不是滚转前远端方向误差；
4. 历史 `handover_expected` 未进入 `research_manifest.json`，因此 v3.1 前缀运行
   的接管误差全部为 null（见 §6）。

## 5. 首次控制/物理分歧（b137）

工具：`audit/b137_divergence.py`；产物：`b137_aligned_trace.csv`、
`b137_first_divergence.json`。

| 首次分歧 | 步 | 证据 |
|---|---:|---|
| 第一次实际动作不同 | **189** | v9/v31：`probe_push [1.0,0,0,0]`；v3：`release_begin [0,0,0,0]` |
| 第一次物理状态显著差异 | 189 | v3 尖端偏移 0.0285 mm；v31 与 v9 为 0.0 |
| 第一次不必要回撤 | **190** | v3 `[-2.5,0,0,0]`，v9 `[+1.0,0,0,0]`；`sib_depth=0.475 < 0.55` |
| 第一次滚转 | 238（v31） | v31 `[0,+2.5,0,+2.5]`；v9 同一步仍为 `approach2` 前推 |
| 第一次目标构型被破坏 | 236（v31） | 234→236 步 `depth 1.281→1.029`、`nearest b153→b156`、`arc 79.371→77.749` |
| v9 目标支进入认证 | 247 | `depth=2.056`、`nearest=b153`、`j2_restore` |

189 步的共同状态（三组一致，逐位相同）：

```
s_w=79.3518  depth=0.9620  d_target=0.9140  d_sib=1.4244  radius=0.6868
nearest=b153  safety_ok=true  min_gap=0.0042mm  inside=false
tip→J2 = 1.523 mm
```

结论：v3 的首次分歧不是“几何失败”，而是**把三帧退出认证用于普通 push**：
`_competitors_clear` 要求连续 3 帧清空，接管首步 `exit_confirmation_pending`
直接触发 `release_begin`。E1b 已把 push 门控改为 `_forward_permission`，
所以 v31 在 189–191 步与 v9 逐位一致。

### 5.1 v9 的真实成功机制（J2）

v9 在 192 步同样被父类 `eval` 判为 `competitor`（相对距离规则），但随后
**没有深回撤**，而是重复“8 步协同回撤 + approach2”：

| 步 | 动作 | xtip_w | arc | depth | d_target | d_sib | nearest |
|---:|---|---:|---:|---:|---:|---:|---|
| 244 | -2.5/-2.5 | 75.195 | 79.937 | 1.449 | 0.836 | 1.783 | b153 |
| 245 | -2.5/-2.5 | 74.865 | 80.202 | 1.701 | 0.833 | 1.847 | b153 |
| 246 | -2.5/-2.5 | 74.535 | 80.385 | 1.904 | 0.813 | 2.022 | b153 |
| 247 | 0/0 | 74.535 | 80.492 | **2.056** | — | — | b153 |

材料真实回撤 0.66 mm，尖端沿目标支前进 0.607 mm —— 这是**弹性释放把 J 头推入
b153**，不是推力。随后 `j2_restore` 交回正常导航，最终 423 步到达。

### 5.2 V3/V3.1 的失败链（同一物理起点）

1. 189（v3）：三帧退出门控误阻断 probe_push → release。
2. 192（v3/v31）：`eval` 用相对距离变化判 `competitor`（d_s=-0.130、d_t=+0.030、
   dS=1.34≫dT=0.94），不是真实捕获。
3. 195–200（v3/v31）：release 8 步后 `_competitors_clear` 以 `sib_exit_depth=0.40`
   判定 b48（0.475）未退出 → `release_escalate` 进入第二层深回撤。
4. 206–236（v31）：以 -3.0 mm/s 深回撤 **31 步**；材料回撤 11.88 mm，而
   s_w 在 30 步内几乎不动（79.48→79.24），第 236 步突然掉到 77.749
   （分岔点后方 0.78 mm）。
5. 237 起：M2-R 从 `s_w=77.4`、`depth=1.067`（投影值，dT=1.039>R=0.682，走廊外）
   开始 7 个候选；所有候选都不在有效选支区 → 深度无真实增量 → 全部 reject。
6. 284：`m2r_search_exhausted:J2`，s_w=76.66，目标距离 31.267 mm。

即：**b137 回归的主因是“严格退出语义被错误用于无捕获历史的普通恢复 + 40 步
深回撤把尖端拉出分岔口”**；`eval` 的相对距离误判是共同诱因，但 v9 能从中恢复。

### 5.3 与计划书陈述的差异（以归档为准）

- 计划书 §2.4 把 192–197 的 0° 候选与 198 `m2r_roll_not_clear` 归为 V3.1 失败链，
  归档一致（实际为 192 begin、193–195 push、197 eval reject、197 begin 30°、
  198 roll blocked → release）。
- 计划书 §7.2 的“35 个候选目标支深度净增量全部为 0”**已核实**：v3 的
  `v3_reg_b49_B / v3_reg_b116_A / v3_reg_b22_A / v3_full_b116 /
  v3_full_b22` 共 35 个候选，`d_depth_mm` 全部为 0.0，每个候选材料进给
  0.2772 mm（见 `audit/reapproach_candidate_starts.csv`）。
- 但“35 个候选全部为 0”的**原因**不是“远端滚转无响应”：35/35 候选开始时
  尖端到分岔点的 3D 距离为 1.24–6.83 mm，**0/35 处于有效选支区**
  （`audit/reapproach_candidate_starts.csv` 的 `in_selection_region` 全为 False）。
  b49_B 的候选甚至从分岔点后方 6.3–6.8 mm 处开始（深回撤 65.84→60.43）。
  因此 Q3 的主导原因是“未到达选支区域 + 试探尺度不足 + 评价把投影深度
  当作进入深度”，而不是“滚转执行器无效”。

## 6. 工程一致性缺陷（已复现）

1. **策略哈希相同（§10.1）**：v3 与 v3.1 的 `policy_hash` 均为
   `9040359e…`；`runner_unified` 把 `controller_class` 硬编码为
   `UnifiedController`，研究源码不在 `CONTROLLER_CHAIN` 中，E0/E1/E1b/E2/E3
   无法区分。`research_versions.json` 的 `research_policy_hash` 只覆盖研究源码
   （v3 与 v3.1 不同目录），但同一目录内不同干预仍然相同。
2. **前缀接管误差 null PASS（§10.2）**：`check_consistency.py` 的
   `prefix` 来自 `research_manifest.json`，其中没有 `handover_expected`；
   `h_exp=None` 时三个误差字段保持 null 且不追加 reason → `pass=true`。
   `v31_e1b_b22_B/consistency.json` 是直接证据。
3. **一步错位风险**：即使有 `handover_expected`，旧检查把 `record[N]` 的
   **动作后**弧长与 `actions.csv` 的**动作前**期望比较；本轮 V4 已区分
   `pre_action` / `post_action` 并分别校验。
4. **无前缀运行相位来源为命令积分**：v3/v31 的 b137 无前缀运行中
   `phase_source` 全部为 `command`（v31：21/21 候选事件）；有前缀的 b49/b22
   为 `actual`。原因是 `_rot_ref` 只在 `_begin_handover` 初始化。
   V4 在首个控制步初始化真实旋转参考（离线测试 T31 覆盖）。

## 7. 17 项源码缺陷核查

逐项状态与证据见 `summary/defect_status.json`。摘要：

| # | 项目 | 状态 | 关键证据 |
|---:|---|---|---|
| 1 | forward_permission 与 competitors_clear 混用 | CONFIRMED | 189 步 v3 push 被三帧退出拦截；v31 push 与 roll 在同一观测下权限不同 |
| 2 | 父类 eval 以相对距离变化认证捕获 | CONFIRMED | 192 步 d_s=-0.130/d_t=+0.030，dS≫dT 仍判 competitor |
| 3 | _wrong_entry_now 预警条件不同于真实捕获 | CONFIRMED（代码路径） | 释放/回撤入口合并；归档未出现该事件 |
| 4 | _next_attempt 替换释放/重接近 | CONFIRMED | M2R 覆写 `_next_attempt`，192 步由 0° 候选替代 8 步释放 |
| 5 | _after_release 丢失支口优先重推 | CONFIRMED | M2R `_after_release` 优先 roll；v9 在 200 步选择 approach2 |
| 6 | 无真实异常时 M2-R 接管 | CONFIRMED | 接管条件是首次 trial reject，不是捕获/持续受阻 |
| 7 | 固定 3 步深度增量门槛 | CONFIRMED | 0.2772 mm 进给 vs 0.15 mm 深度门槛；b137 0° 候选 +0.034 mm |
| 8 | 评价锚点混合滚转位移 | CONFIRMED | v31 候选 4：滚转 -2.094 rad 期间 depth +1.384 mm，计入推进窗口 |
| 9 | 进入/退出确认使用连续唯一观测 | NOT_REPRODUCED（进入/退出）；计数重复见 #10 | `_entry_frame_step` / `_clear_streak_step` 去重 |
| 10 | 同一观测被多个控制器重复计数 | CONFIRMED | 父类 `entry_ok` 与 `_entry_frames` 并行维护；`_j2_success` 复检避免误成功 |
| 11 | 无前缀运行未初始化真实滚转参考 | CONFIRMED | v31 b137 21/21 事件 phase_source=command |
| 12 | 前缀接管重置过多历史/预算 | CONFIRMED | `_begin_handover` 重置 `_rec_cum`、预算、`_hist_by`、`j2_done` |
| 13 | 8 rad 只约束单轮搜索 | CONFIRMED | 预算在 `_m2r_new` 中归零；无单分岔全局硬约束 |
| 14 | 所有四维动作统一预算预检 | CONFIRMED（缺失） | 仅 `_j2_action` 预检；jr/script/ego/endgame 为执行后记账 |
| 15 | 支撑变体死路径 | UNVERIFIED | v3.1 未执行 Support；`m2r_support_done` 空转受步数预算限制 |
| 16 | 候选失败/中断/未执行合并 | CONFIRMED | 预算中断候选保持 `status=started`；汇总按事件计数 |
| 17 | 无效配置/重复函数/死分支 | CONFIRMED | E4/E5 从未启动；`_entry_sustained` 在 M2R 路径不可达；compat 分支重复 |

## 8. 对 V4 的直接约束（由审计得出）

1. 前推权限只由“安全 + 观测完整 + 真实捕获 + 已认证退出”决定；投影深度/距离
   趋势不得成为捕获。
2. 严格退出认证只用于有真实捕获历史的退出；普通恢复的结束由**真实材料卸载量**
   判定，且必须防止过度回撤（b137 反例：1.2 mm）。
3. 回撤后必须先 REAPPROACH，只有重新进入有效选支区才允许滚转/试探。
4. 试探窗口是有界采样单元；深度增量为 0 且位置在选支区外时，先重新接近，
   不增加候选数量。
5. 粗搜索有可信远端方向改善才细化；分辨率不足禁止细化。
6. 相位来源必须是真实基端旋转反馈（无前缀同样初始化）。
7. 所有动作（含正常导航恢复层）统一记账；硬预算在动作前检查。
