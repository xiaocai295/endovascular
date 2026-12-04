# BASELINE_AUDIT — 双器械分叉机制研究 v1 的基线审计与冻结

- 工程：`/data1/wangtao/lerobot_training/endovascular`
- 审计起始 Git HEAD：`dacc8323b8c706137bdd452df437e00fd84c52ed`（分支 `main`，`git diff` 为空）
- 本轮目录：`diagnostics/dual_device_bifurcation_mechanism_v1/`
- 历史目录（v1/v2/v3、multi_path_v1、long_range_dual_nav_v3/v5、candidate_env）**只读**，未改动一个字节
- 全部数值直接取自服务器文件（`run_nav.json` / `progress.json` / `preflight.json` /
  `versions.json` / `safety_trace.csv`）与离线重算，不采信总结性报告

---

## 1. 冻结基线（`frozen_baseline.json`）

| 项 | 值 | 证据来源 |
|---|---|---|
| 参考路径 | `data/ica_paths/brain_ca_dfr/brain_branch_137_smoothed.npy`，1201 点，L=119.0842232882729 mm | 任务 JSON + 运行期 SHA256 校验 |
| 路径 SHA256 | `4881773e79109f6b2486dd4bee86afc200c447c036c75e725ba0131eb0bbfad0` | `run_meta.json` |
| 任务 JSON SHA256 | `897e4f6e2c80a3b65313646ec6efcf8924a84edaacafb29830c19d3249140c7d` | `run_meta.json` / `task_used.json` |
| 血管碰撞网格 | `cerebral_collision.obj`，181 848 面 | `preflight.meta.assets` |
| 碰撞模型 | `simplified_sphere_line_v1`：Triangle+Line+Point（`bothSide=false`）+ Sphere/Line | `preflight.physics` |
| 接触 / 报警 | contact 0.02 mm / alarm 0.5 mm | `preflight.physics` |
| 摩擦 | 0.1 | `preflight.physics` |
| 时间步 | dt=0.003 s × 44 子步 = 0.132 s / 环境步 | `preflight.physics` + `step_dt` |
| LCP | tolerance 1e-4、maxIt 3000、mu 0.1、`build_lcp=false` | `preflight.lcp_solver.config` |
| 导丝 | 长 300 mm、尖端外径 0.203 mm、直段 0.305 mm、B 型 R=1.0 mm / 72°（rest 曲率 1.0 /mm） | `preflight.effective_tip_geometry` |
| 微导管 | 长 300 mm、尖端外径 0.50 mm、直段 0.90 mm、无预弯（`tip_angle=0`） | `preflight` + `config/device_profile.json` |
| 器械半径（碰撞） | 导丝 0.1015 mm / 导管 0.25 mm | `VesselSafetyV4` 胶囊检查 |
| 安全层 | `VesselSafetyV4`：tol −0.02 mm、采样步长 0.02 mm、连续实体包络 + 局部精化（depth 8 / n_sub 12 / 20 000 点）、胶囊采样预算 `min(45015, max(4000, 15·(n_active−1)))` | `summary.safety_layer` |
| 初始滚转相位（seed 0） | `[4.002148315014479, 1.6951199159934145]` | `preflight.initial_rotations_rad` |
| 碰撞点数 / 初始激活 | 3002 / 2 | `preflight` |
| 固定目标 | `[79.9097, 72.1461, 51.301]` mm，到达半径 2.0 mm、弧长回退 2.0 mm、横向 ≤1.0 mm、拓扑证据必需 | 任务 JSON `arrival` |

> 结论：branch_131（v5 `run_goal`）与 branch_137（v3 `D2_goal`）两次成功运行的
> `physics`、`effective_tip_geometry`、`initial_rotations_rad`、`n_collision_points`、
> `n_active`、`lcp_solver.config` **逐项完全相同**（见 `analysis/preflight_compare.json`）。
> 两者唯一的差异是任务级参数（参考路径、目标点、`endgame_from_s`=80 与 111.0842），
> 不涉及器械、材料、碰撞或安全标准。

---

## 2. 版本与 as-run 审计

### 2.1 实际加载的源码（按文件哈希，不按报告描述）

| 文件 | SHA256（前 16） | git blob |
|---|---|---|
| `practical_long_range_navigation_v3/controller_v3.py` | `b4205f92cda70477` | 未跟踪（本轮新增目录的历史副本） |
| `practical_long_range_navigation_v3/runner_v3.py` | `9cccbf748f5a4eca` | 同上 |
| `practical_long_range_navigation_v1/controller_practical.py` | 见 `frozen_baseline.json` | 已跟踪 |
| `multi_path_long_range_validation_v1/runner_mp.py` | 同上 | 已跟踪 |
| `candidate_env/{scene,sofabeamadapter_v33,vessel_safety_v4,branch_entry,reference_path}.py` | 同上 | 已跟踪 |
| `long_range_dual_nav_v3/controller_v4.py` | 同上 | 已跟踪 |

`D2_goal/versions.json` 记录 `controller_v3.sha256=b4205f92…`、`runner_v3.sha256=9cccbf74…`、
`controller_practical` 绝对路径、`mp_controller=controller_mp`、全部 `PRAC_*/J2_*/J3_*`
环境变量与 `jx_cfg`。`D_p2exact` 的 `run_meta.json` 指向
`practical_long_range_navigation_v2/runner_v2.py` → `controller_v2.V2Controller`。

### 2.2 审计发现（缺陷）

**F-1（可复现性，已确认）**：`practical_long_range_navigation_v3/launch_v3.sh` 里写
`J3_ENTER_V=0.50`、`J3_SUSTAINED_MM=0.30`，但 `D2_goal/versions.json` 的 as-run 值
是 `J3_ENTER_V=0.60`、`J3_SUSTAINED_MM=0.12`。**归档启动脚本不能复现当次运行环境。**
影响范围：两者都只被 J3 局部恢复模块读取，而 D2_goal 中 J3 恢复模块全程未触发
（§6），因此**不影响**已归档的物理结果；但作为可复现基线必须记录。
本轮所有新 run 的启动器改为按 as-run 值固定，并在 `versions.json` 之外另存
`env_asrun.json`。

**F-2（版本覆盖不全，已确认）**：`versions.json` 只记录 `controller_v3` / `runner_v3`
的 SHA256 与继承模块的**路径**，没有记录 `controller_practical.py`、`controller_mp.py`、
`controller_v4.py`、`scene.py`、`sofabeamadapter_v33.py`、`vessel_safety_v4.py`、
`branch_entry.py`、`reference_path.py`、`instrument_kinematics.py` 的 SHA256。
本轮在 `frozen_baseline.json` 中补齐（16 个源文件 + 5 类资产）。

**F-3（前缀复现口径，已确认）**：历史 `analysis/check_prefix.py` 只比较
arc / x_w / x_c / rotation / tip_pos 五个量。本轮 `scripts/prefix_fullcheck.py`
改为逐 step 比较 42 个字段（含 cath_tip_pos、tip_tangent、xtips、rotations、
free_segment 子量、min_surface_gap、n_active、action 4 分量）。

实测：`D2_goal` 与 `D_p2exact` 在 **334 个公共环境步、12 621 次字段比较**上
`max_abs_diff_all = 0.000e+00`，`first_divergence=None`。
即"两次运行逐位一致"在**全字段**口径下成立，不只是关键记录。

**F-4（几何角度定义混用，已确认）**：任务 JSON 的 `turn_to_target_deg`
= 180° − 分叉偏折角（入射支行进方向取反后与目标支行进方向的夹角），且用
`select_paths.oriented_dir(n_pts=3)` 的端点短弦计算。J3 的 156.03° 与报告里的
"37.5°"因此不是同一量。本轮统一定义见 §7。

---

## 3. 分叉真实进入（严格口径重算）

评测器：`analysis/entry_eval.py`（严格口径 = 连续 step+1 环境步 × 3 / 每帧
`safety.ok=True` / 目标支走廊内且局部深度 ≥0.50 mm / 竞争支深度 ≥0.55 mm 否决 /
`d_T+0.15 ≤ min d_C` / 窗口深度增量 ≥0.30 mm / 前序分叉 step 严格更早）。

| run | 口径 | J1 | J2 | J3 |
|---|---|---|---|---|
| `D2_goal` | 严格 d≤R | **PASS step 138** depth 2.38 | **PASS step 262** depth 6.81 | **PASS step 389** depth 11.68 |
| `D2_goal` | 容差 0.10 mm | PASS 138 | PASS 208 (3.20) | PASS 383 (7.49) |
| `D_p2exact` | 严格 | PASS 138 | PASS 262 | 未达（arc 96.135 < 97.86） |
| `B_long` | 严格 | PASS 135 | **未通过**（最大深度 7.88 但从未 3 帧连续满足严格走廊+领先） | — |
| `E_tol` / `F_goal` | 严格 | PASS 135 | PASS 213 (4.44) | — |
| `A_phase` / `C_ratchet` | 严格 | PASS 135 | **未通过**：目标支深度仅 1.46，**竞争支 b48 真实进入 4.43/4.44 mm** | — |

要点：
1. **D2_goal 的三个分叉在严格口径下都成立**，且 step 顺序 138 < 262 < 389 严格递增。
2. 严格口径下 J2 的通过点是 step 262（不是历史声称的 255）；历史 `j2_success`（255）
   在"走廊容差 + 安全层"口径下成立，两者不矛盾，但**255 不是严格口径的通过点**。
3. `B_long` 的 7.88 mm 支内推进是真实的，但从未连续 3 帧满足"严格走廊 + 领先竞争支"，
   因此历史"容差口径 PASS"必须标注为容差口径结论（本轮保留，不篡改）。
4. `A_phase` / `C_ratchet` 提供了**唯一的历史"真实进入竞争支"数据**：b48 内 4.43 mm。

---

## 4. J2 受阻段的真实物理量（`D2_goal` step 170–187）

| step | 模式 | s_w | l_T(b153) | d_T | d_C(b48) | x_w | x_c | expo | c_θ | 间隙 |
|---|---|---|---|---|---|---|---|---|---|---|
| 175 | `prac[J2]:creep` | 77.987 | 0.56 | 0.920 | 1.078 | 83.154 | 79.674 | 3.48 | −0.22 | +0.0163 |
| 180 | 同上 | 78.988 | 0.65 | 0.408 | 0.770 | 83.616 | 80.303 | 3.31 | −0.25 | +0.0155 |
| 184 | 同上 | 79.482 | 1.16 | 0.885 | 1.566 | 83.986 | 80.626 | 3.36 | **+0.71** | +0.0079 |
| 186 | 同上 | 79.396 | 1.05 | 0.900 | 1.486 | 84.171 | 80.626 | 3.55 | **−0.75** | +0.0001 |
| 187 | 接管 (`j2_begin`) | 79.381 | 0.99 | 0.909 | 1.444 | 84.263 | 80.939 | 3.32 | **−0.98** | +0.0119 |

- 18 步内材料进给 +1.571 mm、导管 +1.570 mm，`s_w` +1.956 mm，但**目标支深度 −0.126 mm**
  （`eta_s=1.25`、`eta_T=−0.08`）：参考路径弧长在前进，目标支深度在减少。
- 尖端运动方向与目标支轴夹角在 184→187 从 44° 翻到 165°：**J 头在分叉嵴上折回**。
- 同一时刻导管尖端弧长 `s_c=76.79` **领先**导丝尖端 `s_w=79.38`？——不是：`s_c` 是导管
  沿参考路径的投影（76.79 < 79.38），但材料露出量 3.32 mm 而双尖端空间距离只有
  ~1.5–2 mm 量级，说明**自由段是折叠的**：材料露出量 ≠ 有效自由长度 ≠ 尖端空间间距。
  三者必须在后续实验中分别记录。

---

## 5. 恢复动作的真实分解（`D2_goal`，模式分段，`analysis/phase_decomp.py`）

| 段 | steps | Δs_w | Δl_T | Δx_w | Δx_c | expo | η_s | η_T |
|---|---|---|---|---|---|---|---|---|
| `creep`（受阻前） | 170–187 | +1.956 | **−0.126** | +1.571 | +1.570 | 3.32 | 1.25 | −0.08 |
| `hold`（空载 1 步） | 188 | 0 | 0 | 0 | 0 | 3.32 | — | — |
| `probe_push`（直接重推 3 步） | 189–191 | **−0.039** | **−0.090** | +0.264 | 0 | 3.72 | −0.15 | −0.34 |
| `release`（协同回撤 8 步） | 193–200 | **+0.213** | **+0.328** | **−2.31** | **−1.98** | 3.06 | — | — |
| `roll`（4 步 × 2.5 rad/s = 1.32 rad，零进给） | 202–205 | **+0.936** | **+0.971** | 0 | 0 | 3.06 | — | — |
| `push`（1.0 mm/s × 5） | 206–210 | +0.883 | +0.891 | +0.528 | 0 | 3.72 | 1.67 | 1.69 |
| `enter`（0.55 mm/s × 23） | 212–234 | +2.787 | +2.732 | +1.597 | 0 | 5.39 | 1.74 | 1.71 |
| 第二次 `release`（深部） | 236–243 | −0.292 | −0.355 | −2.31 | −0.33 | 3.08 | — | — |
| 第二次 `roll`（深部） | 245–248 | **−0.245** | **−0.209** | 0 | 0 | 3.08 | — | — |
| 第二次 `push` | 249–251 | −0.022 | −0.028 | +0.264 | 0 | 3.48 | −0.08 | −0.11 |

**由此可读出的机制事实（本轮要检验的假设来源）**：
1. "直接重推"在受阻点是**负收益**（η_s=−0.15，深度 −0.09 mm）。
2. "协同回撤 2.31 mm 材料"并**没有把尖端拉出来**：尖端沿路径反而 +0.21 mm、
   目标支深度 +0.33 mm。回撤的真实作用是**卸载折叠构型、释放弯曲能**，
   使尖端弹入目标支，而不是"退回分叉前"。
3. **1.32 rad 基端滚转在零进给下使深度 +0.971 mm**（Δs_w +0.936 mm）：
   滚转本身就在推进入支，不能把它当作"只改朝向"。
4. 同样的"回撤+滚转"在**深度 6.9 mm 的第二次尝试中为负收益**（−0.21 mm）：
   恢复动作的有效性依赖当前状态，不能无条件套用。
5. `η_s, η_T > 1` 出现在 `push`/`enter` 段（1.67–1.74），来源是前序动作储存的
   弹性能被继续释放。**效率 >1 不是"放大"，而是窗口内能量释放**，报告必须区分。

---

## 6. J3 是否在"正常 creep"下通过（审计项 §3.1-6）

- `j2_events.jsonl` 只有 J2 事件：`j2_begin → trial_eval → release_done → trial_eval →
  enter_timeout → release_done → trial_eval → j2_success`，**没有任何 J3 事件**。
- step 330–360 的模式计数：`prac[J3]:creep` 29 步 + `push` 2 步，无 `probe/align/pause_realign`。
- J3 处 b137 / b85 距离：step 341 `0.787 / 0.805`（交汇点附近近似相等）→ step 345
  `0.672 / 1.004` → step 351 `0.611 / 1.767`，尖端平滑进入 b137。
- 结论：**J3 由准备协议的常规 creep 直接通过，J3 局部恢复模块全程未触发**；
  这为"恢复机制按几何需要触发"提供了对照（J2 偏折 ~94°、J3 ~24°）。

---

## 7. 几何量统一（`analysis/geometry_audit.json`）

| 分叉 | 弧长 | 任务 JSON `turn_to_target_deg` | 路线偏折 θ_route（±2 mm） | 支-支偏折 θ_branch（2 mm 弦） | 竞争支夹角（2 mm） | 目标支局部半径 min/mean |
|---|---|---|---|---|---|---|
| J1 | 66.823 | 134.53° | 40.3° | 44.7° | b155: 89.8° | 0.833 / 0.927 |
| J2 | 78.528 | 85.63° | 84.3° | 94.4°（4 mm 弦 84.5°，6 mm 72.2°） | b48: 128.3° | 0.658 / 0.714 |
| J3 | 97.862 | 156.03° | 22.1° | 25.7°（6 mm 弦 35.9°） | b85: 87.4° | 0.416 / 0.466 |

- 任务 JSON 的 `turn_to_target_deg` ≡ 180° − θ_branch：J1 180−44.7=135.3≈134.5，
  J2 180−94.4=85.6=85.63，J3 180−25.7=154.3≈156.0。**它不是"转向角"，是内角**。
- 报告中的 "37.5°" 对应 6 mm 弦口径（35.9°）。**两种数值都对，但定义不同**；
  本轮统一采用
  - `theta_route(δ)`：参考路径在分叉弧长前后 δ 的切线夹角（规划偏折）；
  - `theta_branch(ls)`：入射支行进方向（沿行进）与目标支行进方向的夹角，弦长 ls；
  并在所有报告中显式写明 δ / ls。
- 状态量定义（后续所有实验与控制器统一使用）：

| 符号 | 定义 | 取得方式 |
|---|---|---|
| `s_w` | 导丝尖端沿参考路径的弧长进度（连续窗口投影） | `PathTracker.project_continuous` |
| `s_c` | 导管尖端沿参考路径的弧长进度 | 同上（第二台器械） |
| `l_T` / `l_C` | 尖端在目标支 / 竞争支内的局部深度（自分叉端点沿支弧长） | `BranchGeom.project.depth_mm` |
| `d_T` / `d_C` | 尖端到目标支 / 竞争支中心线最近距离 | `BranchGeom.project.d_mm` |
| `m_b` | `min(d_C) − d_T` | 逐帧计算 |
| `x_w` / `x_c` | 导丝 / 导管**材料进给量**（插入长度 mm） | `sim._inserted_lengths` |
| `l_e` | 材料露出量 `x_w − x_c` | 逐帧计算 |
| 自由段 | `free_arc_mm`（真实采样弧长）、`free_chord_mm`、`free_turn_total_deg` | runner `_free_segment_metrics` |
| 尖端间距 | `tip_spatial_distance_mm` | `instrument_tips()` |
| `u_tip` | 最近 3 个环境步的真实尖端位移方向 | 记录差分 |
| `c_θ` | `cos(∠(u_tip, 目标支行进方向))` | 逐帧计算 |
| `η_s` / `η_T` | `Δs_w/Δx_w`、`Δl_T/Δx_w`（仅 `Δx_w ≥ 0.10 mm` 窗口） | `analysis/mech_metrics.py` |

- 明确区分（本轮禁止混用）：材料露出量 `l_e` ≠ 真实自由弧长 ≠ 双尖端空间距离；
  基端滚转指令 ≠ 尖端实际旋转；参考路径投影弧长 ≠ 真实分支归属。

### 7.1 状态量缺陷：`depth_mm` 的投影假峰（本轮新发现）

`BranchGeom.project` 是**最近点投影**，当目标支的远端段在空间上靠近当前尖端时，
`depth_mm` 会给出远离分叉的"虚假深度"。实测 `D2_goal`：

| step | 参考弧长 s_w | l_T(b153) | 说明 |
|---|---|---|---|
| 144 | 71.61 | 4.84 | J2 在 78.53，此刻距 J2 还有 6.9 mm |
| 147 | 72.67 | **5.92** | 同段继续"变深" |
| 148 | 73.04 | **0.00** | 相邻一步跳回 0 |

即单帧 `l_T` 在分叉 6–7 mm 之外可以给出 5.9 mm 的假深度，并在一步内跳变 5.9 mm。
**影响**：任何"深度 ≥ 阈值"的判据（包括历史 `jam_min_depth` 与受阻判据）都可能被
远场投影满足。**本轮处置**：所有基于 `l_T` 的触发/确认同时要求
`arc_J − 0.8 ≤ s_w ≤ arc_J + 3.5`（分叉邻域），并在报告中把"深度"与"邻域"绑定陈述；
历史记录不重算、不修改，仅在本轮新控制器中加此约束。

---

## 8. 离线评价工具缺陷清单与修正（任务 §3.2 逐项）

| # | 历史问题 | 审计结论 | 本轮修正 |
|---|---|---|---|
| 1 | "连续环境步"是否真连续 | `entry_evidence_v3.py` 用筛选后的记录列表滑窗，未验证 step 号连续 | `entry_eval.py` 强制 `step[k+1]==step[k]+1` |
| 2 | 是否要求安全检查有效 | **缺陷**：`ok` 不含 `safety_ok`（只记录不参与判定） | 每帧必须 `safety.ok=True` |
| 3 | 目标/竞争/前序状态一致性 | 竞争支只在 `inside_corridor and depth≥0.5` 时否决，未排除"竞争支深度 0 即算退出" | 增加 `competitor depth ≥0.55` 否决 + 领先量硬约束 |
| 4 | 前序通过事件是否更早 | **缺陷**：只用分析顺序的 `prev_ok`，不比较 step 先后 | 强制 `step(J_n) > step(J_{n-1})` |
| 5 | `_deep_entry_ok()` 是否绕过条件 | **缺陷**：只要求 depth≥3.5 + 安全 + 领先 + 方向 ≤45°，不检查走廊、不要求持续推进，属第二套宽松判据 | 本轮新控制器只保留单一确认接口（§METHOD_DESIGN） |
| 6 | `approach2`/`enter` 判据是否一致 | **缺陷**：`approach`/`approach2` 用 `_cfm_ok`（无持续、无竞争支约束），`enter` 用 `_cfm_ok`+持续+竞争支，另有 `_deep_entry_ok` 旁路 | 统一为 `confirm_entry()` 单入口 |
| 7 | 竞争支信息缺失是否被当作退出 | **缺陷**：`_sib_depth_ok()` 在 `es.junction != 当前分叉` 或监控器缺失时直接返回 True | 缺失时返回 False（fail-safe），并单独记录 `sib_unknown` |
| 8 | 版本记录是否覆盖依赖模块 | **缺陷**（F-2） | `frozen_baseline.json` 记录 16 源文件 + 5 资产 SHA256 |
| 9 | 前缀复现是否只看关键记录 | **缺陷**（F-3）：5 个标量 | `prefix_fullcheck.py` 42 字段 / 12 621 次比较，实测 0.000e+00 |
| 10 | 离线测试是否因事件未触发而自动通过 | **缺陷**：`test_j3_machine_offline.py` 的 B/D/E 三项均为"事件存在才检查"的条件断言；A 项只要求出现 `j2_begin` 与任一 `trial_eval`，**不要求真正进入成功** | 本轮 `tests/test_fsm_offline.py` 改为"必须到达指定终态"，未触发即 FAIL |

> 上述修正**只作用于离线评价与新控制器**；历史控制器、历史任务、历史目标与历史
> 判据一律不改（已归档的成功结果保持原样，仅在报告中并列给出严格/容差两种口径）。

---

## 9. 历史失败的真实分类（按记录，不按报告）

| run | stop_reason | 最大安全弧长 | 失败类型（本轮归类） |
|---|---|---|---|
| `p2`（v1） | `prac_end:step_budget` | 79.48 | **B 类**：材料进给但尖端零推进（43 步 / +3.97 mm 材料），准备协议无响应检查 |
| `p1`（v1） | `junction_entry_failed:J2` | 76.1 | **误操作型**：导丝单独回撤 7.9 mm 使露出量 −6.0 mm，尖端缩进导管，后续 24 步全失效 |
| `A_phase` | `interrupted`（人工） | 78.714 | **D 类**：真实进入竞争支 b48 4.43 mm；回撤判据只看目标支深度→空转，重复同一错误进入 |
| `C_ratchet` | `interrupted`（人工） | 78.714 | 同 A（b48 4.44 mm） |
| `B_long` | `j2_search_exhausted:J2` | 86.257 | **E 类（判据/预算）**：真实支内 7.88 mm，但严格口径未确认 + trial 预算耗尽 |
| `E_tol`/`F_goal` | `wall_budget` | 90.608 | **G 类**：物理正常、墙钟预算耗尽；F 与 E 逐位相同，说明确定性可复现 |
| `D_p2exact` | `wall_budget` | 96.135 | 同 G（J3 前 1.73 mm 处预算耗尽） |
| branch_37 G2 | `junction_entry_failed` | 93.4（s） | **滚转时机**：51 方向分量翻转后才滚转 → 全部误入侧支 50（历史 v1 记录） |
| v3 `run_goal`（branch_131） | `safety_latch` | 89.84 | **安全层预算**：`capsule_sample_budget_exceeded`，非穿透（已在 v4/v5 修复） |

---

## 10. 本轮实验的起点与假设（由 §4–§8 直接推出）

| 编号 | 假设 | 判定实验 | 预期否证条件 |
|---|---|---|---|
| H1 | 导管支撑位置决定导丝能否把材料进给转化为支内推进；存在一个与局部几何相关的有效露出量区间 | 露出量阶梯（3.3→10 mm），每档固定推进窗口 | 各档 η_T 无显著差异 |
| H2 | 回撤的主要作用是卸载折叠构象、释放弯曲能，而非把尖端拉出 | 消融 B/A（回撤 vs 直接重推），观察 Δl_T 符号 | 回撤段 Δl_T < 0 且后续无改善 |
| H3 | 基端滚转在零进给下即可产生支内推进，且效果依赖当前深度 | 消融 C（仅滚转）/ D3（半角）/ 深部重复 | 滚转段 Δl_T ≈ 0 |
| H4 | J3 这类小偏折分叉不需要恢复动作 | 全长验证中的 J3 段（不触发恢复） | J3 段触发恢复或停滞 |

---

## 11. 审计结论

1. 冻结基线完整、可复核，两次成功运行（branch_131 / branch_137）的物理与器械配置**一致**。
2. branch_137 的"J1→J2→J3→目标"在**严格口径**下成立，且顺序正确；但 J2 的严格通过点
   是 step 262（非 255），历史 255 属于容差口径。
3. 历史离线工具存在 10 类宽松点（其中 5 类会直接产生假阳性），已在本轮新工具中修正；
   修正不改变历史结论，只把结论标注到对应口径。
4. J2 的机制证据（§4–§5）把"回撤 / 滚转 / 支撑位置"三者的贡献**分开量化**，
   但历史数据只有一条轨迹、没有对照，**不能据此断言因果**——这正是本轮
   `support_ladder` / `ablation` / `ablation2` 三个真实物理实验要补的证据。
5. 任务 JSON 的转向角字段与几何偏折角不是同一量，已给出统一替代定义（§7）。
