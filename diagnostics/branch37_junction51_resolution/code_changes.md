# 代码修改与控制器版本

日期：2026-11-22
原则：不改血管/碰撞/器械/物理参数；只改脚本控制、观测、判定与停止逻辑。
历史目录 `diagnostics/branch37_scripted_feasibility/` 保持不变。

---

## 1. 新增文件

| 文件 | 作用 |
|---|---|
| `entry_criteria.py` | D0-1 冻结的分支进入判据与事件分类 |
| `d0_audit.py` | D0 离线审计（36 条历史轨迹 + 49/50/51 几何 + LCP 汇总） |
| `d1_analysis.py` | D1 命令/实际运动/LCP 时间线（输出 `d1_timeline.csv`、图） |
| `build_lcp_timeline.py` | 合并 D1/D2/D3 per-step LCP 与分支事件 -> `lcp_timeline.csv` |
| `analyze_ablation.py` | D2 统计 -> `controller_ablation.csv` |
| `controllers_v2.py` | C0 核心、C1 推进门控、C2 方向判据、C3 条件恢复 |
| `run_case_v2.py` | 第一版 D2 运行器（已废弃，见第 4 节；保留作审计） |
| `run_case_v3.py` | 正式 D2/D3 运行器：复制原 `run_case.py`，只加控制器钩子 |
| `run_suite_v2.py` | 并行运行 `run_case_v3.py` 并写 manifest |

## 2. 控制器版本

### C0_original
- 实现：原 `run_case.py` 的 `SteerPolicy` + `MultiStagePolicy`（未改动）。
- 参数：`v_push=15, v_slow=8, v_cath_max=12, omega_max=1.8, k_rot=1.2,
  push_angle=0.9, lookahead=10, cath_lookahead=15, delta_ref=10, kp_follow=0.5`。
- 导管跟随律：窄段 `r_min_c < 0.50` 停导管；`delta<3` 不前进；`3..25` 按
  `v_c=clip(v_w-0.5*(delta-10), -10, 12)`；`v_c<=v_w-1` 防超车。

### C1_progress_guard
- 只改推进许可，不改方向/导管律。
- 观测：每步计算最近支 `d_best`、第二近支 margin、网格 signed、运动·分支切向。
- 门控（**只在 `s >= 85 mm` 后启用**，保证 1→156→48 前缀与 C0 完全一致）：
  - 非目标支（任何不在 `ON_ROUTE` 上的支，包括 154/141/50/153/155/47）
    且 `forward>0.3` -> `v_w=0, v_c=0`；
  - 交汇点归属不确定（margin<0.15 且 `d_best<=2`）-> 平移降到 3 mm/s；
  - 目标支上但 `forward<-0.3` -> 平移降到 3 mm/s；
  - `ins_w - s > 25 mm` -> 平移置 0（全程安全阀）；
  - 连续 10 步 `s` 增加 <0.3 mm -> 平移置 0；连续 24 步 -> 请求停止
    （同样只在 `s>=85` 后启用）。
- 不引入回撤。

### C2_direction_guidance
- 在 C1 基础上只改“是否取消旋转”的判据（同样只在 `s>=85 mm` 后生效，
  保证 1→156→48 前缀与 C0 一致）：
  - C0：`align = dot(d_tip, t_now) > 0.82 or |d_perp| < 0.25` 时取消旋转；
  - C2：`align_des = dot(d_tip, desired) > 0.90 and |d_perp| < 0.20` 时取消旋转，
    其中 `desired = normalize(0.65*t_future + 0.35*t_now + 0.10*lateral)`。
- `desired` 只用于旋转目标，不当作末端速度指令。
- 其余（推进/导管/门控）与 C1 相同。

### C3_conditional_recovery
- **基于 C1**（不是 C2）：D2 显示 C2 的方向判据在第二分叉造成回退，
  因此 C3 使用 C1 的原方向判据 + 门控 + 恢复。
- 触发/门控同样只在 `s>=85 mm` 后生效，保证前缀与 C0 一致。
- 触发：观测到非目标支（如 50）且运动沿该支深入（forward>0.5）1 步。
- 序列：
  1. 回撤 `v_w=-6 mm/s`，最多 6 步；**按实际尖端是否离开非目标支**提前结束，
     不假定基端回撤量等于尖端回撤量；
  2. 滚转 `±90°`（批次冻结，D3 同时测试 +90 与 −90）；
  3. 以 `4 mm/s` 推进 6 步试探；
  4. 若确认进入 51 -> 接受并停止；若再次进入 50 -> 最多再尝试 1 次；
     两次失败后请求停止。
- 参数在 D3 批次前冻结，未根据单次结果临时调整。

## 3. 判据文件

`entry_criteria.py` 的冻结参数：

- `MIN_RUN_STEPS=4`、`MIN_ARC_GAIN_MM=2.0`（high confidence）；
- `3 步且 >=2 mm` 记为 medium（rapid）；
- `MARGIN_MM=0.15`、`MAX_D_RATIO=1.5`、`FORWARD_ALIGN=0.5`；
- `RETRACT_MM=1.0` / `RETRACT_WINDOW=10`；
- `UNCONFIRMED_MIN_STEPS=4`。

## 4. 运行器版本与废弃说明

本轮有三批被判定无效并隔离的结果（均不进入统计）：

1. `invalid_v2/`：第一版 `run_case_v2.py` 漏掉原 `SteerPolicy` 的导管跟随律，
   C0 在 s≈78 提前停滞，与历史 C0（可达 s≈93.8）不一致。
2. `invalid_forward_bug/`：`run_case_v3.py` 的 `move_dir` 更新顺序错误，
   导致门控/恢复看到的 `forward` 恒为 0；C1 的 off-route 门控和 C3 恢复未生效。
3. `invalid_global_guard/`：门控从 s=0 启用，在第一个分叉的短暂归属不确定处
   减速，改变了 C0 前缀，使 C1 进入 154/141 而非 156。改为 `guard_from_s=85`
   后，C0/C1/C2/C3 前 5 步动作逐位一致（并应保持到 s=85）。

正式运行器 `run_case_v3.py` 直接复制原 `run_case.py`，只增加：
- `--controller C0/C1/C2/C3`；
- `Ctx["move_dir"]`（实际位移方向，用于门控/恢复）；
- `policy.stop_requested` 停止条件；
- 元数据记录 controller/stop_reason。

验证：`run_case_v3.py --controller C0` 与历史 `g2_j3_m135` 在 seed=2、相同动作下
前 10 步的 `action_req / path_s / dof` **逐位一致**（最大差 0.0），
确认 C0 是原控制器。运行器相对原文件的 unified diff 见 `run_case_v3.diff`。

## 5. SHA256（本轮新增/修改文件）

```
771ea97675aac0475f6e475a9ee1d20345623fa8138f1329822e71e76e9aed8c  entry_criteria.py
22dcedef7086ebf094bef4f504f41911ed0ce16235769f5f58e39091a4961c39  controllers_v2.py
c389cf9f827c7d493a6d2770f4991bee2ffb193665005ba6d93df5fc32e87b38  run_case_v3.py
2f5fd766c7eb5229f321ce391f9e0460f4dfd6b02665bae34f99ca7f1a82f9d3  run_suite_v2.py
93ca02b44e6a46352efbfe914b8af198ba7fa4a6b6b488986647d06ab1d4dd1c  d0_audit.py
6b09deb2571c878830a07c2c204d9816a9713e47fc9e4502b0115e7348781726  d1_analysis.py
1cd4291f5ca995ba2e516d0a8526cafd31973c56aff1b0f2a042ee4a6155cf3f  build_lcp_timeline.py
c3bab8da7a21568bfdf48b0eaf4a05030232d1372f73bc1c19931fb80d2721d5  analyze_ablation.py
bf524b8079874c7dd5e1bcf01bba13d5ce9f2135cde84826e11da1a4584ffba1  analyze_catheter_v2.py
2d1a12d9355dc5f262b34ec2eca38205cf1a79bddce398682a468d0524d06157  make_figures.py
2d6a59d3393a551a499aa18126a7d36ebe7c787184d3ae4377b9a48879b39c60  build_manifest.py
708b44c135396f3946c16663b0b5323d8c6466ca0cdb6c0de0b1d6f0fb410203  specs/d1.json
12c47a23d58975a8f0d0501ba81fc7623d3959323c1ea877331f7374363d2199  specs/d2.json
3790da575af69122b0e43549bb715d809a836844c28f1f7a783e3a096103e405  specs/d3.json
```

原始 `diagnostics/branch37_scripted_feasibility/` 未修改；`invalid_v2/`、
`invalid_forward_bug/`、`invalid_global_guard/` 保留作审计证据，不进入统计。
