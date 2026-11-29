# branch_37：51 内非单调推进的最终诊断与可达性验证

日期：2026-11-22  
范围：修复速度/接触观测，定位 51 内非单调推进的机制，完成 E1/E2 与连续 51→116 验证。未运行 116→65→37，未启动 SAC，未使用 `tip_guide`/远端注入，未修改血管、器械几何、材料、摩擦、接触或 LCP 参数，未放宽判据。

## 0. 结论摘要

1. **旧速度观测无效，已修复。** 旧 NPZ 的 `vel` 126 帧完全相同（最大帧间差 0.0，唯一帧 1）；根因是 `read_state()` 未 copy 且未按 `_update_properties()` 的 `position[::-1]` 反转。新观测复制后反转，10 步重放与 `er_a87` 逐位一致。
2. **4.1 mm 处的退出是真实梁松弛，但不是唯一的零输入响应。** 在 4.1 mm 停止全部基端动作，arc 回退 0.84/1.01 mm 到约 3.2 mm；在 1–3 mm 停止，arc 反而前进 4.8–5.2 mm（20 步）。同样是零输入，4.1 mm 是受载/贴壁锁止状态，早期状态是可向前释放的状态。
3. **尖端接触是持续的 LMD 接触约束。** 尖端 signed≈0.15 mm 恰好等于 `contactDistance=0.15 mm`，ContactListener 在尖端报告距离约 0 的接触；这不是“还有 0.05 mm 自由间隙”。但持续接触本身不必然阻断：3 mm 窗口在接触下仍能前进。
4. **基端新增进给主要转化为形态变化/回退，而不是 1:1 远端前进。** 4.1 mm 处继续送丝 50 mm 只造成 arc 归零；3 mm 窗口的 0.1 mm 脉冲只立即带来 0.06 mm，却在后续 40 步伴随 1.29 mm 的梁松弛前进；9.57 mm 处的 0.1/0.2 mm 脉冲只增加 0.39–0.57 mm。
5. **更早停止进入动作显著改善结果。** 3 mm 停止 + 零输入保持 20 步到 8.27/8.21 mm，保持 100 步到 9.73/9.72 mm（d116 1.27/1.22 mm）；4.1 mm 停止只稳定在 3.2 mm。
6. **截至本报告写作时，尚未完成 51→116 的持续通过。** 零输入 coast 到 51 arc≈9.73 mm；晚段 0.2 mm 脉冲到 arc≈10.14 mm；116 入口在 arc≈10.4–10.9 mm。连续脉冲串验证正在进行/结果见第 6 节。
7. **没有证据支持“物理不可达”。** 当前证据支持：原始失败来自 4.1 mm 的不利受载构型，而不是 51 入口本身；剩余限制在 51 远端弯曲/116 开口，需由脉冲串或器械敏感性进一步判定。

## 1. 仪表化修复

详见 `instrumentation_audit.md`。要点：

- 旧 `vel`：126 帧唯一帧数 1，帧间最大差 0.0。
- 修复：`raw = np.array(velocity.value, copy=True)`，`vel = raw[::-1].copy()`；位置/速度同序（tip→base）。
- 验证：`vel_corr[t,0]` 与 `(dof[t,0]-dof[t-1,0])/0.132` 方向 cos 0.95–0.999，幅值比 0.85–1.53；未反转的 `vel_raw[0]` 为 0，`vel_raw[-1]==vel_corr[0]`。
- 短程 10 步重放与 `er_a87` 的 tip/dir/path_s/ins 全部 `0.00e+00`；所有 E1/E2/validation 运行的 split 前缀与参考逐位一致（`0.00e+00`）。
- BeamAdapter 节点自适应重映射：`indexFirstNode` 变化，同一数组下标不保证同一材料点；形态只使用有效节点，速度一致性只在同帧做端点差分校核。
- 接触：使用 `getContactPoints/getContactElements/getDistances()`，逐 step 记录原始单元号、三维接触点、梁弧长/节点、器械归属（从尖端向后 `ins[0]-ins[1]` 内为导丝）。
- LMD：`contactDistance=0.15 mm`；尖端 signed≈0.150 mm 且接触距离≈0，说明接触壳层已激活。旧报告“0.05 mm 自由间隙”的解释已撤回。
- `bend_deg`/`jtip_geo_deg` 是几何代理，不是应变能；没有可靠的接触力/约束乘子接口，不伪造力。

## 2. 方法

- 成功前缀：`er_a87`（A，第二段滚转 s=88.17 mm）与 `er_b87`（B）；新运行逐位重放 0..split 的 `action_req`。
- E1：在 51 arc≈1–2、≈3、≈4.1 mm 的真实状态点停止四个基端动作，保持 20 步；A/B × 3 = 6 次。
- E2：从 3 mm 状态先零动作保持 20 步，再施加一步 0.1 mm（`v_w=0.758 mm/s`）或 0.2 mm（`1.515 mm/s`）基端送丝；随后零动作保持 40 步。晚段脉冲在 60 步 coast 后施加。
- 连续验证：从 cold start 重放前缀，3 mm 停止后零动作保持 60/100 步；以及 60 步 coast 后最多 4 次 0.2 mm 脉冲的状态反馈脉冲串。
- 所有运行 `nonmp`、seed=2、`max_steps`、`sim_error=False`、无 NaN；所有 split 前缀 `0.00e+00`。

## 3. E1：不同进入深度的零输入保持

| case | split arc | 20 步后 arc | Δarc | d116 | 尖端接触 | signed 最小 | LCP | 0–5 mm turn 变化 |
|---|---|---|---|---|---|---|---|---|
| e1_a_1mm | 1.570 | 6.351 | **+4.781** | 4.651 | 2 | 0.150 | 0 | 69.3→66.0° |
| e1_a_3mm | 3.096 | 8.273 | **+5.177** | 2.737 | 2 | 0.148 | 0 | 78.1→61.8° |
| e1_a_41mm | 4.095 | 3.258 | **−0.837** | 7.568 | 3 | 0.150 | 0 | 73.3→69.3° |
| e1_b_1mm | 0.925 | 5.950 | **+5.025** | 4.939 | 1 | 0.178 | 0 | 66.9→66.7° |
| e1_b_3mm | 2.994 | 8.205 | **+5.211** | 2.758 | 1 | 0.150 | 0 | 77.4→61.9° |
| e1_b_41mm | 4.204 | 3.197 | **−1.007** | 7.632 | 6 | 0.150 | 0 | 73.3→69.0° |

关键观察：

- **4.1 mm 是坏窗口**：零输入后 arc 回退约 0.84–1.01 mm，move·t51 转负，梁形态只轻微变化；这与上一轮 4.1 送丝后的退出一致。
- **1–3 mm 是好窗口**：零输入后 arc 前进 4.8–5.2 mm，move·t51 保持正，0–5 mm 段累计转角下降约 12–16°，说明梁在伸直并将尖端向前推。3 mm 窗口最深，20 步到 8.27/8.21 mm。
- 所有保持步 `cmd_vw=cmd_omega=cmd_vc=0`、`d_ins_w=0`；因此这些运动不是基端送丝或滚转指令，而是梁的弹性/接触松弛。
- 尖端 signed 始终在 0.148–0.178 mm，接触点持续存在；LCP=0。

## 4. E2：小位移进给响应

| case | 预保持 | 脉冲 | 实际 Δins | arc 前 | 立即 Δarc | 最大/最终 Δarc | 反向步 | 结果 |
|---|---|---|---|---|---|---|---|---|
| e2_pulse_a_01 | 20 | 0.1 mm | 0.100 | 8.273 | +0.059 | +1.293 | 0 | A_forward |
| e2_pulse_b_01 | 20 | 0.1 mm | 0.100 | 8.205 | +0.068 | +1.301 | 0 | A_forward |
| e2_pulse_a_01_late | 60 | 0.1 mm | 0.100 | 9.570 | +0.021 | +0.414 | 0 | A_forward |
| e2_pulse_a_02_late | 60 | 0.2 mm | 0.200 | 9.570 | +0.030 | +0.387 | 0 | A_forward |
| e2_pulse_b_01_late | 60 | 0.1 mm | 0.100 | 9.568 | +0.017 | +0.567 | 1 | C_partial |
| e2_pulse_b_02_late | 60 | 0.2 mm | 0.200 | 9.568 | +0.022 | +0.568 | 0 | A_forward |

- 3 mm 状态的小脉冲没有触发回退；它主要是在已有 coast 上追加少量前进。脉冲后 40 步的 1.29–1.30 mm 前进主要仍来自梁松弛，而不是 0.1 mm 的基端位移。
- 9.57 mm 处的脉冲只再增加 0.39–0.57 mm，说明接近 51 远端时回报递减；该处距 116 入口还有约 0.3–0.8 mm（B 0.2 mm 脉冲后 arc≈10.14）。
- 所有脉冲试验 signed≥0.149 mm、LCP=0，无穿壁数值证据。

## 5. 连续 51→116 验证

### 5.1 零输入 coast（60/100 步）

| case | split arc | 60 步 arc | 100 步 arc | 100 步 d116 | 100 步最近支 | 尖端接触 | LCP |
|---|---|---|---|---|---|---|---|
| val_coast_a_3mm | 3.096 | 9.570 | 9.735 | 1.267 | 51 | 1 | 2 |
| val_coast_b_3mm | 2.994 | 9.568 | 9.719 | 1.219 | 51 | 1 | 2 |

- coast 在 60 步后接近平台：A 从 9.57→9.735（40 步 +0.165 mm），B 9.568→9.719（+0.151 mm）。
- 末端 move·t51 仍为正（0.955/0.718），但速度很低；51 远端（arc 9–10.9）曲率约 17.6°/mm，可能是新的几何/接触限制。
- **未到达 116 入口**（arc 10.4–10.9）；d116 约 1.2 mm。没有 116 归属事件。

### 5.2 脉冲串连续验证

见第 6 节（本轮最后一项在跑/结果）。

## 6. 脉冲串结果（有限状态反馈）

<!--PULSE_TRAIN_RESULT-->

## 7. 必答问题

### Q1. 零输入后的远端回退是否为真实的梁形态松弛？哪些观测直接支持？

**在 4.1 mm 状态是；在 1–3 mm 状态不是回退，而是同一种松弛的前进方向。**（A 级测量）

- 4.1 mm：所有基端动作 0、`d_ins=0`，arc 4.095→3.258/3.197，move·t51 在保持早期为负；0–5 mm turn 73.3→69.0°，jtip 54.6→54.7°，active arc 102.7→105.4 mm；接触持续，LCP=0。基端没有回撤，故是梁/接触松弛。
- 3 mm：同样零动作，arc 3.096→8.273，move·t51 保持正，turn 78.1→61.8°，lateral 0.911→0.719 mm；说明梁在伸直并把尖端向前释放。
- 1 mm：arc 1.570→6.351，趋势相同但起点更浅。
- 因此“零输入一定回退”不成立；回退与否取决于停止时的受载构型。

### Q2. 尖端在 51 中接触了哪里？是否存在持续接触约束导致的推进受阻？

**接触在 51 外侧壁/远端弯曲处，尖端 1 mm 内有 1–6 个持续点接触。**（A 级测量）

- signed 尖端 0.148–0.150 mm = `contactDistance`；ContactListener 在该处给出距离约 `-1e-3`–`-1e-6` mm 的接触，器械侧接触点投影到 `arc_from_tip≈0–0.07 mm`，即尖端本身。
- 总接触中约 80–95 个在微导管（近端/父血管），导丝仅 5–24 个，集中在尖端附近；不能用总数代表尖端受力。
- **4.1 mm 处**：持续尖端接触 + 贴壁锁止，零输入回退、正送丝也回退，支持“接触约束 + 受载构型”导致推进受阻。
- **3 mm 处**：尖端接触同样持续，但可以向前滑移 5 mm；所以持续接触本身不是充分阻断条件。真正的阻断出现在 4.1 mm 和 51 远端弯曲两处。
- 没有可靠的接触力/约束乘子接口；不断言力的大小，只用接触距离、位置和运动响应。

### Q3. 基端新增进给主要转化为了远端前进、形态变化还是回退？

**取决于状态：4.1 mm 处主要转化为形态变化/回退；3 mm 处主要转化为梁松弛伴随的前进；9.57 mm 处转化为很小的前进 + 形态调整。**（B 级对照）

- 4.1 mm：split 后原控制继续送丝 +49.4/50.9 mm，arc 归零，51 相对过量送丝 61.8/63.3 mm；新增进给没有变成远端前进。
- 3 mm：0.1 mm 脉冲立即带来 0.06 mm，40 步内弧长增加 1.29 mm；但无脉冲 coast 也达到 9.57 mm，脉冲的净增量很小。
- 9.57 mm：0.1/0.2 mm 脉冲只增加 0.39–0.57 mm；接近 51 远端时，进给回报显著递减。
- 结论：原失败不是“送丝不够”，而是送丝在错误构型下转化为屈曲/回退；正确构型下，储存的梁变形才是主要推进来源。

### Q4. 更早停止进入动作、等待松弛后的小幅进给能否改善结果？

**是。**（B 级对照）

- 3 mm 停止 + 零输入 20 步：8.27/8.21 mm；100 步：9.73/9.72 mm；4.1 mm 停止只到 3.2 mm。
- 20 步后 0.1 mm 脉冲不引起回退，40 步到 9.57 mm；但脉冲相对无脉冲 coast 的净增益很小。
- 因此“更早停止 + 等待”是改善的主因；“小幅进给”只能在接近平台时提供有限增量，且尚未把 A/B 推过 10.4 mm。

### Q5. 导管位置或 J-tip 形状是否构成可验证的限制？

- **导管**：本轮未改变导管指令；进入/coast 期间导管远端约在父血管 s≈79–85 mm，接触主要在导管近端（80–95 个），没有证据表明导管支撑是 4.1 mm 退出的主因。51 远端弯曲处是否可由更靠前的导管支撑改善，尚未验证（E3 条件性）。
- **J-tip 形状**：当前 2 mm/72° J-tip 的几何角约 53.7–53.9°，51 远端弯曲约 17.6°/mm；在 arc≈9.7 mm 处出现平台，可能是 J-tip 弯曲平面/远端弯曲不匹配。本轮没有改 J-tip，因此这是 **C 级推断**，不是已验证的限制；也没有据此宣布不可达。
- E3 未触发/未完成的部分明确标注为未验证，不与原配置结果混合。

### Q6. 在原冻结模型下，导丝能否持续到达 116？如果不能，证据支持何种限制，是否已经达到可判定程度？

<!--Q6_RESULT-->

## 8. 证据等级与限制

- **A 级（直接测量）**：速度副本/顺序、基端指令、实际插入、arc、signed、接触位置/数量、LCP。
- **B 级（受控对照）**：E1 深度对照、E2 脉冲/coast 对照、连续验证；所有 split 前缀逐位一致。
- **C 级（推断）**：梁松弛的力学分解、J-tip 几何限制、导管支撑作用；未直接测力/应变，未做器械敏感性时不能定论。
- 限制：
  1. 无可靠接触力/约束乘子；`bend_deg`/`jtip_geo_deg` 只是几何代理。
  2. BeamAdapter 节点自适应重映射；形态指标只对有效节点有意义。
  3. 10–20 mm 形态范围在部分步可能不可用；sidecar 用 `available` 标记。
  4. 51 远端/116 入口尚未完成持续通过；不能外推为“物理不可达”。
  5. 未运行 116→65→37、未启动 SAC、未使用远端引导/状态注入、未放宽判据。

## 9. 产物

- `instrumentation_audit.md`
- `mechanics_timeline.csv`（逐 step 远端运动、梁形态、接触、指令、LCP）
- `entry_depth_comparison.csv`
- `micro_push_results.csv`
- `device_sensitivity.csv`（条件性；见文件状态）
- `final_report.md`
- `e1_trajectories/`、`e2_trajectories/`、`validated_trajectories/`：真实轨迹与 mechanics sidecar
- `figures/`：`e1_entry_depth_arc.png`、`e1_shape_turn.png`、`e2_validation_arc.png`
- `code_diff/instrumentation.patch`
- 复现命令见第 10 节。

## 10. 复现命令

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
export DISPLAY=:99
D=diagnostics/branch37_postentry_final_validation
python -u $D/run_suite_validated.py --cases $D/specs/e1_hold.json \
  --workers 6 --out-dir $D/e1_trajectories --log-dir $D/e1_logs --manifest $D/e1_manifest.csv
python -u $D/run_suite_validated.py --cases $D/specs/e2_continuation.json \
  --workers 4 --out-dir $D/e2_trajectories --log-dir $D/e2_logs --manifest $D/e2_manifest.csv
python -u $D/run_suite_validated.py --cases $D/specs/e2_late_pulses.json \
  --workers 4 --out-dir $D/e2_trajectories --log-dir $D/e2_logs --manifest $D/e2_manifest.csv
python -u $D/run_suite_validated.py --cases $D/specs/validation_coast.json \
  --workers 2 --out-dir $D/validated_trajectories --log-dir $D/validated_logs --manifest $D/validation_manifest.csv
python -u $D/run_suite_validated.py --cases $D/specs/validation_pulse_train.json \
  --workers 2 --out-dir $D/validated_trajectories --log-dir $D/validated_logs --manifest $D/validation_manifest.csv
python -u $D/analyze_mechanics.py
python -u $D/analyze_e1.py
python -u $D/analyze_e2.py
python -u $D/plot_results.py
```
