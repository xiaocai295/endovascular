# branch_37 A1/A2/B 审计

日期：2026-11-22
范围：只做配置/状态一致性审计与 A 组基线复核；**未改 SAC、器械、血管网格、碰撞参数、求解器参数**。
所有原始 A0 产物未覆盖；本目录为独立诊断目录。

## 0. 冻结与运行命令

`frozen_sha256.txt` 记录了本次用于审计的 8 个文件的 SHA256（仿真、环境、诊断脚本、碰撞网格、路径、分支中心线、原始 STL、`monoplanestatic.py`）。

实际运行命令（完整见 `reproduce.sh`）：

```bash
cd /data1/wangtao/lerobot_training/endovascular && source activate.sh
python diagnostics/branch37_20261122/probe_initial_roll.py          # A1 初始状态重复性
python -u scripted_solvability_diag.py --branch brain_branch_37 \
  --max-steps 140 --max-wall-min 34 --log-extra --out /tmp/a37_full.json   # A0 基线（脚本控制器，不是 SAC）
python diagnostics/branch37_20261122/audit_a0.py                    # 离线拓扑/投影
python -u diagnostics/branch37_20261122/compare_mp.py               # 固定动作 MP/non-MP 短程对照
python diagnostics/branch37_20261122/make_deliverables.py           # 本目录产物
```

## 1. 固定配置

- 血管/路径/起终点：`brain_branch_37_smoothed.npy`（128.96mm）。
- 导丝 J-tip 2.0mm / 72°；原始材料与刚度；导丝/导管直径不变。
- dt=0.003；LMD alarm=0.5mm、contact=0.15mm；LCP tolerance=1e-4、maxIt=3000、build_lcp=False、mu=0.1。
- 未改 SAC 权重/观测/动作限幅（本轮也未运行 SAC）。

## 2. A1：MP/non-MP 一致性

### 2.1 只读接口

`SimulationMP.rotations` 已经通过任务队列从 worker 读取真实的
`m_ircontroller.rotationInstrument`，因此无需新增接口；本轮直接使用
`intervention.simulation.rotations`。主进程代理返回 None 的原因不是接口缺失，
而是此前使用了未转发的 `_instruments_combined` 属性。

### 2.2 代码级根因：seed 没有传给仿真

`eve/intervention/monoplanestatic.py:112-120`：

```python
self.simulation.reset(
    insertion_point=ip_pos,
    insertion_direction=ip_dir,
    mesh_path=self.vessel_tree.mesh_path,
    devices=self.devices,
    ...
)
```

这里**没有 `seed=seed`**。`SofaBeamAdapter.__init__` 使用
`self._rng = np.random.default_rng()`（未播种），`_add_devices_combined` 用它
生成初始 `rotationInstrument`。因此：

- `env.reset(seed=0)` 只给 vessel/target 设了种子，**没有控制器械初始滚转**；
- 同一实现重复运行，初始滚转也不同；
- MP worker 与 non-MP 的 RNG 调用顺序不同时，初始滚转也不同。

### 2.3 重复性实测

| 实现 | 重复 0 初始滚转 | 重复 1 初始滚转 | 初始 tip | 初始插入量 |
|---|---|---|---|---|
| MP | `[3.9668, 0.6921]` | `[6.0375, 5.5831]` | `[57.28,86.30,5.91]` | `[0,0]` |
| non-MP | `[1.7683, 4.6741]` | `[4.3242, 0.2003]` | `[57.28,86.30,5.91]` | `[0,0]` |

**同一实现不能重复得到稳定的初始滚转**。这已经触发 A1 的停止条件。

### 2.4 固定动作配对短程

- 初始 tip、初始插入量、前 6 节点位置：MP/non-MP **完全一致**。
- 动作序列：固定 `[[10,0],[8,0]]`，**完全一致**。
- 初始滚转：non-MP `[2.3486,5.4319]`；MP 代理在配对脚本中没有记录（当时用了错误的属性），
  但 2.3 已证明 MP 本身也不可重复。
- 第 10 步：s 都是 10.58mm，tip 三维位置差 **3.36mm**。
- 第 55 步：s 分别 67.65 / 65.24mm；实际支 156 / 1（junction）。

**判定：A1 未通过。** 3.36mm 差异与初始滚转不同兼容，但由于初始状态未受控，
不能把它归因于 MP/non-MP 实现差异，也不能归因于随机滚转相位——两者都没有被隔离。

## 3. A0 拓扑与首分叉

### 3.1 真实连接

branch_1、155、156 的末点完全重合于 `[79.730,109.720,35.061]`（距离 0.0000mm）；
branch_155 的首点距该点 5.402mm。参考路径的原始支标签区间：

```
1:    [0.00, 66.79]  66.79mm
155:  [67.18, 67.18]  0.00mm   <- 仅共享交汇点，不是 0.3–0.4mm 残段
156:  [67.65, 79.14] 11.49mm
48:   [79.62, 85.63]  6.02mm
47:   [86.77, 86.77]  0.00mm
49:   [87.74, 92.88]  5.14mm
50:   [93.40, 93.40]  0.00mm
51:   [94.30,104.32] 10.02mm
116:  [105.36,109.43] 4.07mm
65:   [110.21,114.75] 4.54mm
37:   [115.44,128.96]13.52mm
```

路径真实顺序：**1 → 156 → 48 → 49 → 51 → 116 → 65 → 37**。
155/47/50 是共享交汇点上的零长度标签；`expected=156` 与 `candidate_entry=no`
的计算是正确的，不是“省略 155 造成的误判”。

### 3.2 t=54–63 尖端

| t | tip_v (mm) | 路径投影 s | 到路径 | act | 到155 | 到156 |
|---|---|---|---|---|---|---|
| 54 | `[80.27,110.63,35.42]` | 66.76 | 1.00 | 1 | 1.12 | 1.12 |
| 55 | `[79.34,110.14,35.82]` | 67.18 | 0.95 | 1 | 0.76 | 0.95 |
| 56 | `[78.58,109.29,36.38]` | 67.55 | 1.77 | 155 | 0.57 | 1.77 |
| 60 | `[76.17,108.44,37.57]` | 67.64 | 4.51 | 155 | 0.95 | 4.51 |
| 63 | `[75.80,108.48,38.40]` | 67.65 | 5.27 | 155 | 0.90 | 5.27 |

A0 的脚本控制器确实把尖端带进了 **真实侧支 155**（距 155 中心线 0.57–1.01mm，
距路径最远 5.27mm），不是路径残段。

## 4. LCP

- 4 次 `No convergence in unbuilt nlcp gaussseidel function`，
  error=0.0175964 / 0.0172171 / 0.0156512 / 0.017028，均 after 3000 iterations。
- 全部位于 **step 135 之后、step 139 之前**的卡死状态。
- **step 54（首分叉停滞）之前没有任何 LCP 不收敛。**
- SOFA 日志不包含子步编号；现有日志无法精确到子步。未伪造子步数据。

## 5. 碰撞模型

实际读取：vessel_triangles / vessel LineCollisionModel / instrument_lines /
instrument_points 的 `proximity` 全为 0.0，`active=1`。

`LocalMinDistance` 的重载包含 `Triangle–Point`、`Line–Line` 等，但**没有 `Triangle–Line`**。
当前 `_line_contact_listener` 配对的是 vessel triangles vs instrument lines（不支持），
所以 Line contact 恒为 0；有效通道是 **Triangle–Point**（A0 最大 148 个点接触）。
Line contact=0 不代表没有轴体接触，只代表该监听配对没有可用交点。

安全口径（碰撞网格，有符号距离，>0 为腔内）：

| 对象 | 判据 | 实测 |
|---|---|---|
| 导丝尖端 r=0.1015 | signed ≥ 0.1015 | A0 +0.14；短程 tip margin ≈ +0.04~+0.05 |
| 导丝轴体 r=0.1525 | signed ≥ 0.1525 | 短程 t=40/45/50：signed 0.145–0.150，margin ≈ −0.002~−0.007（贴壁接触） |
| 原始 STL | 顶点距离为上界 | A0 tip 最小 0.15mm，与碰撞网格一致 |
| 中心线净空 | 历史代理指标 | A0 最小 −0.32mm；网格 signed +0.14mm，未穿壁 |

## 6. SAC 状态

A0 的 `a37_full` 是 **脚本化特权控制器**，不是 SAC。本轮**没有运行 SAC**。
`paired_results.csv` 明确标注了 controller=scripted。不能在结论中把 A0 当成
SAC 的行为。SAC checkpoint 已找到（`results/mt_cerebral/.../best_checkpoint.everl`），
但在 A1 通过前不运行，避免用随机滚转相位污染 SAC 归因。

## 7. 有效性结论

- A1：**未通过**（同一实现初始滚转不可重复）。
- A2：**未执行**（没有可信的统一实现）。
- B：**未执行**（A1 未通过，按协议停止）。
- C/D：未启动。

因此本轮不能回答“SAC 为什么进 155”。A0 的 155 进入是脚本控制器的观测，
只能作为现象，不是 SAC 机制证据。
