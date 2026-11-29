# 下一次真实脑血管最小物理验证协议

日期：2026-11-24  
目的：在同一套几何、同一动作序列下，比较**历史 Point/Line（0.15 mm）**与
**v3.1 候选 Sphere/Line（真实半径 + 0.02 mm）**的实际碰撞表现与运行成本。
本协议不在本轮执行。

---

## 0. 前置条件（全部满足才允许启动）

1. `diagnostics/brain_model_consolidation/tests/test_consolidation.py` 全部通过；
2. `diagnostics/brain_model_consolidation/integration.patch` 应用到 **沙箱副本**（不直接改生产）；
3. 候选目录 `diagnostics/brain_model_consolidation/candidate/` 中的
   `collision_radius.py`、`DiagMultiAdaptiveBeamMapping.cpp`、`build_plugin.sh` 已编译并只读加载；
4. `safety_fn` 必须显式传入，禁止 `allow_no_safety=True` 用于物理结论；
5. 训练/评估进程未占用目标 GPU/CPU（启动前 `nvidia-smi` 与 `pgrep` 检查）。
6. 资产 manifest 校验通过：`brain_assets.verify_all()`。

---

## 1. 固定项（两组完全一致）

| 项 | 值 |
|---|---|
| 场景 | `eve_bench.cerebrovascular.MechanicalThrombectomy` |
| 碰撞网格 | `repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj`，SHA256 `14de5d49…` |
| 分支中心线 | `.../branches.json`，SHA256 `67380863…` |
| 器械 profile | `mirage_marathon_v1`（Mirage 103-0608 + Marathon 105-5056） |
| 器械几何 | wire J-tip 2.0 mm/72°，Ø0.203/0.305；cath J-tip 2.0 mm/72°，Ø0.50/0.90 |
| 等效力学 | 不改：wire E 423600/83700 kPa，cath E 79400/79400 kPa |
| 自然形状 | 不改：J-tip 工程近似，不做新标定 |
| 摩擦 / LCP | μ=0.1；LCP build=False，maxIt=3000，tol=1e-4 |
| dt | 0.003 s |
| 插入点 | `[57.28, 86.30, 5.91]`，方向 `[-0.33, 0.41, 0.85]` |
| 动作序列 | 复用 `diagnostics/branch37_postentry_pulse_completion/specs/pulse_completion.json` 的冻结前缀 + 4×0.2 mm 脉冲（228 步） |
| seed | 与 `pc_a_3mm` 相同 |
| 参考路径 | `data/ica_paths/brain_stitched/brain_branch_37.npy`（mm，中心线拼接基线） |

---

## 2. 唯一变量

| 组 | 碰撞实现 | LMD contact | 半径来源 |
|---|---|---|---|
| A（生产） | BeamAdapter 默认 Point/Line | **0.15 mm** | 无 |
| B（候选） | v3.1 Sphere/Line | **0.02 mm** | WireRestShape 逐点外半径（C++ 实际映射） |

禁止事项：
- 不得把 0.15 mm 配到 Sphere/Line，或把 0.02 mm 配到 Point/Line；
- 不得同时改 EI/GJ、摩擦、自然形状、J-tip 几何；
- 不得用 Python 重建的半径替代 C++ 实际映射；
- 不得用缓存 xtip 半径（v1）或 Python 动态映射（v2）。

---

## 3. 运行方式

1. 在沙箱副本中构建 A/B 两套场景（同一 Python/ SOFA / BeamAdapter 版本）；
2. 每组单独进程、单 worker，避免相互影响；
3. 记录每步：
   - `tip`、`xtip`、`path_s`、`path_dist`、分支距离 `d155/d156/d48/d49/d51/d116/d65/d37`；
   - 接触点数（point/line）、LCP 是否收敛、单步耗时；
   - 安全性：`_safety_stopped`、失败快照、`updateOk/updateError`；
4. 运行结束后，用**原始 STL**（不是碰撞网格）离线计算每帧器械节点的实体间隙：
   `gap = signed_distance_to_raw(node) − radius(node)`；
   半径归属使用本轮冻结配置（wire 0.1015/0.1525，cath 0.25/0.45，仅活动节点）。

---

## 4. 通过/否决判据

B 组必须同时满足：

1. **实体间隙**：全过程最小实体间隙 ≥ −0.02 mm（当前 A 组为 −0.0214 mm）；
   或相对 A 组改善 ≥0.02 mm；
2. **可复现**：同一 seed 冷启动两次，关键量（最小间隙、最终 arc、接触数）差 <0.01 mm；
3. **稳定性**：无 NaN、无 `SimError`、无安全停止、无新增穿壁；
4. **成本**：单步耗时 ≤2.5× A 组；
5. **行为差异**：若 B 与 A 在 0.02 mm 内完全一致，则判定"B 类离散化不是瓶颈"，
   **不替换生产**，转向控制器/动作空间/初始相位。

只有 1–5 全部满足，且几何验收（G1–G9）复测通过，才允许把 v3.1 候选合并为生产。

---

## 5. 记录与停止

- 任一组出现 `_safety_stopped`、半径更新失败、LCP 异常或 NaN，立即停止该组并保存失败前后快照；
- 不追加第 5 次脉冲、不调参追成功；
- 结果写入新目录（建议 `diagnostics/brain_physical_ab_v1/`），不得覆盖本目录证据；
- 预计成本：每组约 228 步 × 单步耗时；历史同规模约 2400 s/组。

---

## 6. 不在本协议内

- 不跑完整 branch_37 全路径；
- 不启动 SAC；
- 不做碰撞参数扫描；
- 不重新生成几何或参考路径。
