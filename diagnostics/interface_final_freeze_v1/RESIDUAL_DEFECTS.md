# 残余验收问题修复记录（interface_final_freeze_v1）

审查基线：`a1c7695a4f6fd74dbcc9f098968368e506ff2268`
（本轮开始前 HEAD = 远端 main）
本轮只修复 R01–R05，并完成一次 branch_137 D2 前 10 步真实物理回归；未改任何
物理参数、控制策略、TAL 阈值或成功判据。

- 修复前复现：`logs/pre_fix_repro.log`（9/9 复现成功，含上一轮 F01–F05 回归复现）
- 最终回归：`REGRESSION_RESULTS.json`（离线 169 PASS / 0 FAIL / 3 NOT_RUN + 真实物理 PASS）
- 物理指纹：`PHYSICAL_FINGERPRINT.json`
- 完整性：`ARTIFACT_INTEGRITY.json`
- 真实物理结果：`results/physical_prefix_current.json`
- 严格复核：`results/physical_prefix_validation_current.json`

---

## R01 真实物理测试输出路径（P0）

**修复前最小复现**

```
[R01] 旧入口读残留结果: status=PASS pass=11 evidence=current_run
```

旧总入口（`a1c7695:run_all_tests.py:259-275`）把 `results/physical_prefix_current.json`
当作结构化结果路径传给 `run_suite`，但真实物理命令没有 `--out`，工具实际写
`PHYSICAL_PREFIX_RESULT.json`。只要该路径存在一份旧 JSON 且命令退出码为 0，
旧入口就会把残留结果当成当前真实物理 PASS。

**修复**（`run_all_tests.py:264-337`）

- 每次 `--include-physics` 创建独立临时目录，显式传
  `--out <fresh>/physical_prefix_current.json`；
- 校验结构化结果必须存在且 `evidence_kind=current_physical_run`、`mode=physical`、
  `status=ok`、`steps_completed=steps_requested`、每步
  `n_substeps=n_substeps_expected=n_substeps_safety_ok` 且全部子步安全；
- 对当前结果再调用一次 `validate-existing`，要求 `status=ok/freshness=CURRENT`；
- `--include-physics` 自动使物理门禁为必需；物理失败会反映到最终退出码。

**测试**

- `tests/test_f05_regression_entry.py`：聚合/超时/缺产物/计数不符/UNVERIFIED 共 9/9 PASS；
- 真实物理门禁：`physical_prefix_current status=PASS evidence=current_physical_run rc=0`；
- 修复前复现见 `logs/pre_fix_repro.log` R01。

**物理影响**：无（只改测试编排与证据路径）。

---

## R02 真实物理证据与 Mock 证据隔离（P0）

**修复前最小复现**

```
[R02] 旧 validator 对 mock 结果: rc=0 status=ok freshness=CURRENT
```

旧 `validate_existing()`（`a1c7695:physical_prefix_regression.py:848`）只检查
`schema/status/steps/n_substeps>0`，不检查 `evidence_kind` 与 `mode`，也不重算
任务/路径/动作/基线文件哈希，因此 `mock_offline` 结果可以被判为当前物理 PASS。

**修复**（`physical_prefix_regression.py:848-1071`）

- 明确的证据类型：`mock_offline` / `current_physical_run` / `historical_artifact`；
  `mock_offline` 或 `mode=mock` 一律 `failed / MOCK_EVIDENCE`；
- 初始检查必须 `match=True`、`initial_safety_ok=True`、`safety_not_latched=True`、
  `simulation_error_free=True`；
- 每个控制步必须 `n_substeps == n_substeps_expected ==
  n_substeps_safety_ok == cfg.n_substeps`（44），`all_substeps_safety_ok=True`；
- 实际/期望数值逐项有限性检查；
- 重新计算 `run_dir` 中 preflight/task_used/run_nav/actions 的 SHA256，与结果
  记录对比；重新计算参考路径 SHA256，与任务记录和 baseline 记录对比；
- 对比当前 `physical_config_hash`、`implementation_hash`、`research_config_summary`
  与工具自身 SHA256；
- 旧 v1 结果返回 `UNVERIFIED`，Mock 返回 `FAIL`，均不能作为当前 PASS。

**测试**（`tests/test_f04_physical_prefix_strict.py`，15/15 PASS）

- `F04-validate-mock-rejected`：mock 结果 rc=1、`mock_evidence=True`；
- `F04-validate-substeps`：把某步改成 43 子步 → `all_steps_strict` /
  `substeps_expected_44` 失败；
- `F04-validate-stale-hash`：篡改 `run_nav.json` 记录哈希 →
  `artifact_hash:run_nav.json` 失败；
- `F04-validate-legacy`：上一轮 v1 → UNVERIFIED（rc=2）；
- 真实结果复核：`ok / CURRENT / 44 / [44] / failures=[]`。

**物理影响**：无（只改证据判定）。

---

## R03 统一归档读取与复现入口（P1）

- 物理前缀工具默认 `--run-dir` 改为
  `diagnostics/interface_residual_closure_v1/archive/branch_137_D2_goal`；
- `artifact_consistency.py:287-356` 与 `frozen_baseline_check.py:220-275`
  读取上一轮已提交 `artifact_consistency.json` 的
  `success_baselines.<tag>.files.<name>.sha256`，不再只依赖
  `PHYSICAL_PREFIX_RESULT.json`；
- 两个工具都新增 `SHA256SUMS` 逐文件核验，并把归档副本与服务器原文件对比；
- 结果：`historical_artifacts_verifiable=PASS`、
  `archive_matches_originals=PASS`，17 份归档文件全部匹配；
- 服务器原始运行目录未删除、未覆盖。

**测试**：`r04_physical_fingerprint` 的 `R04-archive`（17 文件全部匹配）；
`frozen_baseline` 20/20 PASS；`ARTIFACT_INTEGRITY.json` 六项 verdict 全 PASS。

---

## R04 物理配置指纹补全（P1）

**修复前**：旧 `PHYSICAL_FINGERPRINT.json` 缺 13 项必要字段（内径、密度、
泊松比、LCP tolerance、资产、插入位姿）。复现：

```
[R04] 旧指纹缺失字段 13 项: ['micro_guidewire.tip_inner_diameter_mm', ...]
```

**修复**：新增 `tools/physical_fingerprint.py`（`:164`），输出
`physical_fingerprint_v2`：

- `devices_resolved_full` 与 `devices_effective`：内径、外径、长度、尖端半径/
  角度、模量、密度、泊松比、碰撞/梁离散、速度上限、有效碰撞半径；
- `physics`：dt、contact/alarm、摩擦、LCP build/max_iterations、`lcp_tolerance=1e-4`、
  `lmd_angle_cone=0.02`；
- `assets`：181848 面碰撞网格、分支几何、可视网格、资产清单 SHA256/大小；
- `insertion`：插入位置/方向；
- `extended_fingerprint_sha256`：覆盖上述内容，不含 seed 与绝对路径；
- `seed_independence`：seed 0/7 的 physical 与 extended 指纹相同；
- `unchanged_vs_round1_snapshot`：与上一轮快照逐项一致；
- `physical_config_hash` 保持 `f86a9af...` 不变。

**测试**（`tests/test_r04_fingerprint.py`，6/6 PASS）：字段完整性、seed 独立性、
无绝对路径、与上一轮一致、17 份归档匹配、固定物理参数存在。

---

## R05 验收证据与 .gitignore（P1）

**修复前**：`.gitignore` 的 `logs/`、`results/`、`*.log` 规则把审计证据排除在
版本库之外。复现：

```
[R05] tracked=38 disk=82 missing=44 logs=25 results=15
```

**修复**：`.gitignore` 末尾为两个审计目录增加否定规则，显式纳入
`logs/**` 与 `results/**`；本轮的原始日志、结构化负向测试结果、真实物理
JSON 与指纹将随目录提交。

**测试**：`git check-ignore` 确认不再忽略；提交后 `git ls-files` 应覆盖
`logs/` 与 `results/` 全部文件。

---

## 非阻塞问题（仅记录，不重构）

| 编号 | 问题 | 本轮处理 |
|---|---|---|
| N01 | 旧 `SimulationMP` 训练链在 `MonoPlaneStatic.step/reset` 后可能先调用 fluoroscopy 再检查 `simulation_error` | 只记录；不影响当前 `SofaBeamAdapter` 研究链 |
| N02 | `research_entry` 是配置检查/场景冒烟入口，不是正式闭环导航入口 | 已在 manifest `execution_scope` 明确标注 |
| N03 | 厂家标称参数与等效几何配置字段命名混用 | 只记录；不改历史字段 |
| N04 | Python 材料坐标重建与 C++ 真实映射存在历史诊断差异 | 只记录；不作为继续改物理模型的理由 |

---

## 真实 10 步回归（本轮唯一物理运行）

- 任务：branch_137 D2 历史动作前 10 步，冷启动，seed=0，固定初始相位；
- 结果：10/10 控制步完成，每步 44 个实际物理子步，共 440 个子步；
- 全部 440 子步 `ok=True`，0 个低于 -0.020 mm 安全容差；
- 初始状态逐位一致，初始安全检查通过；
- 尖端位置、插入深度、滚转、切向、弧长、横向偏差、安全间隙与历史记录
  最大差异均为 `0.0`（容差内）；
- 无安全锁存、无 `simulation_error`、无非有限数值；
- 总耗时 446.4 s，单步 43.15–44.45 s；含离线套件的门禁总墙钟约 593 s，
  低于 30 min 预算；
- 与 Mock 严格隔离：结果 `evidence_kind=current_physical_run`，
  `validate-existing` 为 `CURRENT`，Mock 结果被判定 `MOCK_EVIDENCE`。

**物理影响**：无。真实结果与历史 10 步逐位一致，证明本轮接口修复未改变
底层物理执行语义。
