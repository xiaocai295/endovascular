# 本轮变更记录（CHANGELOG）

基线：`b2ceb4cae7111f97a5bd38664e99b0adaa43e4f0`（与远端 main 一致）。
未执行 `git add` / `git commit` / `git push`。

## 新增文件

| 文件 | 作用 |
|---|---|
| `diagnostics/brain_first_bifurcation_navigation/candidate_env/research_config.py` | 研究物理后端唯一显式配置入口：解析 device variant / physics / safety / action / 源码哈希 / config_hash |
| `diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py` | 研究入口：默认只解析配置并写 run manifest；`--build-scene` 需 `--confirm-physics` |
| `repositories/stEVE_bench/eve_bench/run_manifest.py` | 统一运行清单记录机制（git HEAD/脏状态/源码/配置/资产/控制器/seed/stop_reason） |
| `diagnostics/engineering_consolidation_v1/**` | 审计报告、清单、测试与工具（见下） |

## 修改文件

| 文件 | 变更 | 行为影响 |
|---|---|---|
| `config/device_profile.json` | 新增 `simplified_research_v1.variants.wire_tip_b_v1`（R1.0/72°） | 无（新变体，历史 profile 不变） |
| `repositories/stEVE_bench/eve_bench/device_profile.py` | 新增 variant 深拷贝/覆盖/字段存在性校验、`device_profile_meta()`；`resolve_devices`/`validate_pairing` 接受 variant | 无（默认 variant=None 路径不变） |
| `repositories/stEVE_bench/eve_bench/pathfollowing.py` | 投影缓存键加入 `directions` | 训练观测/奖励在纯滚转时更新方向特征（预期修复） |
| `repositories/stEVE_bench/eve_bench/cerebrovascular.py` | 新增 `require_legacy_point_line_backend()` 并在构造前调用 | 非法 sphere_line 训练配置直接拒绝 |
| `repositories/stEVE/eve/env.py` | 新增 `SimulationInvalidError`；`Env.step` 先检查非有限动作与 simulation_error，再计算 obs/reward | 基础设施故障不再产生观测/奖励 |
| `repositories/stEVE_rl/eve_rl/agent/single.py` | `_play_episode` 捕获 `SimulationInvalidError`，保留有效前缀 | 无效 transition 不进入 replay |
| `repositories/stEVE_rl/eve_rl/replaybuffer/replaybuffer.py` | `Episode.aborted_reason` 字段 | 仅记录 |
| `repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py` | 步数预算风险常量与启动警告 | 仅提示，默认 200 不变 |
| `diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py` | `build_scene`/`build_devices` 新增 `device_variant`、`safety_cls` | 默认行为不变；新入口显式传 V4 |
| `diagnostics/dual_device_bifurcation_mechanism_v3/controllers/tal_controller_v32.py` | 单段+总预算双裁剪；`seg_budget_end`；控制权计数去重 | 触发预算上限时动作被裁剪 |
| `diagnostics/dual_device_bifurcation_mechanism_v3/controllers/tal_controller_v33.py` | 同上 + `err_pause` 局部作用域恢复 | 同 v3.2；守卫不再永久污染 |
| `diagnostics/practical_long_range_navigation_v3/controller_v3.py` | `j2` 形参显式合并进 `jx["J2"]`，冲突报错 | 现有空 dict 调用不变 |
| `diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v32_accounting.py` | `drive_x(action_consistent=True)`；新增 F1d | 测试更严格 |
| `diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v33_guide.py` | 守卫断言改为调用期观测 + 调用后恢复；新增 F2 | 测试更严格 |
| `launch_rl_train.sh` | 默认拒绝启动旧 Point/Line 训练 | 需两个显式 env 才能复现历史 |
| `train.sh` | 标注历史复现状态 | 无 |

## 未修改（关键只读确认）

- `runner_mp.py` / `runner_v5.py`：保留历史 monkey patch，供复现。
- `sofabeamadapter_v33.py`：物理积分/碰撞/安全锁存均未改。
- `vessel_safety_v2/v3/v4.py`：安全判据/容差/采样未改。
- `branch_state_v3.py`：六状态评价未改。
- 所有 `runs/**`、`data/ica_paths/**`、`code_snapshot/**`：未改。

## 测试

- 新增 `diagnostics/engineering_consolidation_v1/tests/test_consolidation.py`：
  28 PASS / 0 FAIL / 3 NOT_RUN（已被其他套件覆盖）。
- 既有：v3.1 7/7、v3.2 8/8、v3.3 8/8、v3 回归 23/23。
- 冻结基线：20/20。
- 全仓库静态检查：681 py compile、74 sh `bash -n`、907 json parse，0 失败。

## 回滚方式

```bash
# 仅查看差异
git diff

# 回滚本轮全部修改（不包含新增未跟踪文件）
git checkout -- config/device_profile.json \
  repositories/stEVE_bench/eve_bench/device_profile.py \
  repositories/stEVE_bench/eve_bench/pathfollowing.py \
  repositories/stEVE_bench/eve_bench/cerebrovascular.py \
  repositories/stEVE/eve/env.py \
  repositories/stEVE_rl/eve_rl/agent/single.py \
  repositories/stEVE_rl/eve_rl/replaybuffer/replaybuffer.py \
  repositories/stEVE_training/training_scripts/MechanicalThrombectomy_train.py \
  diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py \
  diagnostics/dual_device_bifurcation_mechanism_v3/controllers/tal_controller_v32.py \
  diagnostics/dual_device_bifurcation_mechanism_v3/controllers/tal_controller_v33.py \
  diagnostics/practical_long_range_navigation_v3/controller_v3.py \
  diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v32_accounting.py \
  diagnostics/dual_device_bifurcation_mechanism_v3/tests/test_v33_guide.py \
  launch_rl_train.sh train.sh

# 新增文件可单独删除（均为本轮新增）
rm -f diagnostics/brain_first_bifurcation_navigation/candidate_env/research_config.py \
      diagnostics/brain_first_bifurcation_navigation/candidate_env/research_entry.py \
      repositories/stEVE_bench/eve_bench/run_manifest.py
rm -rf diagnostics/engineering_consolidation_v1
```

注意：回滚会同时撤销 B01/B02/B03/B05/B08 等确定性缺陷修复。
