# 重复实现与历史代码审计

扫描方式：`tools/audit_inventory.py`（`git ls-files` + SHA256 + basename + 行相似度），
原始结果见 `DUPLICATION_CANDIDATES.json`、`REPOSITORY_INVENTORY.json`。

## 1. 总量

| 指标 | 数值 |
|---|---|
| 跟踪文件 | 4445 |
| Python | 681 |
| Shell | 74 |
| C++ | 2（`DiagMultiAdaptiveBeamMapping.cpp` 的多份副本） |
| JSON | 907 |
| 精确重复组（同 SHA256） | 297 组 / 739 文件 |
| 同名源码组 | 94 组 |

精确重复的目录分布（Top）：

| 目录 | 组数 | 性质 |
|---|---|---|
| `data/ica_paths` | 99 | `_smoothed.npy` 与原路径逐字节相同（已验证 65 条 identity） |
| `diagnostics/cadfr_physical_validation_v3` | 25 | 历史运行/图产物 |
| `diagnostics/dual_device_bifurcation_mechanism_v3` | 21 | as-run 快照/测试数据 |
| `diagnostics/dual_device_bifurcation_mechanism_v1` | 20 | 历史快照 |
| `diagnostics/..._v2` | 13 | 历史快照 |
| `diagnostics/multi_path_long_range_validation_v1` | 13 | code_snapshot/任务副本 |
| `diagnostics/branch37_junction51_resolution` | 12 | 历史快照 |
| `data/ica_paths` + `cadfr_v4` | 11 | 跨目录同一路径副本 |
| `diagnostics/brain_first_bifurcation_navigation` | 7 | src_snapshot |

**结论：重复的主体是历史快照和路径副本，不是活动链里的多套实现。**
按纪律原位置只读保留，不删除。

## 2. 活动链中的近似重复（需要明确边界，不合并）

| A | B | 行相似度 | 差异 | 处理 |
|---|---|---|---|---|
| `runner_mp.py` | `long_range_dual_nav_v5/runner_v5.py` | 0.716 | 任务入口通用化、预算显式化 | 两者都保留；v5 仅 branch_131 复现 |
| `tal_controller_v32.py` | `tal_controller_v33.py` | 0.952 | 接近观测、暂停守卫、过冲事件 | 保留两份；v3.2=A4 as-run，v3.3=候选 |
| `candidate_env/scene.py` | `candidate_env/scene_v32_ref.py` | 0.871 | v3.3 Adapter + V2 安全层 vs v3.2 ref | `scene_v32_ref.py` 仅历史参考 |
| `candidate_env/sofabeamadapter_v33.py` | `repositories/.../sofabeamadapter.py` | 0.604 | 半径感知 + 真实尖端 + 安全锁存 vs 上游 Point/Line | 严格隔离；训练链禁用新研究入口 |
| `controller_mp.py` | `controller_v4.py` | 0.117（短文件） | `MPController` 新增进入监视/重试 | 继承关系，非重复 |

未合并理由：v3.2/v3.3 或 runner 合并会改变历史成功动作序列；本轮无法用离线
证据证明真实物理等价。按计划书 §5 的要求，暂缓合并并登记使用边界。

## 3. 同名但语义不同的函数/类

- `scene.py`：`candidate_env/scene.py`（v3.3 后端） vs
  `brain_navigation_physical_baseline/candidate_env/scene.py`（v3.2 ref） vs
  `src_snapshot/scene.py`。同名不同后端，禁止按文件名混用。
- `controller.py`：`candidate_env/controller.py`（研究规则控制器） vs
  `repositories/stEVE_rl/eve_rl/util/controller.py`（RL 控制器封装）。同名不同域。
- `pathfinder.py`：`eve_bench/pathfinder.py`（训练路径集合） vs
  `eve/pathfinder/pathfinder.py`（上游目标接口）。同名不同层。
- `device_profile.py`：活动 `eve_bench/device_profile.py`；
  `src_snapshot/device_profile.py` 是历史副本（精确重复组）。

## 4. 已被替代但仍可能被误调用的实现

| 实现 | 风险 | 当前控制 |
|---|---|---|
| `eve.intervention.simulation.SofaBeamAdapter`（Point/Line） | 被训练 env 使用；若只改 profile 标签会"假迁移" | `require_legacy_point_line_backend()` fail-fast |
| `VesselSafetyV2` 作为 scene 默认 | 历史 runner 依赖 monkey patch 才是 V4 | 新入口显式 `safety_cls=VesselSafetyV4` |
| `apply_tip("B")` | 运行时替换 `resolve_devices`，配置不可见 | 新入口使用静态 variant；旧 runner 保留 |
| `launch_rl_train.sh` 默认旧 profile | 误启动旧物理训练 | 默认 exit 9；需两个显式 env |
| `repositories/stEVE_training/.../DualDeviceNav_train.py` | 主动脉历史基线，非脑血管研究 | `train.sh` 标注历史状态 |

## 5. 清理规则执行情况

| 类型 | 本轮处理 |
|---|---|
| 当前正式使用 | 保留并修复（scene/adapter/safety/controllers） |
| 多个活动实现重复 | 未合并，登记边界与相似度 |
| 历史实验源码快照 | 原位置只读保留（`code_snapshot/`、`asrun_*/`） |
| 历史失败实验产物 | 原位置只读保留（`runs/**`） |
| 废弃运行入口 | 标明仅限历史复现（`launch_rl_train.sh`、`train.sh`） |
| 已确认无引用的普通调试代码 | 未删除；候选见下 |
| Python 缓存等可再生成文件 | `.gitignore` 已排除；未在版本库内 |
| 依赖关系不明确 | 保留并标 `STATIC_SCANNED` / `UNKNOWN` |

### 可清理但本轮不清理的候选（无回归保护前不动）

- `diagnostics/brain_first_bifurcation_navigation/candidate_env/debug_capsule_bound.py`
  （调试脚本，未见于活动入口）
- 根目录多个一次性 `verify_*.py` / `probe_*.py` / `check_target_radius.py`
  （历史探针，可能被文档引用）
- `diagnostics/brain_first_bifurcation_navigation/candidate_env/scene_v32_ref.py`
  （历史参考，仍被 as-run 解释需要）

这些文件删除不会改善活动链正确性，且缺少完整引用证据，按纪律保留。

## 6. 唯一主线

见 `ACTIVE_SOURCE_REGISTRY.json`。摘要：

| 职责 | 唯一推荐实现 |
|---|---|
| 研究物理后端 | `candidate_env/sofabeamadapter_v33.py` |
| 器械/物理配置 | `config/device_profile.json` + `eve_bench/device_profile.py` |
| 研究配置解析 | `candidate_env/research_config.py` |
| 研究入口 | `candidate_env/research_entry.py` |
| 路径加载（研究） | `candidate_env/reference_path.py` |
| 路径加载（训练） | `eve_bench/pathfinder.py` |
| 尖端观测 | `candidate_env/instrument_kinematics.py`（研究）/ `TrackingOnly`（训练，未统一） |
| 安全认证 | `candidate_env/vessel_safety_v4.py` |
| 分支评价 | `dual_device_bifurcation_mechanism_v3/controllers/branch_state_v3.py` |
| 基础控制器 | `multi_path_long_range_validation_v1/controller_mp.py`（+`branch_entry.py`） |
| 科研恢复层 | `tal_controller_v32.py`（as-run）/ `tal_controller_v33.py`（候选） |
| 训练入口 | `MechanicalThrombectomy_train.py`（状态：LEGACY_NOT_MIGRATED） |
