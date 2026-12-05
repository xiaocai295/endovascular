# 依赖与调用链地图

## 1. 研究物理链（唯一推荐）

```text
research_entry.py
├─ research_config.resolve_research_config()
│  ├─ eve_bench.device_profile.validate_pairing(device_profile, physics_profile, variant)
│  │  ├─ config/device_profile.json
│  │  │  ├─ profiles.simplified_research_v1 (+ variants.wire_tip_b_v1)
│  │  │  ├─ collision_profiles.candidate_sphere_line   (0.02 / 0.5 mm)
│  │  │  └─ physics_profiles.simplified_sphere_line_v1 (dt 0.003, LCP 3000, friction 0.1)
│  │  └─ _ALLOWED_CONTACT_DISTANCE 配对校验 + 球包络连续性校验
│  └─ 输出 resolved config（physics/safety/action/devices/source hashes/config_hash）
└─ build_research_scene(cfg, seed)                     [本轮不执行]
   └─ scene.build_scene(... device_variant, safety_cls)
      ├─ eve_bench.brain_assets.scene_paths(verify=True)
      │  └─ data/brain/asset_manifest.json → cerebral_collision.obj (181848 faces)
      ├─ eve.intervention.vesseltree.FromMesh
      ├─ VesselSafetyV4(mesh, tol=0.02, step=0.04)
      │  └─ VesselSafetyV3 → VesselSafetyV2（球 + 连续梁 + 不可判定 fail-safe）
      ├─ SofaBeamAdapter v3.3(lmd_contact=0.02, lmd_alarm=0.5, lcp...)
      └─ sim.reset(seed) → _prime_mapping_and_initial_check()
```

## 2. 长程导航历史链（branch_131/75/137）

```text
runner_mp.py
├─ sys.path: long_range_dual_nav_v3, candidate_env, endovascular
├─ import scene as _scene
├─ import controller_v4.LongRangeController, LRConfig
├─ import controller_mp.MPController
├─ import branch_entry.{EntryLimits, JunctionEntryMonitor, build_junction_geoms}
├─ import reference_path.{BranchSet, PathTracker, Polyline, ...}
├─ import vessel_safety_v4.VesselSafetyV4
├─ MONKEY PATCH 1: _scene.VesselSafetyV2 = VesselSafetyV4
├─ MONKEY PATCH 2: apply_tip("B") 替换 _scene.resolve_devices
└─ MPNav.__init__
   ├─ load_task() / load_reference()（SHA256、单位、起终点、长度校验）
   ├─ build_scene(...) → sim
   ├─ BranchSet / build_junction_geoms / JunctionEntryMonitor
   ├─ MPController(...) 或 LongRangeController(...)（--no-entry-guard）
   └─ 运行：sim.step(action, DURATION=1/7.5) → safety_trace → _record → _arrival_ok
```

`runner_v5.py` 是 `runner_mp.py` 的同源前身（行相似度 0.716），差异主要在
任务入口是否通用化；两者都保留 monkey patch，仅用于历史复现。

## 3. 控制器继承图

```text
LongRangeController (long_range_dual_nav_v3/controller_v4.py)
├─ MPController (multi_path_long_range_validation_v1/controller_mp.py)
│  └─ PracticalController (practical_long_range_navigation_v1/controller_practical.py)
│     └─ V3Controller (practical_long_range_navigation_v3/controller_v3.py)
│        ├─ TALControllerV3   (tal_controller_v3.py)
│        ├─ TALControllerV31  (tal_controller_v31.py)
│        ├─ TALControllerV32  (tal_controller_v32.py)
│        └─ TALControllerV33  (tal_controller_v33.py)
└─ （runner_mp --no-entry-guard 直接使用）
```

- `TALControllerV33` 直接继承 `V3Controller`，但代码是 v3.2 的 95.2% 副本，
  不是继承 v3.2。两者暂不合并（会改变历史动作序列）。
- `TALControllerV32/33.__init__` 通过 `jx={"J2":{"names":(),"plan":"off"}}`
  关闭历史 J2 恢复；`j2={}` 现在也会被显式合并（本轮修复死参数）。

## 4. 分支评价链

```text
branch_state_v3.JunctionStateEvaluatorV3.evaluate(tip, s_w, safety_ok, u_tip)
├─ 观测有效性（tip/s_w/safety/几何缺失/非有限）→ OBSERVATION_INVALID
├─ 邻域（|s_w - arc| > neigh_mm）→ OUTSIDE_LOCAL_REGION
├─ 投影 target/competitors → d, depth, R, q, adv_abs, adv_norm
├─ 安全失败 → OBSERVATION_INVALID（不是"已退出"）
└─ 六状态决策（TARGET/COMPETITOR/JUNCTION_UNKNOWN/...）
```

```text
branch_entry.JunctionEntryMonitor.update()
├─ BranchGeom.project（连续中心线线段投影）
├─ 走廊 + depth ≥ enter_depth
└─ 连续 enter_steps 帧 → entered_target / entered_competitor
```

## 5. 训练链

```text
launch_rl_train.sh  [默认拒绝；历史复现需 EVE_ALLOW_LEGACY_TRAINING=1]
└─ MechanicalThrombectomy_train.py
   ├─ BenchEnv(util/env.py)
   │  ├─ observation = PathTrackingObs / +LastAction ...
   │  ├─ reward = PathProgress / PathDeviation / BlockedPushPenalty / ...
   │  ├─ terminal = TargetReached
   │  └─ truncation = Combination([MaxSteps, SimError])
   ├─ MechanicalThrombectomy(cerebrovascular.py)
   │  ├─ validate_pairing() + require_legacy_point_line_backend()  [本轮新增守卫]
   │  ├─ eve.intervention.simulation.SofaBeamAdapter（上游 Point/Line）
   │  ├─ TrackingOnly（共享 DOF 折线 + 累计空间长度估尖端）
   │  └─ ReferencePathSet / ReferencePathFinder（manifest v2）
   ├─ intervention.make_mp() → SimulationMP
   │  └─ worker 超时/崩溃 → simulation_error=True + 属性置 None
   └─ SacAgent(Single)
      ├─ env.step → 若 SimulationInvalidError：保留有效前缀、中止 episode
      ├─ Episode.add_transition → to_replay（terminals 用于 SAC bootstrap）
      └─ ReplayBuffer.push
```

## 6. 活动 vs 历史判定

| 判定 | 文件示例 | 依据 |
|---|---|---|
| 文件存在且被直接 import | `controller_v4.py`、`branch_entry.py` | `runner_mp.py` 导入 |
| 运行时动态加载 | `Sofa`/`SofaRuntime`（importlib） | `sofabeamadapter_v33._reset_impl` |
| 仅历史复现 | `runner_v5.py`、`asrun_*`、`code_snapshot` | 无活动 import；仅文档引用 |
| 实际参与当前物理运行 | `candidate_env/*`、`controller_mp.py` | runner_mp 执行链 |
| 配置文件被解析 | `config/device_profile.json` | `device_profile.py` |
