# branch_recovery_research_v3

SOFA 双器械分岔恢复 V3：状态机缺陷收口与持续推进机制验证。

- 冻结物理/导航：`../unified_long_range_navigation_v1`（基线 `926936d4`）；
- 继承链：`V3Controller → UnifiedController → ResearchController → M2RController`；
- 仅下发基端四维动作 `[[v_w, w_w], [v_c, w_c]]`；不修改 DOF/尖端/物理；
- 不启动 SAC/PPO，不增加机械自由度，不按路径名设置专用参数。

## 目录

```
research_controller.py   研究版控制器（D31–D37、M2R、E0–E5 干预）
research_monitor.py      进入监测器（快速穿越、观测完整性）
entry_eval_research.py   离线认证（进入/退出/重进入/持续恢复分离）
runner_research.py       运行入口（真实旋转反馈注入、指纹归档）
tools/                   因果复算、候选统计、一致性、对比、指纹、守护
tests/                   24 项离线正负向测试
prefixes/                b22/b116 历史动作前缀与 376/383 状态前缀
launch/                  单进程启动、第一批 8 进程批次
results/                 真实运行原始记录
summary/                 小型可审查 JSON/CSV 与因果表
REPORT_V3.md             最终报告
REPORT_CAUSAL_V3.md      b22/b116 逐步因果报告
```

## 运行

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
cd diagnostics/branch_recovery_research_v3
python tests/test_research_v3_offline.py

# 单个真实实验（MODE= M2R, INTERVENTION=E0/E1/E2/E3/E4/E5）
bash launch/start_run.sh M2R E1 \
  /data1/.../unified_long_range_navigation_v1/tasks/task_branch_22.json \
  /data1/.../branch_recovery_research_v3/prefixes/b22_B_s280.json \
  /data1/.../results/v3_b22_E1 441 720 v3_b22_E1 M2R
```

## 干预定义（批次前固定）

| 干预 | 定义 |
|---|---|
| E0 | V2 兼容行为（旧门控/旧相位顺序），同源对照 |
| E1 | 只修 D34 确认计数 + D37 前向门控/所有权/拓扑，不改速度与导管 |
| E2 | E1 + 低速持续推进（0.7 mm/s，3 步/周期，24 步预算） |
| E3 | E2 + 推进期间固定导管轴向位置（v_c=0） |
| E4 | E2 + 导管先有限后置 2.0 mm，再低速推进 |
| E5 | E2 + 导管先有限前置 1.5 mm，再低速推进 |

E2–E5 只在 E1 失败时按必要性启用；不按路径名调整参数。

## 约束

- 原始 V1/V2 产物不覆盖；V3 重新评价写入独立文件；
- 安全锁存/非有限值/前缀不一致/资源超限/预算耗尽即停止对应运行；
- 不自动推送 GitHub。
