# branch_selection_feedback_v1

分岔首次选支与双器械运动反馈实验（SOFA 仿真，冻结父类 C1）。

## 结构

- `protocol.md`：冻结协议（阈值、窗口、动作上限、成功判定、任务清单、预算）。
- `controller/bsf_controller.py`：`BSFController(V5Controller)`，G/F 模块
  独立开关注入，开关关闭时与 C1 逐位一致。
- `controller/bsf_signals.py`：G/F 信号纯函数（控制器与离线回放共用）。
- `controller/bsf_policy_hash.py` + `runner_bsf.py`：独立策略指纹与运行入口
  （parent 信息、绝对路径、源码哈希、开关、首次触发步全部归档）。
- `evaluator/first_entry_eval.py`：独立评价器（逐分岔首次事件表 + 归档交叉核对）。
- `replay/offline_signal_replay.py`：离线信号回放（只读，不产生动作）。
- `tests/test_bsf_offline.py`：44 条离线测试（不变性/退化/缺测/窗口/权限/
  记账/回归/评测解耦）。父类 C1 66 条回归保持 66/66。
- `launch/start_run_bsf.sh`、`tools/watch_bsf.py`、`tools/sched_bsf.py`：
  启动、守护与调度（只管理能核验归属的本轮任务）。

## 运行

```bash
cd /data1/wangtao/lerobot_training/endovascular
source activate.sh
# 离线测试
python diagnostics/branch_selection_feedback_v1/tests/test_bsf_offline.py
# 独立评价（归档）
python diagnostics/branch_selection_feedback_v1/evaluator/first_entry_eval.py \
  --run-dir <run_dir> --task <task.json> --out <out.json>
# 物理实验（groups: none/G/F/GF/E；PREFIX 为空=无前缀整程）
bash diagnostics/branch_selection_feedback_v1/launch/start_run_bsf.sh \
  <task.json> <outdir> 540 660 <tag> G [<prefix.json>]
# 调度（队列 diagnostics/branch_selection_feedback_v1/ledger/queue.json）
python diagnostics/branch_selection_feedback_v1/tools/sched_bsf.py --max-parallel 3
```

环境变量：`RESEARCH_V5_INTERVENTION=C1`（父类字面标识，冻结）、
`BSF_MODULES ∈ {NONE,G,F,GF,E}`、`RESEARCH_PREFIX`（可选局部前缀）。

## 状态查询

- 运行中：`ledger/queue.json`（每 60 s 更新）、`logs/<tag>.log`、
  `<outdir>/heartbeat.jsonl`、`<outdir>/progress.json`。
- 结论归档：`<outdir>/bsf_versions.json`（策略指纹）、`<outdir>/v4_events.jsonl`
  （G/F 触发与干预证据）、`evaluator/archive_evals/*.json`（首次事件表）。
