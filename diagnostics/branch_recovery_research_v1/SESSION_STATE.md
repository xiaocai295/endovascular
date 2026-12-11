# 研究会话状态（供断点续接，2026-12-10 17:10）

## 运行状态（2026-12-11 12:05：全部结束）

两轮共 10 个真实物理实验全部结束，当前无 SOFA runner、无 watchdog、无采样进程。

| 轮次 | 实验 | 结果 |
|---|---|---|
| 1 | 4×M1 + 4×M2（b116/b22 A/B） | M1 0/4 重进入；M2 1/4（b116_B，record 307） |
| 2 | m2flip_b116_B_s208 | FAIL `m2_search_exhausted:J2`，无恢复/重进入；证明 M2 成功方向敏感 |
| 2 | m3_b22_B_s280 | 两个支撑位置执行，`resume=372`，但无重进入；最终 82.723 |

关键结论：M2 的 b116_B 成功是单例且依赖起始滚转方向；M3 只恢复推进、
不解决口部重进入；M1 仍是安全基线。完整结果见 `REPORT.md` §0、§4、§7、§8。

- 步时约 43–46 s；每进程 1 线程、RSS≈0.63–0.66 GB；峰值并发 8，系统 128 核 /
  1 TB，负载约 8.6，未触及其他用户资源。
- 预计接管：b116 约 19:45–20:00；b22 约 20:40–20:55；实验段 80 步约 1.0–1.1 h。

## 关键决策/修复

1. 研究版为 `UnifiedController` 子类，不修改冻结 v9；见 `METHODS.md`。
2. 离线 16/16 测试通过：`tests/test_research_offline.py`。
3. **接管缺陷（已修）**：B 状态接管时 `s_w` 已越过分岔弧长，原逻辑会跳过
   被捕获分岔去 prep 下一个分岔。现在 `_handover_engage_competitor()` 在
   接管时若监测器为 `entered_competitor` 且竞争支深度≥0.50，显式启动同一
   `_j2` 状态机（phase=hold）。离线验证 b116→J2、b22→J3 均正确。
4. 第一批 8 个运行因该缺陷在 17:05 停止并归档到
   `results/_aborted_prefix_v1/`；未删除，作为失败证据保留。
5. M2 `_after_release` 在 trial>0 且目标深度≤0.25 时直接从 M2 候选开始，
   不先执行固定符号滚转。

## 下一步

1. 每个运行结束后运行：
   `python tools/analyze_local.py --run-dir results/<tag>`
2. 对每个状态运行：
   `python tools/compare_modes.py --label <case> --m1 results/m1_<case> --m2 results/m2_<case> --out results/compare_<case>.json`
3. 检查 `research_prefix_mismatch.json` 是否存在；存在则该运行无效。
4. 若 M1 已能重进入目标支且持续推进，按“成熟方法优先”停止增加复杂度，
   不再启动 M3；若 M1/M2 均失败，记录失败证据与剩余阻塞。
5. 局部机制有效后，才考虑 b49 J1 / b131 J3 局部实验与 b137/b75 回归；
   预算不足时如实标注未运行。
6. 汇总 `REPORT.md`、资源报告、原始动作/安全记录索引；不自动推送 GitHub。

## 复现命令

见 `EXPERIMENTS.md` §3；前缀构建：
`python tools/make_prefix.py --run-dir <archive> --steps N --out prefixes/<name>.json`
