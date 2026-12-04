# 本轮 as-run 代码版本说明

- R1_support_ladder / R2_ablation / R3_ablation2 运行时加载的 mech_controller.py
  缺少段步数硬上限（done() 首行 left<=0）。归档版本已修复；差异仅此一行分支。
  影响见 FAILURE_ANALYSIS.md §2.1（R2 seg3 实跑 54 步 / 设计 6 步）。
- FSM_b137 / fsm_smoke 使用 fsm_controller.py（不含段执行器），与归档版本一致。
- controller_v3.py 等继承模块未修改（见 INHERITED_SHA256.txt）。
