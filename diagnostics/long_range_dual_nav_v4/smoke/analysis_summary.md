# 运行数值摘要（smoke）

- 数据来源: run_nav
- 到达: False  停止原因: max_nav_steps
- 最大安全进度（全程安全的环境步）: 1.4245446226390555 mm
- 含失败子步的最大进度: 1.4245446226390555 mm / 99.7042 mm
- 最终弧长: 1.4245446226390555 mm, 最终目标距离: 62.56108234799142 mm, 剩余路径: 98.280 mm
- 最终象限: {'distances_mm': {'b1': 0.6893, 'b155': 42.5345, 'b156': 42.2631, 'b154': 43.1134, 'b96': 40.9771, 'b131': 48.7375, 'b141': 48.6672, 'b126': 62.5611, 'b132': 61.2287}, 'nearest': 'b1', 'margin_mm': 40.2878}
- 全子步: n=132, min_gap=1.4356709935777827 mm, 负间隙子步=0, 低于 -0.02 的子步=0, 连续界检查 0 子步，触发精化 0 次（通过 0，失败 0）
- 符号修复审计: 调用 264 次 / 点 2220，面 2057 棱 163 顶点 0 退化 0；射线复核 0 次（内 0 / 外 0 / 不可判 0）；相对面法向翻转 0 次；歧义 0；耗时 0.21299433708190918 s
- 非安全环境步: [{'step': 0, 'arc_mm': 0.0014772498927324098, 'reason': None, 'min_gap_mm': None}]
- 动作累计: 导丝前推 2.77 mm / 回撤 0.00 mm；导管前推 0.00 mm / 回撤 0.00 mm；滚转 0.00 rad
- J1: 首次投影跨越=None；持续进入=None
- J2: 首次投影跨越=None；持续进入=None
- J3: 首次投影跨越=None；持续进入=None
- GOAL: 首次投影跨越=None；持续进入=None
- 拓扑最近分支序列: [('b1', 0, 3, 1.42)]
- LCP: {'iterations_available': False, 'residual_available': False, 'config': {'tolerance': 0.0001, 'maxIt': 3000, 'mu': 0.1, 'build_lcp': 0}, 'note': 'SOFA v23.06 的 LCPConstraintSolver Python 绑定只暴露配置字段（tolerance/maxIt/mu/build_lcp），不提供逐次求解的迭代数与残差；故逐子步 iter/residual 记为 null（不可取得 ≠ 0）。', 'evidence': 'diagnostics/long_range_dual_nav_v3/probe_repro.json'}
- 末段协议: cycles=0, cath_hold=0, cath_follow=0