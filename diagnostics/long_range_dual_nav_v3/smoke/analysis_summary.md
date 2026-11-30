# 运行数值摘要（smoke）

- 数据来源: run_nav
- 到达: False  停止原因: None
- 最大弧长: 0.7283355645104773 mm / 99.7042 mm
- 最终弧长: 0.7283355645104773 mm, 最终目标距离: 62.91817782081158 mm, 剩余路径: 98.976 mm
- 最终象限: {'distances_mm': {'b1': 0.4235, 'b155': 42.9038, 'b156': 42.6342, 'b154': 43.5299, 'b96': 41.4671, 'b131': 49.1479, 'b141': 49.0777, 'b126': 62.9181, 'b132': 61.5529}, 'nearest': 'b1', 'margin_mm': 41.0436}
- 全子步: n=88, min_gap=1.5937241111993963 mm, 负间隙子步=0, 低于 -0.02 的子步=0, 连续界精化 0/0
- 动作累计: 导丝前推 1.85 mm / 回撤 0.00 mm；导管前推 0.00 mm / 回撤 0.00 mm；滚转 0.00 rad
- J1: 首次投影跨越=None；持续进入=None
- J2: 首次投影跨越=None；持续进入=None
- J3: 首次投影跨越=None；持续进入=None
- 拓扑最近分支序列: [('b1', 0, 2, 0.73)]
- LCP: {'iterations_available': False, 'residual_available': False, 'config': {'tolerance': 0.0001, 'maxIt': 3000, 'mu': 0.1, 'build_lcp': 0}, 'note': 'SOFA v23.06 的 LCPConstraintSolver Python 绑定只暴露配置字段（tolerance/maxIt/mu/build_lcp），不提供逐次求解的迭代数与残差；故逐子步 iter/residual 记为 null（不可取得 ≠ 0）。', 'evidence': 'diagnostics/long_range_dual_nav_v3/probe_repro.json'}
- 末段协议: cycles=0, cath_hold=0, cath_follow=0