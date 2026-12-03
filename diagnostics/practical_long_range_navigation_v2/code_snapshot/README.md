# 代码版本对照

- `controller_v2_asrun.py` / `runner_v2_asrun.py`：**A/B/C 三条 run 实际加载**的版本
  （J2 相位搜索、协同回撤、受阻检测；`corridor_tol_mm` 固定为 0，
  `release` 只检查目标支深度）。
- `controller_v2_fixed.py` / `runner_v2_fixed.py`：D/E/F 实际加载的版本（当前工作文件），
  相对 as-run 的两处修正：
  1. `corridor_tol_mm`（默认 0，E/F 用 0.25）+ `_inside_ok`：进入判据允许名义半径容差，
     但要求安全层同时通过；且 `enter` 与 `trial_eval` 使用同一口径。
  2. `_sib_depth_ok`：`release` 退出必须**所有**支口深度 < 0.55（含竞争支），
     修复 A/C 暴露的“竞争支场景回撤空操作”。
- 两版均未修改任何已跟踪文件（`git_diff_tracked.patch` 为空）。
