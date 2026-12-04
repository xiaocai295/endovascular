# 修正后的机制实验汇总（v2 重算，原始产物未覆盖）

## 支撑阶梯（横坐标=推进段起点露出量）

| run | 段 | 起点 l_e (mm) | 步 | Δs_w | Δl_T | Δx_w | η_s | η_T_push | 段末 d_T | 自由段转角 | 最低间隙 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| R1_support_ladder | 1 | 3.443 | 6 | -0.093 | -0.141 | 0.594 | -0.157 | -0.237 | 0.947 | 107 | 0.0023 |
| R1_support_ladder | 6 | 4.684 | 6 | -0.1878 | -0.3442 | 0.594 | -0.316 | -0.58 | 1.555 | 136 | 0.00647 |
| R1_support_ladder | 11 | 5.925 | 6 | -0.0939 | -0.2685 | 0.594 | -0.158 | -0.452 | 2.526 | 144 | 0.00604 |
| R1_support_ladder | 15 | 6.638 | 6 | -0.0287 | 0.0 | 0.594 | -0.048 | 0.0 | 3.324 | 147 | 0.00516 |
| R1_support_ladder | 20 | 8.406 | 6 | -0.0929 | 0.0 | 0.594 | -0.156 | 0.0 | 4.268 | 160 | 0.0126 |
| R1_support_ladder | 25 | 10.175 | 6 | -0.0929 | 0.0 | 0.594 | -0.156 | 0.0 | 5.432 | 178 | 0.01067 |

## 消融窗口（含零动作步的完整分解）

| run | 组（实际动作序列） | 步 | Δl_T | roll | push | zero | retract | 残差 | η_T(整窗) | η_T_push | 最低间隙 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| R2_ablation | jam_baseline->push->seg1_end->A_repush_only | 9 | -0.1846 | 0.0 | -0.1846 | 0.0 | 0.0 | 8e-06 | -0.259 | -0.237 | 0.0023 |
| R2_ablation | A_repush_only->retract_joint->seg3_end->push->seg4_end->B_retract_only | 64 | -0.5918 | 0.0 | -0.1345 | -0.0916 | -0.3657 | 4e-06 | - | -0.114 | 0.00495 |
| R2_ablation | B_retract_only->retract_joint->seg6_end->roll->seg7_end->push->seg8_end->D_retract_roll | 26 | -0.2054 | 0.0 | 0.0 | 0.0 | -0.2054 | -4.5e-05 | - | 0.0 | 0.00887 |
| R2_ablation | D_retract_roll->cath_retract->seg10_end->roll->seg11_end->push->seg12_end->E_cathretract_roll | 17 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.01183 |
| R3_ablation2 | jam_baseline->roll->seg1_end->push->seg2_end->C_roll_only | 14 | 3.1425 | 0.3107 | 2.3352 | 0.4966 | 0.0 | -1.7e-05 | 4.409 | 3.262 | 0.0004 |
| R3_ablation2 | C_roll_only->retract_joint->seg4_end->push->seg5_end->A2_repush_after_roll | 57 | -2.6648 | 0.0 | -0.3829 | -0.7771 | -1.5048 | -4.8e-05 | - | -0.385 | 0.00248 |
| R3_ablation2 | A2_repush_after_roll->retract_joint->seg7_end->push->seg8_end->A3_repush_repeat | 19 | -0.1658 | 0.0 | 0.1985 | 0.0587 | -0.423 | 1.3e-05 | - | 0.269 | 0.00983 |
| R3_ablation2 | A3_repush_repeat->retract_joint->seg10_end->roll->seg11_end->push->seg12_end->D2_retract_roll_repeat | 26 | -1.2937 | 0.0 | 0.0 | 0.0 | -1.2937 | 1.9e-05 | - | 0.0 | 0.01076 |