# J2 试验级证据（只读自各 run 的 j2_events.jsonl）

## A_phase
- 接管：reason=prep_end s_w=78.62 depth=0.00 d_target=1.60 d_sib=0.53 expo=3.42 g=0.150 eff=True plan=phase

| trial | probe | roll_cmd | s_w | depth | Δdepth | d_target | d_sib | Δd_target | Δd_sib | feed | tip_adv | align° | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 0.00 | 78.71 | 0.00 | 0.00 | 2.49 | 0.39 | 0.78 | -0.05 | 0.40 | 0.48 | 110.8 | reject |
| 1 | 0 | 1.32 | 78.62 | 0.00 | 0.00 | 4.44 | 0.89 | 0.52 | -0.00 | 0.40 | 0.13 | 129.0 | reject |

其他事件：
- competitor_drift: junction=J2 s_w=78.62 depth=0.00 d_target=1.60 d_sib=0.53
- release_done: junction=J2 trial=1.00 s_w=78.71 depth=0.00 moved_mm=0.00 expo=2.92

## B_long
- 接管：reason=pre s_w=77.48 depth=0.22 d_target=1.42 d_sib=1.43 expo=3.48 g=0.150 eff=True plan=long

| trial | probe | roll_cmd | s_w | depth | Δdepth | d_target | d_sib | Δd_target | Δd_sib | feed | tip_adv | align° | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 0.00 | 80.02 | 1.77 | 0.40 | 0.83 | 1.88 | -0.01 | 0.19 | 0.40 | 0.19 | 50.1 | push_more |
| 0 | 0 | 0.00 | 80.53 | 2.19 | 0.43 | 0.79 | 2.31 | -0.04 | 0.42 | 0.26 | 0.33 | 21.5 | push_more |
| 1 | 0 | 1.32 | 81.06 | 2.80 | 0.34 | 0.76 | 2.70 | 0.01 | 0.24 | 0.66 | 0.01 | 66.4 | enter |
| 2 | 0 | 2.64 | 83.70 | 5.43 | 1.28 | 0.78 | 5.04 | 0.14 | 1.15 | 0.66 | 0.32 | 2.0 | reject |
| 3 | 0 | 3.96 | 85.08 | 6.80 | 0.37 | 0.72 | 6.41 | 0.02 | 0.35 | 0.66 | 0.16 | 5.7 | enter |

其他事件：
- cath_retracted: junction=J2 expo=5.86 s_w=79.52
- jam_detected: junction=J2 s_w=79.83 depth=1.36 d_target=0.81 d_sib=1.66 expo=6.23
- release_done: junction=J2 trial=1.00 s_w=80.74 depth=2.46 moved_mm=-0.21 expo=5.33
- enter_timeout: junction=J2 s_w=82.00 depth=3.70 best_depth=3.70
- release_done: junction=J2 trial=2.00 s_w=82.52 depth=4.15 moved_mm=-0.52 expo=5.35
- release_done: junction=J2 trial=3.00 s_w=84.70 depth=6.43 moved_mm=-1.00 expo=5.35
- j2_exhausted: junction=J2 s_w=86.26 steps=121.00 max_depth=7.88 jam_depth=0.22

## C_ratchet
- 接管：reason=prep_end s_w=78.62 depth=0.00 d_target=1.60 d_sib=0.53 expo=3.42 g=0.150 eff=True plan=phase

| trial | probe | roll_cmd | s_w | depth | Δdepth | d_target | d_sib | Δd_target | Δd_sib | feed | tip_adv | align° | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 0.00 | 78.71 | 0.00 | 0.00 | 2.71 | 0.48 | 1.00 | 0.04 | 0.24 | 0.41 | 99.1 | reject |

其他事件：
- competitor_drift: junction=J2 s_w=78.62 depth=0.00 d_target=1.60 d_sib=0.53
- release_done: junction=J2 trial=1.00 s_w=78.71 depth=0.00 moved_mm=0.00 expo=3.09

## D_p2exact
- 接管：reason=takeover s_w=79.38 depth=0.99 d_target=0.91 d_sib=1.44 expo=3.32 g=-0.607 eff=True plan=phase

| trial | probe | roll_cmd | s_w | depth | Δdepth | d_target | d_sib | Δd_target | Δd_sib | feed | tip_adv | align° | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 0.00 | 79.29 | 0.85 | -0.15 | 0.93 | 1.35 | 0.03 | -0.09 | 0.40 | 0.11 | 149.7 | competitor |
| 1 | 0 | 1.32 | 81.94 | 3.65 | 2.48 | 0.76 | 3.66 | -0.13 | 2.09 | 0.66 | 0.38 | 11.3 | enter |
| 2 | 0 | 2.64 | 84.48 | 6.16 | -0.54 | 0.55 | 6.07 | -0.01 | -0.51 | 0.40 | 0.15 | 101.4 | enter |

其他事件：
- release_done: junction=J2 trial=1.00 s_w=79.50 depth=1.16 moved_mm=-0.21 expo=3.06
- enter_timeout: junction=J2 s_w=85.22 depth=6.91 best_depth=6.91
- release_done: junction=J2 trial=2.00 s_w=85.03 depth=6.70 moved_mm=0.19 expo=3.08
- j2_success: junction=J2 s_w=84.60 depth=6.28 d_target=0.55 d_sib=6.18 trials=2.00 roll_cmd=2.64 jam_depth=0.99 max_depth=7.35 expo=3.62

## E_tol
- 接管：reason=pre s_w=77.48 depth=0.22 d_target=1.42 d_sib=1.43 expo=3.48 g=0.150 eff=True plan=long

| trial | probe | roll_cmd | s_w | depth | Δdepth | d_target | d_sib | Δd_target | Δd_sib | feed | tip_adv | align° | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 0.00 | 80.02 | 1.77 | 0.40 | 0.83 | 1.88 | -0.01 | 0.19 | 0.40 | 0.19 | 50.1 | push_more |
| 0 | 0 | 0.00 | 80.53 | 2.19 | 0.43 | 0.79 | 2.31 | -0.04 | 0.42 | 0.26 | 0.33 | 21.5 | enter |

其他事件：
- cath_retracted: junction=J2 expo=5.86 s_w=79.52
- jam_detected: junction=J2 s_w=79.83 depth=1.36 d_target=0.81 d_sib=1.66 expo=6.23
- j2_success: junction=J2 s_w=80.68 depth=2.34 d_target=0.77 d_sib=2.44 trials=0.00 roll_cmd=0.00 jam_depth=0.22 max_depth=2.37 expo=7.13

## F_goal
- 接管：reason=pre s_w=77.48 depth=0.22 d_target=1.42 d_sib=1.43 expo=3.48 g=0.150 eff=True plan=long

| trial | probe | roll_cmd | s_w | depth | Δdepth | d_target | d_sib | Δd_target | Δd_sib | feed | tip_adv | align° | verdict |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 1 | 0.00 | 80.02 | 1.77 | 0.40 | 0.83 | 1.88 | -0.01 | 0.19 | 0.40 | 0.19 | 50.1 | push_more |
| 0 | 0 | 0.00 | 80.53 | 2.19 | 0.43 | 0.79 | 2.31 | -0.04 | 0.42 | 0.26 | 0.33 | 21.5 | enter |

其他事件：
- cath_retracted: junction=J2 expo=5.86 s_w=79.52
- jam_detected: junction=J2 s_w=79.83 depth=1.36 d_target=0.81 d_sib=1.66 expo=6.23
- j2_success: junction=J2 s_w=80.68 depth=2.34 d_target=0.77 d_sib=2.44 trials=0.00 roll_cmd=0.00 jam_depth=0.22 max_depth=2.37 expo=7.13

