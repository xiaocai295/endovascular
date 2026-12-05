import os
import logging
import argparse
import torch.multiprocessing as mp
import torch
from util.util import get_result_checkpoint_config_and_log_path
from util.env import BenchEnv
from util.agent import BenchAgentSynchron
from eve_rl import Runner
from eve_bench import MechanicalThrombectomy


RESULTS_FOLDER = os.getcwd() + "/results/mt_cerebral"

EVAL_SEEDS = "1,2,3,5,6,7,8,9,10,12,13,14,16,17,18,21,22,23,27,31,34,35,37,39,42,43,44,47,48,50,52,55,56,58,61,62,63,68,69,70,71,73,79,80,81,84,89,91,92,93,95,97,102,103,108,109,110,115,116,117,118,120,122,123,124,126,127,128,129,130,131,132,134,136,138,139,140,141,142,143,144,147,148,149,150,151,152,154,155,156,158,159,161,162,167,168,171,175"
EVAL_SEEDS = EVAL_SEEDS.split(",")
EVAL_SEEDS = [int(seed) for seed in EVAL_SEEDS]
HEATUP_STEPS = 5e5
TRAINING_STEPS = 2e7
CONSECUTIVE_EXPLORE_EPISODES = 100
EXPLORE_STEPS_BTW_EVAL = 2.5e5


GAMMA = 0.99
REWARD_SCALING = 1
REPLAY_BUFFER_SIZE = 5e4
CONSECUTIVE_ACTION_STEPS = 1
BATCH_SIZE = 32
UPDATE_PER_EXPLORE_STEP = 0.5


LR_END_FACTOR = 0.15
LR_LINEAR_END_STEPS = 15e6
EARLY_STOP_PATIENCE = 10

DEBUG_LEVEL = logging.DEBUG

# 论文（arXiv:2503.24140）：episode timeout 200 步（≈27s @ 7.5Hz）。
# 风险提示（本轮工程收口记录，不改变默认值）：脑血管长程成功轨迹实际需要
# 258–405 个环境步（branch_131 / branch_75 / branch_137 历史记录）。默认 200
# 会系统性截断长任务；训练步数预算必须由 --train-max-steps / --eval-max-steps
# 显式配置，正式训练步数不在本轮决定。
TRAIN_MAX_STEPS = 200
EVAL_MAX_STEPS = 200
BRAIN_LONG_RANGE_STEPS_OBSERVED = (258, 405)


if __name__ == "__main__":
    mp.set_start_method("spawn", force=True)

    parser = argparse.ArgumentParser(description="perform MT cerebral two-device training")
    parser.add_argument(
        "-nw", "--n_worker", type=int, default=4, help="Number of workers"
    )
    parser.add_argument(
        "-d",
        "--device",
        type=str,
        default="cpu",
        help="Device of trainer, where the NN update is performed. ",
        choices=[
            "cpu",
            "cuda",
            "cuda:0",
            "cuda:1",
            "cuda:2",
            "cuda:3",
            "cuda:4",
            "cuda:5",
            "cuda:6",
            "cuda:7",
        ],
    )
    parser.add_argument(
        "-se",
        "--stochastic_eval",
        action="store_true",
        help="Runs optuna run with stochastic eval function of SAC.",
    )
    parser.add_argument(
        "-n", "--name", type=str, default="test", help="Name of the training run"
    )

    parser.add_argument(
        "-lr",
        "--learning_rate",
        type=float,
        default=0.00021989352630306626,
        help="Learning Rate of Optimizers",
    )
    parser.add_argument(
        "--hidden",
        nargs="+",
        type=int,
        default=[900, 900, 900, 900],
        help="Hidden Layers",
    )
    parser.add_argument(
        "-en",
        "--embedder_nodes",
        type=int,
        default=500,
        help="Number of nodes per layer in embedder",
    )
    parser.add_argument(
        "-el",
        "--embedder_layers",
        type=int,
        default=1,
        help="Number of layers in embedder",
    )
    parser.add_argument(
        "-r",
        "--resume",
        type=str,
        default=None,
        help="Path to a .everl checkpoint to resume from (skips heatup).",
    )
    parser.add_argument(
        "-p",
        "--patience",
        type=int,
        default=EARLY_STOP_PATIENCE,
        help="Early stopping: stop after this many evaluations without a new "
        "best quality (0 disables early stopping).",
    )
    parser.add_argument(
        "--path-manifest",
        type=str,
        default="data/ica_paths/brain_stitched/manifest.json",
        help="Path to LTTO path manifest.json (entry-anchored paths). Train env "
        "uses split=train, eval env uses split=val (disjoint path sets).",
    )
    parser.add_argument(
        "--eval-path-manifest",
        type=str,
        default=None,
        help="Optional explicit eval manifest. When set, train and eval use "
        "split='all' on their respective manifests (for wire-only benchmarks "
        "with fixed disjoint train/val branch lists).",
    )
    parser.add_argument(
        "--path-file",
        type=str,
        default=None,
        help="Single fixed reference path (.npy, mm) for a controlled pilot. "
        "Overrides --path-manifest for both train and eval; insertion stays at "
        "the default ICA point.",
    )
    parser.add_argument(
        "--device-profile",
        type=str,
        default="mirage_marathon_v1",
        help="Device profile name in config/device_profile.json (single source of truth).",
    )
    parser.add_argument(
        "--physics-profile",
        type=str,
        default="production_point_line_v1",
        help="Physics profile name in config/device_profile.json. "
        "production_point_line_v1 = historical Point/Line 0.15 mm; "
        "candidate_sphere_line_v1 = real sphere radius + 0.02 mm (not in production).",
    )
    parser.add_argument(
        "--lookahead-mm",
        type=float,
        default=5.0,
        help="Path lookahead in mm; use 12.5 for the direction A/B treatment.",
    )
    parser.add_argument(
        "--reward-mode",
        type=str,
        default="path",
        choices=["path", "target_delta"],
        help="Dense reward: current path shaping or tip-to-target distance delta.",
    )
    parser.add_argument(
        "--future-tangent-alignment",
        action="store_true",
        help="Use min(current, future) tangent alignment in the existing "
        "alignment observation channels (observation size stays unchanged).",
    )
    parser.add_argument(
        "--direction-constraint",
        action="store_true",
        help="Zero positive translation when tangent alignment is below the "
        "configured threshold; rotation and retraction remain unchanged.",
    )
    parser.add_argument(
        "--direction-alignment-threshold",
        type=float,
        default=0.0,
        help="Alignment threshold used by --direction-constraint.",
    )
    parser.add_argument(
        "--heatup-steps",
        type=float,
        default=HEATUP_STEPS,
        help="Heatup (forward-biased exploration) steps before training starts.",
    )
    parser.add_argument(
        "--eval-every",
        type=float,
        default=EXPLORE_STEPS_BTW_EVAL,
        help="Explore steps between evaluations.",
    )
    parser.add_argument(
        "--explore-episodes",
        type=int,
        default=CONSECUTIVE_EXPLORE_EPISODES,
        help="Episodes per explore/update block; reduce for smoke or "
        "small-budget fine-tuning.",
    )
    parser.add_argument(
        "--train-steps",
        type=float,
        default=TRAINING_STEPS,
        help="Total exploration steps budget.",
    )
    parser.add_argument(
        "--batch-size",
        type=int,
        default=BATCH_SIZE,
        help="SAC batch size (VIST thesis used 256).",
    )
    parser.add_argument(
        "--buffer-size",
        type=float,
        default=REPLAY_BUFFER_SIZE,
        help="Replay buffer capacity (VIST thesis used 1e5).",
    )
    parser.add_argument(
        "--eval-seeds",
        type=int,
        default=len(EVAL_SEEDS),
        help="Use only the first N eval seeds (faster eval; final numbers "
        "should still be produced offline with the full seed set).",
    )
    parser.add_argument(
        "--train-max-steps",
        type=int,
        default=TRAIN_MAX_STEPS,
        help="Max steps per training episode (short pilots can use 100).",
    )
    parser.add_argument(
        "--eval-max-steps",
        type=int,
        default=EVAL_MAX_STEPS,
        help="Max steps per eval episode (short pilots can use 100).",
    )
    parser.add_argument(
        "--refill-steps",
        type=float,
        default=0.0,
        help="With --resume: after loading, run this many no-update "
        "forward-biased heatup steps to refill the replay buffer "
        "(checkpoint 不保存转移数据，buffer 为空，直接恢复训练会让 SAC "
        "在小 buffer 上更新已训练网络，损伤策略).",
    )
    parser.add_argument(
        "--worker-finish-timeout",
        type=float,
        default=180,
        help="Seconds to wait for pending workers after reaching a step or "
        "episode limit before restarting them.",
    )
    parser.add_argument(
        "--push-biased",
        action="store_true",
        help="Enable push-biased action layer: asymmetric action space "
        "(wire midpoint 15 mm/s forward, catheter 7.5 mm/s), rotation gated "
        "by deviation/curvature and rate-limited.",
    )
    parser.add_argument(
        "--push-catheter-v-max",
        type=float,
        default=25.0,
        help="Catheter forward speed upper bound in push-biased mode (mm/s).",
    )
    parser.add_argument(
        "--push-rotation-limit",
        type=float,
        default=1.57,
        help="Rotation limit in push-biased mode (rad/s).",
    )
    parser.add_argument(
        "--push-translation-rate-limit",
        type=float,
        default=10.0,
        help="Max translation change per step in push-biased mode (mm/s).",
    )
    parser.add_argument(
        "--push-rotation-rate-limit",
        type=float,
        default=0.5,
        help="Max rotation change per step in push-biased mode (rad/s).",
    )
    parser.add_argument(
        "--push-rotation-idle-scale",
        type=float,
        default=0.25,
        help="Fraction of rotation always allowed in push-biased mode "
        "(small correction authority when the gate is closed).",
    )
    parser.add_argument(
        "--push-deviation-margin",
        type=float,
        default=0.2,
        help="Allowed excess deviation (mm) beyond local path radius before "
        "rotation opens in push-biased mode.",
    )
    parser.add_argument(
        "--push-curvature-gate",
        type=float,
        default=0.6,
        help="Future path curvature (1/mm) above which rotation opens.",
    )
    parser.add_argument(
        "--no-push-action-penalty",
        action="store_true",
        help="Disable the small rotation/action-change penalty in push-biased mode.",
    )
    parser.add_argument(
        "--safe-heatup",
        action="store_true",
        help="Use a forward-only safe heatup range (wire 0-25, catheter 0-15 "
        "mm/s, rotation +/-0.3 rad/s). Random full-range heatup can drive SOFA "
        "into an LCP infinite loop on branch_1; this avoids retraction and "
        "high-speed catheter/rotation jams while still covering the pure-push "
        "baseline operating point.",
    )
    parser.add_argument(
        "--gentle-heatup",
        action="store_true",
        help="Use a small, bidirectional heatup range (wire -5..10 mm/s, "
        "catheter -3..5 mm/s, rotation +/-0.3/0.2 rad/s) with short episodes. "
        "Intended to avoid deep wall contact during refill while still "
        "covering retraction and small rotations.",
    )
    parser.add_argument(
        "--fixed-insertion",
        action="store_true",
        help="Keep the ICA insertion point fixed instead of sampling it along "
        "branch_1. Use this for controlled comparisons; random insertion is a "
        "separate generalization arm.",
    )
    parser.add_argument(
        "--wire-only",
        action="store_true",
        help="Simulate and control only the guidewire (2D action space). The "
        "microcatheter is removed from the learning problem; use this when "
        "instrument coordination is out of scope.",
    )
    parser.add_argument(
        "--wire-vmax",
        type=float,
        default=None,
        help="Guidewire translation limit in mm/s. None = use device profile (40). "
        "Use 15 for the cerebral speed-cap A/B.",
    )
    parser.add_argument(
        "--blocked-push-penalty",
        action="store_true",
        help="Penalize high forward translation with no reference-path arc "
        "progress (R_block=-0.01 when |v|>5 mm/s and d_arc<0.05 mm).",
    )
    parser.add_argument(
        "--explore-noise",
        type=float,
        default=0.25,
        help="Normalized SAC exploration noise. With a ±15 mm/s action space "
        "0.67 explores up to ~10 mm/s; raise it when the action space is capped.",
    )
    parser.add_argument(
        "--tip-radius",
        type=float,
        default=None,
        help="Optional J-tip radius override (mm). None = device profile. "
        "Only for controlled sensitivity runs.",
    )
    parser.add_argument(
        "--cath-tip-radius",
        type=float,
        default=None,
        help="Optional separate catheter tip radius; defaults to --tip-radius or profile.",
    )
    parser.add_argument(
        "--lcp-max-iterations",
        type=int,
        default=None,
        help="SOFA LCP iteration cap. None = physics profile (3000).",
    )
    parser.add_argument(
        "--dt-simulation",
        type=float,
        default=None,
        help="SOFA time step in seconds. None = physics profile (0.003).",
    )
    args = parser.parse_args()

    # 步数预算风险只提示、不改默认：长程脑血管任务需要 ≥258 步，
    # 正式训练值由调用者通过 CLI 显式决定。
    _lo = BRAIN_LONG_RANGE_STEPS_OBSERVED[0]
    if min(int(args.train_max_steps), int(args.eval_max_steps)) < _lo:
        print(
            f"!! 注意：train/eval max_steps={args.train_max_steps}/"
            f"{args.eval_max_steps} < 历史长程成功所需 {_lo}–"
            f"{BRAIN_LONG_RANGE_STEPS_OBSERVED[1]} 步；长任务会被提前截断。"
            " 本轮不修改默认值，请用 --train-max-steps/--eval-max-steps 显式配置。",
            flush=True,
        )

    trainer_device = torch.device(args.device)
    n_worker = args.n_worker
    trial_name = args.name
    stochastic_eval = args.stochastic_eval
    lr = args.learning_rate
    hidden_layers = args.hidden
    embedder_nodes = args.embedder_nodes
    embedder_layers = args.embedder_layers
    worker_device = torch.device("cpu")

    push_kwargs = {
        "push_biased": args.push_biased,
        "push_catheter_translation_high": args.push_catheter_v_max,
        "push_rotation_limit": args.push_rotation_limit,
        "push_translation_rate_limit": args.push_translation_rate_limit,
        "push_rotation_rate_limit": args.push_rotation_rate_limit,
        "push_rotation_idle_scale": args.push_rotation_idle_scale,
        "push_deviation_margin": args.push_deviation_margin,
        "push_curvature_gate": args.push_curvature_gate,
        "push_action_penalty": not args.no_push_action_penalty,
    }

    custom_parameters = {
        "lr": lr,
        "hidden_layers": hidden_layers,
        "embedder_nodes": embedder_nodes,
        "embedder_layers": embedder_layers,
        "HEATUP_STEPS": args.heatup_steps,
        "EXPLORE_STEPS_BTW_EVAL": args.eval_every,
        "CONSECUTIVE_EXPLORE_EPISODES": args.explore_episodes,
        "BATCH_SIZE": args.batch_size,
        "REPLAY_BUFFER_SIZE": args.buffer_size,
        "UPDATE_PER_EXPLORE_STEP": UPDATE_PER_EXPLORE_STEP,
        "path_lookahead_mm": args.lookahead_mm,
        "path_file": args.path_file,
        "path_manifest": args.path_manifest,
        "eval_path_manifest": args.eval_path_manifest,
        "train_max_steps": args.train_max_steps,
        "eval_max_steps": args.eval_max_steps,
        "reward_mode": args.reward_mode,
        "future_tangent_alignment": args.future_tangent_alignment,
        "direction_constraint": args.direction_constraint,
        "direction_alignment_threshold": args.direction_alignment_threshold,
        "worker_finish_timeout": args.worker_finish_timeout,
        "fixed_insertion": args.fixed_insertion,
        "wire_only": args.wire_only,
        "wire_vmax": args.wire_vmax,
        "blocked_push_penalty": args.blocked_push_penalty,
        "explore_noise": args.explore_noise,
        "safe_heatup": args.safe_heatup,
        "gentle_heatup": args.gentle_heatup,
        "randomize_insertion": not args.fixed_insertion,
        "device_profile": args.device_profile,
        "physics_profile": args.physics_profile,
        "tip_radius": args.tip_radius,
        "cath_tip_radius": (
            args.cath_tip_radius if args.cath_tip_radius is not None else args.tip_radius
        ),
        "lcp_max_iterations": args.lcp_max_iterations,
        "dt_simulation": args.dt_simulation,
        **push_kwargs,
    }

    (
        results_file,
        checkpoint_folder,
        config_folder,
        log_file,
    ) = get_result_checkpoint_config_and_log_path(
        all_results_folder=RESULTS_FOLDER, name=trial_name
    )
    logging.basicConfig(
        filename=log_file,
        level=DEBUG_LEVEL,
        format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
        force=True,
    )

    intervention = MechanicalThrombectomy(
        reference_path_manifest=(
            None if args.path_file else args.path_manifest
        ),
        reference_path_file=args.path_file,
        path_split=("all" if args.eval_path_manifest else "train"),
        path_lookahead_mm=args.lookahead_mm,
        randomize_insertion=not args.fixed_insertion,
        device_profile=args.device_profile,
        physics_profile=args.physics_profile,
        guidewire_tip_radius=args.tip_radius,
        catheter_tip_radius=(
            args.cath_tip_radius if args.cath_tip_radius is not None else args.tip_radius
        ),
        lcp_max_iterations=args.lcp_max_iterations,
        dt_simulation=args.dt_simulation,
        wire_only=args.wire_only,
        guidewire_velocity_limit=args.wire_vmax,
    )
    env_train = BenchEnv(
        intervention=intervention,
        mode="train",
        visualisation=False,
        n_max_steps=args.train_max_steps,
        direction_constraint=args.direction_constraint,
        direction_alignment_threshold=args.direction_alignment_threshold,
        future_tangent_alignment=args.future_tangent_alignment,
        reward_mode=args.reward_mode,
        wire_only=args.wire_only,
        blocked_push_penalty=args.blocked_push_penalty,
        **push_kwargs,
    )
    intervention_eval = MechanicalThrombectomy(
        reference_path_manifest=(
            None
            if args.path_file
            else (args.eval_path_manifest or args.path_manifest)
        ),
        reference_path_file=args.path_file,
        path_split=("all" if args.eval_path_manifest else "val"),
        path_lookahead_mm=args.lookahead_mm,
        randomize_insertion=not args.fixed_insertion,
        device_profile=args.device_profile,
        physics_profile=args.physics_profile,
        guidewire_tip_radius=args.tip_radius,
        catheter_tip_radius=(
            args.cath_tip_radius if args.cath_tip_radius is not None else args.tip_radius
        ),
        lcp_max_iterations=args.lcp_max_iterations,
        dt_simulation=args.dt_simulation,
        wire_only=args.wire_only,
        guidewire_velocity_limit=args.wire_vmax,
    )
    env_eval = BenchEnv(
        intervention=intervention_eval,
        mode="eval",
        visualisation=False,
        n_max_steps=args.eval_max_steps,
        direction_constraint=args.direction_constraint,
        direction_alignment_threshold=args.direction_alignment_threshold,
        future_tangent_alignment=args.future_tangent_alignment,
        reward_mode=args.reward_mode,
        wire_only=args.wire_only,
        blocked_push_penalty=args.blocked_push_penalty,
        **push_kwargs,
    )
    agent = BenchAgentSynchron(
        trainer_device,
        worker_device,
        lr,
        LR_END_FACTOR,
        LR_LINEAR_END_STEPS,
        hidden_layers,
        embedder_nodes,
        embedder_layers,
        GAMMA,
        args.batch_size,
        REWARD_SCALING,
        args.buffer_size,
        env_train,
        env_eval,
        CONSECUTIVE_ACTION_STEPS,
        n_worker,
        stochastic_eval,
        False,
        worker_finish_timeout=args.worker_finish_timeout,
        exploration_action_noise=args.explore_noise,
    )

    env_train_config = os.path.join(config_folder, "env_train.yml")
    env_train.save_config(env_train_config)
    env_eval_config = os.path.join(config_folder, "env_eval.yml")
    env_eval.save_config(env_eval_config)
    infos = list(env_eval.info.info.keys())
    if args.wire_only:
        # 2D 单器械动作空间：只保留导丝平移/旋转。
        if args.gentle_heatup:
            # 动作空间缩小到 ±15 后，归一化噪声覆盖的绝对速度也同比缩小；
            # heatup 必须覆盖完整的 0~15 mm/s，否则策略会被锁在 heatup 均值附近。
            heatup_vmax = min(15.0, args.wire_vmax)
            heatup_action_low = [[-5.0, -0.3]]
            heatup_action_high = [[heatup_vmax, 0.3]]
        elif args.safe_heatup:
            heatup_action_low = [[0.0, -0.3]]
            heatup_action_high = [[25.0, 0.3]]
        else:
            heatup_action_low = [[-10.0, -3.14]]
            heatup_action_high = [[40.0, 3.14]]
    elif args.gentle_heatup:
        # 小步、可回撤、低频旋转：避免 refill 一开始就把 2 mm tip 顶进壁面，
        # 同时保留反向/旋转动作，防止缓冲区全是前向深接触。
        heatup_action_low = [[-5.0, -0.3], [-3.0, -0.2]]
        heatup_action_high = [[10.0, 0.3], [5.0, 0.2]]
    elif args.safe_heatup:
        # 全域随机 heatup 在 branch_1 第 22 步实测触发 SOFA LCP 死循环（8h+ 100% CPU）。
        # 改为前向安全范围：只推/不拉、导管限速、旋转小幅；仍覆盖 0 速度与纯推工作点。
        heatup_action_low = [[0.0, -0.3], [0.0, -0.3]]
        heatup_action_high = [[25.0, 0.3], [15.0, 0.3]]
    elif args.push_biased:
        # heatup 直接覆盖非对称动作空间：策略归一化后天然是“前推为主”
        heatup_action_low = env_train.action_space.low.tolist()
        heatup_action_high = env_train.action_space.high.tolist()
    else:
        heatup_action_low = [[-10.0, -3.14], [-11.0, -3.14]]
        heatup_action_high = [[40, 3.14], [40, 3.14]]
    runner = Runner(
        agent=agent,
        heatup_action_low=heatup_action_low,
        heatup_action_high=heatup_action_high,
        agent_parameter_for_result_file=custom_parameters,
        checkpoint_folder=checkpoint_folder,
        results_file=results_file,
        info_results=infos,
        quality_info="success",
    )
    runner_config = os.path.join(config_folder, "runner.yml")
    runner.save_config(runner_config)

    if args.resume:
        agent.load_checkpoint(args.resume)
        print(
            f"Resumed from {args.resume}: "
            f"exploration={agent.step_counter.exploration}, "
            f"update={agent.step_counter.update}"
        )
        if args.refill_steps > 0:
            # checkpoint 不含 buffer 数据：先无更新 heatup 重填，再恢复训练
            runner.heatup(args.refill_steps)
        first_eval_step_limit = (
            agent.step_counter.exploration + args.eval_every
        )
    else:
        runner.heatup(args.heatup_steps)
        first_eval_step_limit = (
            agent.step_counter.exploration + args.eval_every
        )

    # Unified explore+eval loop with early stopping.
    # patience<=0 disables early stopping (runs until --train-steps).
    patience = args.patience
    next_eval_step_limit = first_eval_step_limit
    best_quality = -float("inf")
    no_improvement_evals = 0

    while agent.step_counter.exploration < args.train_steps:
        runner.explore_and_update(
            args.explore_episodes,
            UPDATE_PER_EXPLORE_STEP,
            explore_steps_limit=next_eval_step_limit,
        )
        quality, reward = runner.eval(episodes=None, seeds=EVAL_SEEDS[: args.eval_seeds])
        if quality > best_quality:
            best_quality = quality
            no_improvement_evals = 0
        else:
            no_improvement_evals += 1
        if patience > 0 and no_improvement_evals >= patience:
            print(
                f"Early stopping: {patience} evals without improvement "
                f"(best quality={best_quality:.3f}, "
                f"exploration steps={agent.step_counter.exploration})"
            )
            break
        # 96/48 worker 一轮会 overshoot 数万步；按"实际 exploration + interval"
        # 计算下一次 eval，避免 limit 追不上导致同一策略重复 eval。
        next_eval_step_limit = (
            int(agent.step_counter.exploration) + int(args.eval_every)
        )

    agent.close()