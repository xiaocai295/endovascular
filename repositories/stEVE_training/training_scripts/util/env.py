import os
import numpy as np
import gymnasium as gym
import eve
import eve.visualisation
from eve_bench.pathfinder import ReferencePathFinder
from eve_bench import pathfollowing as pf


class BenchEnv(eve.Env):
    def __init__(
        self,
        intervention: eve.intervention.SimulatedIntervention,
        mode: str = "train",
        visualisation: bool = False,
        n_max_steps=1000,
        direction_constraint: bool = False,
        direction_alignment_threshold: float = 0.0,
        future_tangent_alignment: bool = False,
        reward_mode: str = "path",
        wire_only: bool = False,
        blocked_push_penalty: bool = False,
        # push-biased 动作层（默认关闭，保持原始 SAC 基线行为）：
        # 非对称动作空间让策略输出 0 就等于稳定前推，旋转按路径状态门控并限速。
        push_biased: bool = False,
        push_wire_translation_low: float = -10.0,
        push_wire_translation_high: float = 40.0,
        push_catheter_translation_low: float = -10.0,
        push_catheter_translation_high: float = 25.0,
        push_rotation_limit: float = 1.57,
        push_translation_rate_limit: float = 10.0,
        push_rotation_rate_limit: float = 0.5,
        push_rotation_idle_scale: float = 0.25,
        push_deviation_margin: float = 0.2,
        push_curvature_gate: float = 0.6,
        push_action_penalty: bool = True,
    ) -> None:
        self.mode = mode
        self.visualisation = visualisation
        self.direction_constraint = direction_constraint
        self.direction_alignment_threshold = direction_alignment_threshold
        self.future_tangent_alignment = future_tangent_alignment
        self.reward_mode = reward_mode
        self.wire_only = wire_only
        self.blocked_push_penalty = blocked_push_penalty
        self.push_biased = push_biased
        self.push_rotation_limit = push_rotation_limit
        self.push_translation_rate_limit = push_translation_rate_limit
        self.push_rotation_rate_limit = push_rotation_rate_limit
        self.push_rotation_idle_scale = push_rotation_idle_scale
        self.push_deviation_margin = push_deviation_margin
        self.push_curvature_gate = push_curvature_gate
        self.push_action_penalty = push_action_penalty

        if push_biased and not isinstance(intervention.target, ReferencePathFinder):
            raise ValueError(
                "push_biased 动作层需要 ReferencePathFinder/ReferencePathSet 目标，"
                f"实际 {type(intervention.target).__name__}"
            )
        if push_biased and wire_only:
            raise ValueError("wire_only 与 push_biased 不兼容：wire_only 是 2D 单器械动作空间。")

        if push_biased:
            # 物理动作空间：导丝 [-10,40]（中位 15 mm/s）、导管 [-10,25]（中位 7.5 mm/s）。
            # 与纯推基线一致：导丝先行，导管低速跟随，不回撤时默认向前。
            low = np.array(
                [
                    [push_wire_translation_low, -push_rotation_limit],
                    [push_catheter_translation_low, -push_rotation_limit],
                ],
                dtype=np.float32,
            )
            high = np.array(
                [
                    [push_wire_translation_high, push_rotation_limit],
                    [push_catheter_translation_high, push_rotation_limit],
                ],
                dtype=np.float32,
            )
            self._action_space = gym.spaces.Box(low=low, high=high, dtype=np.float32)
            self._push_biased = pf.PushBiasedAction(
                translation_low=(push_wire_translation_low, push_catheter_translation_low),
                translation_high=(push_wire_translation_high, push_catheter_translation_high),
                rotation_limit=push_rotation_limit,
                translation_rate_limit=push_translation_rate_limit,
                rotation_rate_limit=push_rotation_rate_limit,
                rotation_idle_scale=push_rotation_idle_scale,
                deviation_margin=push_deviation_margin,
                curvature_gate=push_curvature_gate,
            )
        else:
            self._action_space = None
            self._push_biased = None

        start = eve.start.InsertionPoint(intervention)
        pathfinder = eve.pathfinder.BruteForceBFS(intervention=intervention)
        # Observation

        tracking = eve.observation.Tracking2D(intervention, n_points=3, resolution=2)
        tracking = eve.observation.wrapper.NormalizeTracking2DEpisode(
            tracking, intervention
        )
        tracking = eve.observation.wrapper.Memory(
            tracking, 2, eve.observation.wrapper.MemoryResetMode.FILL
        )
        target_state = eve.observation.Target2D(intervention)
        target_state = eve.observation.wrapper.NormalizeTracking2DEpisode(
            target_state, intervention
        )
        last_action = eve.observation.LastAction(intervention)
        last_action = eve.observation.wrapper.Normalize(last_action)

        observation = eve.observation.ObsDict(
            {
                "tracking": tracking,
                "target": target_state,
                "last_action": last_action,
            }
        )

        # Reward
        target_reward = eve.reward.TargetReached(
            intervention,
            factor=1.0,
            final_only_after_all_interim=False,
        )
        step_reward = eve.reward.Step(factor=-0.005)
        if isinstance(intervention.target, ReferencePathFinder):
            # L2：参考路径导航——观测加 path 组，progress 沿参考路径弧长计，
            # 新增 deviation（超半径才罚）与 separation（>60mm 才罚）
            path_obs = pf.PathTrackingObs(
                intervention,
                future_tangent_alignment=future_tangent_alignment,
                wire_only=wire_only,
            )
            path_obs = eve.observation.wrapper.Normalize(path_obs)
            observation.observations["path"] = path_obs
            if reward_mode == "target_delta":
                target_delta = eve.reward.TipToTargetDistDelta(
                    factor=0.001,
                    intervention=intervention,
                    interim_target=eve.interimtarget.InterimTargetDummy(),
                    max_distance_step_mm=50.0,
                )
                reward = eve.reward.Combination(
                    [target_reward, target_delta, step_reward]
                )
            else:
                reward_terms = [
                    target_reward,
                    pf.PathProgress(intervention),
                    pf.PathDeviation(intervention),
                    pf.BendEnergyShaping(intervention),
                ]
                if blocked_push_penalty:
                    reward_terms.append(pf.BlockedPushPenalty(intervention))
                reward_terms.append(step_reward)
                if push_biased and push_action_penalty:
                    # 小旋转代价 + 动作变化惩罚：只做平滑先验，量级远小于 progress
                    reward_terms.append(pf.ActionSmoothness(intervention))
                reward = eve.reward.Combination(reward_terms)
        else:
            path_delta = eve.reward.PathLengthDelta(pathfinder, 0.001)
            reward = eve.reward.Combination([target_reward, path_delta, step_reward])

        # Terminal and Truncation
        terminal = eve.terminal.TargetReached(intervention)

        max_steps = eve.truncation.MaxSteps(n_max_steps)
        sim_error = eve.truncation.SimError(intervention)

        # train/eval 统一终止条件：只按 max_steps + SimError 截断。
        # 旧版 train 额外用 VesselEnd，eval 不用，导致 eval 中“树端安全锁停滞”
        # 这种失败模式在训练里见不到，属于分布偏移。
        truncation = eve.truncation.Combination([max_steps, sim_error])

        # Info
        target_reached = eve.info.TargetReached(intervention, name="success")
        path_ratio = eve.info.PathRatio(pathfinder)
        steps = eve.info.Steps()
        trans_speed = eve.info.AverageTranslationSpeed(intervention)
        trajectory_length = eve.info.TrajectoryLength(intervention)
        infos = [target_reached, path_ratio, steps, trans_speed, trajectory_length]
        if isinstance(intervention.target, ReferencePathFinder):
            # L2：eval CSV 里记录路径跟随偏差与弧长进度，用于收敛判读
            infos.append(pf.PathFollowError(intervention))
            # 成功口径：success 已由 Target.use_wire_tip 固定为导丝 tip；
            # wire_only 只记录导丝距离，不再把导管作为评价对象。
            if not wire_only:
                infos.append(pf.CathTargetReached(intervention))
            infos.append(pf.TipDistances(intervention, wire_only=wire_only))
        # 动作稳定性指标：推进符号翻转、旋转饱和率、动作变化量（对照实验用）
        action_stats = pf.ActionStats(
            intervention,
            rotation_limit=(push_rotation_limit if push_biased else 3.14),
        )
        # 直接引用同一 PushBiasedAction：deepcopy 到 worker 后会一起复制，
        # 不会像 lambda 闭包那样指向父进程的旧 env。
        action_stats.push_biased = self._push_biased
        infos.append(action_stats)
        info = eve.info.Combination(infos)

        if visualisation:
            intervention.make_non_mp()
            visu = eve.visualisation.SofaPygame(intervention)
        else:
            # 步超时 30s 在新物理基线（dt=0.003/LMD 0.15）深插接触态下不够，
            # 会反复杀 SOFA 重启并污染训练数据（见 rl_smoke worker 日志 kill 循环）；
            # 放宽到 120s，慢步完成优先于杀进程。高并发时可进一步用环境变量
            # EVE_SIM_STEP_TIMEOUT 放宽，避免 CPU 争抢导致误杀。
            intervention.make_mp(
                step_timeout=float(os.environ.get("EVE_SIM_STEP_TIMEOUT", "120"))
            )
            visu = None
        super().__init__(
            intervention,
            observation,
            reward,
            terminal,
            truncation=truncation,
            start=start,
            pathfinder=pathfinder,
            visualisation=visu,
            info=info,
            interim_target=None,
        )

    @property
    def action_space(self) -> gym.spaces.Space:
        # push-biased 用非对称 Box 覆盖介入器械默认的 ±velocity_limits；
        # eve_rl 的 normalize_actions/heatup 都读取 env.action_space，故映射自动生效。
        if self._action_space is not None:
            return self._action_space
        return super().action_space

    def reset(self, *, seed=None, options=None):
        obs = super().reset(seed=seed, options=options)
        if self._push_biased is not None:
            self._push_biased.reset()
        return obs

    def step(self, action: np.ndarray):
        action = np.array(action, copy=True).reshape(
            self.intervention.velocity_limits.shape
        )
        if self._push_biased is not None:
            # 顺序：push-biased 变换 → direction constraint → eve.Env.step
            action = self._push_biased.transform(action, self.intervention)
        if self.direction_constraint and isinstance(
            self.intervention.target, ReferencePathFinder
        ):
            alignments = pf.direction_alignments(
                self.intervention,
                include_future=self.future_tangent_alignment,
            )
            for device_index, alignment in enumerate(alignments):
                if (
                    action[device_index, 0] > 0
                    and alignment < self.direction_alignment_threshold
                ):
                    action[device_index, 0] = 0.0
        return super().step(action)
