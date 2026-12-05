"""L2 层：path-following 观测组与奖励（基于参考路径）。

设计出处：VIST 硕士论文（Magnusson & Pettersson 2026）§3.2 状态、§3.4 奖励。
权重尺度说明：VIST 各项绝对权重与其奖励尺度（R_goal=50、R_step=-0.5、总量×0.1）
配套，且其动作上限 3mm/步（本环境 ~5.3mm/步）。为保持与 stEVE 基线
（TargetReached 1.0 / Step -0.005 / PathLengthDelta 0.001/mm）同一尺度以便消融
对比，以下 factor 默认值取 VIST 结构在我们尺度下的等价档位：
    - progress：0.001/mm（沿用现有 PathLengthDelta 的有效尺度）
    - deviation：-0.001/mm（VIST -0.7 的尺度平移，超出半径部分按 mm 计）
    - separation：-0.0001/mm，门控 60mm（VIST -0.2、>6cm 才罚）
bend energy 项因 E=Σψ² 的尺度依赖仿真器节点间距（VIST 附录 A.0.1），
不照搬其 0.005/0.002，待 probe_bend_energy 实测 E/L 分布后按 2.5:1 比例标定。
"""
from typing import Optional, Tuple
import numpy as np
import gymnasium as gym

from eve.intervention import Intervention
from eve.observation.observation import Observation
from eve.reward.reward import Reward
from eve.info.info import Info

from .pathfinder import ReferencePathFinder

_SEPARATION_THRESHOLD_MM = 60.0  # VIST §3.4：器械尖端间距 >6cm 才罚


def _pathfinder_of(intervention: Intervention) -> ReferencePathFinder:
    target = intervention.target
    if not isinstance(target, ReferencePathFinder):
        raise TypeError(
            f"path-following 组件要求 target 为 ReferencePathFinder，实际 {type(target).__name__}"
        )
    return target


def _device_tip_and_direction(
    intervention: Intervention,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """双器械 tip 位置与朝向（tracking 系）。

    device_trackings3d 返回各器械多段线（tip 在前，导丝先）。
    朝向取首段方向；未插入时退化处理：tip=tracking3d[0]，方向=路径最近点切向。
    """
    target = _pathfinder_of(intervention)
    trackings = intervention.fluoroscopy.device_trackings3d
    tips, directions = [], []
    for tr in trackings[:2]:
        tip = np.asarray(tr[0], dtype=np.float32)
        if len(tr) > 1:
            d = tr[0] - tr[1]
            norm = np.linalg.norm(d)
            direction = d / norm if norm > 1e-9 else None
        else:
            direction = None
        if direction is None:
            # 未伸出：沿用局部投影切向作为中性朝向（alignment=1）
            cache = getattr(target, "_pathfollow_projection", None)
            idx = cache["indices"][len(tips)] if cache is not None else target.closest_index(tip)
            direction = target.path_tangents[idx]
        tips.append(tip)
        directions.append(direction.astype(np.float32))
    return tips[0], directions[0], tips[1], directions[1]


def _wire_tip_and_direction(intervention: Intervention):
    """Guidewire-only tip/direction; no catheter assumptions."""
    target = _pathfinder_of(intervention)
    trackings = intervention.fluoroscopy.device_trackings3d
    tr = trackings[0]
    tip = np.asarray(tr[0], dtype=np.float32)
    if len(tr) > 1:
        d = tr[0] - tr[1]
        norm = np.linalg.norm(d)
        direction = d / norm if norm > 1e-9 else None
    else:
        direction = None
    if direction is None:
        idx = target.closest_index(tip)
        direction = target.path_tangents[idx]
    return tip, direction.astype(np.float32)


def _wire_path_features(intervention: Intervention):
    target = _pathfinder_of(intervention)
    tip_w, dir_w = _wire_tip_and_direction(intervention)
    return _deviation_features(target, tip_w, dir_w)


def _deviation_features(
    target: ReferencePathFinder,
    tip: np.ndarray,
    direction: np.ndarray,
    index: Optional[int] = None,
):
    """VIST §3.2：alignment / deviation / normal / binormal 四元组 + 最近点索引。"""
    i = int(target.closest_index(tip)) if index is None else int(index)
    alignment = float(np.dot(direction, target.path_tangents[i]))
    d = tip - target.path3d[i]
    deviation = float(np.linalg.norm(d))
    offset_n = float(np.dot(d, target.path_normals[i]))
    offset_b = float(np.dot(d, target.path_binormals[i]))
    return i, alignment, deviation, offset_n, offset_b


def _device_path_features(intervention: Intervention):
    """双器械共享同一步局部投影；观测更新后，奖励和 info 复用缓存。

    缓存键必须同时包含**尖端位置**与**尖端朝向**：纯基端滚转可以在尖端
    空间位置几乎不变的情况下改变首段方向，只用位置作键会让 alignment /
    offset 等方向特征停留在上一步（历史缺陷）。
    """
    target = _pathfinder_of(intervention)
    tip_w, dir_w, tip_c, dir_c = _device_tip_and_direction(intervention)
    positions = np.stack([tip_w, tip_c])
    directions = np.stack([dir_w, dir_c])
    cache = getattr(target, "_pathfollow_projection", None)
    if (cache is None
            or not np.array_equal(cache["positions"], positions)
            or not np.array_equal(cache.get("directions"), directions)):
        previous = None if cache is None else cache["indices"]
        indices = target.closest_index_continuous(positions, previous)
        features = (
            _deviation_features(target, tip_w, dir_w, indices[0]),
            _deviation_features(target, tip_c, dir_c, indices[1]),
        )
        cache = {"positions": positions.copy(), "directions": directions.copy(),
                 "indices": indices, "features": features}
        target._pathfollow_projection = cache
    return tip_w, dir_w, tip_c, dir_c, cache["features"]


def _alignment_with_future(
    target: ReferencePathFinder,
    direction: np.ndarray,
    index: int,
    alignment: float,
    include_future: bool,
) -> float:
    if not include_future:
        return alignment
    future_index = int(target.future_index[index])
    future_alignment = float(np.dot(direction, target.path_tangents[future_index]))
    return min(alignment, future_alignment)


def direction_alignments(
    intervention: Intervention, include_future: bool = False
) -> Tuple[float, ...]:
    """动作约束使用的导丝/导管方向对齐度，不推进当前投影缓存。"""
    target = _pathfinder_of(intervention)
    if getattr(intervention, "wire_only", False):
        i_w, align_w, _, _, _ = _wire_path_features(intervention)
        _, dir_w = _wire_tip_and_direction(intervention)
        return (
            _alignment_with_future(
                target, dir_w, i_w, align_w, include_future
            ),
        )
    _, dir_w, _, dir_c, features = _device_path_features(intervention)
    return (
        _alignment_with_future(target, dir_w, features[0][0], features[0][1], include_future),
        _alignment_with_future(target, dir_c, features[1][0], features[1][1], include_future),
    )


class PushBiasedAction:
    """推进偏置动作层：默认稳定前推，旋转按路径状态稀疏门控并限速。

    不修改 SAC 网络/损失。BenchEnv 把策略输出的物理动作 a 交给本类变换：
        1) 平移裁剪到 [translation_low, translation_high]。默认导丝 [-10, 40]、
           导管 [-10, 25] mm/s；中位动作分别为 15 / 7.5 mm/s，因此策略输出 0
           （tanh 均值）就是“导丝前推、导管低速跟随”，不需要先学推进。
        2) 旋转门控 g = max(idle_scale, g_deviation, g_curvature)：
              g_deviation = clip((dev - (radius + dev_margin)) / dev_width, 0, 1)
              g_curvature = clip((kappa_ahead - curvature_gate) / curvature_width, 0, 1)
           不用 tip 首段方向算 alignment：J 形 tip 的首段方向在推进中会翻转
           （实测 align 从 +0.83 掉到 -0.92），用它做门控会让旋转几乎一直放开。
           dev / radius / kappa_ahead 都在 PathTrackingObs 里，门控对策略可观测；
           idle_scale 保留小角度修正能力，避免门控关闭时完全无法纠偏。
        3) 逐维速率限制 |Δa| <= rate_limit（平移 mm/s/步，旋转 rad/s/步）。

    纯推进基线（no-steer）已在 branch_1 上 33 步成功，而稀疏转向反而失败；
    本层的作用是把“不过度旋转”从策略需要探索的行为变成动作空间的默认先验。
    """

    def __init__(
        self,
        translation_low: Tuple[float, float] = (-10.0, -10.0),
        translation_high: Tuple[float, float] = (40.0, 25.0),
        rotation_limit: float = 1.57,
        translation_rate_limit: float = 10.0,
        rotation_rate_limit: float = 0.5,
        rotation_idle_scale: float = 0.25,
        deviation_margin: float = 0.2,
        deviation_width: float = 0.2,
        curvature_gate: float = 0.6,
        curvature_width: float = 0.3,
    ) -> None:
        self.translation_low = np.asarray(translation_low, dtype=np.float32)
        self.translation_high = np.asarray(translation_high, dtype=np.float32)
        self.rotation_limit = float(rotation_limit)
        self.translation_rate_limit = float(translation_rate_limit)
        self.rotation_rate_limit = float(rotation_rate_limit)
        self.rotation_idle_scale = float(rotation_idle_scale)
        self.deviation_margin = float(deviation_margin)
        self.deviation_width = max(float(deviation_width), 1e-6)
        self.curvature_gate = float(curvature_gate)
        self.curvature_width = max(float(curvature_width), 1e-6)
        self._last_action = None
        self._last_gate = np.zeros(2, dtype=np.float32)
        self.reset()

    def reset(self) -> None:
        """从“中位前推、零旋转”开始，第一步即稳定推进，也避免冷启动慢步。"""
        mid = 0.5 * (self.translation_low + self.translation_high)
        self._last_action = np.stack(
            [mid, np.zeros(2, dtype=np.float32)], axis=1
        ).astype(np.float32)
        self._last_gate = np.zeros(2, dtype=np.float32)

    @property
    def last_gate(self) -> np.ndarray:
        """上一步实际使用的旋转门控 (2,)，供 ActionStats 记录。"""
        return self._last_gate

    def transform(self, action: np.ndarray, intervention: Intervention) -> np.ndarray:
        a = np.array(action, dtype=np.float32, copy=True).reshape(2, 2)
        a[:, 0] = np.clip(a[:, 0], self.translation_low, self.translation_high)
        a[:, 1] = np.clip(a[:, 1], -self.rotation_limit, self.rotation_limit)

        target = _pathfinder_of(intervention)
        _, _, _, _, features = _device_path_features(intervention)
        wire_index = features[0][0]
        radius = float(target.path_radii[wire_index])
        future_index = int(target.future_index[wire_index])
        curvature = float(target.path_curvature[future_index])
        g_curve = float(
            np.clip(
                (curvature - self.curvature_gate) / self.curvature_width, 0.0, 1.0
            )
        )
        gates = np.empty(2, dtype=np.float32)
        for device_index, (_, _, deviation, _, _) in enumerate(features):
            g_dev = float(
                np.clip(
                    (deviation - radius - self.deviation_margin) / self.deviation_width,
                    0.0,
                    1.0,
                )
            )
            gates[device_index] = max(
                self.rotation_idle_scale, g_dev, g_curve
            )

        a[:, 1] *= gates
        previous = self._last_action
        a[:, 0] = np.clip(
            a[:, 0],
            previous[:, 0] - self.translation_rate_limit,
            previous[:, 0] + self.translation_rate_limit,
        )
        a[:, 1] = np.clip(
            a[:, 1],
            previous[:, 1] - self.rotation_rate_limit,
            previous[:, 1] + self.rotation_rate_limit,
        )
        self._last_action = a.copy()
        self._last_gate = gates
        return a


class PathTrackingObs(Observation):
    """path-following 观测组（13 维，对应 VIST Table 3.4 的路径相关维度）。

    [r_near, k_near, r_future, k_future,
     align_w, dev_w, off_n_w, off_b_w,
     align_c, dev_c, off_n_c, off_b_c,
     separation]
    near/future 特征取导丝最近点与其 future 点（默认前看 5mm，可配置）。
    future_tangent_alignment=True 时，align_w/align_c 取当前与 future 对齐度的
    较小值，保持 13 维输入以兼容已有 checkpoint。
    movement/rotation/previous_action 维度由现有 LastAction 观测覆盖，不重复。
    """

    def __init__(
        self,
        intervention: Intervention,
        name: str = "path",
        future_tangent_alignment: bool = False,
        wire_only: bool = False,
    ) -> None:
        self.name = name
        self.intervention = intervention
        self.future_tangent_alignment = future_tangent_alignment
        self.wire_only = wire_only
        self.obs = None

    @property
    def space(self) -> gym.spaces.Box:
        if self.wire_only:
            low = np.array([0.0, 0.0, 0.0, 0.0, -1.0, 0.0, -50.0, -50.0], dtype=np.float32)
            high = np.array([5.0, 10.0, 5.0, 10.0, 1.0, 100.0, 50.0, 50.0], dtype=np.float32)
            return gym.spaces.Box(low=low, high=high, dtype=np.float32)
        low = np.array(
            [0.0, 0.0, 0.0, 0.0] + [-1.0, 0.0, -50.0, -50.0] * 2 + [0.0],
            dtype=np.float32,
        )
        # 曲率上限取 10：粗路径（Dijkstra 折线）κ 尖峰实测可达 ~9/mm
        high = np.array(
            [5.0, 10.0, 5.0, 10.0] + [1.0, 100.0, 50.0, 50.0] * 2 + [300.0],
            dtype=np.float32,
        )
        return gym.spaces.Box(low=low, high=high, dtype=np.float32)

    def _compute(self) -> np.ndarray:
        target = _pathfinder_of(self.intervention)
        if self.wire_only:
            i_w, align_w, dev_w, n_w, b_w = _wire_path_features(self.intervention)
            align_w = _alignment_with_future(
                target, _wire_tip_and_direction(self.intervention)[1], i_w, align_w,
                self.future_tangent_alignment,
            )
            i_f = int(target.future_index[i_w])
            return np.array(
                [
                    target.path_radii[i_w],
                    target.path_curvature[i_w],
                    target.path_radii[i_f],
                    target.path_curvature[i_f],
                    align_w,
                    dev_w,
                    n_w,
                    b_w,
                ],
                dtype=np.float32,
            )
        tip_w, dir_w, tip_c, dir_c, features = _device_path_features(self.intervention)
        (i_w, align_w, dev_w, n_w, b_w), (i_c, align_c, dev_c, n_c, b_c) = features
        align_w = _alignment_with_future(
            target, dir_w, i_w, align_w, self.future_tangent_alignment
        )
        align_c = _alignment_with_future(
            target, dir_c, i_c, align_c, self.future_tangent_alignment
        )
        i_f = int(target.future_index[i_w])
        separation = float(np.linalg.norm(tip_w - tip_c))
        return np.array(
            [
                target.path_radii[i_w],
                target.path_curvature[i_w],
                target.path_radii[i_f],
                target.path_curvature[i_f],
                align_w,
                dev_w,
                n_w,
                b_w,
                align_c,
                dev_c,
                n_c,
                b_c,
                separation,
            ],
            dtype=np.float32,
        )

    def step(self) -> None:
        self.obs = self._compute()

    def reset(self, episode_nr: int = 0) -> None:
        self.obs = self._compute()


class PathProgress(Reward):
    """R_progress = factor · (导丝弧长增量)。

    只奖励导丝沿参考路径的净弧长推进（导丝先行）；导管不再按自身进度拿分。
    2026-11-12：去掉 alignment 乘法门控。原先 align→0 时进度奖励趋近 0，
    但 step 惩罚仍在，策略会学成“不对齐就不推/原地转”的死区；纯推进实验
    已证明导丝能靠血管壁导引通过，因此改为非门控的净弧长推进。

    factor=0.017 沿用 VIST 标定（满速对齐推进时 r_progress:r_step ≈ 18:1）。
    """

    def __init__(self, intervention: Intervention, factor: float = 0.017) -> None:
        self.intervention = intervention
        self.factor = factor
        self.reward = 0.0
        self._last_s: Optional[float] = None

    def step(self) -> None:
        target = _pathfinder_of(self.intervention)
        if getattr(self.intervention, "wire_only", False):
            i_w = _wire_path_features(self.intervention)[0]
        else:
            _, _, _, _, features = _device_path_features(self.intervention)
            i_w = features[0][0]
        s_w = float(target.path_s[i_w])
        progress = s_w - self._last_s
        self.reward = self.factor * progress
        self._last_s = s_w

    def reset(self, episode_nr: int = 0) -> None:
        target = _pathfinder_of(self.intervention)
        if getattr(self.intervention, "wire_only", False):
            i_w = _wire_path_features(self.intervention)[0]
        else:
            _, _, _, _, features = _device_path_features(self.intervention)
            i_w = features[0][0]
        self._last_s = float(target.path_s[i_w])
        self.reward = 0.0


class PathDeviation(Reward):
    """VIST R_deviation：-factor · (excess_w + excess_c)。

    单器械偏差只在超过该处血管半径时才计入（VIST §3.4 的门控，
    避免器械在正确血管内的无害偏移被误罚）。
    """

    def __init__(self, intervention: Intervention, factor: float = -0.001) -> None:
        self.intervention = intervention
        self.factor = factor
        self.reward = 0.0

    def step(self) -> None:
        target = _pathfinder_of(self.intervention)
        if getattr(self.intervention, "wire_only", False):
            i_w, _, dev_w, _, _ = _wire_path_features(self.intervention)
            excess = max(0.0, dev_w - float(target.path_radii[i_w]))
            self.reward = self.factor * excess
            return
        _, _, _, _, features = _device_path_features(self.intervention)
        (i_w, _, dev_w, _, _), (i_c, _, dev_c, _, _) = features
        excess_w = max(0.0, dev_w - float(target.path_radii[i_w]))
        excess_c = max(0.0, dev_c - float(target.path_radii[i_c]))
        self.reward = self.factor * (excess_w + excess_c)

    def reset(self, episode_nr: int = 0) -> None:
        self.reward = 0.0


class BlockedPushPenalty(Reward):
    """R_block：高指令前推但参考路径弧长几乎不增加时的惩罚。

    针对"push until jam"局部最优：导丝以高速顶住血管壁，指令速度很高，
    但尖端沿参考路径的弧长不再推进。默认 -0.01/步，与 step penalty(-0.005)
    和 progress reward(+0.017/mm) 同量级，迫使策略改为旋转/回撤。
    """

    def __init__(
        self,
        intervention: Intervention,
        factor: float = -0.01,
        speed_threshold: float = 5.0,
        progress_threshold: float = 0.05,
    ) -> None:
        self.intervention = intervention
        self.factor = factor
        self.speed_threshold = speed_threshold
        self.progress_threshold = progress_threshold
        self.reward = 0.0
        self._last_s: Optional[float] = None

    def step(self) -> None:
        target = _pathfinder_of(self.intervention)
        if getattr(self.intervention, "wire_only", False):
            i_w = _wire_path_features(self.intervention)[0]
        else:
            i_w = _device_path_features(self.intervention)[4][0][0]
        s = float(target.path_s[i_w])
        cmd_v = float(self.intervention.last_action[0, 0])
        if self._last_s is None:
            self.reward = 0.0
        elif (
            abs(cmd_v) > self.speed_threshold
            and (s - self._last_s) < self.progress_threshold
        ):
            self.reward = self.factor
        else:
            self.reward = 0.0
        self._last_s = s

    def reset(self, episode_nr: int = 0) -> None:
        self.reward = 0.0
        self._last_s = None


class DeviceSeparation(Reward):
    """VIST R_separation：两器械尖端间距超过阈值时罚 -factor · sep。"""

    def __init__(
        self,
        intervention: Intervention,
        factor: float = -0.0001,
        threshold_mm: float = _SEPARATION_THRESHOLD_MM,
    ) -> None:
        self.intervention = intervention
        self.factor = factor
        self.threshold_mm = threshold_mm
        self.reward = 0.0

    def step(self) -> None:
        trackings = self.intervention.fluoroscopy.device_trackings3d
        if len(trackings) < 2:
            self.reward = 0.0
            return
        tip_w, _, tip_c, _ = _device_tip_and_direction(self.intervention)
        sep = float(np.linalg.norm(tip_w - tip_c))
        self.reward = self.factor * sep if sep > self.threshold_mm else 0.0

    def reset(self, episode_nr: int = 0) -> None:
        self.reward = 0.0


def bend_energy(P: np.ndarray, min_seg: float = 1e-6) -> float:
    """E = Σψ²（VIST 附录 A.0.1：cos ψᵢ = Tᵢ·Tᵢ₊₁），P 为 tip 在首的 Nx3 节点。"""
    P = np.asarray(P, dtype=np.float64)
    if P.ndim != 2 or len(P) < 3:
        return 0.0
    v = np.diff(P, axis=0)
    n = np.linalg.norm(v, axis=1)
    if n[0] <= min_seg:  # 首段塌缩（未插入）
        return 0.0
    bad = np.flatnonzero(n <= min_seg)
    end = int(bad[0]) if bad.size else len(n)
    v, n = v[:end], n[:end]
    if n.size < 2:
        return 0.0
    u = v / n[:, None]
    dot = np.clip(np.einsum("ij,ij->i", u[:-1], u[1:]), -1.0, 1.0)
    psi = np.arccos(dot)
    return float(np.sum(psi * psi))


def _active_arc_lengths(P: np.ndarray, min_seg: float = 1e-6) -> np.ndarray:
    """tip 在首节点序列的累计弧长（截断塌缩尾），用于按插入长度切分双器械。"""
    P = np.asarray(P, dtype=np.float64)
    if P.ndim != 2 or len(P) < 2:
        return np.zeros(0)
    n = np.linalg.norm(np.diff(P, axis=0), axis=1)
    if n[0] <= min_seg:
        return np.zeros(0)
    bad = np.flatnonzero(n <= min_seg)
    end = int(bad[0]) if bad.size else len(n)
    return np.concatenate([[0.0], np.cumsum(n[:end])])


def _energy_up_to(P: np.ndarray, arc: np.ndarray, length_mm: float) -> float:
    """tip 起弧长 <= length_mm 子段的 E（同轴双器械共享几何，按截断长度区分）。"""
    if length_mm <= 0 or len(arc) < 3:
        return 0.0
    k = int(np.searchsorted(arc, length_mm, side="right"))
    return bend_energy(P[: max(k, 3)]) if k >= 3 else 0.0


class ActionSmoothness(Reward):
    """小旋转代价 + 动作变化惩罚，抑制 bang-bang 振荡。

    使用 intervention.last_action（BenchEnv 变换后的实际执行动作）：
        r = λ_rot·Σw² + λ_dv·Σ(Δv)² + λ_dw·Σ(Δw)²
    默认 λ_rot=-5e-4、λ_dv=-1e-5、λ_dw=-1e-3：
        w=1.57 rad/s 两器械 → -0.0025/步（约为 step 惩罚的一半）
        Δv=10 mm/s 两器械   → -0.002/步
        Δw=0.5 rad/s 两器械 → -0.0005/步
    量级刻意小于 progress（15 mm/s 推进约 +0.034/步），只做平滑先验，
    不阻止分叉/窄段所需的转向与回撤。
    """

    def __init__(
        self,
        intervention: Intervention,
        rotation_factor: float = -5e-4,
        translation_delta_factor: float = -1e-5,
        rotation_delta_factor: float = -1e-3,
    ) -> None:
        self.intervention = intervention
        self.rotation_factor = rotation_factor
        self.translation_delta_factor = translation_delta_factor
        self.rotation_delta_factor = rotation_delta_factor
        self.reward = 0.0
        self._previous = None

    def step(self) -> None:
        action = np.asarray(self.intervention.last_action, dtype=np.float64)
        delta = (
            np.zeros_like(action)
            if self._previous is None
            else action - self._previous
        )
        self.reward = float(
            self.rotation_factor * np.sum(action[:, 1] ** 2)
            + self.translation_delta_factor * np.sum(delta[:, 0] ** 2)
            + self.rotation_delta_factor * np.sum(delta[:, 1] ** 2)
        )
        self._previous = action.copy()

    def reset(self, episode_nr: int = 0) -> None:
        self._previous = None
        self.reward = 0.0


class BendEnergyShaping(Reward):
    """VIST R_bend = -(λ_w·E_w + λ_c·E_c)，E 按插入长度归一化（E/L）。

    λ 标定（2026-10-20 probe_bend_energy normal 模式，推至 150mm 主干实测）：
        稳态 E/L：wire p50 = 0.114 rad²/mm，cath p50 = 0.150 rad²/mm
        λ_w:λ_c 保持 VIST 的 2.5:1；λ_w=0.005 → 每步惩罚 ≈ 0.0006+0.0003，
        为 step 惩罚(-0.005) 的 ~17%，shaping 不盖过任务项。
    E 是外延量（随插入长度增长），不除以 L 会对长轨迹系统性重罚。
    """

    def __init__(
        self,
        intervention: Intervention,
        factor_wire: float = 0.005,
        factor_cath: float = 0.002,
    ) -> None:
        self.intervention = intervention
        self.factor_wire = factor_wire
        self.factor_cath = factor_cath
        self.reward = 0.0

    def _per_length_energies(self) -> Tuple[float, float]:
        sim = self.intervention.simulation
        dof = np.asarray(sim.dof_positions, dtype=np.float64)
        arc = _active_arc_lengths(dof)
        lengths = np.asarray(self.intervention.device_lengths_inserted, dtype=np.float64)
        l_wire = float(lengths[0]) if lengths.size else 0.0
        e_w = _energy_up_to(dof, arc, l_wire)
        if lengths.size > 1:
            l_cath = float(lengths[1])
            e_c = _energy_up_to(dof, arc, l_cath)
            return e_w / max(l_wire, 1.0), e_c / max(l_cath, 1.0)
        return e_w / max(l_wire, 1.0), 0.0

    def step(self) -> None:
        el_w, el_c = self._per_length_energies()
        self.reward = -(self.factor_wire * el_w + self.factor_cath * el_c)

    def reset(self, episode_nr: int = 0) -> None:
        self.reward = 0.0


class CathTargetReached(Info):
    """Catheter-tip success, reported separately from the guidewire success."""

    def __init__(self, intervention: Intervention, name: str = "cath_success") -> None:
        super().__init__(name)
        self.intervention = intervention

    @property
    def info(self):
        target = self.intervention.target
        try:
            trackings = self.intervention.fluoroscopy.device_trackings3d
            if len(trackings) < 2:
                return {self.name: 0.0}
            tip = np.asarray(trackings[1][0], dtype=np.float64)
            dist = float(np.linalg.norm(tip - target.coordinates3d))
            return {self.name: float(dist < getattr(target, "threshold", 5.0))}
        except Exception:
            # info keys are queried before the first reset to build the CSV header
            return {self.name: 0.0}

    def step(self) -> None:
        ...

    def reset(self, episode_nr: int = 0) -> None:
        ...


class TipDistances(Info):
    """Per-episode tip-to-target distances for wire, catheter and distal DOF."""

    def __init__(
        self,
        intervention: Intervention,
        name: str = "tip_distances",
        wire_only: bool = False,
    ) -> None:
        super().__init__(name)
        self.intervention = intervention
        self.wire_only = wire_only

    @property
    def info(self):
        target = self.intervention.target
        try:
            goal = np.asarray(target.coordinates3d, dtype=np.float64)
            trackings = self.intervention.fluoroscopy.device_trackings3d
            if len(trackings) < 1:
                raise ValueError("devices not initialized")
            wire = np.asarray(trackings[0][0], dtype=np.float64)
            wire_dist = float(np.linalg.norm(wire - goal))
            if self.wire_only or len(trackings) < 2:
                return {"wire_dist": wire_dist}
            cath = np.asarray(trackings[1][0], dtype=np.float64)
            distal = np.asarray(
                self.intervention.fluoroscopy.tracking3d[0], dtype=np.float64
            )
            return {
                "wire_dist": wire_dist,
                "cath_dist": float(np.linalg.norm(cath - goal)),
                "distal_dist": float(np.linalg.norm(distal - goal)),
            }
        except Exception:
            # info keys are queried before the first reset to build the CSV header
            if self.wire_only:
                return {"wire_dist": 0.0}
            return {"wire_dist": 0.0, "cath_dist": 0.0, "distal_dist": 0.0}

    def step(self) -> None:
        ...

    def reset(self, episode_nr: int = 0) -> None:
        ...


class PathFollowError(Info):
    """路径跟随质量指标（eval CSV 用，不影响训练）。

    每步记录导丝 tip 到参考路径的偏差，episode 结束输出：
        - path_dev_mean / path_dev_max: 偏差均值/峰值（mm）
        - path_arc_progress: 导丝沿参考路径弧长推进的最远比例（0~1+）
    """

    def __init__(self, intervention: Intervention, name: str = "path_follow") -> None:
        super().__init__(name)
        self.intervention = intervention
        self._devs = []
        self._s_max = 0.0

    @property
    def info(self):
        if self._devs:
            dev_mean = float(np.mean(self._devs))
            dev_max = float(np.max(self._devs))
        else:
            dev_mean = dev_max = 0.0
        return {
            "path_dev_mean": dev_mean,
            "path_dev_max": dev_max,
            "path_arc_progress": self._s_max,
        }

    def step(self) -> None:
        target = _pathfinder_of(self.intervention)
        if getattr(self.intervention, "wire_only", False):
            i_w, _, dev_w, _, _ = _wire_path_features(self.intervention)
        else:
            _, _, _, _, features = _device_path_features(self.intervention)
            i_w, _, dev_w, _, _ = features[0]
        self._devs.append(dev_w)
        s_total = float(target.path_s[-1])
        if s_total > 1e-9:
            self._s_max = max(self._s_max, float(target.path_s[i_w]) / s_total)

    def reset(self, episode_nr: int = 0) -> None:
        self._devs = []
        self._s_max = 0.0


class ActionStats(Info):
    """动作稳定性指标（eval CSV 用，不影响训练/奖励）。

        - translation_sign_flips: 导丝/导管推进指令符号翻转次数（换向次数）
        - rotation_sat_rate: 旋转达到上限 90% 的器械-步占比
        - mean_abs_rotation: 平均 |ω|（rad/s）
        - mean_abs_action_delta: 平均 |Δa|（平移 mm/s + 旋转 rad/s）
        - steer_gate_mean: 平均旋转门控（仅 push-biased 有意义，否则为 0）
    """

    def __init__(
        self,
        intervention: Intervention,
        rotation_limit: float = 3.14,
        name: str = "action_stats",
    ) -> None:
        super().__init__(name)
        self.intervention = intervention
        self.rotation_limit = float(rotation_limit)
        # 非 __init__ 参数：ConfigHandler 只序列化 __init__ 签名；
        # 直接持有 PushBiasedAction，避免 lambda 闭包在 deepcopy 后指向旧 env。
        self.push_biased = None
        self._previous = None
        self._steps = 0
        self._sign_flips = 0
        self._rotation_saturated = 0
        self._rotation_sum = 0.0
        self._delta_sum = 0.0
        self._gate_sum = 0.0

    @property
    def info(self):
        steps = max(self._steps, 1)
        return {
            "translation_sign_flips": float(self._sign_flips),
            "rotation_sat_rate": self._rotation_saturated / steps,
            "mean_abs_rotation": self._rotation_sum / steps,
            "mean_abs_action_delta": self._delta_sum / steps,
            "steer_gate_mean": self._gate_sum / steps,
        }

    def step(self) -> None:
        action = np.asarray(self.intervention.last_action, dtype=np.float64)
        if self._previous is None:
            delta = np.zeros_like(action)
        else:
            delta = action - self._previous
            self._sign_flips += int(
                np.sum(action[:, 0] * self._previous[:, 0] < 0.0)
            )
        self._rotation_sum += float(np.sum(np.abs(action[:, 1])))
        self._delta_sum += float(np.sum(np.abs(delta)))
        self._rotation_saturated += int(
            np.sum(np.abs(action[:, 1]) >= 0.9 * self.rotation_limit)
        )
        if self.push_biased is not None:
            self._gate_sum += float(np.sum(self.push_biased.last_gate))
        self._previous = action.copy()
        self._steps += 1

    def reset(self, episode_nr: int = 0) -> None:
        self._previous = None
        self._steps = 0
        self._sign_flips = 0
        self._rotation_saturated = 0
        self._rotation_sum = 0.0
        self._delta_sum = 0.0
        self._gate_sum = 0.0
