"""器械截面 profile 与 BeamAdapter 碰撞点分布重建。

本模块只做几何/材料坐标计算，不修改 SOFA/BeamAdapter 源码。

关键点：
- 生产 `WireRestShape::getCollisionSampling()` 在 key point 区间内使用
  `(x_{i+1}-x_i)/numEdgesCollis_i` 作为碰撞点步长；
- `InterventionalRadiologyController::interventionalRadiologyCollisionControls()`
  从组合器械最远端向近端按该步长逐个放置碰撞点，并在器械边界处切换；
- 本模块按同一算法重建每个碰撞点的全局材料坐标、局部材料坐标、所属器械，
  并额外给出“有效外包络半径” = 所有覆盖该点器械的截面半径最大值。

这不是按数组索引猜半径：所有量都由 xtip、器械 key_points、num_edges_collis 和
同一套步进规则计算，并会在运行脚本里用实际碰撞点空间弧长做交叉校验。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Sequence, Tuple

import numpy as np

EPS = 1e-6


@dataclass(frozen=True)
class DeviceProfile:
    name: str
    length: float
    straight_length: float
    radius: float
    radius_extremity: float
    key_points: Tuple[float, ...]
    num_edges_collis: Tuple[int, ...]

    @property
    def num_collision_segments(self) -> int:
        return int(sum(self.num_edges_collis))


def profile_from_device(device) -> DeviceProfile:
    """从 stEVE Device / SOFADevice 构建 profile。

    仅支持可在解析上确定截面半径的 procedural shape；非 procedural
    （mesh-based）器械没有可用的 straight_length/radiusExtremity 语义，
    必须显式报错，不能按数组索引猜半径。
    """
    sd = device.sofa_device
    if not getattr(sd, "is_a_procedural_shape", True):
        raise ValueError(
            "collision_radius: non-procedural (mesh-based) device is not supported; "
            "provide an explicit section-radius profile before enabling sphere collision"
        )
    num = sd.num_edges_collis
    if isinstance(num, (int, np.integer)):
        num = (int(num),)
    else:
        num = tuple(int(x) for x in num)
    return DeviceProfile(
        name=str(device.name),
        length=float(sd.length),
        straight_length=float(sd.straight_length),
        radius=float(sd.radius),
        radius_extremity=float(sd.radius_extremity),
        key_points=tuple(float(x) for x in sd.key_points),
        num_edges_collis=num,
    )


def get_collision_sampling(profile: DeviceProfile, x_local: float) -> float:
    """复现 WireRestShape::getCollisionSampling() 的步长。"""
    x_used = min(max(float(x_local) - EPS, 0.0), profile.length)
    if len(profile.num_edges_collis) != len(profile.key_points) - 1:
        # 与 C++ 一致：尺寸不匹配时回退到 length / n0
        n0 = profile.num_edges_collis[0] if profile.num_edges_collis else 20
        return profile.length / max(int(n0), 1)
    for i in range(1, len(profile.key_points)):
        if x_used < profile.key_points[i]:
            n = int(profile.num_edges_collis[i - 1])
            if n <= 0:
                return profile.length / 20.0
            return (profile.key_points[i] - profile.key_points[i - 1]) / n
    # 理论上不会到这里（x_used <= length）；与 C++ 的错误回退一致
    return profile.length / 20.0


def section_radius(profile: DeviceProfile, x_local: float) -> float:
    """局部材料坐标处的真实外半径。"""
    x = min(max(float(x_local), 0.0), profile.length)
    if x > profile.straight_length:
        return float(profile.radius_extremity)
    return float(profile.radius)


def _covering(profiles: Sequence[DeviceProfile], xtips: np.ndarray, x_abs: float):
    cover = []
    for j, p in enumerate(profiles):
        xb = xtips[j] - p.length
        if xb - 1e-9 <= x_abs <= xtips[j] + 1e-9:
            cover.append(j)
    return cover


def compute_collision_distribution(
    profiles: Sequence[DeviceProfile],
    xtips: Sequence[float],
) -> Dict[str, np.ndarray]:
    """重建 MultiAdaptiveBeamMapping 的碰撞点分布（诊断/半径更新用）。

    返回数组均为 proximal -> distal 顺序，与 CollisionDOFs 顺序一致。
    """
    xtips = np.asarray(xtips, dtype=float)
    n_inst = len(profiles)
    if n_inst == 0:
        raise ValueError("no profiles")
    num_seg = max(p.num_collision_segments for p in profiles)
    n_pts = num_seg + 1

    x_global = np.zeros(n_pts)
    x_local = np.zeros(n_pts)
    inst = np.full(n_pts, -1, dtype=int)
    r_local = np.zeros(n_pts)
    r_env = np.zeros(n_pts)

    x_abs = float(np.max(xtips))
    for k in range(n_pts - 1, -1, -1):
        cover = _covering(profiles, xtips, x_abs)
        if cover:
            step_j = int(min(cover))  # 与 C++ m_idInstrumentCurvAbsTable[node][0] 一致
        else:
            step_j = int(np.argmax(xtips))
        lx = x_abs - (xtips[step_j] - profiles[step_j].length)
        env = [section_radius(profiles[j], x_abs - (xtips[j] - profiles[j].length))
               for j in cover]
        if not env:
            env = [section_radius(profiles[step_j], lx)]
        dx = get_collision_sampling(profiles[step_j], lx)

        x_global[k] = x_abs
        x_local[k] = lx
        inst[k] = step_j
        r_local[k] = section_radius(profiles[step_j], lx)
        r_env[k] = float(max(env))

        x_abs = max(0.0, x_abs - dx)

    # 原数组已经是 proximal -> distal：索引 0 是近端（x_abs 最小），
    # 索引 n_pts-1 是远端尖端（x_abs = max xtip）。
    out = {
        "x_global": x_global,
        "x_local": x_local,
        "instrument": inst,
        "radius_local": r_local,
        "radius_envelope": r_env,
        "active": (x_global > 1e-9).astype(bool),
        "n_points": np.array([n_pts], dtype=int),
        "num_seg": np.array([num_seg], dtype=int),
    }
    return out


def envelope_radius_at(profiles: Sequence[DeviceProfile], xtips: Sequence[float],
                       x_abs: float) -> float:
    xs = np.asarray(xtips, dtype=float)
    cover = _covering(profiles, xs, x_abs)
    if not cover:
        j = int(np.argmax(xs))
        return section_radius(profiles[j], x_abs - (xs[j] - profiles[j].length))
    return float(max(section_radius(profiles[j], x_abs - (xs[j] - profiles[j].length))
                     for j in cover))


def envelope_radius_from_material(
    profiles: Sequence[DeviceProfile],
    x_point_list: Sequence[float],
    id_instrument: Sequence[int],
    xtips: Sequence[float],
) -> np.ndarray:
    """用 C++ 导出的真实材料坐标重建每个碰撞点的外半径（与 C++ 同一规则）。

    这是安全校验用的独立复算：输入全部来自 `DiagMultiAdaptiveBeamMapping`
    导出的 `xPointListOut / idInstrumentOut / xtipOut`，不依赖 Python 对
    BeamAdapter 碰撞点分布的再实现。双器械在器械切换边界处，控制器会改变
    最后一个点的位置；此时 Python 分布重建与真实 xPointList 可以不同，
    但“半径 ↔ 材料坐标”的一致性必须成立。
    """
    xpl = np.asarray(x_point_list, dtype=float).reshape(-1)
    ids = np.asarray(id_instrument, dtype=int).reshape(-1)
    xt = np.asarray(xtips, dtype=float).reshape(-1)
    if len(xpl) != len(ids):
        raise ValueError("xPointList 与 idInstrument 长度不一致")
    if len(xt) != len(profiles):
        raise ValueError("xtip 长度与器械数不一致")
    n = len(xpl)
    out = np.full(n, np.nan)
    found = np.zeros(n, dtype=bool)
    global_x = xpl + (xt[ids] - np.array([p.length for p in profiles])[ids])
    for k, p in enumerate(profiles):
        xb = xt[k] - p.length
        cover = (global_x >= xb - 1e-9) & (global_x <= xt[k] + 1e-9)
        lj = global_x - xb
        r = np.where(lj > p.straight_length, p.radius_extremity, p.radius)
        upd = cover & (~found | (r > out))
        out[upd] = r[upd]
        found |= cover
    if not np.all(found):
        idx = np.flatnonzero(~found)
        for i in idx:
            out[i] = section_radius(profiles[ids[i]], xpl[i])
    return out


def radius_jump_boundary_report(
    profiles: Sequence[DeviceProfile],
    xtips: Sequence[float],
    xpl: Sequence[float],
    ids: Sequence[int],
    radii: Sequence[float],
    tol: float = 1e-9,
) -> List[Dict]:
    """导管覆盖末端（半径突变）两侧的采样位置与半径一致性审计。

    - 边界由**实际外包络半径的跳变**确定，而不是 idInstrument（重叠区曲线归
      导丝，id 可以全程为 0）；
    - 两侧分别用各自覆盖器械的**局部 rest 坐标**独立复算半径；
    - 同时核对边界两侧的碰撞点步长与该点所属器械的 get_collision_sampling 一致；
    - 记录边界是否落在相邻两点之间、以及到导管远端 xtip 的距离。
    """
    xt = np.asarray(xtips, dtype=float).reshape(-1)
    xpl = np.asarray(xpl, dtype=float).reshape(-1)
    ids = np.asarray(ids, dtype=int).reshape(-1)
    radii = np.asarray(radii, dtype=float).reshape(-1)
    lengths = np.array([p.length for p in profiles], dtype=float)
    gm = xpl + (xt[ids] - lengths[ids])
    jumps = [k for k in range(1, len(radii))
             if abs(float(radii[k]) - float(radii[k - 1])) > tol]
    out: List[Dict] = []
    for k in jumps:
        def _cover(x):
            return [j for j in range(len(profiles))
                    if xt[j] - lengths[j] - 1e-9 <= x <= xt[j] + 1e-9]

        def _local_radius(j, x):
            return float(section_radius(profiles[j], x - (xt[j] - lengths[j])))

        cb, ca = _cover(gm[k - 1]), _cover(gm[k])
        rb = float(max(_local_radius(j, gm[k - 1]) for j in cb)) if cb else float("nan")
        ra = float(max(_local_radius(j, gm[k]) for j in ca)) if ca else float("nan")
        rec = {
            "index": int(k),
            "gm_before_mm": float(gm[k - 1]), "gm_after_mm": float(gm[k]),
            "id_before": int(ids[k - 1]), "id_after": int(ids[k]),
            "xpl_before_mm": float(xpl[k - 1]), "xpl_after_mm": float(xpl[k]),
            "cover_before": [int(j) for j in cb],
            "cover_after": [int(j) for j in ca],
            "local_before": {str(j): float(gm[k - 1] - (xt[j] - lengths[j]))
                             for j in range(len(profiles))},
            "local_after": {str(j): float(gm[k] - (xt[j] - lengths[j]))
                            for j in range(len(profiles))},
            "radius_before_mm": float(radii[k - 1]),
            "radius_after_mm": float(radii[k]),
            "radius_expected_before_mm": rb,
            "radius_expected_after_mm": ra,
            "step_before_mm": float(gm[k - 1] - gm[k - 2]) if k >= 2 else None,
            "step_after_mm": float(gm[k + 1] - gm[k]) if k + 1 < len(gm) else None,
            "expected_step_before_mm": float(get_collision_sampling(
                profiles[ids[k - 1]], xpl[k - 1])),
            "expected_step_after_mm": float(get_collision_sampling(
                profiles[ids[k]], xpl[k])),
        }
        rec["radius_consistent"] = bool(
            abs(rec["radius_before_mm"] - rb) <= 1e-9
            and abs(rec["radius_after_mm"] - ra) <= 1e-9)
        rec["step_consistent"] = bool(
            (rec["step_before_mm"] is None
             or abs(rec["step_before_mm"] - rec["expected_step_before_mm"]) <= 1e-6)
            and (rec["step_after_mm"] is None
                 or abs(rec["step_after_mm"] - rec["expected_step_after_mm"]) <= 1e-6))
        rec["boundary_inside_pair"] = bool(
            any(gm[k - 1] <= float(xt[j]) <= gm[k] + 1e-9
                for j in range(len(xt))))
        rec["distance_before_to_xtip_cath_mm"] = (
            float(xt[1] - gm[k - 1]) if len(xt) > 1 else None)
        rec["distance_after_to_xtip_cath_mm"] = (
            float(gm[k] - xt[1]) if len(xt) > 1 else None)
        out.append(rec)
    return out
