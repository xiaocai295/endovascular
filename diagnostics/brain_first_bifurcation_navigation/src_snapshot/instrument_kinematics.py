"""精确器械尖端 / 梁曲线重建（只读，不修改 SOFA / BeamAdapter）。

问题背景
--------
旧实现用 `CollisionDOFs` 的映射 ID 去判断“某台器械的尖端在哪”，当导丝领先
导管时，导管尖端落在两个碰撞点之间，按 ID 查不到点 → 返回 NaN。这是错的：
碰撞点映射只是离散采样，不能定义器械尖端是否存在。

本模块按 BeamAdapter 的真实算法独立复算尖端与梁曲线：

1. `WireBeamInterpolation` 暴露的 Data：
   - `curvAbsList`  每个梁的 [x0, x1]（器械自身 rest-shape 弧长坐标，0..length）
   - `edgeList`     每个梁在共享 DOF 链中的边号（node0=edge, node1=edge+1）
   - `lengthList`   每个梁的 rest 长度
   - `DOF0TransformNode0` / `DOF1TransformNode1`
        DOF 局部坐标系到梁局部坐标系的刚体偏移（Data 无法直接转 numpy，
        用 `getValueString()` 解析，精度 6 位有效数字，位置量级 1e-4 mm）
2. 复现 `BeamInterpolation::computeTransform2`：
       global_H_local0 = global_H_DOF0 * DOF0TransformNode0
       global_H_local1 = global_H_DOF1 * DOF1TransformNode1
3. 复现 `getControlPointsFromFrame` + `interpolatePointUsingSpline`：
       P0 = t0, P3 = t1
       P1 = P0 + R0 * x_hat * L/3
       P2 = P3 + R1 * (-x_hat) * L/3
       B(b) = (1-b)^3 P0 + 3b(1-b)^2 P1 + 3b^2(1-b) P2 + b^3 P3

比例验证（真实脑血管入口、单导丝、xtip=6.436 mm）：对全部 3002 个碰撞点按
`xPointList` 复算，与 `CollisionDOFs` 实际映射位置的最大偏差 2.1e-8 mm。

材料坐标约定
------------
- 控制器 `xtip_i` = 器械 i 的插入长度（mm）。
- 碰撞点 `xPointList` = 器械自身 rest-shape 弧长坐标（0=近端, length=远端）。
- 全局材料坐标 = xPointList + (xtip_i - length_i)。
- 器械尖端 = rest 坐标 length_i，全局材料坐标 xtip_i。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

_XHAT = np.array([1.0, 0.0, 0.0])


def parse_transform_data(data_obj, what: str) -> np.ndarray:
    """把 Rigid3d 向量的 Data 解析成 (M,7) [tx,ty,tz,qx,qy,qz,qw]。"""
    try:
        s = data_obj.getValueString()
    except Exception as exc:  # pragma: no cover - 运行时防御
        raise RuntimeError(f"{what}: 无法读取 Data 字符串: {type(exc).__name__}: {exc}")
    vals = np.fromstring(s, sep=" ", dtype=float)
    if vals.size == 0 or vals.size % 7 != 0:
        raise RuntimeError(f"{what}: Data 字符串长度 {vals.size} 不是 7 的整数倍")
    out = vals.reshape(-1, 7)
    if not np.all(np.isfinite(out)):
        raise RuntimeError(f"{what}: Data 含非有限值")
    qn = np.linalg.norm(out[:, 3:7], axis=1)
    if np.any(qn <= 0.0):
        raise RuntimeError(f"{what}: 存在零四元数")
    out[:, 3:7] /= qn[:, None]
    return out


def quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """旋转向量 v（支持批量 q: (...,4) 与 v: (...,3)）。"""
    q = np.asarray(q, dtype=float)
    v = np.asarray(v, dtype=float)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    vx, vy, vz = v[..., 0], v[..., 1], v[..., 2]
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return np.stack(
        [vx + w * tx + y * tz - z * ty,
         vy + w * ty + z * tx - x * tz,
         vz + w * tz + x * ty - y * tx],
        axis=-1,
    )


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    x1, y1, z1, w1 = [q1[..., i] for i in range(4)]
    x2, y2, z2, w2 = [q2[..., i] for i in range(4)]
    return np.stack(
        [w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
         w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
         w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
         w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2],
        axis=-1,
    )


def _normalize(v: np.ndarray, eps: float = 1e-12) -> np.ndarray:
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return v / np.maximum(n, eps)


@dataclass
class InterpTable:
    name: str
    rest_length: float
    curv_abs: np.ndarray      # (M,2) rest-shape 弧长区间
    edge_list: np.ndarray     # (M,) 共享 DOF 链中的边号
    length_list: np.ndarray   # (M,) 梁 rest 长度
    d0: np.ndarray            # (M,7) DOF0 -> 梁局部
    d1: np.ndarray            # (M,7) DOF1 -> 梁局部

    @property
    def n_beams(self) -> int:
        return len(self.length_list)

    def validate(self, allow_empty: bool = False) -> None:
        m = self.n_beams
        if m == 0:
            # 合法零插入：器械尚未进入共享梁，插值梁列表为空。
            # 是否有插入由调用方（tip_states）用 xtip 独立判定。
            if allow_empty:
                return
            raise RuntimeError(f"{self.name}: 插值梁列表为空")
        if self.curv_abs.shape != (m, 2) or self.d0.shape != (m, 7) or self.d1.shape != (m, 7):
            raise RuntimeError(
                f"{self.name}: 梁数据长度不一致 "
                f"curv={self.curv_abs.shape} d0={self.d0.shape} d1={self.d1.shape} m={m}")
        if not np.all(np.isfinite(self.curv_abs)) or not np.all(np.isfinite(self.length_list)):
            raise RuntimeError(f"{self.name}: 梁坐标/长度含非有限值")
        if np.any(self.length_list <= 0.0):
            raise RuntimeError(f"{self.name}: 存在非正梁长度")
        if np.any(np.diff(self.curv_abs[:, 0]) < -1e-9) or np.any(self.curv_abs[:, 1] <= self.curv_abs[:, 0]):
            raise RuntimeError(f"{self.name}: curvAbsList 非单调")
        if np.any(np.diff(self.edge_list) < 0):
            raise RuntimeError(f"{self.name}: edgeList 非单调")
        if self.curv_abs[-1, 1] > self.rest_length + 1e-6:
            raise RuntimeError(
                f"{self.name}: 梁末端 rest 坐标 {self.curv_abs[-1, 1]} 超过器械长度 {self.rest_length}")


class InstrumentKinematics:
    """按器械名持有插值表；`refresh()` 在梁数变化时重读 Data。

    注意：所有数据都来自 BeamAdapter 组件本身的 Data，不修改任何 SOFA 代码。
    """

    def __init__(self, instruments_node, profiles: Sequence):
        self.node = instruments_node
        self.profiles = list(profiles)
        self.tables: List[InterpTable] = []
        self._interp_objects = []
        for p in self.profiles:
            try:
                obj = getattr(instruments_node, f"Interpol_{p.name}")
            except AttributeError as exc:
                raise RuntimeError(
                    f"缺少 WireBeamInterpolation Interpol_{p.name}: {exc}")
            self._interp_objects.append(obj)
            self.tables.append(InterpTable(
                name=str(p.name),
                rest_length=float(p.length),
                curv_abs=np.zeros((0, 2)),
                edge_list=np.zeros(0, dtype=np.int64),
                length_list=np.zeros(0),
                d0=np.zeros((0, 7)),
                d1=np.zeros((0, 7)),
            ))
        self.n_rebuilds = 0
        self.last_refresh_error: Optional[str] = None
        # 零插入器械尖端定义：远端停在插入口
        self.insertion_point = np.zeros(3)
        self.insertion_direction = np.array([1.0, 0.0, 0.0])

    def set_insertion(self, point: Sequence[float], direction: Sequence[float]) -> None:
        p = np.asarray(point, dtype=float).reshape(-1)
        d = np.asarray(direction, dtype=float).reshape(-1)
        if p.shape != (3,) or d.shape != (3,):
            raise RuntimeError("插入点/方向维度非法")
        n = float(np.linalg.norm(d))
        if not np.isfinite(n) or n <= 0:
            raise RuntimeError("插入方向非法")
        self.insertion_point = p.copy()
        self.insertion_direction = d / n

    def refresh(self, force_strings: bool = False) -> None:
        for table, obj in zip(self.tables, self._interp_objects):
            try:
                curv = np.array(obj.curvAbsList.value, dtype=float).reshape(-1, 2)
                edges = np.array(obj.edgeList.value, dtype=np.int64).reshape(-1)
                lengths = np.array(obj.lengthList.value, dtype=float).reshape(-1)
            except Exception as exc:
                raise RuntimeError(
                    f"{table.name}: 读取 curvAbsList/edgeList/lengthList 失败: "
                    f"{type(exc).__name__}: {exc}")
            m = len(lengths)
            need_strings = (
                m > 0
                and (force_strings or m != table.n_beams or len(table.d0) != m)
            )
            if need_strings:
                table.d0 = parse_transform_data(obj.DOF0TransformNode0, f"{table.name}.DOF0TransformNode0")
                table.d1 = parse_transform_data(obj.DOF1TransformNode1, f"{table.name}.DOF1TransformNode1")
                self.n_rebuilds += 1
            elif m == 0:
                table.d0 = np.zeros((0, 7))
                table.d1 = np.zeros((0, 7))
            table.curv_abs = curv
            table.edge_list = edges
            table.length_list = lengths
            table.validate(allow_empty=True)
        self.last_refresh_error = None

    # ------------------------------------------------------------------ 采样
    def _beam_for(self, dev: int, x_rest: float) -> Tuple[int, float, InterpTable]:
        table = self.tables[dev]
        x = float(np.clip(x_rest, 0.0, table.rest_length))
        idx = int(np.searchsorted(table.curv_abs[:, 1], x, side="left"))
        idx = min(idx, table.n_beams - 1)
        x0, x1 = table.curv_abs[idx]
        bary = float(np.clip((x - x0) / max(x1 - x0, 1e-12), 0.0, 1.0))
        return idx, bary, table

    def _frames(self, dev: int, beam: int, dofs: np.ndarray):
        table = self.tables[dev]
        node0 = int(table.edge_list[beam])
        node1 = node0 + 1
        if node1 >= len(dofs):
            raise RuntimeError(
                f"{table.name}: 梁 {beam} 引用 DOF {node1} 超出 {len(dofs)}")
        t0 = dofs[node0]
        t1 = dofs[node1]
        d0 = table.d0[beam]
        d1 = table.d1[beam]
        g0t = t0[:3] + quat_rotate(t0[3:7], d0[:3])
        g0q = quat_mul(t0[3:7], d0[3:7])
        g1t = t1[:3] + quat_rotate(t1[3:7], d1[:3])
        g1q = quat_mul(t1[3:7], d1[3:7])
        return g0t, g0q, g1t, g1q, float(table.length_list[beam])

    def control_points(self, dev: int, x_rest: float, dofs: np.ndarray):
        """返回该 rest 坐标所在梁的 4 个 Bezier 控制点 (4,3)。"""
        beam, _, _ = self._beam_for(dev, x_rest)
        g0t, g0q, g1t, g1q, L = self._frames(dev, beam, dofs)
        p0 = g0t
        p3 = g1t
        p1 = p0 + quat_rotate(g0q, _XHAT) * (L / 3.0)
        p2 = p3 - quat_rotate(g1q, _XHAT) * (L / 3.0)
        return np.stack([p0, p1, p2, p3], axis=0), L, beam

    def control_points_sub(self, dev: int, x_rest_a: float, x_rest_b: float,
                           dofs: np.ndarray):
        """梁在 rest 区间 [x_a, x_b] 上的子曲线控制点 (4,3)。

        注意：不能用整根梁的控制点去估计两个相邻碰撞点之间弦的偏差——
        整根梁的控制点可能在梁的远端，距该短弦可达 0.5 mm 以上。必须在
        Bezier 参数区间 [b_a, b_b] 上做 de Casteljau 细分，只用子曲线的
        控制点。
        """
        beam_a, ba, table = self._beam_for(dev, x_rest_a)
        beam_b, bb, _ = self._beam_for(dev, x_rest_b)
        cp_full, L, _ = self.control_points(dev, x_rest_a, dofs)
        if beam_a == beam_b:
            b0, b1 = (ba, bb) if ba <= bb else (bb, ba)
            return _sub_bezier(cp_full, b0, b1), L, beam_a
        # 跨梁：必须按材料坐标方向取“区间内部”，不能取补集
        cp_full_b, Lb, _ = self.control_points(dev, x_rest_b, dofs)
        cps = []
        if float(x_rest_a) <= float(x_rest_b):
            if ba < 1.0:
                cps.append(_sub_bezier(cp_full, ba, 1.0))
            if bb > 0.0:
                cps.append(_sub_bezier(cp_full_b, 0.0, bb))
        else:
            if ba > 0.0:
                cps.append(_sub_bezier(cp_full, 0.0, ba))
            if bb < 1.0:
                cps.append(_sub_bezier(cp_full_b, bb, 1.0))
        return cps, (L, Lb), (beam_a, beam_b)

    def sample(self, dev: int, x_rest: float, dofs: np.ndarray):
        """返回 (position, unit_tangent, beam, bary, L)。"""
        beam, bary, _ = self._beam_for(dev, x_rest)
        cp, L, _ = self.control_points(dev, x_rest, dofs)
        p0, p1, p2, p3 = cp
        b = bary
        pos = ((1 - b) ** 3) * p0 + 3 * b * (1 - b) ** 2 * p1 \
            + 3 * b * b * (1 - b) * p2 + (b ** 3) * p3
        tan = 3 * (1 - b) ** 2 * (p1 - p0) + 6 * (1 - b) * b * (p2 - p1) \
            + 3 * b * b * (p3 - p2)
        n = np.linalg.norm(tan)
        if n <= 1e-12:
            raise RuntimeError(f"{self.tables[dev].name}: 尖端切向退化")
        return pos, tan / n, beam, bary, L

    def tip(self, dev: int, xtip: float, dofs: np.ndarray):
        """器械尖端：rest 坐标 = length；要求 0 <= xtip <= length。

        零插入（器械无共享梁）是合法状态：尖端定义在插入口，切向取插入方向。
        只要 xtip > 0 却没有梁，就是映射异常，必须失败。
        """
        table = self.tables[dev]
        x = float(xtip)
        if not np.isfinite(x) or x < -1e-9 or x > table.rest_length + 1e-6:
            raise RuntimeError(
                f"{table.name}: xtip={x} 超出 [0,{table.rest_length}]")
        if table.n_beams == 0:
            if x > 1e-9:
                raise RuntimeError(
                    f"{table.name}: xtip={x} 已插入但插值梁列表为空")
            return (self.insertion_point.copy(), self.insertion_direction.copy(),
                    -1, 0.0, 0.0)
        return self.sample(dev, table.rest_length, dofs)

    def tip_states(self, xtips: Sequence[float], dofs: np.ndarray) -> List[Dict]:
        out = []
        tips = []
        for i, x in enumerate(xtips):
            pos, tan, beam, bary, L = self.tip(i, float(x), dofs)
            tips.append((pos, tan))
            out.append({
                "device": self.tables[i].name,
                "inserted_length_mm": float(x),
                "rest_tip_coordinate_mm": float(self.tables[i].rest_length),
                "tip_pos_mm": np.asarray(pos, float).tolist(),
                "tip_tangent": np.asarray(tan, float).tolist(),
                "beam": int(beam),
                "bary": float(bary),
                "beam_rest_length_mm": float(L),
                "zero_insertion": bool(self.tables[i].n_beams == 0),
                "tip_definition": ("insertion_point" if self.tables[i].n_beams == 0
                                   else "beam_interpolation"),
            })
        if len(tips) >= 2:
            p0, p1 = tips[0][0], tips[1][0]
            out[0]["material_protrusion_vs_1_mm"] = float(xtips[0] - xtips[1])
            out[1]["material_protrusion_vs_0_mm"] = float(xtips[1] - xtips[0])
            dist = float(np.linalg.norm(p0 - p1))
            out[0]["tip_spatial_distance_mm"] = dist
            out[1]["tip_spatial_distance_mm"] = dist
        return out

    def curve_samples(self, dev: int, x_rest_a: float, x_rest_b: float,
                      dofs: np.ndarray, n_sub: int):
        """沿真实 Bezier 曲线采样 rest 区间 [x_a, x_b] 的内部点。

        返回 (positions (>=0,3), material_coords (>=0,))。采样点在材料坐标上
        等距（i/n_sub, i=1..n_sub-1），用于连续实体间隙检查。同梁时用
        de Casteljau 子曲线 + 向量化 Bernstein 计算，跨梁时逐点求值。
        """
        xa = float(x_rest_a)
        xb = float(x_rest_b)
        n_sub = int(max(2, n_sub))
        if abs(xb - xa) < 1e-12:
            return np.zeros((0, 3)), np.zeros(0)
        fracs = np.arange(1, n_sub) / float(n_sub)
        ms = xa + fracs * (xb - xa)
        beam_a, ba, _ = self._beam_for(dev, xa)
        beam_b, bb, _ = self._beam_for(dev, xb)
        beam_min = min(beam_a, beam_b)
        beam_max = max(beam_a, beam_b)
        if beam_min == beam_max:
            cp, _, _ = self.control_points(dev, xa, dofs)
            b = ba + fracs * (bb - ba)
            b = np.clip(b, 0.0, 1.0)
            pos = (((1 - b) ** 3)[:, None] * cp[0][None, :]
                   + (3 * b * (1 - b) ** 2)[:, None] * cp[1][None, :]
                   + (3 * b * b * (1 - b))[:, None] * cp[2][None, :]
                   + (b ** 3)[:, None] * cp[3][None, :])
            return pos, ms
        out = []
        for m in ms:
            p, _, _, _, _ = self.sample(dev, float(m), dofs)
            out.append(p)
        return np.asarray(out, float), ms

    # ------------------------------------------------- 连续实体间隙辅助
    def chord_deviation_bound(self, dev: int, x_rest_a: float, x_rest_b: float,
                              dofs: np.ndarray, p_a: np.ndarray, p_b: np.ndarray) -> float:
        """相邻两碰撞点之间梁曲线相对弦的最大偏移上界。

        子曲线完全位于其 4 个控制点的凸包内，因此曲线到弦的距离不超过
        子曲线控制点（P1/P2）到弦的最大距离。用整根梁的控制点会严重高估
        （控制点可能在 0.5 mm 之外），必须先在材料参数区间上细分。
        """
        out = self.control_points_sub(dev, x_rest_a, x_rest_b, dofs)
        cps = out[0]
        if isinstance(cps, np.ndarray):
            cps = [cps]
        h = 0.0
        for cp in cps:
            for p in (cp[1], cp[2]):
                d = _point_segment_distance(p, p_a, p_b)
                if d > h:
                    h = float(d)
        return h


def _sub_bezier(cp: np.ndarray, t0: float, t1: float) -> np.ndarray:
    """返回三次 Bezier 在 [t0,t1] 上的子曲线控制点（de Casteljau 细分）。"""
    t0 = float(np.clip(t0, 0.0, 1.0))
    t1 = float(np.clip(t1, 0.0, 1.0))
    if t1 < t0:
        t0, t1 = t1, t0
    if t1 - t0 < 1e-12:
        p = _bezier_point(cp, t0)
        return np.stack([p, p, p, p], axis=0)
    left, right = _split_bezier(cp, t0)
    if t0 >= 1.0:
        p = cp[3]
        return np.stack([p, p, p, p], axis=0)
    u = (t1 - t0) / max(1.0 - t0, 1e-12)
    sub, _ = _split_bezier(right, u)
    return sub


def _split_bezier(cp: np.ndarray, t: float):
    p0, p1, p2, p3 = cp
    p01 = p0 + t * (p1 - p0)
    p12 = p1 + t * (p2 - p1)
    p23 = p2 + t * (p3 - p2)
    p012 = p01 + t * (p12 - p01)
    p123 = p12 + t * (p23 - p12)
    p0123 = p012 + t * (p123 - p012)
    left = np.stack([p0, p01, p012, p0123], axis=0)
    right = np.stack([p0123, p123, p23, p3], axis=0)
    return left, right


def _bezier_point(cp: np.ndarray, t: float) -> np.ndarray:
    p0, p1, p2, p3 = cp
    b = float(t)
    return (((1 - b) ** 3) * p0 + 3 * b * (1 - b) ** 2 * p1
            + 3 * b * b * (1 - b) * p2 + (b ** 3) * p3)


def _point_segment_distance(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    L2 = float(np.dot(ab, ab))
    if L2 <= 1e-18:
        return float(np.linalg.norm(p - a))
    t = float(np.clip(np.dot(p - a, ab) / L2, 0.0, 1.0))
    q = a + t * ab
    return float(np.linalg.norm(p - q))
