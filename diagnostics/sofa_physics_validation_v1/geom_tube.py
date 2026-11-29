"""已知管腔几何：平面中心线 + 等半径圆管三角网格。

只用于 diagnostics/sofa_physics_validation_v1 的物理一致性验证，
不参与原始脑血管训练/仿真，不修改任何 stEVE/SOFA 源码。

坐标/单位：mm，右手系。中心线位于 xy 平面，z=0。
"""
from __future__ import annotations

import math
from typing import Iterable, List, Sequence, Tuple

import numpy as np


def make_centerline(
    segments: Sequence[Tuple],
    ds: float = 0.2,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """按线段/圆弧生成平面中心线。

    segments:
        ("line", length)            沿当前方向直线
        ("arc", radius, angle_deg)  在当前平面内左转（正角）圆弧
    返回 (points (N,3), tangents (N,3), s (N,))。
    """
    pts: List[np.ndarray] = [np.zeros(3)]
    tans: List[np.ndarray] = [np.array([1.0, 0.0, 0.0])]
    s_vals: List[float] = [0.0]

    p = np.zeros(3)
    d = np.array([1.0, 0.0, 0.0])
    s = 0.0

    for seg in segments:
        if seg[0] == "line":
            length = float(seg[1])
            n = max(int(math.ceil(length / ds)), 1)
            for k in range(1, n + 1):
                p = p + d * (length / n)
                s += length / n
                pts.append(p.copy())
                tans.append(d.copy())
                s_vals.append(s)
        elif seg[0] == "arc":
            radius = float(seg[1])
            angle = math.radians(float(seg[2]))
            arc_len = abs(angle) * radius
            n = max(int(math.ceil(arc_len / ds)), 1)
            # 左转：圆心在左法向 n_left = (-dy, dx, 0)
            left = np.array([-d[1], d[0], 0.0])
            center = p + left * radius * (1.0 if angle >= 0 else -1.0)
            # 起始半径向量
            r0 = p - center
            for k in range(1, n + 1):
                a = angle * k / n
                ca, sa = math.cos(a), math.sin(a)
                # 绕 z 轴旋转
                r = np.array(
                    [r0[0] * ca - r0[1] * sa, r0[0] * sa + r0[1] * ca, 0.0]
                )
                p = center + r
                d = np.array([-math.sin(math.atan2(r[1], r[0])),
                              math.cos(math.atan2(r[1], r[0])), 0.0])
                if angle < 0:
                    d = -d
                s += arc_len / n
                pts.append(p.copy())
                tans.append(d.copy())
                s_vals.append(s)
        else:
            raise ValueError(f"unknown segment {seg[0]!r}")

    return np.asarray(pts), np.asarray(tans), np.asarray(s_vals)


def make_tube_mesh(
    centerline: np.ndarray,
    tangents: np.ndarray,
    radius: float,
    n_circ: int = 64,
    inward: bool = True,
) -> Tuple[np.ndarray, np.ndarray]:
    """生成管腔表面三角网格。返回 (vertices (M,3), faces (F,3))。

    inward=True 时面片法向指向管腔内部（与脑血管碰撞网格一致）。
    """
    m = len(centerline)
    # 平面中心线：固定 n=(0,0,1) 作为环向参考，避免 parallel transport 漂移
    z = np.array([0.0, 0.0, 1.0])
    theta = np.linspace(0.0, 2.0 * math.pi, n_circ, endpoint=False)
    verts = np.zeros((m, n_circ, 3))
    for i in range(m):
        t = tangents[i]
        n = np.cross(z, t)  # 平面内左法向
        n /= max(np.linalg.norm(n), 1e-12)
        for j, a in enumerate(theta):
            verts[i, j] = centerline[i] + radius * (
                math.cos(a) * n + math.sin(a) * z
            )
    verts = verts.reshape(-1, 3)

    faces: List[Tuple[int, int, int]] = []
    for i in range(m - 1):
        for j in range(n_circ):
            j2 = (j + 1) % n_circ
            a = i * n_circ + j
            b = i * n_circ + j2
            c = (i + 1) * n_circ + j2
            d = (i + 1) * n_circ + j
            if inward:
                # 外法向为 (a,b,c)/(a,c,d) 时，翻转为内法向
                faces.append((a, c, b))
                faces.append((a, d, c))
            else:
                faces.append((a, b, c))
                faces.append((a, c, d))
    return verts, np.asarray(faces, dtype=np.int64)


def write_obj(path: str, vertices: np.ndarray, faces: np.ndarray) -> None:
    with open(path, "w", encoding="utf-8") as f:
        for v in vertices:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for tri in faces:
            f.write(f"f {tri[0] + 1} {tri[1] + 1} {tri[2] + 1}\n")


def closest_point_on_polyline(points: np.ndarray, query: np.ndarray):
    """返回每个 query 到折线最近点的距离与最近点。"""
    a = points[:-1]
    b = points[1:]
    ab = b - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    q = np.asarray(query, dtype=float)
    out_d = np.empty(len(q))
    out_p = np.zeros((len(q), 3))
    for i, p in enumerate(q):
        ap = p[None, :] - a
        t = np.clip(np.einsum("ij,ij->i", ap, ab) / den, 0.0, 1.0)
        proj = a + t[:, None] * ab
        d = np.linalg.norm(proj - p[None, :], axis=1)
        k = int(np.argmin(d))
        out_d[i] = d[k]
        out_p[i] = proj[k]
    return out_d, out_p


def project_to_polyline_s(points: np.ndarray, polyline: np.ndarray):
    """返回 (弧长坐标 s, 到折线距离 d, 段内参数 t, 段索引 k)。

    s 按折线累计弧长计算；t 被截断到 [0,1]，因此超出端点的查询会得到
    s=0 或 s=总长。调用方需自行用 s 的边界排除端外点。
    """
    a = polyline[:-1]
    b = polyline[1:]
    ab = b - a
    seg_len = np.linalg.norm(ab, axis=1)
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    s_cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    q = np.asarray(points, dtype=float)
    m = len(q)
    out_s = np.empty(m)
    out_d = np.empty(m)
    out_t = np.empty(m)
    out_k = np.empty(m, dtype=int)
    for i, p in enumerate(q):
        ap = p[None, :] - a
        t = np.clip(np.einsum("ij,ij->i", ap, ab) / den, 0.0, 1.0)
        proj = a + t[:, None] * ab
        d = np.linalg.norm(proj - p[None, :], axis=1)
        k = int(np.argmin(d))
        out_s[i] = s_cum[k] + t[k] * seg_len[k]
        out_d[i] = d[k]
        out_t[i] = t[k]
        out_k[i] = k
    return out_s, out_d, out_t, out_k


def tube_clearance(points: np.ndarray, centerline: np.ndarray, radius: float):
    """到管腔表面的有符号间隙（腔内为正，mm）。"""
    d, _ = closest_point_on_polyline(centerline, np.asarray(points, dtype=float))
    return radius - d


def polyline_chord_penetration(
    points: np.ndarray,
    centerline: np.ndarray,
    radius: float,
    samples_per_seg: int = 21,
):
    """碰撞点折线（弦）相对管腔表面的最大穿透深度（正值 = 穿出管腔）。

    仅对点间直线段采样；用于量化 Point-only 碰撞对梁段中部的遗漏。
    """
    p = np.asarray(points, dtype=float)
    worst = 0.0
    worst_xy = None
    for i in range(len(p) - 1):
        ts = np.linspace(0.0, 1.0, samples_per_seg)
        seg = p[i][None, :] * (1 - ts[:, None]) + p[i + 1][None, :] * ts[:, None]
        c = tube_clearance(seg, centerline, radius)
        k = int(np.argmin(c))
        if -c[k] > worst:
            worst = float(-c[k])
            worst_xy = seg[k]
    return worst, worst_xy
