"""A12 / T1：局部 SDF 构建 + 精度 + 三角网格 vs 距离场 的接触覆盖对照。

三部分：
  1) 局部 SDF（自建精确有符号距离，写 SOFA .raw，float64）在 0.05/0.02/0.01 mm
     三个分辨率下的精度：与真实三角面精确距离比较（误差、符号错误、梯度角误差）。
  2) 覆盖对照：在真实失败点邻域取三类最近特征（面内/棱中/顶点），把探针球心沿
     外法向放到 r+gap 处，逐 gap 读取"是否生成接触"。
     - 三角网格后端：LocalMinDistance（Tri+Line+Point）
     - 距离场后端：RigidDistanceGridCollisionModel + DiscreteIntersection
  3) 体素/内存/构建时间统计，用于判断全脑尺度可行性。

探针用强弹簧固定，只做**检测**判读（不依赖接触响应稳定性）。
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parents[1] / "results"
SCN = Path(__file__).resolve().parents[1] / "scenes"
OUT.mkdir(parents=True, exist_ok=True)
SCN.mkdir(parents=True, exist_ok=True)
MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
R = 0.1015
CD = 0.02
ALARM = 0.5
P0 = np.array([79.53726083, 109.96447016, 35.94227689])


def load_obj(path):
    v, f = [], []
    with open(path) as fh:
        for line in fh:
            if line.startswith("v "):
                p = line.split()
                v.append((float(p[1]), float(p[2]), float(p[3])))
            elif line.startswith("f "):
                idx = [int(t.split("/")[0]) - 1 for t in line.split()[1:]]
                if len(idx) == 3:
                    f.append(idx)
    return np.asarray(v, dtype=np.float64), np.asarray(f, dtype=np.int64)


def cpt(P, A, B, C):
    AB = B - A; AC = C - A; AP = P - A
    d1 = AB @ AP; d2 = AC @ AP
    if d1 <= 0 and d2 <= 0:
        return A
    BP = P - B; d3 = AB @ BP; d4 = AC @ BP
    if d3 >= 0 and d4 <= d3:
        return B
    vc = d1 * d4 - d3 * d2
    if vc <= 0 <= d1 and d3 <= 0:
        return A + AB * (d1 / (d1 - d3))
    CP = P - C; d5 = AB @ CP; d6 = AC @ CP
    if d6 >= 0 and d5 <= d6:
        return C
    vb = d5 * d2 - d1 * d6
    if vb <= 0 <= d2 and d6 <= 0:
        return A + AC * (d2 / (d2 - d6))
    va = d3 * d6 - d5 * d4
    if va <= 0 and (d4 - d3) >= 0 and (d5 - d6) >= 0:
        return B + (C - B) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))
    den = 1.0 / (va + vb + vc)
    return A + AB * (vb * den) + AC * (vc * den)


class Surface:
    """精确的有符号最近距离（正号 = 管腔内）。"""

    def __init__(self, V, F):
        self.V, self.F = V, F
        tri = V[F]
        self.tri = tri
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        self.fn = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-30)
        self.tree = cKDTree(tri.mean(axis=1))

    def closest(self, P, k=0.8):
        P = np.asarray(P, float)
        best = (np.inf, None, None)
        for t in self.tree.query_ball_point(P, k):
            tp = self.tri[t]
            cp = cpt(P, tp[0], tp[1], tp[2])
            d = float(np.linalg.norm(cp - P))
            if d < best[0]:
                best = (d, int(t), cp)
        return best

    def signed(self, P):
        """返回 (signed_distance, normal_into_lumen, tri_index, closest_point)"""
        d, t, cp = self.closest(P)
        if t is None:
            return (np.inf, None, None, None)
        n = self.fn[t].copy()          # 该网格法向指向管腔
        s = float(np.dot(n, P - cp))
        return (d if s >= 0 else -d, n, t, cp)


def build_local_raw(surf: Surface, center, half, h, path):
    """在 center±half 的立方体内，按节点计算精确有符号距离，写 SOFA .raw（float64）。"""
    n = int(round(2 * half / h)) + 1
    xs = np.linspace(center[0] - half, center[0] + half, n)
    ys = np.linspace(center[1] - half, center[1] + half, n)
    zs = np.linspace(center[2] - half, center[2] + half, n)
    Z, Y, X = np.meshgrid(zs, ys, xs, indexing="ij")
    pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], axis=1)
    t0 = time.time()
    # 先批量取最近三角形（KD 查询，向量化），再对每个点的少数候选做精确投影
    dist, idx = surf.tree.query(pts, k=6)
    out = np.full(len(pts), np.inf)
    for j in range(idx.shape[1]):
        t = idx[:, j]
        trip = surf.tri[t]                      # (N,3,3)
        # 对每个点和它的第 j 近三角形做精确最近点（向量化近似：用三角面平面投影+夹紧）
        A = trip[:, 0]; B = trip[:, 1]; C = trip[:, 2]
        AB = B - A; AC = C - A; AP = pts - A
        d1 = np.einsum("ij,ij->i", AB, AP)
        d2 = np.einsum("ij,ij->i", AC, AP)
        BP = pts - B
        d3 = np.einsum("ij,ij->i", AB, BP)
        d4 = np.einsum("ij,ij->i", AC, BP)
        CP = pts - C
        d5 = np.einsum("ij,ij->i", AB, CP)
        d6 = np.einsum("ij,ij->i", AC, CP)
        vc = d1 * d4 - d3 * d2
        vb = d5 * d2 - d1 * d6
        va = d3 * d6 - d5 * d4
        den = va + vb + vc
        den = np.where(np.abs(den) < 1e-30, 1e-30, den)
        v = vb / den
        w = vc / den
        Q = A + AB * v[:, None] + AC * w[:, None]
        # 边界夹紧：分别处理 6 个区域
        Q = np.where(((d1 <= 0) & (d2 <= 0))[:, None], A, Q)
        Q = np.where(((d3 >= 0) & (d4 <= d3))[:, None], B, Q)
        edge_c = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
        Q = np.where(edge_c[:, None], A + AB * (d1 / np.maximum(d1 - d3, 1e-30))[:, None], Q)
        Q = np.where(((d6 >= 0) & (d5 <= d6))[:, None], C, Q)
        edge_a = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
        Q = np.where(edge_a[:, None], A + AC * (d2 / np.maximum(d2 - d6, 1e-30))[:, None], Q)
        edge_b = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)
        e = np.maximum((d4 - d3) + (d5 - d6), 1e-30)
        Q = np.where(edge_b[:, None], B + (C - B) * ((d4 - d3) / e)[:, None], Q)
        d = np.linalg.norm(pts - Q, axis=1)
        out = np.minimum(out, d)
    # 符号：用最近三角形的平面侧（向量化；与真最近点符号等价，除极少数凹角）
    t_near = idx[:, 0]
    nn = surf.fn[t_near]
    A = surf.tri[t_near][:, 0]
    s = np.einsum("ij,ij->i", nn, pts - A)
    signed = np.where(s >= 0, out, -out)
    d = signed.reshape(n, n, n).astype(np.float64)
    d.tofile(path)
    return {"n": n, "bytes": int(d.size * 8), "build_s": time.time() - t0,
            "shape": list(d.shape)}


def interp_grid(d, center, half, p):
    """复现 SOFA DistanceGrid::interp（三线性）。"""
    nz, ny, nx = d.shape
    h = 2 * half / (nx - 1)
    fx = (p[0] - (center[0] - half)) / h
    fy = (p[1] - (center[1] - half)) / h
    fz = (p[2] - (center[2] - half)) / h
    if not (0 <= fx <= nx - 1 and 0 <= fy <= ny - 1 and 0 <= fz <= nz - 1):
        return None
    i, j, k = int(np.floor(fx)), int(np.floor(fy)), int(np.floor(fz))
    i = min(i, nx - 2); j = min(j, ny - 2); k = min(k, nz - 2)
    tx, ty, tz = fx - i, fy - j, fz - k

    def l(a, b, t):
        return a * (1 - t) + b * t

    c00 = l(d[k, j, i], d[k, j, i + 1], tx)
    c10 = l(d[k, j + 1, i], d[k, j + 1, i + 1], tx)
    c01 = l(d[k + 1, j, i], d[k + 1, j, i + 1], tx)
    c11 = l(d[k + 1, j + 1, i], d[k + 1, j + 1, i + 1], tx)
    return l(l(c00, c10, ty), l(c01, c11, ty), tz)


def grad_grid(d, center, half, p):
    nz, ny, nx = d.shape
    h = 2 * half / (nx - 1)
    e = 1e-6
    vals = []
    for axis in range(3):
        pp = np.array(p, float); pm = np.array(p, float)
        pp[axis] += e; pm[axis] -= e
        a = interp_grid(d, center, half, pp)
        b = interp_grid(d, center, half, pm)
        vals.append((a - b) / (2 * e) if (a is not None and b is not None) else np.nan)
    g = np.asarray(vals)
    nn = np.linalg.norm(g)
    return g / nn if nn > 0 else g


def pick_features(surf: Surface, anchor, tri_interior=4499, vertex=3196):
    """返回三类特征的 (接触点 q, 指向管腔的法向 n)。"""
    feats = {}
    # 面内
    tp = surf.tri[tri_interior]
    q = cpt(anchor, tp[0], tp[1], tp[2])
    feats["interior"] = (q, surf.fn[tri_interior].copy())
    # 顶点
    q = surf.V[vertex].copy()
    d, t, cp = surf.closest(q + 1e-4 * np.array([0.3, 0.2, 0.9]))
    feats["vertex"] = (q, surf.fn[t].copy() if t is not None else np.array([0, 0, 1.0]))
    # 棱中点：找离 anchor 最近的、且两端点都在 0.35mm 内的棱
    cand = surf.tree.query_ball_point(anchor, 0.5)
    best = None
    for t in cand:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            ia, ib = surf.F[t][a], surf.F[t][b]
            qq = 0.5 * (surf.V[ia] + surf.V[ib])
            dd = np.linalg.norm(qq - anchor)
            if best is None or dd < best[0]:
                n = surf.fn[t].copy()
                best = (dd, qq, n, int(ia), int(ib), int(t))
    feats["edge"] = (best[1], best[2])
    feats["_edge_info"] = {"tri": best[5], "v0": best[3], "v1": best[4], "dist_to_anchor": best[0]}
    return feats


def probe_contacts(scene, ball, listener_name, n_steps=1):
    import Sofa
    for _ in range(n_steps):
        Sofa.Simulation.animate(scene, 0.003)
    return len(scene.getObject(listener_name).getContactPoints())


def triangle_backend(surf, q, nrm, gap, channels=("triangle", "line", "point")):
    import Sofa
    root = Sofa.Core.Node("root")
    root.gravity = [0, 0, 0]
    root.dt = 0.003
    root.addObject("FreeMotionAnimationLoop")
    root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("LocalMinDistance", contactDistance=CD, alarmDistance=ALARM, angleCone=0.02,
                   name="intersection")
    root.addObject("DefaultContactManager", response="PenalityContactForceField")
    ves = root.addChild("vessel")
    ves.addObject("MeshObjLoader", filename=str(MESH), flipNormals=False, name="meshLoader")
    ves.addObject("MeshTopology", position="@meshLoader.position",
                  triangles="@meshLoader.triangles")
    ves.addObject("MechanicalObject", name="dofs", src="@meshLoader")
    tri = ves.addObject("TriangleCollisionModel", moving=False, simulated=False,
                        name="vessel_triangles")
    if "line" in channels:
        ves.addObject("LineCollisionModel", moving=False, simulated=False, name="vessel_lines")
    if "point" in channels:
        ves.addObject("PointCollisionModel", moving=False, simulated=False, name="vessel_points")
    pr = root.addChild("probe")
    pr.addObject("EulerImplicitSolver")
    pr.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    c = q + nrm * (R + gap)
    mo = pr.addObject("MechanicalObject", name="dofs", template="Vec3d",
                      position=[list(map(float, c))], velocity=[[0.0, 0.0, 0.0]])
    pr.addObject("UniformMass", totalMass=1e-3)
    pr.addObject("RestShapeSpringsForceField", points=[0], stiffness=1e3, angularStiffness=0.0)
    ball = pr.addObject("SphereCollisionModel", name="ball", listRadius=[R], proximity=0.0,
                        group=1)
    root.addObject("ContactListener", name="cl", collisionModel1=tri.getLinkPath(),
                   collisionModel2=ball.getLinkPath())
    Sofa.Simulation.init(root)
    n = probe_contacts(root, ball, "cl")
    Sofa.Simulation.unload(root)
    return n


def sdf_backend(surf, q, nrm, gap, raw, n_grid, center, half):
    import Sofa
    root = Sofa.Core.Node("root")
    root.gravity = [0, 0, 0]
    root.dt = 0.003
    root.addObject("RequiredPlugin", pluginName="SofaDistanceGrid")
    root.addObject("DefaultAnimationLoop")
    root.addObject("DefaultPipeline", draw="0", depth="6", verbose="0")
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("DiscreteIntersection", name="intersection")
    root.addObject("DefaultContactManager", response="PenalityContactForceField")
    ves = root.addChild("vessel")
    ves.addObject("MechanicalObject", name="dofs", template="Rigid3d",
                  position=[[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]])
    dg = ves.addObject("RigidDistanceGridCollisionModel", name="grid",
                       fileRigidDistanceGrid=str(raw), nx=n_grid, ny=n_grid, nz=n_grid,
                       box=[list(center - half), list(center + half)], scale="1.0",
                       usePoints="0", proximity="0.0", moving=False, simulated=False)
    pr = root.addChild("probe")
    pr.addObject("EulerImplicitSolver")
    pr.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixd")
    c = q + nrm * (R + gap)
    mo = pr.addObject("MechanicalObject", name="dofs", template="Vec3d",
                      position=[list(map(float, c))], velocity=[[0.0, 0.0, 0.0]])
    pr.addObject("UniformMass", totalMass=1e-3)
    pr.addObject("RestShapeSpringsForceField", points=[0], stiffness=1e3, angularStiffness=0.0)
    ball = pr.addObject("SphereCollisionModel", name="ball", listRadius=[R], proximity=0.0,
                        group=1)
    root.addObject("ContactListener", name="cl", collisionModel1=dg.getLinkPath(),
                   collisionModel2=ball.getLinkPath())
    Sofa.Simulation.init(root)
    n = probe_contacts(root, ball, "cl")
    Sofa.Simulation.unload(root)
    return n


def main():
    import Sofa
    import SofaRuntime
    for p in ("Sofa.Component.AnimationLoop", "Sofa.Component.Collision.Detection.Algorithm",
              "Sofa.Component.Collision.Detection.Intersection",
              "Sofa.Component.Collision.Response.Contact", "Sofa.Component.Collision.Geometry",
              "Sofa.Component.Constraint.Lagrangian.Correction",
              "Sofa.Component.Constraint.Lagrangian.Solver", "Sofa.Component.LinearSolver.Direct",
              "Sofa.Component.ODESolver.Backward", "Sofa.Component.IO.Mesh",
              "Sofa.Component.Topology.Mapping", "Sofa.Component.Topology.Container.Constant",
              "Sofa.Component.StateContainer", "Sofa.Component.Mass"):
        SofaRuntime.importPlugin(p)
    SofaRuntime.importPlugin("SofaDistanceGrid")

    V, F = load_obj(MESH)
    surf = Surface(V, F)
    report = {}

    # ---------- 1) 局部 SDF 精度 ----------
    center = P0.copy()
    half = 0.6
    acc = []
    rng = np.random.default_rng(0)
    # 近壁测试点：在表面附近 0.02~0.3 mm 内随机取样
    tsel = surf.tree.query_ball_point(center, 0.9)
    for h in (0.05, 0.02, 0.01):
        n = int(round(2 * half / h)) + 1
        raw = SCN / f"a12_local_{int(h*1000):03d}um.raw"
        info = build_local_raw(surf, center, half, h, raw)
        d = np.fromfile(raw, dtype=np.float64).reshape(info["shape"])
        errs, sign_err, gang = [], 0, []
        for _ in range(400):
            t = int(rng.choice(tsel))
            tp = surf.tri[t]
            # 在三角形内随机取一点
            u, v = rng.random(2)
            if u + v > 1:
                u, v = 1 - u, 1 - v
            q = tp[0] + (tp[1] - tp[0]) * u + (tp[2] - tp[0]) * v
            off = rng.uniform(0.02, 0.30)
            nrm = surf.fn[t]
            p = q + nrm * off
            val = interp_grid(d, center, half, p)
            if val is None:
                continue
            errs.append(val - off)
            if val < 0:
                sign_err += 1
            g = grad_grid(d, center, half, p)
            c = float(np.clip(np.dot(g, nrm), -1, 1))
            gang.append(float(np.degrees(np.arccos(c))))
        errs = np.asarray(errs); gang = np.asarray(gang)
        acc.append({
            "resolution_mm": h, "n_grid": info["n"], "bytes": info["bytes"],
            "build_s": round(info["build_s"], 2),
            "n_test": int(len(errs)),
            "err_mean_mm": float(errs.mean()), "err_median_mm": float(np.median(errs)),
            "err_p95_abs_mm": float(np.percentile(np.abs(errs), 95)),
            "err_max_abs_mm": float(np.abs(errs).max()),
            "sign_errors": int(sign_err),
            "grad_angle_mean_deg": float(gang.mean()),
            "grad_angle_p95_deg": float(np.percentile(gang, 95)),
            "grad_angle_max_deg": float(gang.max()),
        })
        print("SDF", json.dumps(acc[-1], ensure_ascii=False))
    report["sdf_accuracy"] = acc

    # ---------- 2) 覆盖对照 ----------
    feats = pick_features(surf, P0)
    report["features"] = {k: (v[0].tolist() if hasattr(v[0], "tolist") else v)
                          for k, v in feats.items() if not k.startswith("_")}
    report["edge_info"] = feats.get("_edge_info")
    print("features:", {k: np.round(v[0], 4).tolist() for k, v in feats.items()
                        if not k.startswith("_")})

    raw001 = SCN / "a12_local_020um.raw"
    n001 = int(round(2 * half / 0.02)) + 1
    gaps = [0.05, 0.03, 0.019, 0.0, -0.03, -0.09]
    cov = {}
    for fname in ("interior", "edge", "vertex"):
        q, nrm = feats[fname]
        row = {}
        for gap in gaps:
            nt = triangle_backend(surf, q, nrm, gap, channels=("triangle",))
            ntl = triangle_backend(surf, q, nrm, gap, channels=("triangle", "line", "point"))
            ns = sdf_backend(surf, q, nrm, gap, raw001, n001, center, half)
            row[f"{gap:+.3f}"] = {"triangle_only": nt, "tri_line_point": ntl, "sdf": ns}
        cov[fname] = row
        print(fname, json.dumps(row, ensure_ascii=False))
    report["coverage"] = cov

    # ---------- 3) 全脑尺度统计 ----------
    lo, hi = V.min(axis=0), V.max(axis=0)
    ext = hi - lo
    scale = {}
    for h in (0.2, 0.1, 0.05, 0.02):
        nvox = int(np.prod(np.ceil(ext / h) + 1))
        scale[f"{h}"] = {"n_voxels": nvox, "bytes_float64": nvox * 8,
                         "GiB": nvox * 8 / 2**30}
    report["global_scale"] = {"bbox_min": lo.tolist(), "bbox_max": hi.tolist(),
                              "extent_mm": ext.tolist(), "table": scale}
    print("global scale:", json.dumps(scale, indent=1))

    (OUT / "a12_sdf_vs_triangle.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print("written", OUT / "a12_sdf_vs_triangle.json")


if __name__ == "__main__":
    main()
