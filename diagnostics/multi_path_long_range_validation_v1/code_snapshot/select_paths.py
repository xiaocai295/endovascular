"""多路径长程双器械导航验证 v1 —— 离线路径筛选与任务规格生成（只读资产）。

不触碰物理环境、不启动 SOFA。只读取：
- `data/ica_paths/brain_ca_dfr/{manifest.json, brain_branch_*_smoothed.npy}`
- `repositories/stEVE_bench/data/cerebrovascular/branches.json`（中心线拓扑）
- `repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj`（碰撞网格）

产出：
- `path_candidates.json`：26 条 CA-DFR 路径的全部可比指标（长度、曲率、净空、
  管腔半径、分叉数、与 branch_131 的共干比例等）；
- `tasks/task_*.json`：被选中路径的冻结任务规格（参考路径 + 真实拓扑分叉 +
  竞争分支 + 到达判据 + 预算），供 `runner_mp.py` 直接读取；
- `PATH_SELECTION.md`：选择依据与逐条固定记录。

拓扑口径（全部由几何决定，不按名字猜）：
1. 路线：把平滑参考路径逐点投到 branches.json 的全部 157 条中心线，取最近者作
   标签，合并 <1.0 mm 的抖动段；
2. 分叉：相邻路线分支 A→B 的端点若在 1.5 mm 内属于同一端点簇，该簇即分叉；
   分叉点取 B（目标/出口支）在该簇的端点；簇内除 A、B 之外的成员为竞争分支；
3. 分叉弧长：把分叉点连续投影到参考路径（线段投影，非顶点吸附），同时记录
   投影横向偏差，用于确认参考路径确实经过该分叉。
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

ENDO = Path(__file__).resolve().parents[2]
DIAG = Path(__file__).resolve().parent
MANIFEST = ENDO / "data/ica_paths/brain_ca_dfr/manifest.json"
BRANCHES = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
COLLISION_OBJ = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"

# ---- 冻结的筛选规则（运行前一次性确定，事后不调整）----
MAX_OVERLAP_WITH_B131 = 0.80     # 与 branch_131 的共干比例上限（避免三条路线几乎重合）
LEN_WINDOW = (90.0, 130.0)       # 建议长度区间（不是强制）
N_JUNC_MIN = 2                   # 至少两个主要分叉
WIRE_RADIUS_MM = 0.1015
CATH_RADIUS_MM = 0.25
TIP_B_SAGITTA_MM = 1.0 * (1.0 - np.cos(np.radians(72.0)))   # B 型尖端自由横向占用 0.691 mm
ARRIVAL = {"radius_mm": 2.0, "arc_back_mm": 2.0, "lateral_max_mm": 1.0}

# 三条必做/选做任务的角色定义（路径本身由下面的规则从数据中挑，不硬编码名字）
ROLES = {
    "A": "90–120 mm 普通长程：多弯道 + 至少两个主要分叉，远端拓扑不同于 branch_131",
    "B": "90–130 mm 复杂长程：分叉数量最多、含历史已知困难分叉，远端拓扑与 A 不同",
    "C": "90–130 mm 高曲率/窄管腔长程：连续弯曲或管腔最窄，作为额外挑战",
    "REG": "v5 成功基线回归：新入口 + 冻结控制器，前若干步与 v5 逐位对照",
}


# --------------------------------------------------------------------- 几何
def arc_lengths(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def tangents(p):
    u = np.diff(p, axis=0)
    u /= np.maximum(np.linalg.norm(u, axis=1)[:, None], 1e-12)
    return np.vstack([u, u[-1]])


def curvature(p, s):
    t = tangents(p)
    k = np.zeros(len(p))
    if len(p) > 2:
        du = t[2:] - t[:-2]
        li = (np.diff(s)[1:] + np.diff(s)[:-1]) / 2.0
        k[1:-1] = np.linalg.norm(du, axis=1) / (2.0 * np.maximum(li, 1e-9))
        k[0], k[-1] = k[1], k[-2]
    return k


def seg_dist(points, p):
    """点到折线的连续距离、最近段、段内参数、投影点。"""
    A, B = points[:-1], points[1:]
    ab = B - A
    L2 = np.einsum("ij,ij->i", ab, ab)
    ap = np.asarray(p, float)[None, :] - A
    t = np.clip(np.where(L2 > 1e-18, np.einsum("ij,ij->i", ap, ab)
                        / np.maximum(L2, 1e-18), 0.0), 0.0, 1.0)
    q = A + t[:, None] * ab
    d = np.linalg.norm(np.asarray(p, float)[None, :] - q, axis=1)
    k = int(np.argmin(d))
    return float(d[k]), k, float(t[k]), q[k]


def project_on_path(P, s, p):
    d, k, t, q = seg_dist(P, p)
    return float(s[k] + t * (s[k + 1] - s[k])), d, k, t, q


def oriented_dir(P, junction, n_pts=3):
    """分支从分叉点出发的方向（取分叉侧 n_pts 个点的弦）。"""
    d0 = np.linalg.norm(P[0] - junction)
    d1 = np.linalg.norm(P[-1] - junction)
    seq = P if d0 <= d1 else P[::-1]
    k = int(min(n_pts, len(seq) - 1))
    v = seq[k] - seq[0]
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros(3)


# --------------------------------------------------------------------- 资产
def load_manifest():
    return {e["branch"]: e for e in json.loads(MANIFEST.read_text())["paths"]}


def load_branches():
    data = json.loads(BRANCHES.read_text())["branches"]
    lines = {b["name"]: np.asarray(b["coordinates"], float) for b in data}
    radii = {b["name"]: np.asarray(b["radii"], float) for b in data}
    meta = {b["name"]: b for b in data}
    return lines, radii, meta


def endpoint_clusters(lines, tol=1.5):
    """端点聚类：两条中心线端点相距 < tol 视为同一分叉节点。"""
    ends = []
    for n, P in lines.items():
        ends.append((n, 0, P[0]))
        ends.append((n, 1, P[-1]))
    lab = np.full(len(ends), -1, int)
    cid = 0
    for i in range(len(ends)):
        if lab[i] >= 0:
            continue
        stack = [i]
        lab[i] = cid
        while stack:
            k = stack.pop()
            for j in range(len(ends)):
                if lab[j] < 0 and np.linalg.norm(ends[j][2] - ends[k][2]) < tol:
                    lab[j] = cid
                    stack.append(j)
        cid += 1
    members = {}
    for i, (n, e, p) in enumerate(ends):
        members.setdefault(int(lab[i]), []).append(n)
    return lab, ends, members, cid


def read_obj_vertices_faces(path):
    verts, faces = [], []
    with open(path, encoding="utf-8", errors="ignore") as fh:
        for line in fh:
            if line.startswith("v "):
                p = line.split()
                verts.append((float(p[1]), float(p[2]), float(p[3])))
            elif line.startswith("f "):
                idx = []
                for tok in line.split()[1:]:
                    i = int(tok.split("/")[0])
                    idx.append(i - 1 if i > 0 else len(verts) + i)
                if len(idx) == 3:
                    faces.append(idx)
    return np.asarray(verts, np.float64), np.asarray(faces, np.int64)


def build_locator(V, F):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    pd = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.ascontiguousarray(V, np.float32), deep=True))
    pd.SetPoints(pts)
    arr = np.empty((len(F), 4), np.int64)
    arr[:, 0] = 3
    arr[:, 1:] = F
    ca = vtk.vtkCellArray()
    ca.SetCells(len(F), numpy_to_vtkIdTypeArray(arr.ravel(), deep=True))
    pd.SetPolys(ca)
    loc = vtk.vtkStaticCellLocator()
    loc.SetDataSet(pd)
    loc.BuildLocator()
    return loc


def surface_distances(loc, P):
    import vtk
    cpp = [0.0, 0.0, 0.0]
    cid = vtk.reference(0)
    sid = vtk.reference(0)
    d2 = vtk.reference(0.0)
    out = np.empty(len(P))
    for i, p in enumerate(P):
        cpp[0] = cpp[1] = cpp[2] = 0.0
        loc.FindClosestPoint(p, cpp, cid, sid, d2)
        out[i] = float(np.sqrt(float(d2)))
    return out


# --------------------------------------------------------------------- 路线
def densify(P, step=0.1):
    """把中心线按弧长重采样到固定步长（只用于最近分支查询）。"""
    s = arc_lengths(P)
    if s[-1] <= 1e-9:
        return P.copy(), np.zeros(len(P))
    n = int(np.ceil(s[-1] / step)) + 1
    ss = np.linspace(0.0, s[-1], n)
    out = np.stack([np.interp(ss, s, P[:, k]) for k in range(3)], axis=1)
    return out, ss


def label_route(P, lines, min_run_mm=1.0):
    """逐点最近中心线标签（KD-tree，0.1 mm 加密）→ 合并短抖动 → 连续区段。"""
    from scipy.spatial import cKDTree
    names = sorted(lines)
    trees, dens = {}, {}
    for n in names:
        d, ss = densify(lines[n])
        dens[n] = (d, ss)
        trees[n] = cKDTree(d)
    D = np.empty((len(names), len(P)))
    for i, n in enumerate(names):
        D[i] = trees[n].query(P)[0]
    lab = np.array(names, dtype=object)[np.argmin(D, axis=0)]
    dmin = D.min(axis=0)
    s = arc_lengths(P)
    runs = []
    i0 = 0
    for i in range(1, len(lab) + 1):
        if i == len(lab) or lab[i] != lab[i0]:
            runs.append([str(lab[i0]), float(s[i0]), float(s[min(i, len(s) - 1)]),
                         float(dmin[i0:i].max())])
            i0 = i
    # 合并 <min_run 的抖动段到前一段（首段则并入后一段）
    merged = []
    for r in runs:
        if r[2] - r[1] < min_run_mm:
            if merged:
                merged[-1][2] = r[2]
                merged[-1][3] = max(merged[-1][3], r[3])
                continue
            if runs.index(r) + 1 < len(runs):
                continue
        if merged and merged[-1][0] == r[0]:
            merged[-1][2] = r[2]
            merged[-1][3] = max(merged[-1][3], r[3])
            continue
        merged.append(list(r))
    # 去掉因抖动产生的“回到前一段”的中间段
    out = []
    for r in merged:
        if out and len(out) >= 2 and r[0] == out[-2][0]:
            out[-1][2] = r[2]
            out[-1][3] = max(out[-1][3], r[3])
            continue
        out.append(r)
    return out


def junctions_from_route(P, s, route_names, lines, lab, ends, members, cluster_count):
    """相邻路线分支的共享端点簇 → 分叉（目标支端点优先作分叉点）。"""
    out = []
    for a, b in zip(route_names[:-1], route_names[1:]):
        best = None
        for i, (n1, e1, p1) in enumerate(ends):
            if n1 != a:
                continue
            for j, (n2, e2, p2) in enumerate(ends):
                if n2 != b:
                    continue
                if lab[i] != lab[j]:
                    continue
                d = float(np.linalg.norm(p1 - p2))
                if best is None or d < best[0]:
                    best = (d, p1, p2, int(lab[i]), (n2, e2))
        if best is None:
            continue
        d, p1, p2, c, (nb, eb) = best
        # 分叉点取**入射支**端点：与 v5 冻结 path_spec 的 J1/J2/J3 口径完全一致
        # （J1=b1[-1]、J2=b155[0]、J3=b154[0]），便于 branch_131 回归逐位对照。
        jp = p1
        arc, lat, k, t, q = project_on_path(P, s, jp)
        arc_b, lat_b, _, _, _ = project_on_path(P, s, p2)
        others = sorted(set(members[c]) - {a, b})
        dir_in = oriented_dir(lines[a], jp)
        dir_out = oriented_dir(lines[b], jp)
        comp = []
        for o in others:
            dc = oriented_dir(lines[o], jp)
            ang = float(np.degrees(np.arccos(np.clip(np.dot(dir_out, dc), -1, 1))))
            ang_in = float(np.degrees(np.arccos(np.clip(np.dot(dir_in, dc), -1, 1))))
            comp.append({"branch": o, "angle_vs_target_deg": ang,
                         "angle_vs_incoming_deg": ang_in})
        comp.sort(key=lambda r: r["angle_vs_target_deg"])
        out.append({
            "arc_on_reference_mm": float(arc),
            "point_mm": np.asarray(jp, float).tolist(),
            "outgoing_endpoint_mm": np.asarray(p2, float).tolist(),
            "arc_of_outgoing_endpoint_mm": float(arc_b),
            "incoming_branch": a, "outgoing_branch": b,
            "cluster": int(c),
            "cluster_members": sorted(set(members[c])),
            "reference_lateral_at_arc_mm": float(lat),
            "endpoint_gap_mm": float(d),
            "turn_to_target_deg": float(np.degrees(np.arccos(
                np.clip(np.dot(dir_in, dir_out), -1, 1)))),
            "competitors": comp,
            "primary_competitor": comp[0]["branch"] if comp else None,
        })
    return out


def lumen_radius_along(P, route_runs, lines, radii):
    """沿路径（按路线区段）取最近中心线点的半径（KD-tree，0.1 mm 加密）。"""
    from scipy.spatial import cKDTree
    trees = {}
    rs = np.full(len(P), np.nan)
    for run in route_runs:
        n = run[0]
        d, ss = densify(lines[n])
        trees[n] = (cKDTree(d), d, ss)
    best_d = np.full(len(P), np.inf)
    for n, (tree, d, ss) in trees.items():
        dist = tree.query(P)[0]
        m = dist < best_d
        if not np.any(m):
            continue
        best_d[m] = dist[m]
        # 最近加密点 → 插值半径
        idx = tree.query(P[m])[1]
        rr = radii[n]
        s_b = arc_lengths(lines[n])
        pos = ss[idx]
        rs[m] = np.interp(pos, s_b, rr)
    return rs


def overlap_fraction(P, other, tol=0.3):
    """参考路径采样点中，距另一条参考路径 < tol mm 的比例。"""
    from scipy.spatial import cKDTree
    d, _ = densify(other)
    dist = cKDTree(d).query(P)[0]
    return float(np.mean(dist < tol))


def metrics_for(branch, man, lines, radii, meta, loc, ref131=None):
    e = man[branch]
    path_file = ENDO / e["out"]
    sha = hashlib.sha256(path_file.read_bytes()).hexdigest()
    P = np.load(path_file).astype(np.float64)
    if str(e.get("units")) == "m":
        P = P * 1000.0
    s = arc_lengths(P)
    kap = curvature(P, s)
    runs = label_route(P, lines)
    route_names = [r[0] for r in runs]
    lab, ends, members, ncl = endpoint_clusters(lines)
    junc = junctions_from_route(P, s, route_names, lines, lab, ends, members, ncl)
    lum = lumen_radius_along(P, runs, lines, radii)
    dist = surface_distances(loc, P)
    route_only = [(r[0], r[1], r[2]) for r in runs[1:]] if len(runs) > 1 else []
    m_after = np.array([any(a <= x <= b for _, a, b in route_only) for x in s])
    return {
        "branch": branch,
        "path_file": str(path_file.relative_to(ENDO)),
        "path_sha256": sha,
        "manifest_sha256": e.get("sha256"),
        "sha_match": bool(sha == e.get("sha256")),
        "status": e.get("status"),
        "units_in_file": e.get("units"),
        "n_points": int(len(P)),
        "length_mm": float(s[-1]),
        "start_mm": P[0].tolist(),
        "end_mm": P[-1].tolist(),
        "goal_mm": e["goal_mm"],
        "route": route_names,
        "route_runs": [{"branch": r[0], "s0": r[1], "s1": r[2],
                        "max_lateral_mm": r[3]} for r in runs],
        "n_junctions": len(junc),
        "junctions": junc,
        "kappa_max_1_per_mm": float(kap.max()),
        "kappa_p95_1_per_mm": float(np.percentile(kap, 95)),
        "kappa_p50_1_per_mm": float(np.percentile(kap, 50)),
        "kappa_max_after_first_junction": (float(kap[m_after].max())
                                           if m_after.any() else None),
        "frac_len_kappa_gt_0p8": float(np.mean(kap > 0.8)),
        "frac_len_kappa_gt_1p2": float(np.mean(kap > 1.2)),
        "wall_clearance_min_mm": float(dist.min()),
        "wall_clearance_at_s_mm": float(s[int(np.argmin(dist))]),
        "wall_clearance_p05_mm": float(np.percentile(dist, 5)),
        "wire_geometric_margin_mm": float(dist.min() - WIRE_RADIUS_MM),
        "cath_geometric_margin_mm": float(dist.min() - CATH_RADIUS_MM),
        "lumen_radius_min_mm": float(np.nanmin(lum)),
        "lumen_radius_p05_mm": float(np.nanpercentile(lum, 5)),
        "lumen_radius_at_goal_mm": float(lum[-1]),
        "manifest_kappa_p95": e.get("kappa_p95_1_per_mm"),
        "manifest_kappa_max": e.get("kappa_max_1_per_mm"),
        "manifest_wall_min_collision_mm": e.get("wall_min_collision_mm"),
        "manifest_physical_feasible": e.get("physical_feasible"),
        "overlap_with_b131_frac": (float(overlap_fraction(P, ref131))
                                   if ref131 is not None else None),
        "target_branch_len_mm": float(meta[branch].get("length_mm", np.nan)),
        "target_branch_radius_min_mm": float(meta[branch].get("radius_min_mm", np.nan)),
        "target_branch_radius_mean_mm": float(meta[branch].get("radius_mean_mm", np.nan)),
        "target_branch_type": meta[branch].get("branch_type"),
    }


def select(cands):
    """按冻结规则挑 A/B/C 三条（规则在正式运行前写死，不看运行结果调整）。

    - A（必做）：长度 90–120 mm、2–4 个主要分叉、与 branch_131 拓扑相异
      （共干比例 ≤0.70）；同等条件下取远端管腔最窄者（更具挑战）。
    - B（必做）：长度 90–130 mm、与 branch_131 相异（≤0.70）；分叉数最多，
      同分叉数取更长者。
    - C（额外挑战）：与 A、B 不重合（两两共干 ≤0.65）；在“曲率 p95 排名 +
      目标支管腔半径排名”之和最小者（即最弯或最窄）。C 允许与 branch_131
      共干（作为“越过既有成功终点继续前进”的受控延伸任务），但必须记录。
    """
    ok = [c for c in cands if c["n_junctions"] >= N_JUNC_MIN
          and LEN_WINDOW[0] <= c["length_mm"] <= LEN_WINDOW[1]
          and c["sha_match"] and c["status"] == "ok"
          and c["overlap_with_b131_frac"] is not None]
    distinct = [c for c in ok if c["overlap_with_b131_frac"] <= 0.70]

    def key_ov(a, b):
        return a["overlap_with_b131_frac"]  # 由 build 时补充 pairwise 结果

    a_pool = [c for c in distinct
              if 2 <= c["n_junctions"] <= 4 and c["length_mm"] <= 120.0]
    A = sorted(a_pool, key=lambda c: (c["target_branch_radius_mean_mm"],
                                      -c["n_junctions"]))[0]
    b_pool = [c for c in distinct if c["branch"] != A["branch"]]
    B = sorted(b_pool, key=lambda c: (-c["n_junctions"], -c["length_mm"]))[0]
    c_pool = [c for c in ok if c["branch"] not in (A["branch"], B["branch"])
              and c["pairwise_overlap"].get(A["branch"], 1.0) <= 0.65
              and c["pairwise_overlap"].get(B["branch"], 1.0) <= 0.65]
    rk = {c["branch"]: i for i, c in enumerate(
        sorted(c_pool, key=lambda c: -c["kappa_p95_1_per_mm"]))}
    rk2 = {c["branch"]: i for i, c in enumerate(
        sorted(c_pool, key=lambda c: c["target_branch_radius_mean_mm"]))}
    C = sorted(c_pool, key=lambda c: (rk[c["branch"]] + rk2[c["branch"]],
                                      -c["kappa_p95_1_per_mm"]))[0]
    return {"A": A, "B": B, "C": C}, ok


def key_of(name):
    return name.replace("brain_branch_", "b")


def build_task(role, c, lines, meta, man):
    route = [r["branch"] for r in c["route_runs"]]
    juncs = c["junctions"]
    jchecks = []
    for i, j in enumerate(juncs):
        tgt = key_of(j["outgoing_branch"])
        sib = key_of(j["primary_competitor"]) if j["primary_competitor"] else None
        jchecks.append({"name": f"J{i + 1}", "arc": j["arc_on_reference_mm"],
                        "target": tgt, "sibling": sib,
                        "incoming": key_of(j["incoming_branch"]),
                        "competitors": [key_of(x["branch"]) for x in j["competitors"]]})
    branch_names = []
    for r in route:
        if r not in branch_names:
            branch_names.append(r)
    for j in juncs:
        for m in j["cluster_members"]:
            if m not in branch_names:
                branch_names.append(m)
    # 目标支远端节点上的竞争分支（到达判据的拓扑证据需要）
    lab, ends, members, _ = endpoint_clusters(lines)
    tgt = route[-1]
    goal_arc = c["length_mm"]
    goal_comp = []
    for i, (n, e, p) in enumerate(ends):
        if n != tgt:
            continue
        d_end = float(np.linalg.norm(p - np.asarray(c["end_mm"], float)))
        if d_end > 1.5:
            continue
        for m in members[int(lab[i])]:
            if m != tgt and m not in branch_names:
                branch_names.append(m)
            if m != tgt:
                goal_comp.append(m)
    n_steps = int(np.ceil(c["length_mm"] / 0.30)) + 60
    checkpoints = [float(x) for x in range(10, int(c["length_mm"]) - 2, 10)]
    checkpoints += [float(c["length_mm"] - 3.0), float(c["length_mm"] - 2.0),
                    float(c["length_mm"] - 1.0)]
    return {
        "schema": "multi_path_long_range_task_v1",
        "role": role,
        "role_definition": ROLES[role],
        "task_id": f"{role}_branch_{tgt.replace('brain_branch_', '')}",
        "reference_path": {
            "branch": tgt,
            "file": c["path_file"],
            "units": c["units_in_file"],
            "sha256": c["path_sha256"],
            "n_points": c["n_points"],
            "length_mm": c["length_mm"],
            "start_mm": c["start_mm"],
            "end_mm": c["end_mm"],
            "goal_mm": c["goal_mm"],
        },
        "route": route,
        "junctions": [{
            "name": f"J{i + 1}",
            "arc_on_reference_mm": j["arc_on_reference_mm"],
            "point_mm": j["point_mm"],
            "incoming_branch": j["incoming_branch"],
            "outgoing_branch": j["outgoing_branch"],
            "competitors": [x["branch"] for x in j["competitors"]],
            "primary_competitor": j["primary_competitor"],
            "turn_to_target_deg": j["turn_to_target_deg"],
            "competitor_angles_deg": {x["branch"]: x["angle_vs_target_deg"]
                                      for x in j["competitors"]},
            "reference_lateral_at_arc_mm": j["reference_lateral_at_arc_mm"],
        } for i, j in enumerate(juncs)],
        "junction_checks": jchecks,
        "branch_set": branch_names,
        "goal_adjacent_branches": sorted(set(goal_comp)),
        "arrival": {
            **ARRIVAL,
            "target_branch": tgt,
            "topology_required": True,
            "topology_rule": ("当步最近分支必须为目标支；目标支到尖端的距离必须比"
                              "目标区任意竞争分支至少小 0.20 mm；横向偏差按参考路径口径"),
        },
        "passage_limits": {
            "wire_radius_mm": WIRE_RADIUS_MM,
            "cath_radius_mm": CATH_RADIUS_MM,
            "tip_B_free_sagitta_mm": float(TIP_B_SAGITTA_MM),
            "lumen_radius_min_mm": c["lumen_radius_min_mm"],
            "wall_clearance_min_mm": c["wall_clearance_min_mm"],
            "wire_geometric_margin_mm": c["wire_geometric_margin_mm"],
            "cath_geometric_margin_mm": c["cath_geometric_margin_mm"],
            "kappa_max_1_per_mm": c["kappa_max_1_per_mm"],
            "note": ("净空为参考中心线到 181848 面碰撞网格的最近表面距离；"
                     "器械可通行余量 = 净空 − 器械半径；曲率上限由 2 自由度 B 型"
                     "尖端与梁模型共同决定，本轮不修改。"),
        },
        "budget": {
            "max_nav_steps": int(n_steps),
            "max_wall_min": 470.0,
            "rule": "max_nav_steps = ceil(L/0.30)+60；max_wall_min 与 v5 相同（470）",
            "checkpoint_arcs_mm": checkpoints,
        },
        "controller": {
            "carina_roll": 0, "carina_v": 1.5, "creep_v": 1.2,
            "v_open": 7.0, "v_open_max_s": 57.0, "v_open_kappa": 0.85,
            "endgame_from": 80.0, "endgame_exposure_min": 10.0,
            "endgame_cath_max_v": 3.0, "ego_push_v": 2.6, "ego_push_v_hi": 2.8,
            "ego_max_cycles": 16,
            "note": ("全部沿用 v5 实际生效值，三条路径统一、不逐路径调参；"
                     "v_open_max_s=57 与 endgame_from_s=80 是历史路径依赖的绝对弧长，"
                     "本轮保持原值以保证与 v5 的可比性，并在报告中标注该限制"),
        },
        "selection_metrics": {k: c[k] for k in (
            "length_mm", "n_junctions", "route", "kappa_max_1_per_mm",
            "kappa_p95_1_per_mm", "kappa_max_after_first_junction",
            "frac_len_kappa_gt_0p8", "wall_clearance_min_mm", "lumen_radius_min_mm",
            "overlap_with_b131_frac", "target_branch_radius_mean_mm",
            "manifest_kappa_p95", "manifest_wall_min_collision_mm")},
    }


def main():
    man = load_manifest()
    lines, radii, meta = load_branches()
    V, F = read_obj_vertices_faces(COLLISION_OBJ)
    loc = build_locator(V, F)
    ref131 = np.load(ENDO / man["brain_branch_131"]["out"]).astype(np.float64) * 1000.0
    print(f"collision mesh: {len(V)} verts / {len(F)} faces")

    cands = []
    paths = {}
    for b in sorted(man):
        c = metrics_for(b, man, lines, radii, meta, loc, ref131=ref131)
        cands.append(c)
        paths[b] = np.load(ENDO / man[b]["out"]).astype(np.float64) * 1000.0
        print(f"{b:20s} L={c['length_mm']:7.2f} junc={c['n_junctions']} "
              f"k95={c['kappa_p95_1_per_mm']:5.2f} kmax={c['kappa_max_1_per_mm']:5.2f} "
              f"wall={c['wall_clearance_min_mm']:6.3f} "
              f"rmin={c['lumen_radius_min_mm']:5.3f} "
              f"ov131={c['overlap_with_b131_frac']:.2f} "
              f"route={'->'.join(key_of(x) for x in c['route'])}")

    # ---- 两两共干比例（只对候选池计算，用于排除三条几乎重合的路线）----
    pool_names = [c["branch"] for c in cands
                  if c["n_junctions"] >= N_JUNC_MIN
                  and LEN_WINDOW[0] <= c["length_mm"] <= LEN_WINDOW[1]]
    for c in cands:
        c["pairwise_overlap"] = {}
    for i, a in enumerate(pool_names):
        for b in pool_names[i + 1:]:
            f = overlap_fraction(paths[a], paths[b])
            for c in cands:
                if c["branch"] == a:
                    c["pairwise_overlap"][b] = f
                elif c["branch"] == b:
                    c["pairwise_overlap"][a] = f

    (DIAG / "path_candidates.json").write_text(
        json.dumps({"criteria": {
            "len_window_mm": list(LEN_WINDOW), "n_junctions_min": N_JUNC_MIN,
            "distinct_from_b131_max_overlap": 0.70,
            "pairwise_max_overlap": 0.65,
            "wire_radius_mm": WIRE_RADIUS_MM, "cath_radius_mm": CATH_RADIUS_MM,
            "overlap_definition": "参考路径采样点距另一条参考路径 <0.3 mm 的比例",
            "roles": ROLES}, "paths": cands},
            ensure_ascii=False, indent=1), encoding="utf-8")

    chosen, pool = select(cands)
    by = {c["branch"]: c for c in cands}
    for role in ("A", "B", "C"):
        c = chosen[role]
        task = build_task(role, c, lines, meta, man)
        d = DIAG / "tasks"
        d.mkdir(exist_ok=True)
        (d / f"task_{role}_branch_{c['branch'].replace('brain_branch_', '')}.json").write_text(
            json.dumps(task, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"[select] {role}: {c['branch']} L={c['length_mm']:.2f} "
              f"junc={c['n_junctions']} route={'->'.join(key_of(x) for x in c['route'])}")
    # ---- branch_131 回归任务（同一套生成器，用于确认新入口未破坏 v5 成功配置）----
    reg = build_task("REG", by["brain_branch_131"], lines, meta, man)
    reg["role_definition"] = "v5 成功基线回归：新入口 + 冻结控制器，前若干步与 v5 逐位对照"
    (DIAG / "tasks" / "task_REG_branch_131.json").write_text(
        json.dumps(reg, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[select] REG: brain_branch_131 junc="
          f"{[(j['name'], round(j['arc_on_reference_mm'], 4)) for j in reg['junctions']]}")
    print("[select] pool size:", len(pool))


if __name__ == "__main__":
    main()
