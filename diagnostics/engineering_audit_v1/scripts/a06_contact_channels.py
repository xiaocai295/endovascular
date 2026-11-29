"""A06: 用 SOFA v23.06 LocalMinDistance 的**精确公式**离线判定失败帧的三条接触通道。

通道（均来自 LocalMinDistance.cpp @ v23.06）：
  T : Triangle( vessel ) - Sphere( instrument )   —— 需要球心在三角面平面上的投影落在三角形内部
  L : Line( vessel )     - Sphere( instrument )   —— 需要球心在棱段上的投影落在段内部 (alpha in (0,1))
  P : Point( vessel )    - Sphere( instrument )   —— 无投影约束，只用顶点法向锥过滤

目的：定量说明“当前只有 T/L 两通道时失败帧为何无约束；补上 P 通道后同一状态是否立刻有约束”。
"""
from __future__ import annotations

import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path(__file__).resolve().parents[3]
OBJ = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
FRAMES = ENDO / "diagnostics/brain_first_bifurcation_navigation/results/round5_fix_full/failure_frames.npz"

R = 0.1015
CD = 0.02
ALARM = 0.5
ANGLE_CONE = 0.02
CONE_FACTOR = 0.5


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


def main():
    V, F = load_obj(OBJ)
    tri = V[F]
    fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    fn = fn / np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-30)

    # 顶点邻域：三角面 / 棱
    tri_of_v = defaultdict(list)
    for ti, t in enumerate(F):
        for vi in t:
            tri_of_v[int(vi)].append(ti)
    edge_pairs = set()
    for t in F:
        for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            edge_pairs.add((min(a, b), max(a, b)))
    edges_of_v = defaultdict(list)
    for (a, b) in edge_pairs:
        edges_of_v[a].append((a, b))
        edges_of_v[b].append((a, b))

    vtree = cKDTree(V)
    etree = cKDTree(V[list(edge_pairs)][:, :2].mean(axis=1))
    edges = np.asarray(sorted(edge_pairs))
    ctree = cKDTree(tri.mean(axis=1))

    def channel_point(P):
        """Sphere-Point + testValidity(Point) 精确实现。"""
        out = []
        for vi in vtree.query_ball_point(P, 1.5):
            Q = V[vi]
            QP = P - Q          # computeIntersection 传的是 QP = P - Q
            d = float(np.linalg.norm(QP))
            if d >= ALARM + R or d < 1e-12:
                continue
            # testValidity(Point, PQ)
            tlist = tri_of_v.get(int(vi), [])
            nsum = np.zeros(3)
            for t in tlist:
                nsum += fn[t]
            ok = True
            nn = np.linalg.norm(nsum)
            nmean = nsum / nn if nn > 1e-10 else nsum
            if nn > 1e-10:
                if float(nmean @ QP) < -ANGLE_CONE * d:
                    ok = False
            if ok:
                for (a, b) in edges_of_v.get(int(vi), []):
                    l = (P - V[a]) + (P - V[b])
                    ln = np.linalg.norm(l)
                    if ln < 1e-12:
                        continue
                    l = l / ln
                    cac = float(nmean @ l) * CONE_FACTOR
                    if cac < 0:
                        cac = 0.0
                    cac += ANGLE_CONE
                    if float(l @ QP) < -cac * d:
                        ok = False
                        break
            if ok:
                out.append({"vertex": int(vi), "dist": d, "value": d - (R + CD)})
        return out

    def channel_line(P):
        out = []
        for ei in etree.query_ball_point(P, 1.5):
            a, b = int(edges[ei][0]), int(edges[ei][1])
            AB = V[b] - V[a]
            AP = P - V[a]
            A2 = float(AB @ AB)
            if A2 < 1e-18:
                continue
            alpha = float(AP @ AB) / A2
            if alpha < 1e-6 or alpha > 1 - 1e-6:
                continue
            Q = V[a] + AB * alpha
            QP = P - Q
            d = float(np.linalg.norm(QP))
            if d >= ALARM + R:
                continue
            # testValidity(Line): 两侧相邻三角面的均值法向 + 切向锥
            tl = [t for t in np.where(np.any(F == a, axis=1) & np.any(F == b, axis=1))[0]]
            nmean = np.zeros(3)
            for t in tl:
                nmean += fn[t]
            nn = np.linalg.norm(nmean)
            nmean = nmean / nn if nn > 1e-10 else nmean
            ok = True
            if nn > 1e-10 and float(nmean @ QP) < -ANGLE_CONE * d:
                ok = False
            if ok:
                out.append({"edge": [a, b], "dist": d, "value": d - (R + CD)})
        return out

    def channel_triangle(P):
        out = []
        for ti in ctree.query_ball_point(P, 1.5):
            A, B, C = tri[ti]
            AB = B - A
            AC = C - A
            AP = P - A
            a11 = AB @ AB
            a22 = AC @ AC
            a12 = AB @ AC
            det = a11 * a22 - a12 * a12
            if abs(det) < 1e-30:
                continue
            b1 = AP @ AB
            b2 = AP @ AC
            al = (b1 * a22 - b2 * a12) / det
            be = (b2 * a11 - b1 * a12) / det
            if not (al >= 1e-6 and be >= 1e-6 and al + be <= 0.999999):
                continue
            Q = A + AB * al + AC * be
            d = float(np.linalg.norm(Q - P))
            if d >= ALARM + R:
                continue
            QP = P - Q
            if float(fn[ti] @ QP) < 0:   # bothSide=False
                continue
            out.append({"tri": int(ti), "dist": d, "value": d - (R + CD)})
        return out

    frames = np.load(FRAMES, allow_pickle=True)
    coll = frames["after_coll"]
    act = frames["after_activated"]
    idx = np.where(act)[0]

    report = {"note": "exact LMD v23.06 formulas, bothSide=False, angleCone=0.02, coneFactor=0.5",
              "R": R, "contactDistance": CD, "alarmDistance": ALARM}
    for tag, i in (("before_3548", int(idx[-1])), ("after_3549", int(idx[-1]))):
        P = np.asarray(frames[f"{'before' if tag.startswith('before') else 'after'}_coll"][i], float)
        tp = channel_triangle(P)
        lp = channel_line(P)
        pp = channel_point(P)
        print(f"\n[{tag}] P={np.round(P,6)}")
        for name, lst in (("T tri-sphere", tp), ("L line-sphere", lp), ("P point-sphere", pp)):
            vals = sorted([x["value"] for x in lst])
            print(f"  {name:14s}: n={len(lst):3d} min_value={vals[0]:+.6f}" if vals
                  else f"  {name:14s}: n=0")
        report[tag] = {
            "P": P.tolist(),
            "T": {"n": len(tp), "min_value": min([x['value'] for x in tp], default=None)},
            "L": {"n": len(lp), "min_value": min([x['value'] for x in lp], default=None)},
            "P": {"n": len(pp), "min_value": min([x['value'] for x in pp], default=None)},
        }

    # 覆盖通道组合在整条已插入路径上的统计（每 5 个点取 1）
    stats = {"T_only": 0, "T_or_L": 0, "T_or_L_or_P": 0, "none": 0}
    for i in idx[::5]:
        P = np.asarray(coll[i], float)
        t = len(channel_triangle(P)) > 0
        l = len(channel_line(P)) > 0
        p = len(channel_point(P)) > 0
        if not (t or l or p):
            stats["none"] += 1
        if t:
            stats["T_only"] += 1
        if t or l:
            stats["T_or_L"] += 1
        if t or l or p:
            stats["T_or_L_or_P"] += 1
    n = len(idx[::5])
    print(f"\n全路径 {n} 个碰撞球采样：T通道有接触 {stats['T_only']}，T或L {stats['T_or_L']}，"
          f"T或L或P {stats['T_or_L_or_P']}，三者都没有 {stats['none']}")
    report["full_path"] = {"n": n, **stats}
    out = ENDO / "diagnostics/engineering_audit_v1/results/a06_contact_channels.json"
    out.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print("written", out)


if __name__ == "__main__":
    main()
