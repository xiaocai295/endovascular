"""J1 失败机制的离线复核（只读记录与中心线，不启动 SOFA、不改物理）。

问题：A/B 在 J1（66.8 mm）反复触发“误入 b155 → 回撤 → 再推”，需要确认属于
(a) 真实进入竞争支 b155、(b) 分叉过渡区被离散顶点距离误判、(c) 已进入目标支
b156 却被错误回撤，还是 (d) 证据不足。

对每一步计算：
- 尖端到每条候选分支的**最近离散顶点距离**（生产 `BranchSet.nearest` 的口径）；
- 尖端到每条分支折线的**连续线段投影距离**（本文件新增口径）；
- 投影弧长与“相对 J1 的局部进入深度”（沿该分支从 J1 侧端点起算）；
- 是否落在该分支的管腔走廊内（连续距离 ≤ 该处 centerline 半径）；
- 尖端短窗口运动方向与分支切向的夹角。

输出 `j1_diagnosis.json` 与 `j1_diagnosis.md`。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
BRANCHES = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
DIAG = {"A_branch_137": {"j1": 66.823, "target": "brain_branch_156",
                         "siblings": ["brain_branch_155"]},
        "B_branch_37": {"j1": 66.801, "target": "brain_branch_156",
                        "siblings": ["brain_branch_155"]},
        "C_branch_75": {"j1": 68.524, "target": "brain_branch_155",
                        "siblings": ["brain_branch_156"]},
        "regression_branch131": {"j1": 66.682, "target": "brain_branch_155",
                                 "siblings": ["brain_branch_156"]}}
CAND = ["brain_branch_1", "brain_branch_155", "brain_branch_156"]


def load_branches():
    data = json.loads(BRANCHES.read_text())["branches"]
    lines = {b["name"]: np.asarray(b["coordinates"], float) for b in data}
    radii = {b["name"]: np.asarray(b["radii"], float) for b in data}
    return lines, radii


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def proj_segment(P, p):
    """点到折线的连续投影：返回 (距离, 弧长, 段号, t, 段切向)。"""
    A, B = P[:-1], P[1:]
    ab = B - A
    L2 = np.einsum("ij,ij->i", ab, ab)
    ap = np.asarray(p, float)[None, :] - A
    t = np.clip(np.where(L2 > 1e-18,
                         np.einsum("ij,ij->i", ap, ab) / np.maximum(L2, 1e-18), 0.0), 0, 1)
    q = A + t[:, None] * ab
    d = np.linalg.norm(np.asarray(p, float)[None, :] - q, axis=1)
    k = int(np.argmin(d))
    seg = ab[k] / max(float(np.linalg.norm(ab[k])), 1e-12)
    return float(d[k]), float(arc(P)[k] + t[k] * np.linalg.norm(ab[k])), k, float(t[k]), seg


def orient_from_junction(P, jpoint):
    """把分支定向为从 J1 侧端点出发，返回 (P_or, radii_or, 是否翻转)。"""
    d0 = np.linalg.norm(P[0] - jpoint)
    d1 = np.linalg.norm(P[-1] - jpoint)
    if d0 <= d1:
        return P, False
    return P[::-1], True


def analyze_run(name, cfg, lines, radii):
    d = HERE / "runs" / name
    pj = d / "progress_at_stop.json"
    if not pj.exists():
        pj = d / "progress.json"
    prog = json.loads(pj.read_text())
    recs = [r for r in prog["records"] if int(r.get("step", -1)) >= 0]
    j1 = cfg["j1"]
    # J1 点：b1 末端（v5 口径）
    P1 = lines["brain_branch_1"]
    jpoint = P1[-1]
    ors = {}
    for b in CAND:
        Por, flipped = orient_from_junction(lines[b], jpoint)
        ors[b] = {"P": Por, "R": (radii[b][::-1] if flipped else radii[b])}
    rows = []
    for i, r in enumerate(recs):
        if r["arc_mm"] < j1 - 6.0 or r["arc_mm"] > j1 + 12.0:
            continue
        p = np.asarray(r["tip_pos_mm"], float)
        row = {"step": r["step"], "arc": r["arc_mm"], "mode": r["mode"],
               "tip": p.tolist()}
        for b in CAND:
            P = ors[b]["P"]
            dv, _, _ = None, None, None
            dvert = float(np.min(np.linalg.norm(P - p[None, :], axis=1)))
            dseg, s_loc, k, t, tan = proj_segment(P, p)
            # 该处管腔半径（按投影弧长插值）
            sb = arc(P)
            rr = ors[b]["R"]
            rad = float(np.interp(s_loc, sb, rr)) if len(rr) == len(P) else float("nan")
            row[b] = {"d_vertex": dvert, "d_seg": dseg, "s_from_j1": s_loc,
                      "radius": rad, "inside_corridor": bool(dseg <= rad)}
        # 运动方向（3 步窗口）
        if i >= 3:
            v = p - np.asarray(recs[i - 3]["tip_pos_mm"], float)
            n = float(np.linalg.norm(v))
            row["motion_mm"] = n
            if n > 0.02:
                u = v / n
                for b in CAND:
                    _, _, _, _, tan = proj_segment(ors[b]["P"], p)
                    row.setdefault("angle_vs", {})[b] = float(np.degrees(np.arccos(
                        np.clip(float(np.dot(u, tan)), -1, 1))))
        rows.append(row)
    # 逐 step 判定：连续口径下，哪条分支走廊内、以及进入深度
    for row in rows:
        inside = [b for b in CAND if row[b]["inside_corridor"]]
        row["inside_branches"] = inside
        # 进入深度：以 b155/b156 为准（J1 之后的分支）
        for b in ("brain_branch_155", "brain_branch_156"):
            row[f"depth_{b[-3:]}"] = max(0.0, row[b]["s_from_j1"])
    return {"n_steps": len(rows), "j1_point": jpoint.tolist(), "rows": rows}


def summarize(name, res, cfg):
    rows = res["rows"]
    if not rows:
        return {"n": 0}
    # 用连续口径判定每一步属于哪一支：最近连续距离且在该支走廊内，其次取最近
    labels = []
    for r in rows:
        cands = [(r[b]["d_seg"], b) for b in CAND]
        cands.sort()
        d, b = cands[0]
        labels.append(b if r[b]["inside_corridor"] else f"outside:{b}")
    # 连续区段
    runs, i0 = [], 0
    for i in range(1, len(labels) + 1):
        if i == len(labels) or labels[i] != labels[i0]:
            runs.append({"label": labels[i0], "step0": rows[i0]["step"],
                         "step1": rows[min(i, len(rows) - 1)]["step"],
                         "arc0": rows[i0]["arc"], "arc1": rows[min(i, len(rows) - 1)]["arc"],
                         "n": i - i0,
                         "max_depth_155": max(r["depth_155"] for r in rows[i0:i]),
                         "max_depth_156": max(r["depth_156"] for r in rows[i0:i]),
                         "max_vertex_gap": max(abs(r["brain_branch_155"]["d_seg"]
                                                   - r["brain_branch_155"]["d_vertex"])
                                               for r in rows[i0:i])})
            i0 = i
    # 离散 vs 连续口径的分支判定差异
    diff = []
    for r in rows:
        dseg = {b: r[b]["d_seg"] for b in ("brain_branch_155", "brain_branch_156")}
        dver = {b: r[b]["d_vertex"] for b in ("brain_branch_155", "brain_branch_156")}
        b_seg = min(dseg, key=dseg.get)
        b_ver = min(dver, key=dver.get)
        if b_seg != b_ver:
            diff.append({"step": r["step"], "arc": r["arc"],
                         "by_seg": b_seg, "by_vertex": b_ver,
                         "d_seg_155": dseg["brain_branch_155"],
                         "d_seg_156": dseg["brain_branch_156"],
                         "d_ver_155": dver["brain_branch_155"],
                         "d_ver_156": dver["brain_branch_156"]})
    return {"n": len(rows), "runs": runs, "label_flip_steps": diff[:40],
            "n_label_flip": len(diff),
            "max_depth_155": max(r["depth_155"] for r in rows),
            "max_depth_156": max(r["depth_156"] for r in rows),
            "mean_vertex_minus_seg_155": float(np.mean(
                [r["brain_branch_155"]["d_vertex"] - r["brain_branch_155"]["d_seg"]
                 for r in rows])),
            "mean_vertex_minus_seg_156": float(np.mean(
                [r["brain_branch_156"]["d_vertex"] - r["brain_branch_156"]["d_seg"]
                 for r in rows]))}


def jr_event_diagnostics(recs, lines, radii, jpoint):
    """在每个 jr_ok_settle / jr_retry / jr_backout_done 帧上，给出连续口径的
    b155/b156 距离、进入深度与最近支，用于检验“单帧距离优势”是否成立。"""
    ors = {}
    for b in ("brain_branch_155", "brain_branch_156"):
        Por, flipped = orient_from_junction(lines[b], jpoint)
        ors[b] = {"P": Por, "R": (radii[b][::-1] if flipped else radii[b]),
                  "S": arc(Por)}
    out = []
    for r in recs:
        m = str(r.get("mode") or "")
        if not (m.startswith("jr_ok_settle") or m.startswith("jr_retry")
                or m.startswith("jr_backout_done")):
            continue
        p = np.asarray(r["tip_pos_mm"], float)
        row = {"step": r["step"], "mode": m, "arc": r["arc_mm"]}
        for b in ors:
            d, s, k, t, tan = proj_segment(ors[b]["P"], p)
            row[b[-3:]] = {"d_seg_mm": round(d, 3), "depth_mm": round(max(0.0, s), 3)}
        out.append(row)
    return out


def main():
    lines, radii = load_branches()
    out = {}
    for name, cfg in DIAG.items():
        d = HERE / "runs" / name
        if not (d / "progress_at_stop.json").exists() and \
                not (d / "progress.json").exists() and not (d / "run_nav.json").exists():
            continue
        if (d / "run_nav.json").exists() and not (d / "progress_at_stop.json").exists():
            # 已完成的运行：从 run_nav 取记录
            data = json.loads((d / "run_nav.json").read_text())
            recs = [r for r in data["records"] if int(r.get("step", -1)) >= 0]
            (d / "_records_tmp.json").write_text(json.dumps({"records": recs}))
            res = analyze_records(recs, cfg, lines, radii)
        else:
            res = analyze_run(name, cfg, lines, radii)
        recs = [r for r in (json.loads((d / "progress_at_stop.json").read_text())["records"]
                            if (d / "progress_at_stop.json").exists()
                            else json.loads((d / "progress.json").read_text())["records"])
                if int(r.get("step", -1)) >= 0]
        jpoint = lines["brain_branch_1"][-1]
        ev = jr_event_diagnostics(recs, lines, radii, jpoint)
        out[name] = {"summary": summarize(name, res, cfg), "cfg": cfg,
                     "jr_events": ev}
        s = out[name]["summary"]
        if not s.get("n"):
            print(f"\n== {name}: 未到达 J1 窗口（无行）")
            continue
        print(f"\n== {name}: steps_in_window={s.get('n')} "
              f"max_depth_b155={s.get('max_depth_155'):.3f} "
              f"max_depth_b156={s.get('max_depth_156'):.3f} "
              f"label_flips={s.get('n_label_flip')}")
        print(f"   mean(vertex-seg) b155={s.get('mean_vertex_minus_seg_155'):.3f} "
              f"b156={s.get('mean_vertex_minus_seg_156'):.3f}")
        for r in s.get("runs", [])[:8]:
            print(f"   [{r['step0']}-{r['step1']}] {r['label']:<28s} n={r['n']:3d} "
                  f"arc {r['arc0']:.2f}→{r['arc1']:.2f} "
                  f"depth155={r['max_depth_155']:.2f} depth156={r['max_depth_156']:.2f}")
        if ev:
            print("   jr 事件帧（连续口径）:")
            for e in ev[:12]:
                print(f"     step {e['step']:3d} {e['mode']:<18s} arc {e['arc']:.2f} "
                      f"b155 d={e['155']['d_seg_mm']:.2f} depth={e['155']['depth_mm']:.2f} | "
                      f"b156 d={e['156']['d_seg_mm']:.2f} depth={e['156']['depth_mm']:.2f}")
    (HERE / "j1_diagnosis.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("\n[write] j1_diagnosis.json")


def analyze_records(recs, cfg, lines, radii):
    """与 analyze_run 相同，但直接吃记录列表（已完成运行）。"""
    j1 = cfg["j1"]
    P1 = lines["brain_branch_1"]
    jpoint = P1[-1]
    rows = []
    ors = {}
    for b in CAND:
        Por, flipped = orient_from_junction(lines[b], jpoint)
        ors[b] = {"P": Por, "R": (radii[b][::-1] if flipped else radii[b])}
    for i, r in enumerate(recs):
        if r["arc_mm"] < j1 - 6.0 or r["arc_mm"] > j1 + 12.0:
            continue
        p = np.asarray(r["tip_pos_mm"], float)
        row = {"step": r["step"], "arc": r["arc_mm"], "mode": r["mode"],
               "tip": p.tolist()}
        for b in CAND:
            P = ors[b]["P"]
            dvert = float(np.min(np.linalg.norm(P - p[None, :], axis=1)))
            dseg, s_loc, k, t, tan = proj_segment(P, p)
            sb = arc(P)
            rr = ors[b]["R"]
            rad = float(np.interp(s_loc, sb, rr)) if len(rr) == len(P) else float("nan")
            row[b] = {"d_vertex": dvert, "d_seg": dseg, "s_from_j1": s_loc,
                      "radius": rad, "inside_corridor": bool(dseg <= rad)}
        if i >= 3:
            v = p - np.asarray(recs[i - 3]["tip_pos_mm"], float)
            n = float(np.linalg.norm(v))
            row["motion_mm"] = n
        rows.append(row)
    for row in rows:
        row["inside_branches"] = [b for b in CAND if row[b]["inside_corridor"]]
        for b in ("brain_branch_155", "brain_branch_156"):
            row[f"depth_{b[-3:]}"] = max(0.0, row[b]["s_from_j1"])
    return {"n_steps": len(rows), "j1_point": jpoint.tolist(), "rows": rows}


if __name__ == "__main__":
    main()
