"""冻结完整长程任务的路径规格（离线、只读，不触碰物理环境）。

输出 `path_spec.json`：最终目标、路径长度、分叉弧长与拓扑顺序、目标区几何、
各分叉通过的转角与兄弟分支、以及沿路径的采样表（s / 位置 / 切向 / 曲率 / 归属）。

本文件不修改任何 GVE / CA-DFR 资产，只读取：
- data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy（CA-DFR 参考路径）
- repositories/stEVE_bench/data/cerebrovascular/branches.json（中心线拓扑）
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

ENDO = Path(__file__).resolve().parents[2]
BRANCHES = ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"
REF = ENDO / "data/ica_paths/brain_ca_dfr/brain_branch_131_smoothed.npy"
MANIFEST = ENDO / "data/ica_paths/brain_ca_dfr/manifest.json"
OUT = Path(__file__).resolve().parent

# 完整任务拓扑（由 branches.json 端点邻接关系确定，运行前冻结）
ROUTE = [
    ("brain_branch_1", 0.0),      # 插入点 → 首分叉
    ("brain_branch_155", None),   # 首分叉 → 第二分叉
    ("brain_branch_154", None),   # 第二分叉 → 第三分叉
    ("brain_branch_131", None),   # 第三分叉 → 最终目标
]
# 每个分叉的兄弟（非目标）分支，用于错误进入判定
SIBLINGS = {
    "J1": ["brain_branch_156"],
    "J2": ["brain_branch_96"],
    "J3": ["brain_branch_141"],
    "GOAL": ["brain_branch_126", "brain_branch_132"],
}
ARRIVAL_RADIUS_MM = 2.0
ARRIVAL_ARC_BACK_MM = 2.0
ARRIVAL_LATERAL_MAX_MM = 1.0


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


def seg_distance(points, p):
    """点到折线的连续（线段）距离与弧长。"""
    A, B = points[:-1], points[1:]
    ab = B - A
    L2 = np.einsum("ij,ij->i", ab, ab)
    ap = p[None, :] - A
    t = np.where(L2 > 1e-18, np.einsum("ij,ij->i", ap, ab) / np.maximum(L2, 1e-18), 0.0)
    t = np.clip(t, 0.0, 1.0)
    q = A + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    return float(d[k]), int(k), float(t[k]), q[k]


def main():
    man = {e["branch"]: e for e in json.loads(MANIFEST.read_text())["paths"]}
    e131 = man["brain_branch_131"]
    ref = np.load(REF).astype(np.float64) * 1000.0
    s = arc_lengths(ref)
    tan = tangents(ref)
    kap = curvature(ref, s)

    raw = {b["name"]: b for b in json.loads(BRANCHES.read_text())["branches"]}
    lines = {n: np.asarray(raw[n]["coordinates"], float) for n in raw}
    radii = {n: np.asarray(raw[n]["radii"], float) for n in raw}

    # ---- 分叉点（真实拓扑端点）----
    j1 = lines["brain_branch_1"][-1]
    j2 = lines["brain_branch_155"][0]
    j3 = lines["brain_branch_154"][0]
    goal = np.asarray(e131["goal_mm"], float)

    def arc_of(p):
        d, k, t, q = seg_distance(ref, np.asarray(p, float))
        arc = s[k] + t * (s[k + 1] - s[k])
        return float(arc), float(d)

    junctions = []
    for name, p, cur, nxt in (
        ("J1", j1, "brain_branch_1", "brain_branch_155"),
        ("J2", j2, "brain_branch_155", "brain_branch_154"),
        ("J3", j3, "brain_branch_154", "brain_branch_131"),
        ("GOAL", goal, "brain_branch_131", None),
    ):
        arc, dref = arc_of(p)
        i = int(np.clip(np.searchsorted(s, arc), 0, len(s) - 1))
        rec = {"name": name, "point_mm": np.asarray(p, float).tolist(),
               "arc_on_reference_mm": arc, "reference_lateral_at_arc_mm": dref,
               "reference_tangent": tan[i].tolist(),
               "incoming_branch": cur, "outgoing_branch": nxt,
               "siblings": SIBLINGS[name]}
        # 出路转角（入射切向 → 目标分支首段方向）
        rec["turn_to_target_deg"] = None
        for sib in SIBLINGS[name] + ([nxt] if nxt else []):
            if not rec.get(sib.replace("brain_branch_", "b_")):
                pass
        junctions.append(rec)

    # 逐分叉转角（用真实中心线端点方向）
    def dir_from(p, toward):
        v = np.asarray(toward, float) - np.asarray(p, float)
        n = np.linalg.norm(v)
        return v / n if n > 1e-12 else np.zeros(3)

    def dir_end(name, at_end):
        P = lines[name]
        if at_end:
            return dir_from(P[-2], P[-1])
        return dir_from(P[1], P[0])

    junction_turns = {
        "J1": {
            "incoming_dir": dir_end("brain_branch_1", True).tolist(),
            "target_155_deg": float(np.degrees(np.arccos(np.clip(np.dot(
                dir_end("brain_branch_1", True),
                dir_from(j1, lines["brain_branch_155"][-2])), -1, 1)))),
            "sibling_156_deg": float(np.degrees(np.arccos(np.clip(np.dot(
                dir_end("brain_branch_1", True),
                dir_from(j1, lines["brain_branch_156"][-2])), -1, 1)))),
        },
        "J2": {
            "incoming_dir": dir_from(lines["brain_branch_155"][1], lines["brain_branch_155"][0]).tolist(),
            "target_154_deg": float(np.degrees(np.arccos(np.clip(np.dot(
                dir_from(lines["brain_branch_155"][1], lines["brain_branch_155"][0]),
                dir_from(j2, lines["brain_branch_154"][1])), -1, 1)))),
            "sibling_96_deg": float(np.degrees(np.arccos(np.clip(np.dot(
                dir_from(lines["brain_branch_155"][1], lines["brain_branch_155"][0]),
                dir_from(j2, lines["brain_branch_96"][1])), -1, 1)))),
        },
        "J3": {
            "incoming_dir": dir_from(lines["brain_branch_154"][1], lines["brain_branch_154"][0]).tolist(),
            "target_131_deg": float(np.degrees(np.arccos(np.clip(np.dot(
                dir_from(lines["brain_branch_154"][1], lines["brain_branch_154"][0]),
                dir_from(j3, lines["brain_branch_131"][-2])), -1, 1)))),
            "sibling_141_deg": float(np.degrees(np.arccos(np.clip(np.dot(
                dir_from(lines["brain_branch_154"][1], lines["brain_branch_154"][0]),
                dir_from(j3, lines["brain_branch_141"][1])), -1, 1)))),
        },
    }

    # ---- 沿路径的归属（连续线段距离，候选集为完整任务相关分支）----
    cand = ["brain_branch_1", "brain_branch_155", "brain_branch_156",
            "brain_branch_154", "brain_branch_96",
            "brain_branch_131", "brain_branch_141",
            "brain_branch_126", "brain_branch_132"]
    labels, label_d = [], []
    for i in range(len(ref)):
        best, bd = None, 1e9
        for n in cand:
            d, _, _, _ = seg_distance(lines[n], ref[i])
            if d < bd:
                best, bd = n, d
        labels.append(best)
        label_d.append(bd)
    labels = np.array(labels)
    label_d = np.array(label_d)

    # 连续区段
    runs = []
    i0 = 0
    for i in range(1, len(labels) + 1):
        if i == len(labels) or labels[i] != labels[i0]:
            runs.append({"branch": str(labels[i0]), "s0": float(s[i0]),
                         "s1": float(s[min(i, len(s) - 1)]),
                         "max_lateral_mm": float(label_d[i0:i].max())})
            i0 = i

    # ---- 半径 / 曲率 / 自由空间代理 ----
    sr = np.arange(0.0, s[-1] + 1e-9, 0.5)
    rows = []
    for x in sr:
        i = int(np.clip(np.searchsorted(s, x), 0, len(s) - 1))
        n = str(labels[i])
        j = int(np.argmin(np.linalg.norm(lines[n] - ref[i][None, :], axis=1)))
        rows.append({"s": round(float(x), 3),
                     "p": [round(float(v), 4) for v in ref[i]],
                     "tan": [round(float(v), 4) for v in tan[i]],
                     "kappa": round(float(kap[i]), 4),
                     "branch": n,
                     "lumen_radius_mm": round(float(radii[n][j]), 4)})

    # 任务所需最小管腔半径（131 段）与最紧曲率
    m131 = np.array([r["branch"] == "brain_branch_131" for r in rows])
    spec = {
        "frozen": True,
        "reference_path": {
            "file": str(REF.relative_to(ENDO)),
            "sha256": e131["sha256"],
            "n_points": int(len(ref)),
            "length_mm": float(s[-1]),
            "start_mm": ref[0].tolist(),
            "end_mm": ref[-1].tolist(),
            "manifest_goal_mm": goal.tolist(),
            "kappa_max_1_per_mm": float(kap.max()),
            "kappa_p95_1_per_mm": float(np.percentile(kap, 95)),
            "wall_min_collision_mm": e131["wall_min_collision_mm"],
            "wall_min_esdf_mm": e131["wall_min_esdf_mm"],
        },
        "task": {
            "initial_insertion_mm": 0.1,
            "initial_tip_mm": ref[0].tolist(),
            "final_goal_mm": goal.tolist(),
            "route": [b for b, _ in ROUTE],
            "junction_order": ["J1", "J2", "J3", "GOAL"],
            "junctions": junctions,
            "junction_turns_deg": junction_turns,
            "branch_runs_along_reference": runs,
            "branch_131_lumen_radius_min_mm": float(min(r["lumen_radius_mm"] for r, f in zip(rows, m131) if f)),
            "branch_131_kappa_max_1_per_mm": float(max(r["kappa"] for r, f in zip(rows, m131) if f)),
        },
        "arrival_criteria": {
            "radius_mm": ARRIVAL_RADIUS_MM,
            "arc_back_mm": ARRIVAL_ARC_BACK_MM,
            "lateral_max_mm": ARRIVAL_LATERAL_MAX_MM,
            "definition": (
                "导丝真实尖端到 manifest goal 的欧氏距离 <= 2.0 mm，同时参考路径弧长 >= "
                "length-2.0 mm 且横向偏差 <= 1.0 mm，且当步安全检查通过、无安全锁存；"
                "到达前不得更换目标点。"),
        },
        "samples_every_0p5mm": rows,
    }
    (OUT / "path_spec.json").write_text(
        json.dumps(spec, ensure_ascii=False, indent=1), encoding="utf-8")

    print(json.dumps({k: spec["task"][k] for k in (
        "initial_tip_mm", "final_goal_mm", "route", "junction_order",
        "branch_runs_along_reference", "branch_131_lumen_radius_min_mm",
        "branch_131_kappa_max_1_per_mm")}, ensure_ascii=False, indent=1))
    print("junction arcs:", [(j["name"], round(j["arc_on_reference_mm"], 3))
                             for j in junctions])
    print("turns:", json.dumps(junction_turns, ensure_ascii=False))


if __name__ == "__main__":
    main()
