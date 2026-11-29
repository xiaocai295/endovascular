#!/usr/bin/env python
"""阶段 E：评测口径修复与离线回归（不运行 SOFA）。

E1: 接触通道观测字段已在 run_*.py 中实现；本模块汇总说明。
E2: 把旧的 fwd116（实际是方向余弦，无量纲）拆成三个独立字段：
    - tip_displacement_mm             每一步尖端位移大小，mm/step
    - signed_forward_displacement_mm  位移在 116 切向上的有符号投影，mm/step
    - movement_direction_cosine       位移方向与 116 切向的余弦，无量纲
    - tip_tangent_cosine              器械尖端切向与 116 切向的余弦，无量纲
E3: 修复 identify() 中 `best_d - prev_d < margin` 的滞回缺陷，
    对历史 pc_a/pc_b 轨迹做 old/new 离线对照。

输出：results/e2_metrics_<case>.csv, results/e3_branch_regression_<case>.csv,
      results/e_metrics_summary.json
"""
from __future__ import annotations

import json
import math
import os
import sys
from typing import Dict, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

_HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(_HERE, "..", "..", ".."))
OUT = os.path.abspath(os.path.join(_HERE, "..", "results"))
os.makedirs(OUT, exist_ok=True)

BRANCH_JSON = os.path.join(
    ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json")
TRAJ_DIR = os.path.join(
    ROOT, "diagnostics/branch37_postentry_pulse_completion/trajectories")
CASES = ("pc_a_3mm", "pc_b_3mm")
GOAL = "brain_branch_116"


class Branch:
    def __init__(self, name, coordinates, radii):
        self.name = name
        self.coordinates = np.asarray(coordinates, dtype=float)
        self.radii = np.asarray(radii, dtype=float)


class BranchTree(dict):
    def keys(self):
        return super().keys()


def load_branches():
    with open(BRANCH_JSON, encoding="utf-8") as f:
        data = json.load(f)
    tree = BranchTree()
    for b in data["branches"]:
        tree[b["name"]] = Branch(b["name"], b["coordinates"], b["radii"])
    return tree


def project_branch(p, branch: Branch):
    c = branch.coordinates
    a = c[:-1]
    b = c[1:]
    ab = b - a
    den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
    ap = p[None, :] - a
    t = np.clip(np.einsum("ij,ij->i", ap, ab) / den, 0.0, 1.0)
    q = a + t[:, None] * ab
    d = np.linalg.norm(p[None, :] - q, axis=1)
    k = int(np.argmin(d))
    seg_len = math.sqrt(den[k])
    arc = float(np.concatenate([[0.0], np.cumsum(np.sqrt(den))])[k] + t[k] * seg_len)
    tan = ab[k] / max(seg_len, 1e-12)
    return float(d[k]), arc, float(branch.radii[min(k, len(branch.radii) - 1)]), tan


class VesselIndex:
    def __init__(self, tree: BranchTree):
        pts, rad, names, owner = [], [], [], []
        self.coords: Dict[str, np.ndarray] = {}
        self.radii: Dict[str, np.ndarray] = {}
        for name in tree.keys():
            br = tree[name]
            c = np.asarray(br.coordinates, dtype=float)
            r = np.asarray(br.radii, dtype=float)
            if len(c) < 2:
                continue
            self.coords[name] = c
            self.radii[name] = r
            pts.append(c)
            rad.append(r)
            names.extend([name] * len(c))
            owner.extend([(name, j) for j in range(len(c))])
        self.tree = cKDTree(np.vstack(pts))
        self.rad = np.concatenate(rad)
        self.names = np.asarray(names)
        self.owner = owner

    def identify_old(self, p, direction, prev=None, junction_radius=1.0, margin=0.12):
        dmin, imin = self.tree.query(p)
        local_r = float(self.rad[imin])
        near = self.tree.query_ball_point(p, junction_radius)
        cand: Dict[str, Tuple[float, float, int]] = {}
        for k in near:
            n, idx = self.owner[k]
            c = self.coords[n]
            q = c[idx]
            dd = float(np.linalg.norm(p - q))
            j0, j1 = max(idx - 1, 0), min(idx + 1, len(c) - 1)
            t = c[j1] - c[j0]
            nt = float(np.linalg.norm(t))
            align = float(np.dot(direction, t / nt)) if nt > 1e-9 else 0.0
            if n not in cand or dd < cand[n][0]:
                cand[n] = (dd, align, idx)
        if not cand:
            return str(self.names[imin]), "out", float(dmin), 0.0, local_r
        ranked = sorted(cand.items(), key=lambda kv: kv[1][0])
        best_n, (best_d, best_align, _) = ranked[0]
        ambiguous = len(ranked) >= 2 and (ranked[1][1][0] - best_d) < margin
        if ambiguous:
            if prev in cand:
                return prev, "junction", best_d, best_align, local_r
            return "junction", "junction", best_d, best_align, local_r
        if prev in cand and (best_d - cand[prev][0]) < margin:
            return prev, "junction", best_d, best_align, local_r
        if best_d < max(0.6 * local_r, 0.2) and best_align > 0.2:
            return best_n, "in", best_d, best_align, local_r
        return best_n, "wall", best_d, best_align, local_r

    def identify_new(self, p, direction, prev=None, junction_radius=1.0, margin=0.12):
        """修正滞回：只有 prev 与 best 的差距在 margin 内才保留 prev。"""
        dmin, imin = self.tree.query(p)
        local_r = float(self.rad[imin])
        near = self.tree.query_ball_point(p, junction_radius)
        cand: Dict[str, Tuple[float, float, int]] = {}
        for k in near:
            n, idx = self.owner[k]
            c = self.coords[n]
            q = c[idx]
            dd = float(np.linalg.norm(p - q))
            j0, j1 = max(idx - 1, 0), min(idx + 1, len(c) - 1)
            t = c[j1] - c[j0]
            nt = float(np.linalg.norm(t))
            align = float(np.dot(direction, t / nt)) if nt > 1e-9 else 0.0
            if n not in cand or dd < cand[n][0]:
                cand[n] = (dd, align, idx)
        if not cand:
            return str(self.names[imin]), "out", float(dmin), 0.0, local_r, "no_candidate"
        ranked = sorted(cand.items(), key=lambda kv: kv[1][0])
        best_n, (best_d, best_align, _) = ranked[0]
        top_two_ambiguous = len(ranked) >= 2 and (ranked[1][1][0] - best_d) < margin

        if prev in cand:
            prev_d, prev_align, _ = cand[prev]
            if best_n == prev:
                # prev 就是最近分支：不应仅因“prev==best”返回 junction。
                # 只有另一分支与 best 的差距在 margin 内时才是真正交汇歧义。
                if top_two_ambiguous and ranked[1][0] != prev:
                    return "junction", "junction", best_d, best_align, local_r, "ambiguous_best_prev"
                if best_d < max(0.6 * local_r, 0.2) and best_align > 0.2:
                    return prev, "in", best_d, best_align, local_r, "best_is_prev_in"
                return prev, "wall", best_d, best_align, local_r, "best_is_prev_wall"
            if best_d < prev_d - margin:
                # best 明显更近：不再保留 prev
                if top_two_ambiguous and ranked[1][0] != prev:
                    return "junction", "junction", best_d, best_align, local_r, "switch_ambiguous"
                if best_d < max(0.6 * local_r, 0.2) and best_align > 0.2:
                    return best_n, "in", best_d, best_align, local_r, "switch_best"
                return best_n, "wall", best_d, best_align, local_r, "switch_best_wall"
            if abs(best_d - prev_d) <= margin:
                return prev, "junction", best_d, best_align, local_r, "hysteresis_prev"
            if prev_d < max(0.6 * local_r, 0.2) and prev_align > 0.2:
                return prev, "in", best_d, best_align, local_r, "prev_closer"
            return prev, "wall", best_d, best_align, local_r, "prev_closer_wall"

        if top_two_ambiguous:
            return "junction", "junction", best_d, best_align, local_r, "ambiguous_no_prev"
        if best_d < max(0.6 * local_r, 0.2) and best_align > 0.2:
            return best_n, "in", best_d, best_align, local_r, "best_in"
        return best_n, "wall", best_d, best_align, local_r, "best_wall"


def load_steps(case):
    raw = os.path.join(TRAJ_DIR, f"{case}.json")
    with open(raw, encoding="utf-8") as f:
        d = json.load(f)
    return d["records"]


def main():
    tree = load_branches()
    vidx = VesselIndex(tree)
    goal = tree[GOAL]
    summary = {"cases": {}, "note": "旧 fwd116 是方向余弦，不是 mm/step"}
    for case in CASES:
        recs = load_steps(case)
        rows = []
        prev_old = None
        prev_new = None
        for i, r in enumerate(recs):
            tip = np.asarray(r["tip"], dtype=float)
            direc = np.asarray(r["dir"], dtype=float)
            mv = np.asarray(r["move_vec"], dtype=float)
            mn = float(np.linalg.norm(mv))
            mvn = mv / mn if mn > 1e-9 else np.full(3, np.nan)
            d116, arc116, r116, tan116 = project_branch(tip, goal)
            old_label, old_state, old_d, old_align, old_r = vidx.identify_old(
                tip, direc, prev=prev_old)
            new_label, new_state, new_d, new_align, new_r, reason = vidx.identify_new(
                tip, direc, prev=prev_new)
            prev_old = old_label if old_label not in ("junction", None) else prev_old
            prev_new = new_label if new_label not in ("junction", None) else prev_new
            row = {
                "i": i,
                "t": r.get("step", i),
                "tip_x": tip[0], "tip_y": tip[1], "tip_z": tip[2],
                "d116": d116, "arc116": arc116, "r116": r116,
                "tip_displacement_mm": mn,
                "signed_forward_displacement_mm": float(np.dot(mv, tan116)),
                "movement_direction_cosine": float(np.dot(mvn, tan116)) if mn > 1e-9 else float("nan"),
                "tip_tangent_cosine": float(np.dot(direc, tan116)),
                "move_dir_valid": bool(mn > 1e-9),
                "old_label": old_label, "old_state": old_state,
                "old_d": old_d, "old_align": old_align,
                "new_label": new_label, "new_state": new_state,
                "new_d": new_d, "new_align": new_align, "new_reason": reason,
                "label_changed": bool(old_label != new_label or old_state != new_state),
            }
            rows.append(row)
        # 写 CSV
        import csv
        with open(os.path.join(OUT, f"e2_metrics_{case}.csv"), "w", newline="",
                  encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        with open(os.path.join(OUT, f"e3_branch_regression_{case}.csv"), "w", newline="",
                  encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)

        moves = np.array([r["tip_displacement_mm"] for r in rows])
        cos = np.array([r["movement_direction_cosine"] for r in rows])
        tan_cos = np.array([r["tip_tangent_cosine"] for r in rows])
        signed_fwd = np.array([r["signed_forward_displacement_mm"] for r in rows])
        changed = [r for r in rows if r["label_changed"]]
        # old 的“prev 明显更差却仍保留 prev”案例
        stuck = [r for r in rows
                 if r["old_label"] != r["new_label"]
                 and r["old_label"] not in ("junction",)]
        summary["cases"][case] = {
            "n_steps": len(rows),
            "n_zero_move": int(np.sum(~np.array([r["move_dir_valid"] for r in rows]))),
            "move_mm_per_step_mean": float(np.nanmean(moves)),
            "move_mm_per_step_min": float(np.nanmin(moves)),
            "signed_forward_displacement_mean": float(np.nanmean(signed_fwd)),
            "movement_direction_cosine_mean": float(np.nanmean(cos)),
            "tip_tangent_cosine_mean": float(np.nanmean(tan_cos)),
            "n_label_or_state_changed": len(changed),
            "n_old_label_differs_from_new": len(stuck),
            "changed_examples": changed[:10],
            "old_stuck_examples": stuck[:10],
        }
        print(case, json.dumps(summary["cases"][case], ensure_ascii=False)[:800])
    with open(os.path.join(OUT, "e_metrics_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    print("saved ->", os.path.join(OUT, "e_metrics_summary.json"))


if __name__ == "__main__":
    main()
