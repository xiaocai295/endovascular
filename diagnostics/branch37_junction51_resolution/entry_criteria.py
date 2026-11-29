"""D0-1：统一、可复现的分支进入判据（离线，只读）。

判据（探索性，不是文献阈值）：
    - 管腔：尖端到碰撞网格有符号距离 > 0（真实网格，不是中心线半径代理）。
    - 归属：最近分支中心线距离 d_best 比第二近 d_second 至少小 MARGIN_MM，
      且 d_best <= MAX_D_RATIO * r_local + 0.05 mm。
    - 前进：实际位移方向（不是 J-tip 静态朝向）与目标分支“由近端向远端”的
      切向点积 >= FORWARD_ALIGN。
    - 持续进入：同一分支连续 >= MIN_RUN_STEPS 步满足上述条件，
      且该支有向弧长增加 >= MIN_ARC_GAIN_MM。
    - 短时探查：连续 2..3 步或弧长 < 2 mm；若发生在交汇点附近则记为 junction_transit。
    - 回撤：进入后同一支弧长在 <= RETRACT_WINDOW 步内减少 >= RETRACT_MM。
    - 未确认：管腔内但归属 margin 不足，连续 >= MIN_RUN_STEPS 步，记为 unconfirmed。

所有事件同时保留数值（d、r、signed、arc、步号），便于人工复核。
"""
from __future__ import annotations

import json
import os
import sys
from dataclasses import dataclass, asdict, field
from typing import Dict, List, Optional, Tuple

import numpy as np
from scipy.spatial import cKDTree

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
OLD = os.path.join(ROOT, "diagnostics", "branch37_scripted_feasibility")
sys.path.insert(0, OLD)
import diag_lib as L  # noqa: E402

# 冻结判据（D0-1）
MIN_RUN_STEPS = 4
MIN_ARC_GAIN_MM = 2.0
MARGIN_MM = 0.15
MAX_D_RATIO = 1.5
MAX_D_ABS_MM = 1.6
FORWARD_ALIGN = 0.5
RETRACT_MM = 1.0
RETRACT_WINDOW = 10
UNCONFIRMED_MIN_STEPS = 4
CAND_RADIUS_MM = 3.5

TARGET_BRANCH = "brain_branch_51"
ON_ROUTE = {"brain_branch_1", "brain_branch_156", "brain_branch_48",
            "brain_branch_49", "brain_branch_51", "brain_branch_116",
            "brain_branch_65", "brain_branch_37"}
RELEVANT = ["brain_branch_1", "brain_branch_155", "brain_branch_156",
            "brain_branch_48", "brain_branch_47", "brain_branch_49",
            "brain_branch_50", "brain_branch_51", "brain_branch_116",
            "brain_branch_65", "brain_branch_37", "brain_branch_153"]


@dataclass
class Branch:
    name: str
    c: np.ndarray
    r: np.ndarray
    s: np.ndarray
    tangent: np.ndarray

    @property
    def length(self) -> float:
        return float(self.s[-1])


def load_branches(path: str = L.BRANCH_JSON) -> Dict[str, Branch]:
    data = json.load(open(path, encoding="utf-8"))["branches"]
    out = {}
    for b in data:
        c = np.asarray(b["coordinates"], dtype=float)
        r = np.asarray(b["radii"], dtype=float)
        if len(c) < 2:
            continue
        seg = np.diff(c, axis=0)
        sl = np.linalg.norm(seg, axis=1)
        s = np.concatenate([[0.0], np.cumsum(sl)])
        t = seg / np.maximum(sl[:, None], 1e-12)
        t = np.vstack([t, t[-1:]])
        out[b["name"]] = Branch(b["name"], c, r, s, t)
    return out


class BranchIndex:
    def __init__(self, branches: Dict[str, Branch], path: L.PathIndex):
        self.B = branches
        pts, owner = [], []
        for name, b in branches.items():
            pts.append(b.c)
            owner.extend([name] * len(b.c))
        self.tree = cKDTree(np.vstack(pts))
        self.owner = np.asarray(owner)
        # 近端：分支两端中，参考路径投影更小的那一端
        self.sign = {}
        for name, b in branches.items():
            s0 = path.project(b.c[0])[0]
            s1 = path.project(b.c[-1])[0]
            self.sign[name] = 1.0 if s0 <= s1 else -1.0

    def candidates(self, p: np.ndarray) -> List[str]:
        idx = self.tree.query_ball_point(p, CAND_RADIUS_MM)
        if not idx:
            _, i = self.tree.query(p)
            idx = [int(i)]
        names = list(dict.fromkeys(self.owner[i] for i in idx))
        if len(names) < 2:
            for n in RELEVANT:
                if n in self.B and n not in names:
                    names.append(n)
        return names

    def project(self, p: np.ndarray, name: str):
        b = self.B[name]
        a = b.c[:-1]
        ab = b.c[1:] - a
        den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
        t = np.clip(np.einsum("ij,ij->i", p[None, :] - a, ab) / den, 0.0, 1.0)
        q = a + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=1)
        k = int(np.argmin(d))
        arc_raw = float(b.s[k] + t[k] * (b.s[k + 1] - b.s[k]))
        arc = arc_raw if self.sign[name] > 0 else b.length - arc_raw
        rloc = float(b.r[k] + t[k] * (b.r[k + 1] - b.r[k]))
        tang = b.tangent[k] * self.sign[name]
        return float(d[k]), arc, rloc, tang, k


@dataclass
class Event:
    case_id: str
    branch: str
    event: str
    t_start: int
    t_end: int
    n_steps: int
    arc_start_mm: float
    arc_end_mm: float
    arc_gain_mm: float
    max_depth_mm: float
    mean_forward_align: float
    min_signed_mm: float
    max_contacts: int
    min_attribution_margin_mm: float
    note: str = ""


def _load_case(case_json: str):
    j = json.load(open(case_json, encoding="utf-8"))
    z = np.load(case_json[:-5] + ".npz", allow_pickle=True)
    return j, z


def classify_case(case_json: str, path: L.PathIndex,
                  bindex: BranchIndex) -> Tuple[List[Event], Dict, Dict]:
    cid = os.path.basename(case_json)[:-5]
    j, z = _load_case(case_json)
    tips = np.asarray(z["tip"], dtype=float)
    T = len(tips) - 1  # 环境 step 数；数组索引 1..T 对应 step 0..T-1
    signed = L.signed_clearance(tips, L.COLLISION_OBJ)
    move = np.zeros_like(tips)
    n = np.linalg.norm(np.diff(tips, axis=0), axis=1)
    move[1:] = np.where(n[:, None] > 1e-9, np.diff(tips, axis=0) / np.maximum(n, 1e-9)[:, None], 0.0)

    names_all = sorted(bindex.B.keys())
    dmat = {nm: np.full(T + 1, np.inf) for nm in names_all}
    amat = {nm: np.full(T + 1, np.nan) for nm in names_all}
    rmat = {nm: np.full(T + 1, np.nan) for nm in names_all}
    fmat = {nm: np.full(T + 1, np.nan) for nm in names_all}

    for t in range(T + 1):
        cand = bindex.candidates(tips[t])
        for nm in cand:
            d, arc, rloc, tang, k = bindex.project(tips[t], nm)
            dmat[nm][t] = d
            amat[nm][t] = arc
            rmat[nm][t] = rloc
            fmat[nm][t] = float(np.dot(move[t], tang))

    # 每步最近支 / 次近支 / margin
    dvals = np.stack([dmat[nm] for nm in names_all], axis=0)  # (B, T+1)
    order = np.argsort(dvals, axis=0)
    best_i = order[0]
    second_i = order[1] if len(names_all) > 1 else order[0]
    best_d = dvals[best_i, np.arange(T + 1)]
    second_d = dvals[second_i, np.arange(T + 1)]
    margin = second_d - best_d
    best_name = np.asarray([names_all[i] for i in best_i], dtype=object)

    attributed = np.zeros(T + 1, dtype=bool)
    label = np.empty(T + 1, dtype=object)
    label[:] = None
    for t in range(1, T + 1):
        b = best_name[t]
        if (margin[t] >= MARGIN_MM and signed[t] > 0.0
                and best_d[t] <= MAX_D_RATIO * rmat[b][t] + 0.05
                and best_d[t] <= MAX_D_ABS_MM + rmat[b][t]):
            attributed[t] = True
            label[t] = b
    in_lumen = signed > 0.0

    contacts = np.asarray(z["contacts_point"], dtype=float) if "contacts_point" in z else np.full(T, np.nan)
    contacts_full = np.full(T + 1, np.nan)
    contacts_full[1:] = contacts[:T]

    events: List[Event] = []
    summary: Dict = {
        "case_id": cid, "steps": T,
        "first_unconfirmed_t": None, "first_50_t": None, "first_51_t": None,
        "max_50_depth": 0.0, "max_51_depth": 0.0,
        "max_51_forward_depth": 0.0, "max_49_depth": 0.0,
        "sustained_51": False, "sustained_50": False,
        "retract_50": False, "min_signed": float(np.min(signed)),
        "lcp_total": None,
    }

    # 未确认交汇段
    t = 1
    while t <= T:
        if in_lumen[t] and (not attributed[t]) and best_d[t] <= 2.0:
            t0 = t
            while (t + 1 <= T and in_lumen[t + 1] and (not attributed[t + 1])
                   and best_d[t + 1] <= 2.0):
                t += 1
            if t - t0 + 1 >= UNCONFIRMED_MIN_STEPS:
                if summary["first_unconfirmed_t"] is None:
                    summary["first_unconfirmed_t"] = int(t0 - 1)
                events.append(Event(
                    cid, "junction", "unconfirmed_junction", int(t0 - 1), int(t - 1),
                    int(t - t0 + 1), float("nan"), float("nan"), float("nan"),
                    float("nan"), float("nan"), float(np.min(signed[t0:t + 1])),
                    int(np.nanmax(contacts_full[t0:t + 1])) if np.any(np.isfinite(contacts_full[t0:t + 1])) else -1,
                    float(np.min(margin[t0:t + 1])),
                    "attribution margin < %.2f mm near a junction" % MARGIN_MM,
                ))
        t += 1

    for nm in names_all:
        # 只对相关分支输出事件，避免 157 支噪声
        if nm not in RELEVANT:
            continue
        runs = []
        t = 1
        while t <= T:
            good = (label[t] == nm) and in_lumen[t] and (fmat[nm][t] >= FORWARD_ALIGN)
            if good:
                t0 = t
                while (t + 1 <= T and label[t + 1] == nm and in_lumen[t + 1]
                       and fmat[nm][t + 1] >= FORWARD_ALIGN):
                    t += 1
                runs.append((t0, t))
            t += 1
        # 合并被单个未确认步打断的同一支连续运行（分叉口常见），
        # 前提是弧长仍连续增加。
        merged = []
        for r in runs:
            if merged and r[0] - merged[-1][1] == 2:
                prev_end_arc = amat[nm][merged[-1][1]]
                next_start_arc = amat[nm][r[0] - 1]
                if next_start_arc >= prev_end_arc - 0.2:
                    merged[-1] = (merged[-1][0], r[1])
                    continue
            merged.append(r)
        runs = merged

        for t0, t1 in runs:
            nst = t1 - t0 + 1
            arc0 = amat[nm][t0 - 1]
            arc1 = amat[nm][t1]
            gain = float(arc1 - arc0)
            depth = float(np.nanmax(amat[nm][t0:t1 + 1]))
            mean_fwd = float(np.nanmean(fmat[nm][t0:t1 + 1]))
            if nst >= MIN_RUN_STEPS and gain >= MIN_ARC_GAIN_MM:
                conf = "high"
            elif nst >= 3 and gain >= MIN_ARC_GAIN_MM:
                conf = "medium"
            elif nst >= MIN_RUN_STEPS and gain >= 1.0:
                conf = "medium"
            else:
                conf = "low"
            if nm == TARGET_BRANCH:
                base = "target"
            elif nm in ON_ROUTE:
                base = "on_route"
            else:
                base = "off_route"
            if conf == "high":
                ev = f"sustained_{base}_entry"
            elif conf == "medium":
                ev = f"rapid_{base}_entry"
            elif nst >= 2 and gain >= 0.5:
                ev = f"brief_{base}_probe"
            else:
                ev = "junction_transit"
            note = f"confidence={conf}"
            if conf == "medium" and nst < MIN_RUN_STEPS:
                note += f"; n={nst} steps but gain={gain:.2f}mm>={MIN_ARC_GAIN_MM}mm"
            evt = Event(
                cid, nm, ev, int(t0 - 1), int(t1 - 1), int(nst),
                float(arc0), float(arc1), gain, depth,
                mean_fwd,
                float(np.min(signed[t0:t1 + 1])),
                int(np.nanmax(contacts_full[t0:t1 + 1])) if np.any(np.isfinite(contacts_full[t0:t1 + 1])) else -1,
                float(np.min(margin[t0:t1 + 1])),
                note,
            )
            events.append(evt)
            if nm == "brain_branch_51":
                summary["first_51_t"] = summary["first_51_t"] if summary["first_51_t"] is not None else int(t0 - 1)
                summary["max_51_depth"] = max(summary["max_51_depth"], depth)
                summary["max_51_forward_depth"] = max(summary["max_51_forward_depth"], max(gain, 0.0))
                if ev in ("sustained_target_entry", "rapid_target_entry"):
                    summary["sustained_51"] = True
            if nm == "brain_branch_50":
                summary["first_50_t"] = summary["first_50_t"] if summary["first_50_t"] is not None else int(t0 - 1)
                summary["max_50_depth"] = max(summary["max_50_depth"], depth)
                if ev in ("sustained_off_route_entry", "rapid_off_route_entry"):
                    summary["sustained_50"] = True
            if nm == "brain_branch_49":
                summary["max_49_depth"] = max(summary["max_49_depth"], depth)

        # 回撤：进入后 10 步内同支弧长下降 >=1mm
        for t0, t1 in runs:
            if t1 + 1 > T:
                continue
            end_arc = amat[nm][t1]
            win = min(t1 + RETRACT_WINDOW, T)
            for t2 in range(t1 + 1, win + 1):
                if label[t2] != nm:
                    continue
                drop = end_arc - amat[nm][t2]
                if drop >= RETRACT_MM:
                    ev = "retraction"
                    events.append(Event(
                        cid, nm, ev, int(t1 - 1), int(t2 - 1), int(t2 - t1 + 1),
                        float(end_arc), float(amat[nm][t2]), float(-drop),
                        float(np.nanmax(amat[nm][t1:t2 + 1])),
                        float(np.nanmean(fmat[nm][t1:t2 + 1])),
                        float(np.min(signed[t1:t2 + 1])),
                        int(np.nanmax(contacts_full[t1:t2 + 1])) if np.any(np.isfinite(contacts_full[t1:t2 + 1])) else -1,
                        float(np.min(margin[t1:t2 + 1])),
                        "arc decreased by >= %.1f mm within %d steps" % (RETRACT_MM, RETRACT_WINDOW),
                    ))
                    if nm == "brain_branch_50":
                        summary["retract_50"] = True
                    break

    # 逐 step 轨迹（供 figure / 人工复核）
    timeline = {
        "case_id": cid, "steps": int(T),
        "label": [None if label[t] is None else str(label[t]) for t in range(T + 1)],
        "attributed": attributed.astype(int).tolist(),
        "signed": signed.tolist(),
        "margin": margin.tolist(),
        "best_d": best_d.tolist(),
        "best_branch": [str(x) for x in best_name],
        "arc": {nm: amat[nm].tolist() for nm in RELEVANT if nm in amat},
        "d": {nm: dmat[nm].tolist() for nm in RELEVANT if nm in dmat},
        "forward": {nm: fmat[nm].tolist() for nm in RELEVANT if nm in fmat},
        "contacts": contacts_full.tolist(),
    }
    return events, summary, timeline


def main():
    import argparse
    p = argparse.ArgumentParser()
    p.add_argument("--case-json", required=True)
    p.add_argument("--out", default=None)
    a = p.parse_args()
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    bindex = BranchIndex(load_branches(), path)
    events, summary, timeline = classify_case(a.case_json, path, bindex)
    out = {"summary": summary, "events": [asdict(e) for e in events],
           "timeline": timeline}
    text = json.dumps(out, ensure_ascii=False, indent=1)
    if a.out:
        open(a.out, "w", encoding="utf-8").write(text)
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    for e in events:
        print(asdict(e))


if __name__ == "__main__":
    main()
