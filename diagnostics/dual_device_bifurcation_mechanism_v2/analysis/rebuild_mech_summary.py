"""v1 机制实验数据的口径修正与重算（不覆盖原产物）。

修正（v2 计划书 §3.4）：
1. **试验标签错位**：v1 `mech_events.trial_result.label` 记的是窗口**起点**的 mark 标签，
   导致 R3 的 "jam_baseline" 实际是"滚转+推进"。本脚本按 run_nav.json 的
   `mode` 序列（含 `segN_end` / `mark:<label>`）**重建段与试验窗口**，标签取
   "该窗口内实际执行的段序列"，并保留 v1 原始标签作为 `v1_label` 便于对照。
2. **支撑曲线横坐标**：改用每个 `push` 段**起点**的材料露出量，而不是段末。
3. **滚转增量分解闭合**：把窗口拆成 roll / push / 零动作（seg_end、mark）三类，
   逐段求和并与整窗差值核对，残差必须 < 1e-6。
4. **效率口径分离**：`eta_T_window`（整窗，含滚转）与 `eta_T_push`（仅推进段）。
5. **步数与安全窗口**：按真实环境步号区间统计安全间隙（时间窗口），不用弧长筛选。

输出：
  analysis/corrected_mech_summary.json
  analysis/corrected_mech_summary.md
  analysis/phase_decomposition_corrected.csv
  analysis/fig_support_corrected.png
  analysis/fig_ablation_corrected.png
"""
from __future__ import annotations

import csv
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
V1 = ROOT / "diagnostics/dual_device_bifurcation_mechanism_v1"
for _p in (ROOT, ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import BranchSet                        # noqa: E402
from branch_entry import build_junction_geoms               # noqa: E402

TASK = V1 / "tasks/task_A_branch_137.json"
RUNS = ["R1_support_ladder", "R2_ablation", "R3_ablation2"]
TAG_RE = re.compile(r":(?:mark:)?([A-Za-z0-9_.]+)$")


def key_of(n: str) -> str:
    return n.replace("brain_branch_", "b")


def j2_geoms(task):
    bs = BranchSet(list(task["branch_set"]))
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    j = [x for x in task["junctions"] if x["name"] == "J2"][0]
    spec = {"name": "J2", "arc": float(j["arc_on_reference_mm"]),
            "point_mm": j["point_mm"], "target": key_of(j["outgoing_branch"]),
            "competitors": [key_of(c) for c in j.get("competitors") or []]}
    return spec, build_junction_geoms(spec, lines, radii)


def parse_mode(mode: Optional[str]) -> Dict:
    m = str(mode or "")
    seg = None
    mm = re.search(r"seg(\d+)_end", m)
    if mm:
        seg = int(mm.group(1))
    mark = None
    mk = re.search(r":mark:([A-Za-z0-9_.]+)$", m)
    if mk:
        mark = mk.group(1)
    tag = TAG_RE.search(m)
    return {"mode": m, "is_seg_end": seg is not None, "seg_end": seg,
            "mark": mark, "tag": (tag.group(1) if tag else m)}


def build_windows(recs: List[dict]) -> List[Dict]:
    """按 mode 序列切出段窗口与 mark 点（只用 run_nav 记录，时间轴即 step）。"""
    segs: List[Dict] = []
    marks: List[Dict] = []
    cur = {"tag": None, "i0": 0}
    for i, r in enumerate(recs):
        pm = parse_mode(r.get("mode"))
        tag = pm["tag"]
        if pm["mark"] is not None:
            marks.append({"label": pm["mark"], "i": i, "step": int(r["step"]),
                          "s_w": float(r["arc_mm"])})
        if tag != cur["tag"]:
            if cur["tag"] is not None and i - 1 >= cur["i0"]:
                segs.append({"tag": cur["tag"], "i0": cur["i0"], "i1": i - 1})
            cur = {"tag": tag, "i0": i}
    if cur["tag"] is not None:
        segs.append({"tag": cur["tag"], "i0": cur["i0"], "i1": len(recs) - 1})
    return segs, marks


def seg_metrics(recs: List[dict], a: int, b: int, spec, grp) -> Dict:
    r0, r1 = recs[a], recs[b]
    p0 = np.asarray(r0["tip_pos_mm"], float)
    p1 = np.asarray(r1["tip_pos_mm"], float)
    t0 = grp["b153"].project(p0)
    t1 = grp["b153"].project(p1)
    c0 = grp["b48"].project(p0)
    c1 = grp["b48"].project(p1)
    dxw = float(r1["material_mm"]) - float(r0["material_mm"])
    dxc = float(r1["cath_material_mm"]) - float(r0["cath_material_mm"])
    ds = float(r1["arc_mm"]) - float(r0["arc_mm"])
    dlT = float(t1["depth_mm"]) - float(t0["depth_mm"])
    gaps = [(r.get("safety") or {}).get("min_surface_gap")
            for r in recs[a:b + 1]]
    gaps = [g for g in gaps if g is not None]
    return {"step0": int(r0["step"]), "step1": int(r1["step"]),
            "n_steps": int(r1["step"]) - int(r0["step"]) + 1,
            "s_w0": round(float(r0["arc_mm"]), 3), "s_w1": round(float(r1["arc_mm"]), 3),
            "expo0": round(float(r0["exposure_material_mm"]), 3),
            "expo1": round(float(r1["exposure_material_mm"]), 3),
            "dx_w": round(dxw, 4), "dx_c": round(dxc, 4), "ds_w": round(ds, 4),
            "dl_T": round(dlT, 4),
            "d_T0": round(float(t0["d_mm"]), 3), "d_T1": round(float(t1["d_mm"]), 3),
            "d_C0": round(float(c0["d_mm"]), 3), "d_C1": round(float(c1["d_mm"]), 3),
            "l_T0": round(float(t0["depth_mm"]), 3), "l_T1": round(float(t1["depth_mm"]), 3),
            "free_arc": (r1.get("free_segment") or {}).get("free_arc_mm"),
            "free_turn": (r1.get("free_segment") or {}).get("free_turn_total_deg"),
            "min_gap": (round(min(gaps), 5) if gaps else None),
            "n_neg_gap": sum(1 for g in gaps if g < 0.0),
            "eta_s": (round(ds / dxw, 3) if dxw >= 0.10 else None),
            "eta_T": (round(dlT / dxw, 3) if dxw >= 0.10 else None)}


def analyze(run: str, plan: Optional[dict], spec, grp) -> Dict:
    d = json.loads((V1 / f"runs/{run}/run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in d["records"] if int(r["step"]) >= 0]
    segs, marks = build_windows(recs)
    out = {"run": run, "n_steps": len(recs),
           "stop_reason": d["summary"].get("stop_reason"),
           "min_gap_run": d["summary"].get("min_surface_gap_all_substeps_mm"),
           "n_below_tol_run": d["summary"].get("n_substeps_below_minus_tol"),
           "segments": [], "trials": [], "plan": plan}

    # ---- 段表 ----
    kinds = [s["tag"] for s in segs]
    for k, s in enumerate(segs):
        m = seg_metrics(recs, s["i0"], s["i1"], spec, grp)
        m["seg_index"] = k
        m["kind"] = s["tag"]
        out["segments"].append(m)

    # ---- 试验窗口：两个 mark 之间（含所有零动作步）----
    for i in range(len(marks) - 1):
        a, b = marks[i], marks[i + 1]
        m = seg_metrics(recs, a["i"], b["i"], spec, grp)
        inner = [s for s in out["segments"]
                 if a["i"] <= segs_index(segs, s["seg_index"]) ["i0"] and
                 segs_index(segs, s["seg_index"])["i1"] <= b["i"]]
        roll = sum(x["dl_T"] for x in inner if x["kind"] == "roll")
        push = sum(x["dl_T"] for x in inner if x["kind"] == "push")
        zero = sum(x["dl_T"] for x in inner
                   if x["kind"] not in ("roll", "push", "retract_material",
                                        "retract_joint", "cath_retract"))
        retr = sum(x["dl_T"] for x in inner
                   if x["kind"] in ("retract_material", "retract_joint", "cath_retract"))
        m.update({"group_label_v1": a["label"],
                  "group_label": "->".join(x["kind"] for x in inner
                                           if x["kind"] not in ("mark",)),
                  "v1_label": a["label"],
                  "parts": {k2: round(v2, 4) for k2, v2 in
                            (("roll", roll), ("push", push), ("zero_action", zero),
                             ("retract", retr))},
                  "closure_residual": round(m["dl_T"] - (roll + push + zero + retr), 6),
                  "eta_T_push": None})
        pw = [x for x in inner if x["kind"] == "push" and x["dx_w"] >= 0.10]
        if pw:
            m["eta_T_push"] = round(sum(x["dl_T"] for x in pw)
                                    / sum(x["dx_w"] for x in pw), 3)
        m["terms"] = [{"kind": x["kind"], "steps": x["n_steps"],
                       "dl_T": x["dl_T"], "dx_w": x["dx_w"],
                       "expo0": x["expo0"]} for x in inner]
        out["trials"].append(m)
    return out


def segs_index(segs, idx):
    return segs[idx]


def main() -> None:
    task = json.loads(TASK.read_text())
    spec, grp = j2_geoms(task)
    res = []
    for run in RUNS:
        plan = None
        for cand in ("plan_support_ladder", "plan_ablation", "plan_ablation2"):
            p = V1 / f"configs/{cand}.json"
            if p.exists():
                j = json.loads(p.read_text())
                if j.get("name", "").split("_")[0][:3].lower() in run.lower() or True:
                    plan = plan or {}
        res.append(analyze(run, plan, spec, grp))

    (HERE / "analysis/corrected_mech_summary.json").write_text(
        json.dumps({"runs": res,
                    "definitions": {
                        "expo0": "段/窗口起点材料露出量 x_w-x_c（mm）",
                        "eta_T": "Δl_T/Δx_w（整窗，含滚转与零动作）",
                        "eta_T_push": "仅推进段 Δl_T/Δx_w",
                        "parts": "窗口内按动作类型的 Δl_T 分解（roll/push/zero_action/retract）",
                        "closure_residual": "整窗 Δl_T 减去各分项之和的残差（应≈0）",
                        "min_gap": "该 step 区间内逐环境步最低安全间隙（时间窗口）"}},
                   ensure_ascii=False, indent=1), encoding="utf-8")

    # ---- 表 ----
    lines = ["# 修正后的机制实验汇总（v2 重算，原始产物未覆盖）", "",
             "## 支撑阶梯（横坐标=推进段起点露出量）", "",
             "| run | 段 | 起点 l_e (mm) | 步 | Δs_w | Δl_T | Δx_w | η_s | η_T_push | 段末 d_T | 自由段转角 | 最低间隙 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in res:
        if not r["run"].startswith("R1"):
            continue
        for s in r["segments"]:
            if s["kind"] != "push":
                continue
            lines.append(
                f"| {r['run']} | {s['seg_index']} | {s['expo0']} | {s['n_steps']} | "
                f"{s['ds_w']} | {s['dl_T']} | {s['dx_w']} | "
                f"{'-' if s['eta_s'] is None else s['eta_s']} | "
                f"{'-' if s['eta_T'] is None else s['eta_T']} | {s['d_T1']} | "
                f"{'-' if s['free_turn'] is None else round(s['free_turn'])} | {s['min_gap']} |")
    lines += ["", "## 消融窗口（含零动作步的完整分解）", "",
              "| run | 组（实际动作序列） | 步 | Δl_T | roll | push | zero | retract | 残差 | η_T(整窗) | η_T_push | 最低间隙 |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in res:
        if r["run"].startswith("R1"):
            continue
        for t in r["trials"]:
            lines.append(
                f"| {r['run']} | {t['group_label']} | {t['n_steps']} | {t['dl_T']} | "
                f"{t['parts']['roll']} | {t['parts']['push']} | {t['parts']['zero_action']} | "
                f"{t['parts']['retract']} | {t['closure_residual']} | "
                f"{'-' if t['eta_T'] is None else t['eta_T']} | "
                f"{'-' if t['eta_T_push'] is None else t['eta_T_push']} | {t['min_gap']} |")
    (HERE / "analysis/corrected_mech_summary.md").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines))

    # ---- CSV ----
    with open(HERE / "analysis/phase_decomposition_corrected.csv", "w", newline="",
              encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["run", "seg_index", "kind", "step0", "step1", "n_steps",
                    "expo0", "expo1", "ds_w", "dl_T", "dx_w", "dx_c",
                    "d_T0", "d_T1", "d_C1", "l_T0", "l_T1", "free_arc", "free_turn",
                    "min_gap", "n_neg_gap", "eta_s", "eta_T"])
        for r in res:
            for s in r["segments"]:
                w.writerow([r["run"], s["seg_index"], s["kind"], s["step0"], s["step1"],
                            s["n_steps"], s["expo0"], s["expo1"], s["ds_w"], s["dl_T"],
                            s["dx_w"], s["dx_c"], s["d_T0"], s["d_T1"], s["d_C1"],
                            s["l_T0"], s["l_T1"], s["free_arc"], s["free_turn"],
                            s["min_gap"], s["n_neg_gap"], s["eta_s"], s["eta_T"]])

    # ---- 图 ----
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        pts = []
        for r in res:
            if not r["run"].startswith("R1"):
                continue
            for s in r["segments"]:
                if s["kind"] == "push":
                    pts.append(s)
        if pts:
            ex = [p["expo0"] for p in pts]
            fig, ax = plt.subplots(1, 2, figsize=(9, 3.4))
            ax[0].plot(ex, [p["dl_T"] for p in pts], "o-")
            ax[0].axhline(0, color="k", lw=0.6)
            ax[0].set_xlabel("材料露出量 at push start (mm)")
            ax[0].set_ylabel("Δl_T (mm)")
            ax[1].plot(ex, [p["d_T1"] for p in pts], "s-", color="C3")
            ax[1].set_xlabel("材料露出量 at push start (mm)")
            ax[1].set_ylabel("push 末 d_T (mm)")
            for a in ax:
                a.grid(alpha=0.3)
            fig.tight_layout()
            fig.savefig(HERE / "analysis/fig_support_corrected.png", dpi=130)
        ab = [t for r in res if not r["run"].startswith("R1") for t in r["trials"]]
        if ab:
            lab = [f"{t['group_label'][:24]}" for t in ab]
            fig, ax = plt.subplots(figsize=(max(7, 0.6 * len(ab)), 3.6))
            ax.bar(range(len(ab)), [t["dl_T"] for t in ab], color="C0")
            ax.set_xticks(range(len(ab)))
            ax.set_xticklabels(lab, rotation=55, ha="right", fontsize=6)
            ax.axhline(0, color="k", lw=0.6)
            ax.set_ylabel("窗口 Δl_T (mm)")
            fig.tight_layout()
            fig.savefig(HERE / "analysis/fig_ablation_corrected.png", dpi=130)
        print("figures → analysis/fig_support_corrected.png, fig_ablation_corrected.png")
    except Exception as exc:                                # noqa: BLE001
        print(f"[warn] figure skipped: {exc}")


if __name__ == "__main__":
    main()
