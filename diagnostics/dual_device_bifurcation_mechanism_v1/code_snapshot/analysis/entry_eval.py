"""离线分叉进入评测（严格口径，修正历史工具的全部已知宽松点）。

本模块只读 run 记录与冻结拓扑，不参与控制，不修改任何历史文件。

修正项（对应任务 §3.2 清单）：
R1 连续环境步：三帧必须是 **step 号连续 +1 的环境步**，不是“筛选后的相邻记录”。
R2 安全联合：每一帧都要求当步 `safety.ok is True`（历史工具只记录不要求）。
R3 归属一致：目标支必须在走廊内且深度达标；竞争支在走廊内且深度 ≥ VETO 时**否决**；
   同时要求 d_target + LEAD <= min d_competitor。
R4 顺序：前序分叉必须已在**更早的 step** 获批（不是“分析顺序上的前一个”）。
R5 持续推进：窗口内目标支深度增量 ≥ ADV_MM（不能只靠单帧投影）。
R6 明确报告“竞争支真实进入”的最大深度，避免把“目标支深度为 0”误当退出。
R7 两套口径并列：严格 d<=R，与容差 d<=R+TOL（TOL=0.10/0.25），且容差口径**必须**安全通过；
   任何成功都必须同时给出严格口径结果，禁止只用宽松口径宣布成功。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
for _p in (ROOT, ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env",
           ROOT / "diagnostics/multi_path_long_range_validation_v1"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from reference_path import BranchSet                                  # noqa: E402
from branch_entry import build_junction_geoms                          # noqa: E402

DEPTH_MIN = 0.50
ADV_MM = 0.30
LEAD_MM = 0.15
VETO_DEPTH = 0.55
WINDOW_STEPS = 3
NEIGH_MM = 12.0


def key_of(name: str) -> str:
    return name.replace("brain_branch_", "b")


def junction_geoms(task: dict) -> Dict[str, dict]:
    bs = BranchSet(list(task["branch_set"]))
    lines = {n: np.asarray(ln.points, float) for n, ln in bs.lines.items()}
    radii = {n: (None if ln.radii is None else np.asarray(ln.radii, float))
             for n, ln in bs.lines.items()}
    out = {}
    for j in task["junctions"]:
        junc = {"name": j["name"], "arc": float(j["arc_on_reference_mm"]),
                "point_mm": j["point_mm"],
                "target": key_of(j["outgoing_branch"]),
                "competitors": [key_of(c) for c in j.get("competitors") or []]}
        out[j["name"]] = {"spec": junc,
                          "grp": build_junction_geoms(junc, lines, radii)}
    return out


def _frames(run_dir: Path, task: dict, geoms: Dict[str, dict]):
    d = json.loads((run_dir / "run_nav.json").read_text(encoding="utf-8"))
    recs = [r for r in d["records"] if int(r["step"]) >= 0]
    frames: Dict[str, List[dict]] = {}
    for name, g in geoms.items():
        arc_j = float(g["spec"]["arc"])
        tgt = g["spec"]["target"]
        comps = g["spec"]["competitors"]
        rows = []
        for r in recs:
            if abs(float(r["arc_mm"]) - arc_j) > NEIGH_MM:
                continue
            p = np.asarray(r["tip_pos_mm"], float)
            t = g["grp"][tgt].project(p) if tgt in g["grp"] else None
            if t is None:
                continue
            crow = {}
            for c in comps:
                if c in g["grp"]:
                    crow[c] = g["grp"][c].project(p)
            rows.append({
                "step": int(r["step"]), "arc": float(r["arc_mm"]),
                "depth": float(t["depth_mm"]), "d_target": float(t["d_mm"]),
                "R": float(t["radius_mm"]), "inside_strict": bool(t["inside_corridor"]),
                "safety_ok": bool((r.get("safety") or {}).get("ok") is True),
                "min_gap": (r.get("safety") or {}).get("min_surface_gap"),
                "comps": {c: {"d": float(v["d_mm"]), "depth": float(v["depth_mm"]),
                              "inside": bool(v["inside_corridor"])}
                          for c, v in crow.items()},
                "expo": float(r.get("exposure_material_mm") or 0.0),
                "mode": r.get("mode"),
            })
        frames[name] = rows
    return frames, d["summary"]


def evaluate(run_dir: Path, task: dict, geoms: Dict[str, dict],
             tol: float = 0.0) -> dict:
    frames, summary = _frames(run_dir, task, geoms)
    out = {"run": run_dir.name, "tol_mm": float(tol),
           "stop_reason": summary.get("stop_reason"),
           "n_env_steps": summary.get("n_env_steps"),
           "max_safe_arc_mm": summary.get("max_safe_arc_mm"),
           "final_goal_distance_mm": summary.get("final_goal_distance_mm"),
           "min_surface_gap_all_substeps_mm":
               summary.get("min_surface_gap_all_substeps_mm"),
           "n_substeps_below_minus_tol": summary.get("n_substeps_below_minus_tol"),
           "junctions": {}}
    prev_step = -1
    for name in [j["name"] for j in task["junctions"]]:
        rows = frames[name]
        tgt = geoms[name]["spec"]["target"]
        approved = None
        # R1/R2/R3/R5：滑窗（要求连续环境步）
        for i in range(0, max(0, len(rows) - WINDOW_STEPS + 1)):
            w = rows[i:i + WINDOW_STEPS]
            if not (w[1]["step"] == w[0]["step"] + 1 and w[2]["step"] == w[1]["step"] + 1):
                continue
            ok = []
            for f in w:
                d_ok = (f["d_target"] <= f["R"] + tol) if tol > 0 else f["inside_strict"]
                comp_veto = any(c["inside"] and c["depth"] >= VETO_DEPTH
                                for c in f["comps"].values())
                lead = (min(c["d"] for c in f["comps"].values()) - f["d_target"]
                        if f["comps"] else 1e9)
                ok.append(bool(d_ok and f["depth"] >= DEPTH_MIN and not comp_veto
                               and lead >= LEAD_MM and f["safety_ok"]))
            adv = w[-1]["depth"] - w[0]["depth"]
            if all(ok) and adv >= ADV_MM:
                approved = {"step": w[-1]["step"], "arc": w[-1]["arc"],
                            "depth": w[-1]["depth"], "adv_mm": adv,
                            "min_gap_in_window": min(f["min_gap"] for f in w
                                                     if f["min_gap"] is not None),
                            "expo": w[-1]["expo"]}
                break
        # R4：顺序必须严格递增
        ordered = bool(approved and approved["step"] > prev_step)
        if approved and not ordered:
            approved["order_violation"] = True
        if approved and ordered:
            prev_step = approved["step"]
        # R6：竞争支真实进入深度（是否存在“已进竞争支”）
        comp_max = {c: max((f["comps"][c]["depth"] for f in rows
                            if c in f["comps"]), default=None)
                    for c in geoms[name]["spec"]["competitors"]}
        comp_entered = {c: any(f["comps"].get(c, {}).get("inside")
                               and f["comps"][c]["depth"] >= 1.0 for f in rows)
                        for c in comp_max}
        out["junctions"][name] = {
            "arc": geoms[name]["spec"]["arc"], "target": tgt,
            "competitors": geoms[name]["spec"]["competitors"],
            "approved": bool(approved and ordered),
            "approved_window": approved,
            "prior_step": None if prev_step < 0 else prev_step,
            "max_depth_mm": max((f["depth"] for f in rows), default=None),
            "max_d_target_mm": max((f["d_target"] for f in rows), default=None),
            "n_frames_in_window": len(rows),
            "n_safety_fail_frames": int(sum(1 for f in rows if not f["safety_ok"])),
            "competitor_max_depth_mm": comp_max,
            "competitor_entered": comp_entered,
            "first_step": (rows[0]["step"] if rows else None),
            "last_step": (rows[-1]["step"] if rows else None),
        }
    out["all_approved"] = all(j["approved"] for j in out["junctions"].values())
    return out


HIST = {
    "D2_goal(v3)": "diagnostics/practical_long_range_navigation_v3/runs/D2_goal",
    "D_p2exact(v2)": "diagnostics/practical_long_range_navigation_v2/runs/D_p2exact",
    "B_long(v2)": "diagnostics/practical_long_range_navigation_v2/runs/B_long",
    "E_tol(v2)": "diagnostics/practical_long_range_navigation_v2/runs/E_tol",
    "F_goal(v2)": "diagnostics/practical_long_range_navigation_v2/runs/F_goal",
    "A_phase(v2)": "diagnostics/practical_long_range_navigation_v2/runs/A_phase",
    "C_ratchet(v2)": "diagnostics/practical_long_range_navigation_v2/runs/C_ratchet",
}


def main() -> None:
    task = json.loads((ROOT / "diagnostics/practical_long_range_navigation_v3/tasks/"
                       "task_A_branch_137.json").read_text())
    geoms = junction_geoms(task)
    res = {}
    for label, rel in HIST.items():
        rd = ROOT / rel
        if not (rd / "run_nav.json").exists():
            continue
        res[label] = {f"tol_{t:g}": evaluate(rd, task, geoms, tol=t)
                      for t in (0.0, 0.10, 0.25)}
    out = {"criterion": {"depth_min_mm": DEPTH_MIN, "advance_mm": ADV_MM,
                         "lead_mm": LEAD_MM, "competitor_veto_depth_mm": VETO_DEPTH,
                         "window_steps": WINDOW_STEPS, "neighbourhood_mm": NEIGH_MM,
                         "requires": ["连续 step+1 环境步", "每帧 safety.ok",
                                      "目标支走廊内且 depth>=0.5",
                                      "竞争支 depth<0.55 否决",
                                      "d_target+0.15<=min d_comp",
                                      "窗口深度增量>=0.30",
                                      "前序分叉 step 更早"]},
           "runs": res}
    (HERE / "analysis/offline_entry_audit.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{'run':16s} {'tol':>4s} " + " ".join(f"{n:>22s}" for n in
                                                 ("J1", "J2", "J3")))
    for label in res:
        for tol in ("tol_0", "tol_0.1", "tol_0.25"):
            row = res[label][tol]
            cells = []
            for n, j in row["junctions"].items():
                cmax = j["competitor_max_depth_mm"]
                ctxt = ",".join(f"{c}:{v:.2f}" for c, v in cmax.items()
                                if v is not None)
                if j["approved"]:
                    cells.append(f"PASS s{j['approved_window']['step']} "
                                 f"d{j['approved_window']['depth']:.2f}")
                elif j["max_depth_mm"] is None:
                    cells.append("no   (no frames)")
                else:
                    cells.append(f"no   dep={j['max_depth_mm']:.2f} c[{ctxt}]")
            print(f"{label:16s} {tol:>6s} " + " ".join(f"{c:>22s}" for c in cells))
    print("→ analysis/offline_entry_audit.json")


if __name__ == "__main__":
    main()
