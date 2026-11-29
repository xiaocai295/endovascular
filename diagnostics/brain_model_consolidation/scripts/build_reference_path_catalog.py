"""审查全部参考路径集合，建立 CA-DFR 生产路径集与逐条分类。

输出:
  results/reference_path_validation.csv
  results/reference_path_catalog.json
  data/ica_paths/brain_ca_dfr/{manifest.json, brain_branch_*.npy, *_smoothed.npy}
"""
from __future__ import annotations

import csv
import glob
import hashlib
import json
import os
import shutil
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
OUT = ENDO / "diagnostics/brain_model_consolidation/results"
OUT.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(ENDO / "diagnostics/brain_geometry_baseline/scripts"))
import gbcommon as gb  # noqa: E402

INSERTION = np.array([57.28, 86.30, 5.91])
KAPPA_LIMIT = 1.5          # 1/mm, 原方法 physical_validation 定义
WALL_LIMIT = 0.20          # mm, req_clear_mm
CA_DIR = ENDO / "data/ica_paths/brain_ca_dfr"


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


def sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def kappa(P):
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    if len(seg) < 3:
        return np.array([0.0])
    u = np.diff(P, axis=0) / np.maximum(seg[:, None], 1e-12)
    t = np.vstack([u, u[-1]])
    du = t[2:] - t[:-2]
    li = (seg[1:] + seg[:-1]) / 2
    return np.linalg.norm(du, axis=1) / (2 * np.maximum(li, 1e-12))


def tangent_angles(P):
    seg = np.diff(P, axis=0)
    ln = np.linalg.norm(seg, axis=1)
    ok = ln > 1e-9
    if ok.sum() < 2:
        return np.array([0.0])
    u = seg[ok] / ln[ok, None]
    dot = np.clip(np.einsum("ij,ij->i", u[1:], u[:-1]), -1, 1)
    return np.degrees(np.arccos(dot))


def branch_sequence(P, tree, branch_ids):
    """最近中心线分支 id 序列（压缩连续重复）。"""
    _, idx = tree.query(P)
    ids = branch_ids[idx]
    seq = [ids[0]]
    for v in ids[1:]:
        if v != seq[-1]:
            seq.append(v)
    return [int(v) for v in seq]


def branch_coverage(P, branch_P, tol=1.5):
    """路径对目标分支中心线的弧长覆盖率（0..1）。"""
    s_b = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(branch_P, axis=0), axis=1))])
    if s_b[-1] <= 1e-9:
        return 0.0
    ss = np.arange(0.0, s_b[-1], 0.05)
    dense = np.stack([np.interp(ss, s_b, branch_P[:, i]) for i in range(3)], axis=1)
    tr = cKDTree(dense)
    dist, idx = tr.query(P)
    m = dist < tol
    if m.sum() < 2:
        return 0.0
    return float((ss[idx[m]].max() - ss[idx[m]].min()) / s_b[-1])


def main():
    t0 = time.time()
    log("loading local raw STL (endovascular/data/brain) ...")
    Vr, Fr = gb.read_binary_stl(ENDO / "data/brain/raw/brain_vascular.stl")
    Vw, Fw = gb.weld(Vr, Fr)
    q_raw = gb.SurfaceQuery(Vw, Fw, "raw")
    log("loading local collision OBJ ...")
    Vc, Fc = gb.read_obj(ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj")
    q_col = gb.SurfaceQuery(Vc, Fc, "coll")

    # 中心线分支用于拓扑序列
    bj = json.load(open(ENDO / "repositories/stEVE_bench/data/cerebrovascular/branches.json"))
    pts, bids, ends = [], [], {}
    for b in bj["branches"]:
        P = np.asarray(b["coordinates"], float)
        pts.append(P)
        bids += [int(b["name"].split("_")[-1])] * len(P)
        ends[int(b["name"].split("_")[-1])] = (P[0], P[-1])
    pts = np.vstack(pts)
    bids = np.asarray(bids)
    tree = cKDTree(pts)

    rows = []
    catalog = {"generated": time.strftime("%Y-%m-%dT%H:%M:%S"), "insertion_mm": INSERTION.tolist(),
               "kappa_limit_1_per_mm": KAPPA_LIMIT, "wall_limit_mm": WALL_LIMIT, "paths": []}

    # 目标分支的真实中心线（用于覆盖率检查）
    branch_centerlines = {int(b["name"].split("_")[-1]): np.asarray(b["coordinates"], float)
                          for b in bj["branches"]}
    # stitched manifest 的目标定义由 target_goal() 决定，作为目标点基准
    stitched_goals = {e["branch"]: np.asarray(e["goal_mm"], float)
                      for e in json.load(open(ENDO / "data/ica_paths/brain_stitched/manifest.json"))}

    # ---------------- CA-DFR / LTTO (brain/*.npy)
    raw_files = [f for f in sorted(glob.glob(str(ENDO / "data/ica_paths/brain/brain_branch_*.npy")))
                 if not f.endswith("_smoothed.npy") and not f.endswith("_coarse.npy")
                 and not f.endswith("_start_goal.npy")]
    for f in raw_files:
        name = Path(f).stem
        bid = int(name.split("_")[-1])
        sm = ENDO / f"data/ica_paths/brain/{name}_smoothed.npy"
        if not sm.exists():
            continue
        summary = ENDO / f"data/ica_paths/brain/{name}_summary.json"
        meta = json.load(open(summary)) if summary.exists() else {}
        pv = meta.get("physical_validation", {})
        P = np.load(sm).astype(float) * 1000.0  # m -> mm
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        k = kappa(P)
        _, d_raw, _ = q_raw.closest(P)
        _, d_col, _ = q_col.closest(P)
        ang = tangent_angles(P)
        seq = branch_sequence(P, tree, bids)
        goal = np.asarray(meta.get("goal_xyz_m", [np.nan] * 3), float) * 1000.0
        goal_err = float(np.linalg.norm(P[-1] - goal)) if np.isfinite(goal).all() else float("nan")
        start_err = float(np.linalg.norm(P[0] - INSERTION))
        dup = int((seg < 1e-6).sum())
        jump = int((seg > max(5 * np.median(seg), 2.0)).sum())
        cov = branch_coverage(P, branch_centerlines[bid])
        tgt = stitched_goals.get(name)
        end_tgt = float(np.linalg.norm(P[-1] - tgt)) if tgt is not None else float("nan")
        target_ok = bool(cov >= 0.90 and np.isfinite(end_tgt) and end_tgt <= 2.0)
        metrics = dict(
            path_set="brain_ca_dfr", branch=name, path_kind="ltto_ca_dfr_smoothed",
            units="m", file=str(sm.relative_to(ENDO)), sha256=sha256(sm),
            n_points=len(P), length_mm=float(seg.sum()),
            spacing_p50_mm=float(np.median(seg)), spacing_max_mm=float(seg.max()),
            n_duplicate_points=dup, n_jump_segments=jump,
            kappa_p95_1_per_mm=float(np.percentile(k, 95)), kappa_max_1_per_mm=float(k.max()),
            tangent_angle_p95_deg=float(np.percentile(ang, 95)), tangent_angle_max_deg=float(ang.max()),
            wall_min_raw_mm=float(d_raw.min()), wall_min_coll_mm=float(d_col.min()),
            wall_min_esdf_mm=float(pv.get("smoothed_wall_min_mm", np.nan)),
            start_err_mm=start_err, goal_err_mm=goal_err,
            target_branch_coverage=float(cov), end_to_benchmark_goal_mm=end_tgt,
            branch_sequence="->".join(map(str, seq)),
            ca_dfr_optimized=True,
            physical_feasible=bool(pv.get("physical_feasible", False)),
            kappa_ok=bool(np.percentile(k, 95) <= KAPPA_LIMIT),
            wall_ok=bool(d_col.min() >= WALL_LIMIT),
            start_ok=bool(start_err <= 0.5), goal_ok=bool(goal_err <= 1.0),
            target_ok=target_ok,
            duplicate_ok=bool(dup == 0), jump_ok=bool(jump == 0),
        )
        if all([metrics["physical_feasible"], metrics["kappa_ok"], metrics["wall_ok"],
                metrics["start_ok"], metrics["goal_ok"], metrics["target_ok"],
                metrics["duplicate_ok"], metrics["jump_ok"]]):
            metrics["decision"] = "REUSE"
        elif not metrics["target_ok"]:
            metrics["decision"] = "ENTRY_ONLY"
        elif metrics["start_ok"] and metrics["goal_ok"] and metrics["kappa_ok"]:
            metrics["decision"] = "VALIDATE"
        else:
            metrics["decision"] = "RETIRE"
        rows.append(metrics)
        catalog["paths"].append({k2: v for k2, v in metrics.items() if k2 not in ("sha256",)})

    log(f"CA-DFR paths: {len(rows)} (REUSE {sum(r['decision']=='REUSE' for r in rows)})")

    # ---------------- brain_stitched
    st_man = json.load(open(ENDO / "data/ica_paths/brain_stitched/manifest.json"))
    for e in st_man:
        if e.get("status") != "ok":
            continue
        raw = Path(e["out"])
        sm = raw.with_name(raw.stem + "_smoothed.npy")
        P = np.load(raw).astype(float)
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        k = kappa(P)
        _, d_raw, _ = q_raw.closest(P)
        _, d_col, _ = q_col.closest(P)
        ang = tangent_angles(P)
        seq = branch_sequence(P, tree, bids)
        bid = int(e["branch"].split("_")[-1])
        cov = branch_coverage(P, branch_centerlines[bid])
        g = np.asarray(e["goal_mm"], float)
        rows.append(dict(
            path_set="brain_stitched", branch=e["branch"], path_kind="centerline_stitched_unsmoothed",
            units="mm", file=str(raw.relative_to(ENDO)), sha256=sha256(raw),
            n_points=len(P), length_mm=float(seg.sum()),
            spacing_p50_mm=float(np.median(seg)), spacing_max_mm=float(seg.max()),
            n_duplicate_points=int((seg < 1e-6).sum()),
            n_jump_segments=int((seg > max(5 * np.median(seg), 2.0)).sum()),
            kappa_p95_1_per_mm=float(np.percentile(k, 95)), kappa_max_1_per_mm=float(k.max()),
            tangent_angle_p95_deg=float(np.percentile(ang, 95)), tangent_angle_max_deg=float(ang.max()),
            wall_min_raw_mm=float(d_raw.min()), wall_min_coll_mm=float(d_col.min()),
            wall_min_esdf_mm=float("nan"),
            start_err_mm=float(np.linalg.norm(P[0] - INSERTION)),
            goal_err_mm=float(np.linalg.norm(P[-1] - np.asarray(e["goal_mm"], float))),
            target_branch_coverage=float(cov),
            end_to_benchmark_goal_mm=float(np.linalg.norm(P[-1] - g)),
            target_ok=bool(cov >= 0.90 and np.linalg.norm(P[-1] - g) <= 2.0),
            branch_sequence="->".join(map(str, seq)),
            ca_dfr_optimized=False, physical_feasible=False,
            kappa_ok=bool(np.percentile(k, 95) <= KAPPA_LIMIT),
            wall_ok=bool(d_col.min() >= WALL_LIMIT),
            start_ok=bool(np.linalg.norm(P[0] - INSERTION) <= 0.5),
            goal_ok=bool(np.linalg.norm(P[-1] - np.asarray(e["goal_mm"], float)) <= 1.0),
            duplicate_ok=bool((seg < 1e-6).sum() == 0),
            jump_ok=bool((seg > max(5 * np.median(seg), 2.0)).sum() == 0),
            decision="BASELINE_ONLY",
            smoothed_duplicate_sha_equal=bool(sm.exists() and sha256(sm) == sha256(raw)),
        ))

    # ---------------- brain_feasible
    fb_man = json.load(open(ENDO / "data/ica_paths/brain_feasible/manifest.json"))
    for e in fb_man:
        raw = Path(e["out"])
        P = np.load(raw).astype(float)
        seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
        k = kappa(P)
        _, d_raw, _ = q_raw.closest(P)
        _, d_col, _ = q_col.closest(P)
        ang = tangent_angles(P)
        seq = branch_sequence(P, tree, bids)
        bid = int(e["branch"].split("_")[-1])
        cov = branch_coverage(P, branch_centerlines[bid])
        g = np.asarray(e["goal_mm"], float)
        rows.append(dict(
            path_set="brain_feasible", branch=e["branch"], path_kind="postprocessed_feasible_centerline",
            units="mm", file=str(raw.relative_to(ENDO)), sha256=sha256(raw),
            n_points=len(P), length_mm=float(seg.sum()),
            spacing_p50_mm=float(np.median(seg)), spacing_max_mm=float(seg.max()),
            n_duplicate_points=int((seg < 1e-6).sum()),
            n_jump_segments=int((seg > max(5 * np.median(seg), 2.0)).sum()),
            kappa_p95_1_per_mm=float(np.percentile(k, 95)), kappa_max_1_per_mm=float(k.max()),
            tangent_angle_p95_deg=float(np.percentile(ang, 95)), tangent_angle_max_deg=float(ang.max()),
            wall_min_raw_mm=float(d_raw.min()), wall_min_coll_mm=float(d_col.min()),
            wall_min_esdf_mm=float("nan"),
            start_err_mm=float(np.linalg.norm(P[0] - INSERTION)),
            goal_err_mm=float(np.linalg.norm(P[-1] - np.asarray(e["goal_mm"], float))),
            target_branch_coverage=float(cov),
            end_to_benchmark_goal_mm=float(np.linalg.norm(P[-1] - g)),
            target_ok=bool(cov >= 0.90 and np.linalg.norm(P[-1] - g) <= 2.0),
            branch_sequence="->".join(map(str, seq)),
            ca_dfr_optimized=False,
            physical_feasible=bool(e.get("wire_ok", False)),
            kappa_ok=bool(np.percentile(k, 95) <= KAPPA_LIMIT),
            wall_ok=bool(d_col.min() >= WALL_LIMIT),
            start_ok=bool(np.linalg.norm(P[0] - INSERTION) <= 0.5),
            goal_ok=bool(np.linalg.norm(P[-1] - np.asarray(e["goal_mm"], float)) <= 1.0),
            duplicate_ok=bool((seg < 1e-6).sum() == 0),
            jump_ok=bool((seg > max(5 * np.median(seg), 2.0)).sum() == 0),
            decision="VALIDATE",
        ))

    fields = []
    for r in rows:
        for k2 in r:
            if k2 not in fields:
                fields.append(k2)
    for r in rows:
        for k2 in fields:
            r.setdefault(k2, "")
    with open(OUT / "reference_path_validation.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    with open(OUT / "reference_path_catalog.json", "w", encoding="utf-8") as f:
        json.dump({"catalog": catalog, "rows": rows}, f, indent=2, ensure_ascii=False)

    # ---------------- 建立 CA-DFR 生产目录
    CA_DIR.mkdir(parents=True, exist_ok=True)
    reuse = [r for r in rows if r["path_set"] == "brain_ca_dfr" and r["decision"] == "REUSE"]
    reuse_names = {r["branch"] for r in reuse}
    # 清理本目录内不属于当前 REUSE 集合的路径文件（仅限本脚本生成的 brain_branch_*.npy）
    for f in list(CA_DIR.glob("brain_branch_*.npy")):
        stem = f.stem[: -len("_smoothed")] if f.stem.endswith("_smoothed") else f.stem
        if stem not in reuse_names:
            f.unlink()
            log(f"removed stale CA-DFR file {f.name}")
    for r in reuse:
        name = r["branch"]
        src_raw = ENDO / f"data/ica_paths/brain/{name}.npy"
        src_sm = ENDO / f"data/ica_paths/brain/{name}_smoothed.npy"
        for src in (src_raw, src_sm):
            dst = CA_DIR / src.name
            if dst.exists() and sha256(dst) == sha256(src):
                continue
            shutil.copyfile(src, dst)
    log(f"copied {len(reuse)} CA-DFR pairs to {CA_DIR}")

    entries = []
    for r in reuse:
        name = r["branch"]
        entries.append({
            "branch": name,
            "out": f"data/ica_paths/brain_ca_dfr/{name}_smoothed.npy",
            "raw_ltto": f"data/ica_paths/brain_ca_dfr/{name}.npy",
            "units": "m",
            "path_kind": "ltto_ca_dfr_smoothed",
            "ca_dfr_optimized": True,
            "status": "ok",
            "n_points": r["n_points"],
            "length_mm": round(r["length_mm"], 2),
            "goal_mm": [round(float(v), 4) for v in np.load(ENDO / r["file"]).astype(float)[-1] * 1000.0],
            "kappa_p95_1_per_mm": round(r["kappa_p95_1_per_mm"], 4),
            "kappa_max_1_per_mm": round(r["kappa_max_1_per_mm"], 4),
            "wall_min_esdf_mm": round(r["wall_min_esdf_mm"], 4),
            "wall_min_collision_mm": round(r["wall_min_coll_mm"], 4),
            "sha256": r["sha256"],
            "physical_feasible": True,
            "provenance": "vascular_navigation LTTO/CA-DFR inference (summary.json physical_validation), "
                          "then 10x Laplacian smooth (alpha=0.5); copied byte-identical into endovascular",
        })
    manifest = {
        "schema_version": "reference_path_manifest_v2",
        "path_kind": "ltto_ca_dfr_smoothed",
        "ca_dfr_optimized": True,
        "units": "m",
        "curvature_constraint": {"kappa_p95_1_per_mm_max": KAPPA_LIMIT, "wall_clearance_min_mm": WALL_LIMIT},
        "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "n_paths": len(entries),
        "paths": entries,
    }
    with open(CA_DIR / "manifest.json", "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
    log(f"wrote {CA_DIR/'manifest.json'} ({len(entries)} paths)")

    # ---------------- wire-only 子集（仅 CA-DFR 覆盖的分支）
    for split in ("train", "val"):
        src = ENDO / f"data/ica_paths/brain_wire_only_{split}/manifest.json"
        old = json.load(open(src))
        keep = {e["branch"] for e in old}
        sel = []
        for e in entries:
            if e["branch"] in keep:
                d = dict(e)
                d["benchmark"] = "wire_only"
                sel.append(d)
        out = {
            "schema_version": "reference_path_manifest_v2",
            "path_kind": "ltto_ca_dfr_smoothed",
            "ca_dfr_optimized": True,
            "units": "m",
            "benchmark": "wire_only",
            "curvature_constraint": manifest["curvature_constraint"],
            "generated": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "n_paths": len(sel),
            "paths": sel,
            "coverage_note": f"derived from brain_wire_only_{split} restricted to branches with validated CA-DFR paths; "
                             f"dropped {sorted(keep - {e['branch'] for e in sel})}",
        }
        with open(CA_DIR / f"wire_only_{split}.json", "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2, ensure_ascii=False)
        log(f"wrote wire_only_{split}.json: {len(sel)} paths")

    log(f"done ({time.time()-t0:.1f}s)")


if __name__ == "__main__":
    main()
