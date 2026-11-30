"""v3 安全锁存定位取证（只读）：失败子步的实体球位置、独立几何复算、拓扑邻接。

用法：python diagnose_latch.py [run_dir]
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
V1 = HERE.parent / "long_range_dual_nav_v1"
for p in (CAND, ENDO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
RUN = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else (HERE / "run_goal")

from reference_path import BranchSet, PathTracker, load_path  # noqa: E402


def sd_query(mesh_path):
    from vessel_safety_v2 import SurfaceQuery, read_obj  # noqa: E402
    V, F = read_obj(str(mesh_path))
    return SurfaceQuery(V, F, "collision")


def main():
    z = np.load(RUN / "failure_frames.npz", allow_pickle=True)
    info = json.loads(str(z["info_json"]))
    print("=== 锁存信息 ===")
    print(json.dumps({k: v for k, v in info.items()
                      if k not in ("capsule_check",)}, ensure_ascii=False, indent=1)[:2500])
    cap = info.get("capsule_check") or {}
    print("capsule:", json.dumps({k: cap.get(k) for k in (
        "min_gap", "max_slack_mm", "curve_stretch", "n_segments_checked")}, indent=1))
    print("keys:", list(z.files))

    before = {k[len("before_"):]: z[k] for k in z.files if k.startswith("before_")
              and not k.startswith("before_dof")}
    after = {k[len("after_"):]: z[k] for k in z.files if k.startswith("after_")
             and not k.startswith("after_dof")}
    print("\nbefore coll", before["coll"].shape, "after coll", after["coll"].shape)
    print("before xtips", before["xtips"], "after xtips", after["xtips"])

    # ---- 独立几何复算：对前后两帧所有激活球算有符号净空 ----
    spec = json.loads((V1 / "path_spec.json").read_text())
    ref = load_path("brain_branch_131")
    tracker = PathTracker(ref, window_mm=6.0)
    tracker.reset(len(ref.points) - 1)
    q = sd_query(ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj")
    print("\n=== 前后帧净空（独立复算 sd - radius）===")
    for tag, fr in (("before", before), ("after", after)):
        coll = np.asarray(fr["coll"], float)
        rad = np.asarray(fr["radii"], float)
        ids = np.asarray(fr["ids"], int) if "ids" in fr else None
        act = np.asarray(fr["active"], bool) if "active" in fr else None
        xpl = np.asarray(fr["xpl"], float) if "xpl" in fr else None
        sd = np.asarray(q.signed_clearance_simple(coll), float)
        gap = sd - rad
        order = np.argsort(gap)
        print(f"[{tag}] n={len(coll)} min_gap={gap[order[0]]:.4f} "
              f"n_neg={(gap < 0).sum()} n_below_tol={(gap < -0.02).sum()}")
        for i in order[:5]:
            p = coll[i]
            pr = tracker.project_continuous(p)
            print(f"   i={i:4d} gap={gap[i]:8.4f} r={rad[i]:.4f} sd={sd[i]:8.4f} "
                  f"xpl={None if xpl is None else round(float(xpl[i]), 2)} "
                  f"id={None if ids is None else int(ids[i])} act={None if act is None else bool(act[i])} "
                  f"pos={np.round(p, 3)} ref_s={pr['arc_mm']:.2f} d_ref={pr['lateral_mm']:.2f}")

    # ---- 位移最大的球（真实运动，而不是材料坐标） ----
    cb = np.asarray(before["coll"], float)
    ca = np.asarray(after["coll"], float)
    if cb.shape == ca.shape:
        d = np.linalg.norm(ca - cb, axis=1)
        o = np.argsort(d)[::-1]
        print("\n=== 单子步位移最大的球 ===")
        xa = np.asarray(after.get("xpl", np.zeros(len(ca))), float)
        for i in o[:8]:
            p0, p1 = cb[i], ca[i]
            pr = tracker.project_continuous(p1)
            print(f"   i={i:4d} |d|={d[i]:7.4f} xpl={xa[i]:7.2f} "
                  f"p0={np.round(p0, 3)} p1={np.round(p1, 3)} ref_s={pr['arc_mm']:.2f}")
        print(f"swap check: same-point max d={np.max(np.linalg.norm(ca - cb, axis=1)):.4f}")

    # ---- 附近分支（是否有薄壁嵴/开口） ----
    B = BranchSet(["brain_branch_1", "brain_branch_155", "brain_branch_154",
                   "brain_branch_131", "brain_branch_141", "brain_branch_126",
                   "brain_branch_132"])
    print("\n=== 失败位置附近分支中心线距离 ===")
    coll_a = np.asarray(after["coll"], float)
    sd_a = np.asarray(q.signed_clearance_simple(coll_a), float)
    rad_a = np.asarray(after["radii"], float)
    worst = int(np.argmin(sd_a - rad_a))
    pw = coll_a[worst]
    print("worst point", np.round(pw, 3))
    for n in ("brain_branch_131", "brain_branch_141", "brain_branch_126", "brain_branch_132"):
        i, dd = B.nearest(n, pw)
        print(f"   {n}: d={dd:.3f} mm (centerline index {i}, s={B.branch(n).s[i]:.2f})")
    # 局部管腔半径（沿参考路径）
    cp = json.loads((RUN / "run_nav.json").read_text())["summary"]["clearance_profile_mm"]
    ss = np.asarray(cp["s"], float)
    rr = np.asarray(cp["r"], float)
    pr = tracker.project_continuous(pw)
    j = int(np.argmin(abs(ss - pr["arc_mm"])))
    print(f"参考路径 s={ss[j]:.3f} 处碰撞网格净空半径={rr[j]:.3f} mm；"
          f"失败球到参考中心线={pr['lateral_mm']:.3f} mm，球半径={rad_a[worst]:.4f} mm")
    out = {"info": info, "capsule": {k: cap.get(k) for k in (
                "min_gap", "max_slack_mm", "curve_stretch")},
           "worst_point": pw.tolist(), "worst_ref_s_mm": float(pr["arc_mm"]),
           "worst_lateral_mm": float(pr["lateral_mm"]),
           "lumen_radius_at_s_mm": float(rr[j]),
           "before_xtips": np.asarray(before["xtips"], float).tolist(),
           "after_xtips": np.asarray(after["xtips"], float).tolist()}
    (RUN / "latch_diagnosis.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
