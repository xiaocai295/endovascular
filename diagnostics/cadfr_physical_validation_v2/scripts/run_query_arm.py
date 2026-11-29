"""V2 局部短查询执行器：Coarse / Rule-based / CA-DFR（/Fixed）在同一物理、同一控制器、同一起点。

与 V1 的差异：
  * 支持自定义插入点（在参考路径局部区间起点插入）
  * 逐物理子步记录 LCP 约束冲量（computeConstraintForces=True，只读）
  * 记录查询窗口内的推进、间隙、接触与载荷

单位：constraintForces 为冲量 kg*mm/s = mN*s；力[mN] = 冲量/0.003；N = /1000
（量纲由 calib_sphere 标定：稳态法向冲量 = m*g*dt，dt 减半冲量减半）
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

os.environ.setdefault("DISPLAY", ":99")
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(k, "1")

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
HERE = Path(__file__).resolve().parent
OUT = HERE.parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ENDO / "diagnostics/cadfr_physical_validation_v1/scripts"))

DURATION = 1.0 / 7.5
DT_SUB = 0.003
REACH_TOL_MM = 2.0


class PathIndex:
    def __init__(self, path: np.ndarray) -> None:
        self.path = np.asarray(path, dtype=np.float64)
        seg = self.path[1:] - self.path[:-1]
        seg_len = np.linalg.norm(seg, axis=-1)
        u = seg / np.maximum(seg_len, 1e-12)[:, None]
        self.tangents = np.vstack([u, u[-1:]])
        self.s = np.concatenate([[0.0], np.cumsum(seg_len)])
        self.length = float(self.s[-1])
        normals = np.zeros_like(self.tangents)
        prev_n = np.array([1.0, 0.0, 0.0])
        if abs(float(np.dot(prev_n, self.tangents[0]))) > 0.9:
            prev_n = np.array([0.0, 1.0, 0.0])
        prev_n = prev_n - np.dot(prev_n, self.tangents[0]) * self.tangents[0]
        prev_n /= np.linalg.norm(prev_n)
        for i in range(len(self.path) - 1):
            dn = self.tangents[i + 1] - self.tangents[i]
            nd = float(np.linalg.norm(dn))
            if nd > 1e-6:
                prev_n = dn / nd
            normals[i] = prev_n
        normals[-1] = normals[-2] if len(self.path) > 1 else prev_n
        self.normals = normals

    def project(self, p):
        a = self.path[:-1]
        b = self.path[1:]
        ab = b - a
        den = np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12)
        ap = p[None, :] - a
        t = np.clip(np.einsum("ij,ij->i", ap, ab) / den, 0.0, 1.0)
        q = a + t[:, None] * ab
        d = np.linalg.norm(p[None, :] - q, axis=-1)
        k = int(np.argmin(d))
        idx = k + 1 if t[k] > 0.5 else k
        return float(self.s[k] + t[k] * math.sqrt(den[k])), idx, float(d[k])


def attach_radii(path_mm, vessel_tree):
    pts, radii = [], []
    for name in vessel_tree.keys():
        br = vessel_tree[name]
        if hasattr(br, "radii"):
            pts.append(np.asarray(br.coordinates, float))
            radii.append(np.asarray(br.radii, float))
    pts = np.vstack(pts)
    radii = np.concatenate(radii)
    out = np.empty(len(path_mm))
    for lo in range(0, len(path_mm), 512):
        blk = path_mm[lo:lo + 512]
        d2 = ((blk[:, None, :] - pts[None, :, :]) ** 2).sum(-1)
        out[lo:lo + 512] = radii[np.argmin(d2, axis=1)]
    return out


def _up(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros_like(v)


class WireSteerPolicy:
    """与 V1 完全相同的单导丝路径跟随常量。"""

    def __init__(self, v_push=15.0, v_slow=8.0, omega_max=1.8, k_rot=1.2,
                 push_angle=0.90, dev_margin=0.20, lookahead_mm=10.0,
                 align_eps=0.82, perp_eps=0.25):
        self.v_push, self.v_slow, self.omega_max = v_push, v_slow, omega_max
        self.k_rot, self.push_angle, self.dev_margin = k_rot, push_angle, dev_margin
        self.lookahead_mm, self.align_eps, self.perp_eps = lookahead_mm, align_eps, perp_eps

    def act(self, path, radii, i, tip, d_tip, axis):
        j = int(np.searchsorted(path.s, float(path.s[i]) + self.lookahead_mm, side="left"))
        j = min(max(j, i + 1), len(path.s) - 1)
        t_now, t_fut = path.tangents[i], path.tangents[j]
        lateral = path.path[i] - tip
        ln = float(np.linalg.norm(lateral))
        desired = _up(0.65 * t_fut + 0.35 * t_now + 0.10 * lateral / max(ln, 0.5))
        if np.linalg.norm(desired) < 1e-9:
            desired = t_now
        d_perp = d_tip - float(np.dot(d_tip, axis)) * axis
        if np.linalg.norm(d_perp) < 1e-6:
            d_perp = path.normals[i]
        d_perp = _up(d_perp)
        des_perp = desired - float(np.dot(desired, axis)) * axis
        if np.linalg.norm(des_perp) < 1e-6:
            des_perp = path.normals[i]
        des_perp = _up(des_perp)
        align = float(np.dot(d_tip, t_now))
        if align > self.align_eps or np.linalg.norm(d_perp) < self.perp_eps:
            angle, omega = 0.0, 0.0
        else:
            cross = np.cross(d_perp, des_perp)
            angle = math.atan2(float(np.dot(cross, axis)), float(np.dot(d_perp, des_perp)))
            omega = float(np.clip(self.k_rot * angle, -self.omega_max, self.omega_max))
        local_r = float(radii[i])
        dev = float(np.linalg.norm(tip - path.path[i]))
        inside = dev <= max(local_r, 0.3) + self.dev_margin
        v = self.v_push * (1.0 - 0.5 * abs(angle) / self.push_angle) if (
            abs(angle) < self.push_angle and inside) else self.v_slow
        return np.array([[v, omega]], dtype=float), {
            "bend_err": angle, "align": align, "dev": dev, "local_r": local_r,
            "v_cmd": v, "omega_cmd": omega}


def resample_local(P, s0, s1, step=0.1):
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))])
    L = float(s1 - s0)
    n = max(3, int(round(L / step)) + 1)
    ss = np.linspace(s0, s1, n)
    Q = np.stack([np.interp(ss, s, P[:, i]) for i in range(3)], axis=1)
    i0 = int(np.searchsorted(s, s0, side="left"))
    i1 = min(int(np.searchsorted(s, s1, side="right")) - 1, len(P) - 1)
    Q[0] = P[min(i0, len(P) - 1)]
    Q[-1] = P[max(i1, 0)]
    return Q


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--branch", required=True)
    ap.add_argument("--arm", required=True, choices=("coarse", "rule", "cadfr", "fixed"))
    ap.add_argument("--s0", type=float, required=True)
    ap.add_argument("--s1", type=float, required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--steps", type=int, default=60)
    ap.add_argument("--wall-min", type=float, default=40.0)
    ap.add_argument("--cf", type=int, default=1)
    ap.add_argument("--tag", default="")
    ap.add_argument("--outdir", default=str(OUT / "results"))
    ap.add_argument("--tol", type=float, default=0.02)
    args = ap.parse_args()

    from scene_v2 import build_scene

    man = json.load(open(ENDO / "data/ica_paths/brain_ca_dfr/manifest.json", encoding="utf-8"))
    ent = {e["branch"]: e for e in man["paths"] if e.get("status") == "ok"}[args.branch]
    paths = {
        "coarse": ENDO / f"data/ica_paths/brain/{args.branch}_coarse.npy",
        "rule": OUT / f"paths/{args.branch}_rule_ltto.npy",
        "cadfr": ENDO / ent["out"],
        "fixed": ENDO / f"diagnostics/cadfr_physical_validation_v1/paths/{args.branch}_fixed_ltto.npy",
    }
    full = np.load(paths[args.arm]).astype(np.float64) * 1000.0
    local = resample_local(full, args.s0, args.s1)
    path = PathIndex(local)
    direction = (local[1] - local[0])
    direction = direction / np.linalg.norm(direction)

    t_build = time.time()
    sc = build_scene("simplified_research_v1", "simplified_sphere_line_v1", True,
                     seed=args.seed, tol_mm=args.tol,
                     insertion_point=local[0].tolist(), insertion_direction=direction.tolist())
    sim = sc.sim
    build_s = time.time() - t_build
    radii = attach_radii(local, sc.vessel_tree)
    ctrl = WireSteerPolicy()

    lcp = next(o for o in sim.root.objects if "LCP" in o.getClassName())
    lcp.computeConstraintForces.value = bool(args.cf)

    sub_rec = []
    orig_after = sim._after_substep

    def hooked_after():
        orig_after()
        cf = np.asarray(lcp.constraintForces.value, float).reshape(-1)
        info = sim._safety_trace[-1] if sim._safety_trace else {}
        nrm = cf[0::3] if cf.size >= 3 else np.array([])
        sub_rec.append({
            "substep": len(sub_rec),
            "n_values": int(cf.size),
            "n_normal": int(nrm.size),
            "impulse_sum": float(nrm.sum()) if nrm.size else 0.0,
            "impulse_max": float(nrm.max()) if nrm.size else 0.0,
            "impulse_neg_any": bool((nrm < -1e-12).any()) if nrm.size else False,
            "gap_mm": float(info.get("min_surface_gap", float("nan"))),
        })

    sim._after_substep = hooked_after

    tag = args.tag or f"{args.branch}_{args.arm}_s0_{int(args.s0)}_{int(args.s1)}_seed{args.seed}"
    meta = {
        "tag": tag, "branch": args.branch, "arm": args.arm, "path_file": str(paths[args.arm]),
        "s0_mm": args.s0, "s1_mm": args.s1, "local_length_mm": path.length,
        "n_local_points": int(len(local)), "seed": args.seed, "cf": bool(args.cf),
        "insertion_mm": local[0].tolist(), "insertion_direction": direction.tolist(),
        "build_s": build_s, "scene_meta": sc.meta,
        "dt_env_s": DURATION, "dt_sub_s": DT_SUB,
    }
    print(f"[BUILD] {build_s:.1f}s local L={path.length:.2f}mm start={np.round(local[0],3).tolist()} "
          f"cf={bool(args.cf)}", flush=True)

    steps, stop_reason, err = [], None, None
    t0 = time.time()
    s_prev = 0.0
    for k in range(args.steps):
        if sim._safety_stopped:
            stop_reason = "safety_latch"
            break
        if time.time() - t0 > args.wall_min * 60.0:
            stop_reason = "wall_budget"
            break
        tip_info = sim.instrument_tips()[0]
        tip = np.asarray(tip_info["tip_pos_mm"], float)
        d_tip = np.asarray(tip_info["tip_tangent"], float)
        axis = np.asarray(tip_info.get("axis", d_tip), float)
        s_cur, i_cur, dev = path.project(tip)
        action, log = ctrl.act(path, radii, i_cur, tip, d_tip, axis)
        n_sub_before = len(sub_rec)
        tw = time.time()
        try:
            sim.step(action, DURATION)
        except Exception as exc:  # noqa: BLE001
            err = f"{type(exc).__name__}: {exc}"
            stop_reason = "exception"
            break
        wall = time.time() - tw
        if bool(getattr(sim, "simulation_error", False)):
            err = "simulation_error"
            stop_reason = "sim_error"
            break
        new_sub = sub_rec[n_sub_before:]
        imp = np.array([r["impulse_sum"] for r in new_sub], float) if new_sub else np.array([])
        gaps = np.array([r["gap_mm"] for r in new_sub], float) if new_sub else np.array([])
        tip2 = np.asarray(sim.instrument_tips()[0]["tip_pos_mm"], float)
        s_after, _, dev_after = path.project(tip2)
        steps.append({
            "step": k, "wall_s": wall, "s_mm": s_after, "frac": s_after / max(path.length, 1e-9),
            "ds_mm": s_after - s_prev, "dev_mm": dev_after,
            "tip": tip2.tolist(), "xtip_mm": float((sim.inserted_lengths or [float("nan")])[0]),
            "contacts_last_sub": len(sim._contact_listener.getContactPoints() or []),
            "n_substeps": len(new_sub),
            "n_cf_values_max": int(max([r["n_values"] for r in new_sub], default=0)),
            "impulse_mean_mN_s": float(imp.mean()) if imp.size else 0.0,
            "impulse_max_mN_s": float(imp.max()) if imp.size else 0.0,
            "impulse_sum_mN_s": float(imp.sum()) if imp.size else 0.0,
            "load_mean_mN": float(imp.mean() / DT_SUB) if imp.size else 0.0,
            "load_max_mN": float(imp.max() / DT_SUB) if imp.size else 0.0,
            "gap_min_mm": float(np.nanmin(gaps)) if gaps.size else float("nan"),
            "contact_substeps": int(np.sum(np.array([r["n_normal"] for r in new_sub]) > 0)) if new_sub else 0,
            "v_cmd": log["v_cmd"], "omega_cmd": log["omega_cmd"],
            "bend_err": log["bend_err"], "align": log["align"],
        })
        s_prev = s_after
        print(f"[STEP] {k} s={s_after:.2f}/{path.length:.2f} gap={steps[-1]['gap_min_mm']:+.4f} "
              f"load_mean={steps[-1]['load_mean_mN']:.4f}mN contacts={steps[-1]['contacts_last_sub']}", flush=True)
        if s_after >= path.length - REACH_TOL_MM:
            stop_reason = "window_reached"
            break
    else:
        stop_reason = "max_steps"

    sim.close()
    total = time.time() - t0
    last = steps[-1] if steps else {}
    loads = [s["load_mean_mN"] for s in steps if s.get("n_substeps", 0) > 0]
    peaks = [s["load_max_mN"] for s in steps]
    gaps_all = [s["gap_min_mm"] for s in steps if np.isfinite(s["gap_min_mm"])]
    sub_loads = [r["impulse_sum"] / DT_SUB for r in sub_rec if r["n_normal"] > 0]
    substeps_total = len(sub_rec)
    contact_substeps = sum(1 for r in sub_rec if r["n_normal"] > 0)
    summary = dict(meta)
    summary.update({
        "steps_run": len(steps), "stop_reason": stop_reason, "error": err,
        "run_wall_s": total,
        "final_s_mm": last.get("s_mm"), "final_frac": last.get("frac"),
        "window_reached": bool(stop_reason == "window_reached"),
        "min_gap_mm": float(min(gaps_all)) if gaps_all else None,
        "mean_gap_mm": float(np.mean(gaps_all)) if gaps_all else None,
        "substeps_total": substeps_total,
        "contact_substeps": contact_substeps,
        "contact_time_ratio": float(contact_substeps / substeps_total) if substeps_total else None,
        "load_mean_mN": float(np.mean(loads)) if loads else None,
        "load_p95_mN": float(np.percentile(sub_loads, 95)) if sub_loads else None,
        "load_peak_mN": float(max(peaks)) if peaks else None,
        "load_cum_mN_s": float(np.sum([r["impulse_sum"] for r in sub_rec])) if sub_rec else None,
        "load_mean_N": float(np.mean(loads) / 1000.0) if loads else None,
        "load_p95_N": float(np.percentile(sub_loads, 95) / 1000.0) if sub_loads else None,
        "load_peak_N": float(max(peaks) / 1000.0) if peaks else None,
        "load_cum_N_s": float(np.sum([r["impulse_sum"] for r in sub_rec]) / 1000.0) if sub_rec else None,
        "n_negative_impulses": int(sum(1 for r in sub_rec if r["impulse_neg_any"])),
        "safety_latched": stop_reason == "safety_latch",
        "success": bool(stop_reason == "window_reached"),
    })
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / f"{tag}.json").write_text(
        json.dumps({"summary": summary, "steps": steps, "substeps": sub_rec},
                   ensure_ascii=False, indent=1), encoding="utf-8")
    if steps:
        with open(outdir / f"{tag}_steps.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(steps[0].keys()))
            w.writeheader()
            for r in steps:
                w.writerow({k: (round(v, 6) if isinstance(v, float) else v) for k, v in r.items()})
    np.savez_compressed(outdir / f"{tag}.npz",
                        local_path=local.astype(np.float32),
                        s=np.array([s["s_mm"] for s in steps], np.float32),
                        gap=np.array([s["gap_min_mm"] for s in steps], np.float32),
                        load=np.array([s["load_mean_mN"] for s in steps], np.float32),
                        sub_impulse=np.array([r["impulse_sum"] for r in sub_rec], np.float32))
    print(json.dumps({k: summary[k] for k in (
        "tag", "steps_run", "stop_reason", "final_frac", "window_reached", "min_gap_mm",
        "contact_time_ratio", "load_mean_mN", "load_p95_mN", "load_peak_mN", "run_wall_s")},
        ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
