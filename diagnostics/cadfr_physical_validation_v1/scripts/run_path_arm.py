"""单导丝物理执行器（参考路径 → SOFA），用于 Coarse / Fixed-LTTO / CA-DFR 三臂对照。

设计约束（与任务书一致）：
  * 只读参考路径；参考路径通过 PathIndex 投影 + 前视切向驱动基端动作；
  * 不设置器械尖端坐标/速度，不调用 set_tip_guide，不做运动学强制贴合；
  * 控制器跨三种路径完全相同（常量取自 branch37 已验证的 SteerPolicy，仅去掉导管通道）；
  * 物理配置来自 config/device_profile.json 的 simplified_research_v1 +
    simplified_sphere_line_v1（v3.3 适配器 + VesselSafetyV2），未修改任何物理参数。

用法：
  python run_path_arm.py --path <npy> --path-units m --arm coarse --seed 0 --steps 200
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

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for p in (str(ENDO / "repositories/stEVE"), str(ENDO / "repositories/stEVE_bench"), str(CAND)):
    if p not in sys.path:
        sys.path.insert(0, p)

DURATION = 1.0 / 7.5          # 一个环境步 = 0.1333 s
GOAL_TOL_MM = 5.0             # 与 ReferencePathFinder threshold=5 一致
SUCCESS_FRAC = 0.95


# --------------------------------------------------------------------- 路径
class PathIndex:
    """与 branch37 diagnostics 中 PathIndex 相同的几何定义（vessel CS, mm）。"""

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

    def project(self, p: np.ndarray):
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


def attach_path_radii(path_mm: np.ndarray, vessel_tree) -> np.ndarray:
    """每个路径点挂最近中心线点的血管半径（与 eve_bench.pathfinder 同义）。"""
    pts, radii = [], []
    for name in vessel_tree.keys():
        br = vessel_tree[name]
        if hasattr(br, "radii"):
            pts.append(np.asarray(br.coordinates, dtype=np.float64))
            radii.append(np.asarray(br.radii, dtype=np.float64))
    pts = np.vstack(pts)
    radii = np.concatenate(radii)
    out = np.empty(len(path_mm), dtype=np.float64)
    for lo in range(0, len(path_mm), 512):
        block = path_mm[lo:lo + 512]
        d2 = ((block[:, None, :] - pts[None, :, :]) ** 2).sum(-1)
        out[lo:lo + 512] = radii[np.argmin(d2, axis=1)]
    return out


def _up(v):
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.zeros_like(v)


# ---------------------------------------------------------------- 控制器（单导丝）
class WireSteerPolicy:
    """branch37 SteerPolicy 的单导丝版本（常量完全一致，无导管通道）。

    只读取：路径弧长/切向/法向、路径挂接半径、尖端位置与方向。
    """

    name = "wire_steer_frozen"

    def __init__(self, v_push=15.0, v_slow=8.0, omega_max=1.8, k_rot=1.2,
                 push_angle=0.90, dev_margin=0.20, lookahead_mm=10.0,
                 align_eps=0.82, perp_eps=0.25):
        self.v_push = v_push
        self.v_slow = v_slow
        self.omega_max = omega_max
        self.k_rot = k_rot
        self.push_angle = push_angle
        self.dev_margin = dev_margin
        self.lookahead_mm = lookahead_mm
        self.align_eps = align_eps
        self.perp_eps = perp_eps

    def act(self, path: PathIndex, radii: np.ndarray, i: int, tip: np.ndarray,
            d_tip: np.ndarray, axis: np.ndarray):
        j = int(np.searchsorted(path.s, float(path.s[i]) + self.lookahead_mm, side="left"))
        j = min(max(j, i + 1), len(path.s) - 1)
        t_now = path.tangents[i]
        t_fut = path.tangents[j]
        lateral = path.path[i] - tip
        ln = float(np.linalg.norm(lateral))
        desired = 0.65 * t_fut + 0.35 * t_now + 0.10 * lateral / max(ln, 0.5)
        desired = _up(desired)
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

        action = np.array([[v, omega]], dtype=float)
        return action, {"bend_err": angle, "align": align, "dev": dev,
                        "local_r": local_r, "v_cmd": v, "omega_cmd": omega}


# --------------------------------------------------------------------- 工具
def count_contacts(listener) -> int:
    if listener is None:
        return -1
    try:
        return int(len(listener.getContactPoints() or []))
    except Exception:
        return -1


def safety_of_step(trace_slice) -> dict:
    if not trace_slice:
        return {"ok": None, "min_gap": float("nan"), "n_outside": -1, "n_below": -1}
    gaps = [float(t.get("min_surface_gap", float("nan"))) for t in trace_slice]
    gaps = [g for g in gaps if np.isfinite(g)]
    return {
        "ok": all(bool(t.get("ok", False)) for t in trace_slice),
        "min_gap": float(min(gaps)) if gaps else float("nan"),
        "n_outside": int(max(int(t.get("n_outside_wall", 0) or 0) for t in trace_slice)),
        "n_below": int(max(int(t.get("n_below_tol", 0) or 0) for t in trace_slice)),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--path", required=True)
    ap.add_argument("--path-units", default="m", choices=("m", "mm"))
    ap.add_argument("--arm", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--wall-min", type=float, default=75.0)
    ap.add_argument("--stop-s-mm", type=float, default=0.0,
                    help="固定弧长预算（>0 时到达该弧长即停止；用于等弧长对照）")
    ap.add_argument("--outdir", default=str(ENDO / "diagnostics/cadfr_physical_validation_v1/results"))
    ap.add_argument("--tag", default="")
    ap.add_argument("--tol", type=float, default=0.02)
    args = ap.parse_args()

    for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ.setdefault(v, "1")
    os.environ.setdefault("DISPLAY", ":99")

    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    tag = args.tag or f"{args.arm}_s{args.seed}"

    from scene import build_scene  # noqa: E402  候选物理基线（sphere_line / v3.3）

    t_build0 = time.time()
    sc = build_scene("simplified_research_v1", "simplified_sphere_line_v1",
                     wire_only=True, seed=args.seed, tol_mm=args.tol)
    sim = sc.sim
    build_s = time.time() - t_build0

    P = np.load(args.path).astype(np.float64)
    if args.path_units == "m":
        P = P * 1000.0
    path = PathIndex(P)
    radii = attach_path_radii(P, sc.vessel_tree)
    goal = path.path[-1]

    ctrl = WireSteerPolicy()
    tip_info = sim.instrument_tips()[0]
    tip = np.asarray(tip_info["tip_pos_mm"], float)
    s0, i0, d0 = path.project(tip)

    meta = {
        "tag": tag, "arm": args.arm, "path_file": str(args.path),
        "path_units": args.path_units, "seed": int(args.seed),
        "n_path_points": int(len(P)), "path_length_mm": path.length,
        "goal_mm": goal.tolist(), "start_projection_s_mm": s0,
        "start_projection_d_mm": d0, "build_s": build_s,
        "controller": "WireSteerPolicy (branch37 SteerPolicy constants, single-wire)",
        "durations_s": DURATION, "max_steps": int(args.steps),
        "arc_budget_mm": float(args.stop_s_mm),
        "physics_meta": sc.meta,
    }
    print(f"[BUILD] {time.time()-t_build0:.1f}s L={path.length:.2f}mm s0={s0:.3f} "
          f"d0={d0:.3f} ncoll={sc.meta['num_collision_spheres']}", flush=True)

    recs, trace = [], []
    stop_reason, error = None, None
    t_run0 = time.time()
    s_prev = s0
    i_cur = i0
    for step in range(args.steps):
        if sim._safety_stopped:
            stop_reason = "safety_latch"
            break
        if time.time() - t_run0 > args.wall_min * 60.0:
            stop_reason = "wall_budget"
            break

        tip_info = sim.instrument_tips()[0]
        tip = np.asarray(tip_info["tip_pos_mm"], float)
        d_tip = np.asarray(tip_info["tip_tangent"], float)
        axis = np.asarray(tip_info.get("axis", d_tip), float)
        s_cur, i_cur, dev = path.project(tip)

        action, log = ctrl.act(path, radii, i_cur, tip, d_tip, axis)
        t0 = time.time()
        try:
            sim.step(action, DURATION)
        except Exception as exc:  # noqa: BLE001
            error = f"{type(exc).__name__}: {exc}"
            stop_reason = "exception"
            break
        wall = time.time() - t0
        if bool(getattr(sim, "simulation_error", False)):
            error = "simulation_error"
            stop_reason = "sim_error"
            break

        trace.extend(sim._safety_trace[len(trace):])
        step_trace = [t for t in trace if int(t.get("substep", -1)) >= step * 44]
        sec = safety_of_step(step_trace) if step_trace else {"ok": None, "min_gap": float("nan"),
                                                             "n_outside": -1, "n_below": -1}
        ins = list(sim.inserted_lengths or [])
        rec = {
            "step": step, "wall_s": wall, "t_sim_s": (step + 1) * DURATION,
            "s_mm": s_cur, "dev_mm": dev, "frac": s_cur / max(path.length, 1e-9),
            "ds_mm": s_cur - s_prev, "tip": tip.tolist(),
            "goal_dist_mm": float(np.linalg.norm(goal - tip)),
            "xtip_mm": float(ins[0]) if ins else float("nan"),
            "tri_sphere": count_contacts(sim._contact_listener),
            "tri_line": count_contacts(sim._line_contact_listener),
            "vline_sphere": count_contacts(getattr(sim, "_vessel_line_sphere_listener", None)),
            "vline_line": count_contacts(getattr(sim, "_vessel_line_line_listener", None)),
            "min_gap_mm": sec["min_gap"], "safety_ok": sec["ok"],
            "n_outside_wall": sec["n_outside"], "n_below_tol": sec["n_below"],
            "v_cmd": log["v_cmd"], "omega_cmd": log["omega_cmd"],
            "bend_err": log["bend_err"], "align": log["align"],
            "local_r_mm": log["local_r"],
        }
        recs.append(rec)
        s_prev = s_cur
        print(f"[MARK] tag={tag} step={step} s={s_cur:.3f} dev={dev:.3f} "
              f"gap={sec['min_gap']:+.4f} tri={rec['tri_sphere']}", flush=True)

        if s_cur >= SUCCESS_FRAC * path.length and rec["goal_dist_mm"] <= GOAL_TOL_MM:
            stop_reason = "path_reached"
            break
        if args.stop_s_mm > 0.0 and s_cur >= args.stop_s_mm:
            stop_reason = "arc_budget"
            break
    else:
        stop_reason = "max_steps"

    sim.close()
    total = time.time() - t_run0
    last = recs[-1] if recs else {}
    gaps = [r["min_gap_mm"] for r in recs if np.isfinite(r["min_gap_mm"])]
    summary = dict(meta)
    summary.update({
        "steps_run": len(recs), "stop_reason": stop_reason, "error": error,
        "run_wall_s": total,
        "max_frac": max([r["frac"] for r in recs], default=0.0),
        "final_s_mm": last.get("s_mm"), "final_frac": last.get("frac"),
        "final_goal_dist_mm": last.get("goal_dist_mm"),
        "min_gap_mm": min(gaps) if gaps else None,
        "contact_steps": sum(1 for r in recs if r["tri_sphere"] > 0),
        "max_tri_sphere": max([r["tri_sphere"] for r in recs], default=0),
        "safety_latched": stop_reason == "safety_latch",
        "n_outside_wall_any": any((r["n_outside_wall"] or 0) > 0 for r in recs),
        "success": bool(stop_reason == "path_reached"),
        "arc_budget_reached": bool(last.get("s_mm", 0.0) >= args.stop_s_mm > 0.0),
        "steps_to_budget": (int(np.argmax(np.array([r["s_mm"] for r in recs]) >= args.stop_s_mm))
                            + 1 if args.stop_s_mm > 0 and recs
                            and any(r["s_mm"] >= args.stop_s_mm for r in recs) else None),
        "success_strict": bool(stop_reason == "path_reached"
                               and not any((r["n_outside_wall"] or 0) > 0 for r in recs)),
        "closed": True,
    })
    with open(outdir / f"{tag}.json", "w", encoding="utf-8") as f:
        json.dump({"summary": summary, "steps": recs}, f, ensure_ascii=False, indent=1)
    np.savez_compressed(outdir / f"{tag}.npz",
                        path_mm=P.astype(np.float32),
                        steps=np.array([r["step"] for r in recs], dtype=np.int32),
                        s=np.array([r["s_mm"] for r in recs], dtype=np.float32),
                        dev=np.array([r["dev_mm"] for r in recs], dtype=np.float32),
                        gap=np.array([r["min_gap_mm"] for r in recs], dtype=np.float32),
                        tip=np.array([r["tip"] for r in recs], dtype=np.float32))
    with open(outdir / f"{tag}_steps.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(recs[0].keys()) if recs else ["step"])
        w.writeheader()
        for r in recs:
            w.writerow({k: (round(v, 6) if isinstance(v, float) else v) for k, v in r.items()})
    print(json.dumps({k: summary[k] for k in (
        "tag", "steps_run", "stop_reason", "max_frac", "final_goal_dist_mm",
        "min_gap_mm", "contact_steps", "success", "success_strict", "run_wall_s")},
        ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
