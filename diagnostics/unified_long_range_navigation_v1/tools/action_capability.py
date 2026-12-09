"""真实物理基础动作能力测试（统一入口，v2）。

用途
----
在真实 SOFA 场景中执行一段脚本化动作，逐控制步记录：
请求动作 → 校验动作 → 实际子步数 → 材料位移 → 基端旋转变化 → 尖端有符号位移
（沿该处参考路径切向）→ 路径弧长/横向 → 露出量 → 安全间隙。

v2 修复的判据缺陷（v1 把“尖端位移范数”当响应，无法判断方向，也无法区分
“材料没动”和“尖端没动”）：

- `material_response`：材料位移方向与指令一致，且幅值 >= 0.5×期望（弹性/间隙容差）；
- `rotation_response`：基端旋转增量方向与指令一致，且幅值 >= 0.5×期望；
- `tip_signed_response`：尖端沿参考切向的有符号位移方向与指令一致；
- `substep_safety`：每个控制周期必须实际执行 44 个子步，且全部安全；
- 只有以上四项全部成立才 `response_ok`，否则给出具体失败类：
  `no_material_response` / `material_wrong_sign` / `rotation_not_transmitted` /
  `tip_blocked` / `tip_wrong_direction` / `substep_safety_failed`。

入口 20 步（`results/action_capability_entry*`）保持原样：它是低约束段的
基础动作证据，**不作为“完整尖端回撤能力 PASS”**。

本工具不修改控制器、不写 DOF、不搬尖端。
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
UNIFIED = HERE.parent
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT, CAND, UNIFIED,
           ROOT / "diagnostics/long_range_dual_nav_v3"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from interface import DURATION, validate_action  # noqa: E402
from research_config import (  # noqa: E402
    build_research_scene, research_config_summary, resolve_research_config,
)

# 主干内“导丝稳定领先导管”构型下的回撤可控性对照（全部为同一初始构型）
DEFAULT_SCRIPT = [
    {"name": "zero_hold", "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 2},
    {"name": "wire_retract", "v_w": -2.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 3},
    {"name": "hold_after_wire", "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 1},
    {"name": "cath_retract", "v_w": 0.0, "w_w": 0.0, "v_c": -3.0, "w_c": 0.0,
     "steps": 3},
    {"name": "hold_after_cath", "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 1},
    {"name": "both_retract", "v_w": -2.0, "w_w": 0.0, "v_c": -3.0, "w_c": 0.0,
     "steps": 3},
    {"name": "hold_after_both", "v_w": 0.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 1},
    {"name": "wire_repush", "v_w": 2.0, "w_w": 0.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 3},
    {"name": "roll_pos", "v_w": 0.0, "w_w": 2.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 2},
    {"name": "roll_neg", "v_w": 0.0, "w_w": -2.0, "v_c": 0.0, "w_c": 0.0,
     "steps": 2},
]


def _load_script(path):
    if path is None:
        return DEFAULT_SCRIPT
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(d, list) or not d:
        raise ValueError("script 必须是非空列表")
    return d


def _state(sim, trackers):
    tips = sim.instrument_tips()
    xt = np.asarray(sim._inserted_lengths, float)
    rots = np.asarray(sim._rotations, float)
    projs = [tr.project_continuous(np.asarray(t["tip_pos_mm"], float))
             for tr, t in zip(trackers, tips)]
    last = sim._safety_trace[-1] if sim._safety_trace else {}
    return {
        "tips": tips,
        "xtips_mm": xt.tolist(),
        "rotations_rad": rots.tolist(),
        "tip_pos_mm": [list(map(float, t["tip_pos_mm"])) for t in tips],
        "arc_mm": [float(p["arc_mm"]) for p in projs],
        "lateral_mm": [float(p["lateral_mm"]) for p in projs],
        "safety_ok": bool(last.get("ok", False)),
        "min_surface_gap_mm": last.get("min_surface_gap"),
        "safety_stopped": bool(sim._safety_stopped),
        "simulation_error": bool(getattr(sim, "simulation_error", False)),
    }


def _signed_tip(before, after, line, instrument=0) -> float:
    """尖端沿该处参考路径切向的有符号位移（mm）。"""
    arc = float(before["arc_mm"][instrument])
    s = np.asarray(line.s, float)
    i = int(np.clip(np.searchsorted(s, arc), 0, len(s) - 1))
    tan = np.asarray(line.tangents[i], float)
    d = np.asarray(after["tip_pos_mm"][instrument], float) \
        - np.asarray(before["tip_pos_mm"][instrument], float)
    return float(np.dot(d, tan))


def _seg_eval(seg, before, after, trace, dt, line):
    cmd = {"v_w": float(seg.get("v_w", 0.0)), "w_w": float(seg.get("w_w", 0.0)),
           "v_c": float(seg.get("v_c", 0.0)), "w_c": float(seg.get("w_c", 0.0))}
    n = int(seg["steps"])
    exp = {"v_w": cmd["v_w"] * dt * n, "v_c": cmd["v_c"] * dt * n,
           "w_w": cmd["w_w"] * dt * n, "w_c": cmd["w_c"] * dt * n}
    d_mat = [float(after["xtips_mm"][i] - before["xtips_mm"][i]) for i in range(2)]
    d_rot = [float(after["rotations_rad"][i] - before["rotations_rad"][i])
             for i in range(2)]
    d_tan = [_signed_tip(before, after, line, i) for i in range(2)]
    checks = {}
    reasons = []

    def _mat_ok(i, key):
        e = exp[key]
        if abs(e) < 0.05:
            return None
        got = d_mat[i]
        ok = (abs(got) >= 0.5 * abs(e) - 0.02)
        sign_ok = (got * e) > 0
        checks[f"{key}_material"] = bool(ok)
        checks[f"{key}_material_sign"] = bool(sign_ok)
        if not ok:
            reasons.append(f"{key}:no_material_response")
        elif not sign_ok:
            reasons.append(f"{key}:material_wrong_sign")
        return ok and sign_ok

    def _rot_ok(i, key):
        e = exp[key]
        if abs(e) < 0.05:
            return None
        got = d_rot[i]
        ok = abs(got) >= 0.5 * abs(e)
        sign_ok = (got * e) > 0
        checks[f"{key}_rotation"] = bool(ok)
        checks[f"{key}_rotation_sign"] = bool(sign_ok)
        if not ok:
            reasons.append(f"{key}:rotation_not_transmitted")
        elif not sign_ok:
            reasons.append(f"{key}:rotation_wrong_sign")
        return ok and sign_ok

    _mat_ok(0, "v_w")
    _mat_ok(1, "v_c")
    _rot_ok(0, "w_w")
    _rot_ok(1, "w_c")
    # 有符号尖端方向：只在推进/回撤段判定
    tip_dir = {}
    for i, key in ((0, "v_w"), (1, "v_c")):
        e = exp[key]
        if abs(e) < 0.10:
            continue
        got = d_tan[i]
        blocked = abs(got) < 0.05
        wrong = (got * e) < 0 and not blocked
        tip_dir[key] = {"signed_tip_mm": got, "expected_mm": e,
                        "blocked": bool(blocked), "wrong_direction": bool(wrong)}
        checks[f"{key}_tip_moved"] = not blocked
        checks[f"{key}_tip_direction"] = not wrong and not blocked
        if blocked:
            reasons.append(f"{key}:tip_blocked")
        elif wrong:
            reasons.append(f"{key}:tip_wrong_direction")
    # 逐子步安全与子步数
    n_sub = len(trace)
    sub_ok = (n_sub == 44 * n) and all(bool(t.get("ok", False)) for t in trace)
    checks["substeps"] = bool(sub_ok)
    checks["n_substeps"] = n_sub
    if not sub_ok:
        reasons.append("substep_safety_failed")
    active = [k for k in ("v_w", "v_c", "w_w", "w_c") if abs(cmd[k]) > 1e-9]
    if not active:
        cls = "zero_action_hold"
    elif sub_ok and not reasons:
        cls = "response_ok"
    elif not sub_ok:
        cls = "substep_safety_failed"
    else:
        first = reasons[0]
        cls = first.split(":", 1)[1]
    return {"segment": seg["name"], "command": cmd, "n_steps": n,
            "expected": exp, "material_delta_mm": d_mat,
            "rotation_delta_rad": d_rot, "tip_tangential_mm": d_tan,
            "arc_delta_mm": [float(after["arc_mm"][i] - before["arc_mm"][i])
                             for i in range(2)],
            "lateral_after_mm": after["lateral_mm"],
            "exposure_material_after_mm": float(after["xtips_mm"][0]
                                                - after["xtips_mm"][1]),
            "min_gap_mm": after["min_surface_gap_mm"],
            "n_substeps": n_sub,
            "checks": checks, "reasons": reasons, "classification": cls,
            "tip_direction": tip_dir}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", default=str(
        UNIFIED / "tasks/task_branch_137.json"))
    ap.add_argument("--outdir", default=str(
        UNIFIED / "results/action_capability_retract_main_v1"))
    ap.add_argument("--script", default=None)
    ap.add_argument("--prefix-actions", default=None,
                    help="可选：先连续回放的历史 actions.csv 前缀")
    ap.add_argument("--prefix-steps", type=int, default=0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-total-s", type=float, default=5400.0)
    args = ap.parse_args(argv)

    out = Path(args.outdir)
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f"输出目录非空，拒绝覆盖: {out}")
    out.mkdir(parents=True, exist_ok=True)
    cfg = resolve_research_config(seed=args.seed, verify_assets=True)
    scene = build_research_scene(cfg, seed=args.seed)
    sim = scene.sim
    from reference_path import PathTracker
    task = json.loads(Path(args.task).read_text(encoding="utf-8"))
    ref_rel = task["reference_path"]["file"]
    ref = np.load(ROOT / ref_rel).astype(float)
    if task["reference_path"].get("units") == "m":
        ref *= 1000.0
    from reference_path import Polyline, _arc_lengths, _curvature, _tangents
    s = _arc_lengths(ref)
    line = Polyline(task["reference_path"].get("branch", ""), ref, s,
                    _tangents(ref), _curvature(ref, s))
    trackers = [PathTracker(line, window_mm=4.0) for _ in range(2)]
    for tr in trackers:
        tr.reset(0)

    rows = []
    segments = []
    t0 = time.time()
    status = "ok"
    stop_reason = "script_completed"
    prefix_rows = []
    try:
        if args.prefix_actions and args.prefix_steps > 0:
            with open(args.prefix_actions, encoding="utf-8") as f:
                data = [r for r in csv.DictReader(f)
                        if str(r.get("v_w_cmd", "")).strip() != ""]
            for row in data[: int(args.prefix_steps)]:
                a = validate_action(np.array([
                    [float(row["v_w_cmd"]), float(row.get("w_w_cmd") or 0.0)],
                    [float(row.get("v_c_cmd") or 0.0),
                     float(row.get("w_c_cmd") or 0.0)]]), DURATION)
                before = _state(sim, trackers)
                n0 = len(sim._safety_trace)
                sim.step(a, DURATION)
                after = _state(sim, trackers)
                prefix_rows.append({
                    "step": int(row["step"]), "action": a.tolist(),
                    "n_substeps": len(sim._safety_trace) - n0,
                    "arc_mm": after["arc_mm"],
                    "exposure_material_mm": float(after["xtips_mm"][0]
                                                  - after["xtips_mm"][1]),
                    "min_gap_mm": after["min_surface_gap_mm"],
                    "safety_ok": after["safety_ok"]})
                if after["safety_stopped"] or after["simulation_error"]:
                    status = "safety_stop"
                    stop_reason = "prefix_safety_stop"
                    break
                if time.time() - t0 > args.max_total_s:
                    status, stop_reason = "limit", "max_total_s_prefix"
                    break
            segments.append({"name": "historical_prefix",
                             "n_steps": len(prefix_rows),
                             "final_arc_mm": (prefix_rows[-1]["arc_mm"]
                                              if prefix_rows else None),
                             "final_exposure_material_mm": (
                                 prefix_rows[-1]["exposure_material_mm"]
                                 if prefix_rows else None),
                             "all_substeps_44": all(
                                 r["n_substeps"] == 44 for r in prefix_rows),
                             "all_safe": all(r["safety_ok"] for r in prefix_rows)})
        if status == "ok":
            for seg in _load_script(args.script):
                before = _state(sim, trackers)
                n_sub_before = len(sim._safety_trace)
                n = 0
                for _ in range(int(seg["steps"])):
                    a = validate_action(np.array([
                        [float(seg.get("v_w", 0.0)), float(seg.get("w_w", 0.0))],
                        [float(seg.get("v_c", 0.0)), float(seg.get("w_c", 0.0))]],
                        float), DURATION)
                    sim.step(a, DURATION)
                    n += 1
                    cur = _state(sim, trackers)
                    rows.append({"segment": seg["name"], "action": a.tolist(),
                                 "state": cur})
                    if cur["safety_stopped"] or cur["simulation_error"]:
                        status = ("safety_stop" if cur["safety_stopped"]
                                  else "simulation_error")
                        stop_reason = ("safety_latch" if cur["safety_stopped"]
                                       else "simulation_error")
                        break
                    if time.time() - t0 > args.max_total_s:
                        status, stop_reason = "limit", "max_total_s"
                        break
                after = _state(sim, trackers)
                trace = sim._safety_trace[n_sub_before:]
                seg_eval = _seg_eval(seg, before, after, trace, DURATION, line)
                seg_eval["status"] = status
                segments.append(seg_eval)
                if status != "ok":
                    break
    except Exception as exc:  # noqa: BLE001
        import traceback
        status = "exception"
        stop_reason = f"{type(exc).__name__}: {exc}"
        (out / "traceback.txt").write_text(traceback.format_exc(),
                                           encoding="utf-8")
    finally:
        try:
            sim.close()
        except Exception:  # noqa: BLE001
            pass

    n_ctrl = len(prefix_rows) + len(rows)
    result = {
        "schema": "action_capability_v2",
        "task_id": task.get("task_id"),
        "seed": int(args.seed),
        "config_summary": research_config_summary(cfg),
        "fingerprints": {k: cfg.get(k) for k in (
            "config_hash", "physical_config_hash", "implementation_hash")},
        "control_dt": float(DURATION),
        "prefix_steps": len(prefix_rows),
        "status": status,
        "stop_reason": stop_reason,
        "total_s": round(time.time() - t0, 1),
        "n_control_steps": n_ctrl,
        "n_substeps": len(sim._safety_trace),
        "segments": segments,
        "rows": rows,
        "note": ("response_ok 需同时满足：材料位移方向与幅值、基端旋转、"
                 "有符号尖端切向位移、每周期 44 子步且全部安全。"
                 "入口 20 步（action_capability_entry*）不作为完整尖端回撤 PASS。"),
    }
    (out / "action_capability.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=1, default=float),
        encoding="utf-8")
    print(json.dumps({"status": status, "stop": stop_reason,
                      "steps": n_ctrl,
                      "segments": [(s.get("segment") or s.get("name"),
                                    s.get("classification"),
                                    s.get("material_delta_mm"),
                                    s.get("tip_tangential_mm"), s.get("reasons"))
                                   for s in segments]},
                     ensure_ascii=False, default=float))
    return 0 if status == "ok" else 1


if __name__ == "__main__":
    raise SystemExit(main())
