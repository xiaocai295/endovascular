"""v3 运行入口：统一 TAL（tal）与历史错误状态回放+同进程交接（handoff）。

关键点：
1. 复用 runner_v3/runner_mp 的物理、安全、记录、归档（不改冻结物理）。
2. 控制器只替换为 `TALControllerV3`（v3 评价器 + C* 锁定退出 + 四事件链 + 拓扑顺序）。
3. `handoff` 模式：从**历史 run 的实际动作序列**确定性回放到交接点，交接条件由
   v3 评价器判定（不是固定 step/坐标）；交接后同一 SOFA 进程继续由 TAL 恢复。
4. 启动即写 `versions_v3.json`；结束再写 `versions_final_v3.json`
   （含**运行结束**的 legacy 计数与控制权统计，避免"启动为 0"冒充"全程为 0"）。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import signal
import subprocess
import sys
import time
from collections import deque
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_ROOT = _HERE.parents[1]
_V2 = _ROOT / "diagnostics/dual_device_bifurcation_mechanism_v2"
_V1 = _ROOT / "diagnostics/dual_device_bifurcation_mechanism_v1"
_V3 = _ROOT / "diagnostics/practical_long_range_navigation_v3"
_MP = _ROOT / "diagnostics/multi_path_long_range_validation_v1"
_CAND = _ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
_V3C = _HERE / "controllers"
for _p in (_V3C, _V2 / "controllers", _V1 / "controllers", _V3, _MP, _CAND, _ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np                       # noqa: E402
import runner_v3                        # noqa: E402
import runner_mp                        # noqa: E402
from branch_entry import BranchGeom      # noqa: E402
from tal_controller_v33 import TALControllerV33 as TALControllerV3  # noqa: E402
from branch_state_v3 import COMPETITOR   # noqa: E402

MODE = os.environ.get("MECH_MODE", "tal")
CTRL = None
PARENT_GEOMS = None


def _sha(p) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _git(*a):
    try:
        return subprocess.run(["git"] + list(a), cwd=str(_ROOT), capture_output=True,
                              text=True).stdout.strip()
    except Exception:
        return None


def _ensure_parent_geoms(task_path) -> dict:
    """为每个分叉补 incoming（父支）几何：退出认证的"回到父支"证据。"""
    global PARENT_GEOMS
    if PARENT_GEOMS is not None:
        return PARENT_GEOMS
    task = json.loads(Path(task_path).read_text(encoding="utf-8"))
    with open(_ROOT / "repositories/stEVE_bench/data/cerebrovascular/branches.json",
              encoding="utf-8") as f:
        data = json.load(f)
    by = {b["name"]: b for b in data["branches"]}
    out = {}
    for j in task["junctions"]:
        full = j["incoming_branch"]
        if full not in by:
            continue
        key = full.replace("brain_branch_", "b")
        out[j["name"]] = (key, BranchGeom.from_points(
            key, np.asarray(by[full]["coordinates"], float),
            np.asarray(j["point_mm"], float),
            np.asarray(by[full]["radii"], float)))
    PARENT_GEOMS = out
    return out


def _factory(*args, **kwargs):
    global CTRL
    mons = kwargs.get("entry_monitors") or {}
    for jn, (key, g) in _ensure_parent_geoms(os.environ["V3_TASK"]).items():
        mon = mons.get(jn)
        if mon is not None and key not in mon.grp:
            mon.grp[key] = g
    common = dict(
        prac_mode=os.environ.get("PRAC_MODE", "prep"),
        prep_mm=runner_v3._f("PRAC_PREP_MM", 8.0),
        probe_omega=runner_v3._f("PRAC_PROBE_OMEGA", 2.4),
        probe_steps=runner_v3._i("PRAC_PROBE_STEPS", 2),
        align_tol=runner_v3._f("PRAC_ALIGN_TOL", 0.22),
        align_max=runner_v3._i("PRAC_ALIGN_MAX", 8),
        creep_v=runner_v3._f("PRAC_CREEP_V", 2.0),
        creep_after_mm=runner_v3._f("PRAC_AFTER_MM", 2.5),
        actuator=os.environ.get("PRAC_ACTUATOR", "both"),
        cath_exposure_mm=runner_v3._f("PRAC_CATH_EXPO", 2.5),
        deadband=runner_v3._f("PRAC_DEADBAND", 0.20),
        g_min=runner_v3._f("PRAC_G_MIN", 0.15),
        servo=os.environ.get("PRAC_SERVO", "roll_error"),
        score_target=runner_v3._f("PRAC_SCORE_TARGET", 0.35),
        j2={}, jx={}, tal=dict(_tal_cfg()), **kwargs)
    c = TALControllerV3(*args, **common)
    assert c.j2_names == (), f"legacy j2_names 未关闭: {c.j2_names}"
    assert str(c.j2p.get("plan")) == "off", f"legacy plan: {c.j2p.get('plan')}"
    CTRL = c
    return c


def _tal_cfg() -> dict:
    p = os.environ.get("TAL_CFG")
    if not p:
        return {}
    return json.loads(Path(p).read_text(encoding="utf-8"))


runner_mp.MPController = _factory

INHERIT = [
    "diagnostics/practical_long_range_navigation_v3/controller_v3.py",
    "diagnostics/practical_long_range_navigation_v1/controller_practical.py",
    "diagnostics/multi_path_long_range_validation_v1/controller_mp.py",
    "diagnostics/multi_path_long_range_validation_v1/runner_mp.py",
    "diagnostics/multi_path_long_range_validation_v1/branch_entry.py",
    "diagnostics/long_range_dual_nav_v3/controller_v4.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/scene.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/sofabeamadapter_v33.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/vessel_safety_v4.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/reference_path.py",
    "diagnostics/brain_first_bifurcation_navigation/candidate_env/instrument_kinematics.py",
    "config/device_profile.json",
    "repositories/stEVE_bench/eve_bench/device_profile.py",
]


class NavV3(runner_v3.MPNavV2):
    # ------------------------------------------------------------------ 心跳
    def _heartbeat(self, step, mode, arc, wall=None) -> None:
        """轻量真实控制步心跳（不降低安全采样、不改变物理语义）。"""
        try:
            now = time.time()
            self._hb = getattr(self, "_hb", {"n": 0})
            self._hb.update({"ts": now, "wall_s": wall, "step": int(step),
                             "mode": str(mode), "arc_mm": float(arc),
                             "n_steps": int(self._hb.get("n_steps", 0)) + 1,
                             "pid": os.getpid()})
            (self.outdir / "heartbeat.json").write_text(
                json.dumps(self._hb, ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass

    def _record(self, step, mode, tips, proj, ctrl, action=None, step_wall=None):
        rec = super()._record(step, mode, tips, proj, ctrl, action=action,
                              step_wall=step_wall)
        self._heartbeat(step, mode, rec["arc_mm"], step_wall)
        return rec

    # ------------------------------------------------------------------ 版本
    def _log_versions(self) -> None:
        info = {
            "schema": "dual_device_bifurcation_mechanism_v3_versions_v1",
            "mode": MODE,
            "argv": sys.argv,
            "cwd": os.getcwd(),
            "python": sys.executable,
            "git": {"head": _git("rev-parse", "HEAD"),
                    "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
                    "status_short": _git("status", "--short"),
                    "diff_stat": _git("diff", "--stat")},
            "own_modules": {},
            "inherited_modules": {},
            "env": {k: v for k, v in os.environ.items()
                    if k.startswith(("PRAC_", "J2_", "J3_", "TAL_", "MECH_",
                                     "V3_", "ABL_"))},
        }
        for rel in ("controllers/tal_controller_v33.py",
                    "controllers/tal_controller_v32.py", "controllers/tal_controller_v31.py",
                    "controllers/tal_controller_v3.py",
                    "controllers/branch_state_v3.py", "runner_mech_v33.py"):
            p = _HERE / rel
            if p.exists():
                info["own_modules"][rel] = {"path": str(p), "sha256": _sha(p)}
        for rel in INHERIT:
            p = _ROOT / rel
            if p.exists():
                info["inherited_modules"][rel] = {"sha256": _sha(p)}
        info["frozen_baseline_sha256"] = _sha(_HERE / "frozen_baseline.json")
        info["task_sha256"] = _sha(Path(self.task_path))
        info["resolved_config"] = {
            "max_nav_steps": int(self.max_nav_steps),
            "max_wall_min": float(self.max_wall_min),
            "step_dt": float(self.args.step_dt),
            "tip": self.tip_name,
            "device_profile": self.args.device_profile,
            "physics_profile": self.args.physics_profile,
            "tol_mm": float(self.args.tol),
            "safety_step_mm": float(self.args.safety_step_mm),
            "endgame_from_s": float(self.cfg.endgame_from_s),
            "v_open": float(self.cfg.v_open),
            "v_open_max_s": float(self.cfg.v_open_max_s),
            "seed": int(self.args.seed),
            "prac": {k: v for k, v in vars(self.ctrl).items()
                     if k in ("prep_mm", "probe_omega", "probe_steps", "align_tol",
                              "align_max", "creep_v", "creep_after_mm", "actuator",
                              "cath_exposure_mm", "deadband", "g_min", "servo",
                              "score_target", "prac_max_steps")},
            "replay_run": os.environ.get("V3_REPLAY_RUN"),
        }
        if CTRL is not None:
            info["tal_cfg"] = {k: CTRL.tal_cfg[k] for k in CTRL.tal_cfg}
            info["legacy_isolation"] = {
                "j2_names": list(CTRL.j2_names),
                "j2_plan": str(CTRL.j2p.get("plan")),
                "jx_names": {n: list(c.get("names") or ())
                             for n, c in CTRL.jx_cfg.items()},
                "legacy_calls_at_start": dict(CTRL.legacy_calls),
            }
            info["resolved_config"]["tal_cfg"] = dict(info["tal_cfg"])
        if MODE == "handoff":
            rp = Path(os.environ["V3_REPLAY_RUN"])
            info["replay_run"] = {"path": str(rp),
                                  "run_nav_sha256": _sha(rp / "run_nav.json")}
        try:
            out = self.outdir / "versions_v3.json"
            out.write_text(json.dumps(info, ensure_ascii=False, indent=1,
                                      default=float), encoding="utf-8")
            if not out.exists():
                raise RuntimeError("versions_v3.json 未生成")
            (self.outdir / "resolved_config.json").write_text(
                json.dumps(info["resolved_config"], ensure_ascii=False, indent=1,
                           default=float), encoding="utf-8")
        except Exception as exc:                      # noqa: BLE001
            print(f"[v3] FATAL 版本记录失败，拒绝启动物理运行: {exc}", flush=True)
            raise SystemExit(2)
        print(f"[v3.3] versions ok mode={MODE} tal_sha="
              f"{info['own_modules'].get('controllers/tal_controller_v33.py', {}).get('sha256', '')[:16]}",
              flush=True)

    def _finalize(self) -> None:
        try:
            super()._finalize()
        finally:
            if CTRL is None:
                return
            info = {"legacy_calls_final": dict(CTRL.legacy_calls),
                    "owner_counts_final": dict(CTRL.owner_counts),
                    "junction_progress_final": dict(CTRL.progress),
                    "episodes": CTRL.episodes,
                    "done": CTRL.done,
                    "handoff": CTRL.handoff,
                    "legacy_isolation": {
                        "j2_names": list(CTRL.j2_names),
                        "j2_plan": str(CTRL.j2p.get("plan")),
                        "jx_names": {n: list(c.get("names") or ())
                                     for n, c in CTRL.jx_cfg.items()}},
                    "stop_reason": self.stop_reason,
                    "n_env_steps": len([r for r in self.records if r["step"] >= 0])}
            try:
                (self.outdir / "versions_final_v3.json").write_text(
                    json.dumps(info, ensure_ascii=False, indent=1, default=float),
                    encoding="utf-8")
            except Exception as exc:                  # noqa: BLE001
                print(f"[v3] final version record failed: {exc}", flush=True)

    def _dump_j2(self) -> None:
        super()._dump_j2()
        try:
            if CTRL is not None:
                CTRL.dump_tal(self.outdir)
        except Exception as exc:                     # noqa: BLE001
            print(f"[v3] dump_tal failed: {exc}", flush=True)

    # ------------------------------------------------------------------ 观测
    def _make_st(self, tips, proj):
        p_w = np.asarray(tips[0]["tip_pos_mm"], float)
        t_w = np.asarray(tips[0]["tip_tangent"], float)
        p_c = np.asarray(tips[1]["tip_pos_mm"], float)
        t_c = np.asarray(tips[1]["tip_tangent"], float)
        xtip_w = float(np.asarray(self.sim._inserted_lengths, float)[0])
        xtip_c = float(np.asarray(self.sim._inserted_lengths, float)[1])
        axis, bend = self.ctrl.tip_geometry(
            self._sample_point, p_w, float(self.profiles[0].length))
        safety_info = self._last_safety()
        attribution = self._attribution(p_w)["distances_mm"]
        s_des = min(float(proj[0]["arc_mm"]) + self.cfg.look_mm, self.ref.length)
        path_tan = np.asarray(self.tracker_w.at(s_des)["tangent"], float)
        tip_angle = float(np.degrees(np.arccos(np.clip(
            np.dot(t_w, path_tan), -1, 1))))
        return {
            "s_w": float(proj[0]["arc_mm"]),
            "lateral_w": float(proj[0]["lateral_mm"]),
            "s_c": float(proj[1]["arc_mm"]),
            "tip_w": p_w, "tan_w": t_w, "tip_c": p_c, "tan_c": t_c,
            "xtip_w": xtip_w, "xtip_c": xtip_c,
            "spatial": tips[0].get("tip_spatial_distance_mm"),
            "axis": axis, "bend": bend,
            "safety_ok": bool(safety_info.get("ok", False)),
            "clearance": self._clearance(),
            "vessel_clearance_at": self.vessel_clearance_at,
            "tip_angle_deg": tip_angle,
            "probe_done": True, "pure_roll_budget": 0,
            "attribution": attribution,
        }

    # ------------------------------------------------------------------ handoff
    def _navigate_handoff(self) -> None:
        """历史动作确定性回放 → 评价器判定交接 → 同进程 TAL 恢复。"""
        rp = Path(os.environ["V3_REPLAY_RUN"])
        ref = json.loads((rp / "run_nav.json").read_text(encoding="utf-8"))
        acts = [r for r in ref["records"] if r.get("action") is not None]
        tol = runner_v3._f("V3_REPLAY_TOL_MM", 0.05)
        self.phase = "replay"
        tips = self._tips_pair()
        proj = self._projections(tips)
        self._record(-1, "initial", tips, proj, None)
        self._record(len(self.records) - 1, "switch_nav", tips, proj, None)
        self.checkpoints["initial"] = {"step": -1, "arc_mm": float(proj[0]["arc_mm"])}
        self.handoff_info = {"replay_run": str(rp), "n_actions": len(acts),
                             "verified_until": None, "max_dev_mm": 0.0,
                             "first_divergence": None, "handoff_step": None,
                             "t_enter_comp": None, "c_star": None}
        print(f"[v3] handoff replay begin: run={rp.name} actions={len(acts)} "
              f"tol={tol}mm", flush=True)
        win = deque(maxlen=int(CTRL.tal_cfg["comp_frames"]))
        js = {}
        step = 0
        for rec in acts:
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                break
            if time.time() - self.t_start > self.max_wall_min * 60.0:
                self.stop_reason = "wall_budget"
                break
            # 回放阶段也必须响应 STOP / 中断（V3Controller.step 在回放期不被调用）
            if (self.outdir / "STOP").exists() or bool(
                    getattr(self.ctrl, "interrupt_requested", False)):
                self.stop_reason = "interrupted"
                CTRL._emit({"event": "replay_interrupted", "step": int(rec["step"])})
                print(f"[v3] replay interrupted at step {rec['step']} (STOP)", flush=True)
                break
            tips = self._tips_pair()
            proj = self._projections(tips)
            step = int(rec["step"]) - 1
            js = CTRL.observe_replay(self._make_st(tips, proj), step=step)
            if js:
                win.append(js)
                if (len(win) >= int(CTRL.tal_cfg["comp_frames"])
                        and all(x.get("state") == COMPETITOR for x in win)
                        and all(float((x.get("competitors") or {}).get(
                            x.get("competitor_id"), {}).get("depth_mm") or 0.0)
                            >= float(CTRL.tal_cfg["err_enter_depth_mm"]) for x in win)):
                    cid = js.get("competitor_id")
                    dep = float((js["competitors"].get(cid) or {}).get("depth_mm"))
                    CTRL._emit({"event": "competitor_entered", "junction": js["junction"],
                                "step": int(js["step"]), "c_star": cid,
                                "depth_mm": dep, "d_c": (js["competitors"][cid])["d_mm"],
                                "R_c": (js["competitors"][cid])["radius_mm"],
                                "window": [x.get("step") for x in win],
                                "source": "v3_evaluator_during_historical_replay"})
                    CTRL._emit({"event": "historical_prefix_verified",
                                "verified_until_step": step - 1,
                                "max_dev_mm": self.handoff_info["max_dev_mm"],
                                "n_replayed": len(self.records) - 2})
                    CTRL._emit({"event": "controller_handoff", "step": step,
                                "from": "historical_action_replay",
                                "to": "TALControllerV3",
                                "t_enter_comp": int(win[-1].get("step")),
                                "c_star": cid})
                    self.handoff_info.update({
                        "verified_until": step - 1,
                        "handoff_step": step,
                        "t_enter_comp": int(win[0].get("step")),
                        "c_star": cid,
                        "competitor_depth_at_handoff": dep,
                        "mode": "replay_handoff"})
                    hist = list(CTRL.hists.get(js["junction"], []))
                    CTRL.begin_from_handoff(self._make_st(tips, proj), js,
                                            "competitor_entry",
                                            t_enter_comp=int(win[0].get("step")),
                                            history=hist)
                    self.phase = "tal"
                    print(f"[v3] HANDOFF step={step} c*={cid} depth={dep:.3f} "
                          f"max_dev={self.handoff_info['max_dev_mm']:.4f}mm", flush=True)
                    break
            action = np.asarray(rec["action"], float).reshape(2, 2)
            t_step = time.time()
            self.sim.step(action, runner_mp.DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            self._flush_safety()
            tips = self._tips_pair()
            proj = self._projections(tips)
            self._record(int(rec["step"]), "replay_prefix", tips, proj,
                         {"mode": "replay_prefix", "owner": "HISTORICAL_PREFIX_REPLAY",
                          "v_cmd_wire": float(action[0, 0]),
                          "omega_cmd_wire": float(action[0, 1]),
                          "v_cmd_cath": float(action[1, 0]),
                          "legacy_recovery_active": True,
                          "replay_step": int(rec["step"])}, action=action,
                         step_wall=wall)
            dev = float(np.linalg.norm(
                np.asarray(tips[0]["tip_pos_mm"], float)
                - np.asarray(rec["tip_pos_mm"], float)))
            if dev > self.handoff_info["max_dev_mm"]:
                self.handoff_info["max_dev_mm"] = dev
            if dev > tol:
                self.handoff_info["first_divergence"] = {"step": int(rec["step"]),
                                                         "dev_mm": dev}
                CTRL._emit({"event": "replay_divergence", "step": int(rec["step"]),
                            "dev_mm": dev, "tol_mm": tol})
                self.stop_reason = "replay_divergence"
                print(f"[v3] REPLAY DIVERGENCE step={rec['step']} dev={dev:.4f}mm "
                      f"> tol={tol}", flush=True)
                return
            if int(rec["step"]) % 20 == 0:
                print(f"[v3 replay {int(rec['step']):03d}] arc={proj[0]['arc_mm']:.3f} "
                      f"dev={dev:.5f} wall={wall:.1f}s", flush=True)
                self._dump_progress(int(rec["step"]))
                if (int(rec["step"]) + 1) % 5 == 0:
                    self._log_health("replay", int(rec["step"]))
        if self.stop_reason is not None:
            return
        if self.handoff_info["handoff_step"] is None:
            self.stop_reason = "handoff_condition_not_reached"
            CTRL._emit({"event": "handoff_not_reached",
                        "n_replayed": len(self.records) - 2,
                        "max_dev_mm": self.handoff_info["max_dev_mm"]})
            print("[v3] handoff condition not reached", flush=True)
            return
        # ---- 交接后的统一 TAL 动作循环 ----
        self._post_handoff_loop(step + 1)

    def _post_handoff_loop(self, step: int) -> None:
        last_arc = float(self.records[-1]["arc_mm"])
        pure_roll_used = 0
        for _ in range(max(1, int(self.max_nav_steps) - int(step))):
            if self.sim._safety_stopped:
                self.stop_reason = "safety_latch"
                break
            if time.time() - self.t_start > self.max_wall_min * 60.0:
                self.stop_reason = "wall_budget"
                break
            tips = self._tips_pair()
            proj = self._projections(tips)
            st = self._make_st(tips, proj)
            out = self.ctrl.step(st)
            log = out["log"]
            log["tip_angle_vs_path_deg"] = st["tip_angle_deg"]
            log["goal_distance_mm"] = float(np.linalg.norm(st["tip_w"] - self.goal))
            if out.get("action") is None:
                self._record(step, "stopped", tips, proj, log, None, 0.0)
                self.stop_reason = out.get("stop", "stopped")
                break
            action = np.asarray(out["action"], float).reshape(2, 2)
            t_step = time.time()
            self.sim.step(action, runner_mp.DURATION)
            wall = time.time() - t_step
            self.timing["step_wall_s"].append(wall)
            self.safety_trace.extend(self.sim._safety_trace[len(self.safety_trace):])
            self._flush_safety()
            tips = self._tips_pair()
            proj = self._projections(tips)
            arc_now = float(proj[0]["arc_mm"])
            rec = self._record(step, log.get("mode", "nav"), tips, proj, log,
                               action=action, step_wall=wall)
            self._dump_progress(step)
            if float(action[0, 0]) > 0:
                pure_roll_used = 0
            if arc_now > last_arc + 0.02:
                pure_roll_used = 0
            last_arc = max(last_arc, arc_now)
            print(f"[v3 {step:03d}] {log.get('mode', '?'):<28s} "
                  f"arc={arc_now:7.3f} lat={rec['lateral_mm']:5.2f} "
                  f"v={log.get('v_cmd_wire')} w={log.get('omega_cmd_wire')} "
                  f"gd={rec['goal_distance_mm']:6.3f} wall={wall:5.1f}s "
                  f"owner={log.get('owner')}", flush=True)
            if (step + 1) % 5 == 0:
                self._log_health("nav", step)
            if self._arrival_ok(rec):
                self.arrived = True
                self.arrival = {"step": int(step), "arc_mm": float(arc_now),
                                "goal_distance_mm": float(rec["goal_distance_mm"]),
                                "lateral_mm": float(rec["lateral_mm"]),
                                "branch": rec["branch"],
                                "topology_evidence": self._topology_evidence(rec),
                                "criteria": self.task["arrival"]}
                self.stop_reason = "goal_reached"
                print(f"[v3] 到达固定目标 step={step} gd="
                      f"{rec['goal_distance_mm']:.3f}", flush=True)
                break
            if self.ctrl.stop_reason is not None:
                self.stop_reason = self.ctrl.stop_reason
                break
            step += 1
        if self.stop_reason is None:
            self.stop_reason = "max_nav_steps"

    def navigate(self):
        if MODE == "handoff":
            return self._navigate_handoff()
        return super().navigate()

    def _dump_progress(self, step: int) -> None:
        super()._dump_progress(step)
        try:
            extra = {"mech_mode": MODE, "handoff": getattr(self, "handoff_info", None),
                     "junction_progress": (dict(CTRL.progress) if CTRL else None)}
            (self.outdir / "handoff_state.json").write_text(
                json.dumps(extra, ensure_ascii=False, indent=1, default=float),
                encoding="utf-8")
        except Exception:
            pass


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", required=True)
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device-profile", default="simplified_research_v1")
    ap.add_argument("--physics-profile", default="simplified_sphere_line_v1")
    ap.add_argument("--tol", type=float, default=0.02)
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--step-dt", type=float, default=44 * 0.003)
    ap.add_argument("--track-window-mm", type=float, default=4.0)
    ap.add_argument("--tip", default="B", choices=["A", "B", "C"])
    ap.add_argument("--probe-arc-mm", type=float, default=8.0)
    ap.add_argument("--max-nav-steps", type=int, default=None)
    ap.add_argument("--max-wall-min", type=float, default=None)
    ap.add_argument("--carina-roll", type=int, default=None)
    ap.add_argument("--carina-v", type=float, default=None)
    ap.add_argument("--creep-v", type=float, default=None)
    ap.add_argument("--v-open", type=float, default=None)
    ap.add_argument("--v-open-max-s", type=float, default=None)
    ap.add_argument("--v-open-kappa", type=float, default=None)
    ap.add_argument("--endgame-from", type=float, default=None)
    ap.add_argument("--endgame-exposure-min", type=float, default=None)
    ap.add_argument("--endgame-cath-max-v", type=float, default=None)
    ap.add_argument("--ego-push-v", type=float, default=None)
    ap.add_argument("--ego-push-v-hi", type=float, default=None)
    ap.add_argument("--ego-max-cycles", type=int, default=None)
    ap.add_argument("--enter-depth-mm", type=float, default=0.50)
    ap.add_argument("--enter-steps", type=int, default=3)
    ap.add_argument("--max-jr-starts", type=int, default=0)
    ap.add_argument("--max-jr-steps", type=int, default=0)
    ap.add_argument("--no-progress-window", type=int, default=80)
    ap.add_argument("--no-progress-gain", type=float, default=0.50)
    ap.add_argument("--no-progress-min-events", type=int, default=2)
    ap.add_argument("--no-entry-guard", action="store_true")
    args = ap.parse_args()
    os.environ["V3_TASK"] = str(Path(args.task).resolve())
    signal.signal(signal.SIGINT, runner_v3._on_signal)
    signal.signal(signal.SIGTERM, runner_v3._on_signal)
    NavV3(args).run()


if __name__ == "__main__":
    main()
