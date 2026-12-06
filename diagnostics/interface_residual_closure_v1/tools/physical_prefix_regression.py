"""branch_137 v3/D2 成功前缀的严格物理回归（仅前缀，不重跑长程）。

严格性要求（相对 v1 的增强）
---------------------------
1. 初始化通过 = 初始状态逐位吻合 **且** 初始安全检查有效（`_initial_safety_info.ok`）；
2. `steps_requested` 保留调用方请求值，绝不用“可用动作数”覆盖；
3. 动作文件不足、动作/期望/实际缺字段、形状非法、NaN/Inf 一律显式失败，
   缺失字段不得当作零误差；
4. 每个控制步必须同时满足数值容差、全部物理子步安全通过、无安全锁存；
5. 实际完成步数必须等于请求步数；锁存/提前结束/超时/数据不足均不得 PASS；
6. 每步记录实际物理子步数，并检查该步**所有**子步的安全状态；
7. 运行前对比任务、参考路径、动作与成功基线（run_nav/preflight）哈希；
8. 单步超时由**外部父进程**守护：子进程卡在 `sim.step()` 时父进程直接 kill，
   不是等 `sim.step()` 返回后再看墙钟。

模式
----
- `--mode physical`：真实 SOFA（唯一会启动物理后端的模式）；
- `--mode mock`：真实子进程 + 假 scene，只验证验收逻辑（不导入/不启动 SOFA）；
- `--mode validate-existing --existing <json>`：只读复核历史结果文件，
  不重跑；缺少 v2 严格字段的历史结果标记 UNVERIFIED，不冒充当前版本 PASS。

退出码：0=PASS；1=FAIL；2=UNVERIFIED（仅 validate-existing）。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import multiprocessing as mp
import os
import queue
import sys
import time
import traceback
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")
os.environ.setdefault("DISPLAY", ":99")

import numpy as np

HERE = Path(__file__).resolve().parent
CLOSURE = HERE.parent
ROOT = CLOSURE.parents[1]
CAND = ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
MPD = ROOT / "diagnostics/multi_path_long_range_validation_v1"
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT, CAND, MPD):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# ---- 运行前固定的容差（不得在运行后放宽）----
XTIPS_TOL_MM = 1e-6
TIP_POS_TOL_MM = 1e-3
TANGENT_TOL = 1e-3
ARC_TOL_MM = 1e-3
LATERAL_TOL_MM = 1e-3
INITIAL_ROT_TOL_RAD = 1e-12
SAFETY_GAP_TOL_MM = 1e-3

CMD_COLS = ("v_w_cmd", "w_w_cmd", "v_c_cmd", "w_c_cmd")
EXPECTED_FIELDS = ("xtips_mm", "rotations_rad", "tip_pos_mm", "cath_tip_pos_mm",
                   "tip_tangent", "cath_tip_tangent", "arc_mm", "cath_arc_mm",
                   "lateral_mm", "cath_lateral_mm")
PHYSICS_KEYS = ("collision_model", "contact_distance_mm", "alarm_distance_mm",
                "dt_simulation_s", "friction", "lcp_build",
                "lcp_max_iterations", "vessel_both_side")


class StrictFailure(RuntimeError):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code = code
        self.detail = detail


def _sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _load_json(p: Path) -> Any:
    if not p.is_file():
        raise StrictFailure("missing_artifact", str(p))
    return json.loads(p.read_text(encoding="utf-8"))


def _atomic_write(p: Path, obj: Any) -> None:
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    os.replace(tmp, p)


def _vec(value, n: int, name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=float)
    if arr.shape != (n,):
        raise StrictFailure("bad_shape", f"{name}: {arr.shape} != {(n,)}")
    if not np.all(np.isfinite(arr)):
        raise StrictFailure("non_finite", name)
    return arr


def _vec3(value, name: str) -> np.ndarray:
    return _vec(value, 3, name)


def _num(value, name: str) -> float:
    if isinstance(value, bool) or value is None:
        raise StrictFailure("missing_expected_field", name)
    try:
        out = float(value)
    except (TypeError, ValueError) as exc:
        raise StrictFailure("bad_number", f"{name}={value!r}") from exc
    if not math.isfinite(out):
        raise StrictFailure("non_finite", name)
    return out


def _canonical(obj: Any) -> str:
    raw = json.dumps(obj, ensure_ascii=False, sort_keys=True,
                     separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


def _load_reference(task: Dict[str, Any]):
    """独立实现的参考路径加载与校验（不依赖 runner/scene/SOFA）。"""
    rp = task.get("reference_path") or {}
    rel = rp.get("file")
    if not isinstance(rel, str) or not rel:
        raise StrictFailure("bad_reference", "reference_path.file 缺失")
    p = ROOT / rel
    if not p.is_file():
        raise StrictFailure("missing_reference", str(p))
    sha = _sha(p)
    recorded = rp.get("sha256")
    if not isinstance(recorded, str) or len(recorded) != 64:
        raise StrictFailure("bad_reference", "reference_path.sha256 缺失")
    if sha != recorded:
        raise StrictFailure("reference_hash_mismatch",
                            f"{sha} != {recorded}")
    arr = np.load(p).astype(np.float64)
    if arr.ndim != 2 or arr.shape[1] != 3 or arr.shape[0] < 2:
        raise StrictFailure("bad_reference_shape", str(arr.shape))
    if not np.all(np.isfinite(arr)):
        raise StrictFailure("non_finite_reference", str(p))
    units = rp.get("units")
    if units == "m":
        arr = arr * 1000.0
    elif units != "mm":
        raise StrictFailure("bad_reference_units", repr(units))
    seg = np.linalg.norm(np.diff(arr, axis=0), axis=1)
    if float(seg.min()) <= 1e-9:
        raise StrictFailure("reference_duplicate_points", str(p))
    length = float(seg.sum())
    if abs(length - _num(rp.get("length_mm"), "length_mm")) > 1e-6:
        raise StrictFailure("reference_length_mismatch",
                            f"{length} != {rp.get('length_mm')}")
    start = _vec3(rp.get("start_mm"), "start_mm")
    end = _vec3(rp.get("end_mm"), "end_mm")
    if (float(np.linalg.norm(arr[0] - start)) > 1e-6
            or float(np.linalg.norm(arr[-1] - end)) > 1e-6):
        raise StrictFailure("reference_endpoint_mismatch", str(p))
    from reference_path import Polyline, _arc_lengths, _curvature, _tangents
    s = _arc_lengths(arr)
    line = Polyline(str(rp.get("branch") or ""), arr, s, _tangents(arr),
                    _curvature(arr, s))
    return line, {"sha256_recorded": recorded, "sha256_actual": sha,
                  "length_mm": length, "n_points": int(arr.shape[0]),
                  "units": units}


def _action_from_row(row: Dict[str, Any], step: int, n_dev: int) -> np.ndarray:
    values = []
    for name in CMD_COLS:
        raw = row.get(name)
        if raw is None or str(raw).strip() == "":
            raise StrictFailure("missing_action_field", f"step={step} {name}")
        try:
            v = float(raw)
        except ValueError as exc:
            raise StrictFailure("bad_action_field",
                                f"step={step} {name}={raw!r}") from exc
        if not math.isfinite(v):
            raise StrictFailure("non_finite_action", f"step={step} {name}")
        values.append(v)
    action = np.asarray(values, float).reshape(n_dev, 2)
    if action.shape != (n_dev, 2) or not np.all(np.isfinite(action)):
        raise StrictFailure("bad_action_shape", f"step={step} {action.shape}")
    return action


def _expected_from_record(rec: Dict[str, Any], step: int,
                          n_dev: int) -> Dict[str, Any]:
    missing = [k for k in EXPECTED_FIELDS if rec.get(k) is None]
    if missing:
        raise StrictFailure("missing_expected_field",
                            f"step={step} {missing}")

    def _positions(primary, secondary, name):
        raw = rec[primary]
        if (isinstance(raw, list) and len(raw) == n_dev
                and all(isinstance(x, (list, tuple)) for x in raw)):
            return [_vec3(p, f"{name}[{i}]") for i, p in enumerate(raw)]
        if secondary is None or rec.get(secondary) is None:
            raise StrictFailure("missing_expected_field",
                                f"step={step} {secondary}")
        return ([_vec3(raw, f"{name}[0]")]
                + [_vec3(rec[secondary], f"{name}[1]")])

    tip_pos = _positions("tip_pos_mm", "cath_tip_pos_mm", "tip_pos_mm")
    tip_tan = _positions("tip_tangent", "cath_tip_tangent", "tip_tangent")

    def _dual(primary, secondary, name):
        raw = rec[primary]
        if (isinstance(raw, list) and len(raw) == n_dev
                and not isinstance(raw[0], (list, tuple))):
            return _vec(raw, n_dev, name)
        if rec.get(secondary) is None:
            raise StrictFailure("missing_expected_field",
                                f"step={step} {secondary}")
        return _vec([float(raw), float(rec[secondary])], n_dev, name)

    out = {
        "xtips_mm": _vec(rec["xtips_mm"], n_dev, "xtips_mm"),
        "rotations_rad": _vec(rec["rotations_rad"], n_dev, "rotations_rad"),
        "tip_pos_mm": tip_pos,
        "tip_tangent": tip_tan,
        "arc_mm": _dual("arc_mm", "cath_arc_mm", "arc_mm"),
        "lateral_mm": _dual("lateral_mm", "cath_lateral_mm", "lateral_mm"),
    }
    if len(out["tip_pos_mm"]) != n_dev or len(out["tip_tangent"]) != n_dev:
        raise StrictFailure("bad_expected_shape",
                            f"step={step} tip count != {n_dev}")
    safety = rec.get("safety") or {}
    gap = safety.get("min_surface_gap")
    out["min_surface_gap_mm"] = (None if gap is None
                                 else _num(gap, "expected_min_surface_gap"))
    if rec.get("safety_stopped") is True:
        raise StrictFailure("baseline_safety_stopped", f"step={step}")
    return out


def _prepare_plan(run_dir: Path, steps: int) -> Dict[str, Any]:
    pre = _load_json(run_dir / "preflight.json")
    task = _load_json(run_dir / "task_used.json")
    nav = _load_json(run_dir / "run_nav.json")
    actions_path = run_dir / "actions.csv"
    if not actions_path.is_file():
        raise StrictFailure("missing_artifact", str(actions_path))
    with open(actions_path, encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    hashes = {
        "preflight.json": _sha(run_dir / "preflight.json"),
        "task_used.json": _sha(run_dir / "task_used.json"),
        "run_nav.json": _sha(run_dir / "run_nav.json"),
        "actions.csv": _sha(actions_path),
    }
    if hashes["task_used.json"] != pre.get("task_sha256"):
        raise StrictFailure("task_hash_mismatch",
                            f"{hashes['task_used.json']} != {pre.get('task_sha256')}")
    n_dev = int(pre.get("n_devices", 2))
    if n_dev != 2:
        raise StrictFailure("bad_device_count", f"preflight n_devices={n_dev}")

    ref, ref_info = _load_reference(task)
    valid_rows = [r for r in rows
                  if any(str(r.get(c, "")).strip() != "" for c in CMD_COLS)]
    actions_total = len(valid_rows)
    if steps <= 0:
        raise StrictFailure("bad_steps_requested", str(steps))
    if actions_total < steps:
        raise StrictFailure(
            "insufficient_actions",
            f"requested={steps} available={actions_total}")
    todo = valid_rows[:steps]

    records = {}
    for r in nav.get("records") or []:
        try:
            records[int(r["step"])] = r
        except (KeyError, TypeError, ValueError) as exc:
            raise StrictFailure("bad_run_nav_record", str(r)[:200]) from exc

    plan = []
    for row in todo:
        try:
            step = int(row["step"])
        except (KeyError, TypeError, ValueError) as exc:
            raise StrictFailure("bad_action_step", str(row)[:200]) from exc
        rec = records.get(step)
        if rec is None:
            raise StrictFailure("missing_run_nav_record", f"step={step}")
        action = _action_from_row(row, step, n_dev)
        expected = _expected_from_record(rec, step, n_dev)
        rec_action = rec.get("action")
        action_matches = None
        if rec_action is not None:
            ra = np.asarray(rec_action, float).reshape(-1)
            if ra.shape != (n_dev * 2,):
                raise StrictFailure("bad_record_action_shape",
                                    f"step={step} {ra.shape}")
            action_matches = bool(np.all(
                np.abs(ra - action.reshape(-1)) <= 1e-12))
            if not action_matches:
                raise StrictFailure("action_record_mismatch", f"step={step}")
        plan.append({"step": step, "action": action,
                     "expected": expected,
                     "action_matches_run_nav": action_matches})

    return {"preflight": pre, "task": task, "nav": nav, "ref": ref,
            "ref_info": ref_info, "hashes": hashes,
            "actions_total": actions_total, "n_dev": n_dev, "plan": plan}


def _physical_baseline(pre: Dict[str, Any], cfg: Dict[str, Any]) -> Dict[str, Any]:
    old = {k: (pre.get("physics") or {}).get(k) for k in PHYSICS_KEYS}
    new = {k: (cfg.get("physics") or {}).get(k) for k in PHYSICS_KEYS}
    missing = [k for k, v in old.items() if v is None]
    if missing:
        raise StrictFailure("missing_preflight_physics", str(missing))
    tip = pre.get("effective_tip_geometry") or {}
    dev = (cfg.get("devices") or {}).get("micro_guidewire") or {}
    tip_now = {
        "tip_radius_mm": dev.get("tip_radius_mm"),
        "tip_angle_deg": dev.get("tip_angle_deg"),
        "tip_length_mm": dev.get("tip_length_mm"),
        "straight_length_mm": (
            None if dev.get("length_mm") is None
            or dev.get("tip_length_mm") is None
            else float(dev["length_mm"]) - float(dev["tip_length_mm"])),
    }
    tip_old = {
        "tip_radius_mm": tip.get("tip_radius_mm"),
        "tip_angle_deg": tip.get("tip_angle_deg"),
        "tip_length_mm": tip.get("tip_length_mm_from_wire_rest_shape"),
        "straight_length_mm": tip.get("straight_length_mm"),
    }

    def _close(a, b, tol=1e-9):
        if a is None or b is None:
            return False
        if (isinstance(a, (int, float)) and not isinstance(a, bool)
                and isinstance(b, (int, float)) and not isinstance(b, bool)):
            return abs(float(a) - float(b)) <= tol
        return a == b

    tip_match = all(_close(tip_old[k], tip_now[k]) for k in tip_now)
    phys_match = all(_close(old[k], new[k]) for k in PHYSICS_KEYS)
    if not phys_match:
        raise StrictFailure("physical_config_mismatch", f"{old} != {new}")
    if not tip_match:
        raise StrictFailure("device_config_mismatch", f"{tip_old} != {tip_now}")

    def _rounded(d):
        return {k: (round(float(v), 9) if isinstance(v, (int, float))
                    and not isinstance(v, bool) else v)
                for k, v in d.items()}

    return {
        "physics_baseline": old,
        "physics_now": new,
        "physics_hash": _canonical(_rounded(new)),
        "physics_match": phys_match,
        "device_baseline": tip_old,
        "device_now": tip_now,
        "device_hash": _canonical(_rounded(tip_now)),
        "device_match": tip_match,
        "tip_variant_preflight": pre.get("tip_variant"),
        "tip_variant_now": (cfg.get("device") or {}).get("variant"),
        "physical_config_hash_now": cfg.get("physical_config_hash"),
        "implementation_hash_now": cfg.get("implementation_hash"),
    }


class _MockSim:
    """假 scene：只按预期值产出状态，用于验证严格验收逻辑。"""

    def __init__(self, pre: Dict[str, Any], plan: List[Dict[str, Any]],
                 n_dev: int, case: str):
        self._case = case
        self._plan = {p["step"]: p for p in plan}
        self._n_dev = n_dev
        self._xtips = np.asarray(pre["initial_xtips_mm"], float)
        self._rots = np.asarray(pre["initial_rotations_rad"], float)
        self._tips = [{"tip_pos_mm": list(t["tip_pos_mm"]),
                       "tip_tangent": list(t["tip_tangent"])}
                      for t in pre["initial_tips"]]
        self._safety_trace: List[Dict[str, Any]] = []
        self._safety_stopped = False
        self.simulation_error = False
        self._n_collision_points = int(pre.get("n_collision_points", -1))
        self._initial_safety_info = {
            "ok": case != "initial_bad", "min_surface_gap": 1.5}
        self._instruments_combined = type("C", (), {})()
        self._instruments_combined.m_ircontroller = type("R", (), {})()
        ctrl = self._instruments_combined.m_ircontroller
        ctrl.xtip = type("V", (), {"value": self._xtips.tolist()})()
        ctrl.rotationInstrument = type(
            "V", (), {"value": self._rots.tolist()})()
        self._steps_seen = 0
        self._closed = False

    def instrument_tips(self):
        return [dict(t) for t in self._tips]

    def step(self, action, duration):
        self._steps_seen += 1
        idx = self._steps_seen - 1
        steps = sorted(self._plan)
        if self._case == "short_completion" and idx >= 5:
            raise StrictFailure("incomplete_steps",
                                f"stopped_after={idx}")
        if self._case == "hang" and idx == 1:
            time.sleep(300.0)
        if idx >= len(steps):
            raise StrictFailure("extra_step", f"idx={idx}")
        item = self._plan[steps[idx]]
        exp = item["expected"]
        self._xtips = np.array(exp["xtips_mm"], float)
        self._rots = np.array(exp["rotations_rad"], float)
        self._tips = [{"tip_pos_mm": list(p), "tip_tangent": list(t)}
                      for p, t in zip(exp["tip_pos_mm"], exp["tip_tangent"])]
        ctrl = self._instruments_combined.m_ircontroller
        ctrl.xtip.value = self._xtips.tolist()
        ctrl.rotationInstrument.value = self._rots.tolist()
        if self._case == "nonfinite" and idx == 1:
            self._xtips = self._xtips.copy()
            self._xtips[0] = float("nan")
            ctrl.xtip.value = self._xtips.tolist()
        gap = exp.get("min_surface_gap_mm")
        gap = 1.5 if gap is None else float(gap)
        n_sub = 44
        entries = [{"ok": True, "min_surface_gap": gap, "substep": j}
                   for j in range(n_sub)]
        if self._case == "bad_substep" and idx == 1:
            entries[9] = {"ok": False, "min_surface_gap": -0.01, "substep": 9}
        if self._case == "latch" and idx == 1:
            entries = entries[:3]
            entries[-1] = {"ok": False, "min_surface_gap": -0.02, "substep": 2}
            self._safety_stopped = True
        if self._case == "sim_error" and idx == 1:
            self.simulation_error = True
        self._safety_trace.extend(entries)

    def close(self):
        self._closed = True


class _MockScene:
    def __init__(self, pre, plan, n_dev, case):
        self.sim = _MockSim(pre, plan, n_dev, case)
        self.devices = [object()] * n_dev
        self.meta = {"num_collision_spheres": int(pre.get("n_collision_points", -1)),
                     "mock": True, "mock_case": case}


def _initial_check(scene, pre: Dict[str, Any], meta: Optional[Dict[str, Any]],
                   n_dev: int) -> Dict[str, Any]:
    sim = scene.sim
    ctrl = sim._instruments_combined.m_ircontroller
    xtips = _vec(ctrl.xtip.value, n_dev, "initial_xtips_mm")
    rots = _vec(ctrl.rotationInstrument.value, n_dev, "initial_rotations_rad")
    tips = sim.instrument_tips()
    if not isinstance(tips, list) or len(tips) != n_dev:
        raise StrictFailure("bad_initial_tips", f"len={len(tips) if isinstance(tips, list) else None}")
    tip_pos = [_vec3(t.get("tip_pos_mm"), f"initial_tip_pos[{i}]")
               for i, t in enumerate(tips)]
    exp_xtips = _vec(pre.get("initial_xtips_mm"), n_dev, "pre_initial_xtips")
    exp_rots = _vec(pre.get("initial_rotations_rad"), n_dev,
                    "pre_initial_rotations")
    exp_tips = [_vec3(t.get("tip_pos_mm"), f"pre_initial_tip[{i}]")
                for i, t in enumerate(pre.get("initial_tips") or [])]
    if len(exp_tips) != n_dev:
        raise StrictFailure("bad_preflight_initial_tips",
                            str(len(exp_tips)))
    info = sim._initial_safety_info or {}
    safety_ok = bool(info.get("ok", False))
    checks = {
        "xtips_match": bool(np.max(np.abs(xtips - exp_xtips)) <= XTIPS_TOL_MM),
        "rotations_match": bool(np.max(np.abs(rots - exp_rots))
                                <= INITIAL_ROT_TOL_RAD),
        "tip_pos_match": bool(max(
            float(np.linalg.norm(a - b))
            for a, b in zip(tip_pos, exp_tips)) <= TIP_POS_TOL_MM),
        "initial_safety_ok": safety_ok,
        "safety_not_latched": not bool(getattr(sim, "_safety_stopped", False)),
        "simulation_error_free": not bool(getattr(sim, "simulation_error",
                                                  False)),
    }
    if meta is not None:
        n_pre = int(pre.get("n_collision_points", -1))
        n_meta = int(meta.get("num_collision_spheres", -1))
        checks["collision_points_match"] = (n_pre == n_meta)
    if not all(checks.values()):
        raise StrictFailure("initial_check_failed",
                            str({k: v for k, v in checks.items() if not v}))
    return {
        "xtips_mm": xtips.tolist(),
        "rotations_rad": rots.tolist(),
        "tip_pos_mm": [p.tolist() for p in tip_pos],
        "expected_xtips_mm": exp_xtips.tolist(),
        "expected_rotations_rad": exp_rots.tolist(),
        "expected_tip_pos_mm": [p.tolist() for p in exp_tips],
        "safety": info,
        "checks": checks,
        "match": True,
    }


def _step_once(scene, cfg, item, trackers, n_dev: int) -> Dict[str, Any]:
    sim = scene.sim
    ctrl = sim._instruments_combined.m_ircontroller
    n_before = len(getattr(sim, "_safety_trace", None) or [])
    t0 = time.time()
    sim.step(item["action"], cfg["action"]["duration_requested_s"])
    wall = time.time() - t0

    xtips = _vec(ctrl.xtip.value, n_dev, "xtips_mm")
    rots = _vec(ctrl.rotationInstrument.value, n_dev, "rotations_rad")
    tips = sim.instrument_tips()
    if not isinstance(tips, list) or len(tips) != n_dev:
        raise StrictFailure("bad_actual_tips", f"step={item['step']}")
    tip_pos = [_vec3(t.get("tip_pos_mm"), f"tip_pos_mm[{i}]")
               for i, t in enumerate(tips)]
    tip_tan = [_vec3(t.get("tip_tangent"), f"tip_tangent[{i}]")
               for i, t in enumerate(tips)]
    projs = [tr.project_continuous(np.asarray(p, float))
             for tr, p in zip(trackers, tip_pos)]

    exp = item["expected"]
    trace = list(getattr(sim, "_safety_trace", None) or [])[n_before:]
    latched = bool(getattr(sim, "_safety_stopped", False))
    sim_err = bool(getattr(sim, "simulation_error", False))
    n_expected_sub = int(cfg["action"]["n_substeps"])
    bad_subs = [i for i, t in enumerate(trace) if not bool(t.get("ok", False))]

    problems: List[str] = []
    if not trace:
        problems.append("no_substep_safety_records")
    if bad_subs:
        problems.append(f"substep_safety_failed:{bad_subs[:5]}")
    if len(trace) != n_expected_sub and not latched:
        problems.append(f"n_substeps:{len(trace)}!={n_expected_sub}")
    if latched:
        problems.append("safety_latched")
    if sim_err:
        problems.append("simulation_error")

    xtips_diff = np.abs(xtips - exp["xtips_mm"])
    rot_diff = np.abs(rots - exp["rotations_rad"])
    tip_diff = [float(np.linalg.norm(a - b))
                for a, b in zip(tip_pos, exp["tip_pos_mm"])]
    tan_diff = [float(np.max(np.abs(a - b)))
                for a, b in zip(tip_tan, exp["tip_tangent"])]
    arc = [float(p["arc_mm"]) for p in projs]
    lateral = [float(p["lateral_mm"]) for p in projs]
    if not (np.all(np.isfinite(arc)) and np.all(np.isfinite(lateral))):
        raise StrictFailure("non_finite", f"step={item['step']} arc/lateral")
    arc_diff = np.abs(np.asarray(arc) - exp["arc_mm"])
    lat_diff = np.abs(np.asarray(lateral) - exp["lateral_mm"])
    last = trace[-1] if trace else {}
    gap_now = last.get("min_surface_gap")
    gap_exp = exp["min_surface_gap_mm"]
    gap_diff = (None if gap_exp is None or gap_now is None
                else abs(float(gap_now) - float(gap_exp)))

    if float(np.max(xtips_diff)) > XTIPS_TOL_MM:
        problems.append("xtips_tolerance")
    if float(np.max(rot_diff)) > INITIAL_ROT_TOL_RAD:
        problems.append("rotations_tolerance")
    if max(tip_diff) > TIP_POS_TOL_MM:
        problems.append("tip_pos_tolerance")
    if max(tan_diff) > TANGENT_TOL:
        problems.append("tangent_tolerance")
    if float(np.max(arc_diff)) > ARC_TOL_MM:
        problems.append("arc_tolerance")
    if float(np.max(lat_diff)) > LATERAL_TOL_MM:
        problems.append("lateral_tolerance")
    if gap_diff is not None and gap_diff > SAFETY_GAP_TOL_MM:
        problems.append("safety_gap_tolerance")

    rec = {
        "step": int(item["step"]),
        "wall_s": round(wall, 2),
        "action": item["action"].tolist(),
        "action_matches_run_nav": item["action_matches_run_nav"],
        "xtips_mm": xtips.tolist(),
        "expected_xtips_mm": exp["xtips_mm"].tolist(),
        "xtips_abs_diff_mm": xtips_diff.tolist(),
        "rotations_rad": rots.tolist(),
        "expected_rotations_rad": exp["rotations_rad"].tolist(),
        "tip_pos_mm": [p.tolist() for p in tip_pos],
        "expected_tip_pos_mm": [p.tolist() for p in exp["tip_pos_mm"]],
        "tip_pos_diff_mm": tip_diff,
        "tip_tangent": [p.tolist() for p in tip_tan],
        "expected_tip_tangent": [p.tolist() for p in exp["tip_tangent"]],
        "tangent_abs_diff": tan_diff,
        "arc_mm": arc,
        "expected_arc_mm": exp["arc_mm"].tolist(),
        "lateral_mm": lateral,
        "expected_lateral_mm": exp["lateral_mm"].tolist(),
        "min_surface_gap_mm": gap_now,
        "expected_min_surface_gap_mm": gap_exp,
        "n_substeps": len(trace),
        "n_substeps_expected": n_expected_sub,
        "n_substeps_safety_ok": len(trace) - len(bad_subs),
        "all_substeps_safety_ok": bool(trace) and not bad_subs,
        "first_bad_substep": (None if not bad_subs else int(bad_subs[0])),
        "safety_ok": bool(last.get("ok", False)),
        "safety_stopped": latched,
        "simulation_error": sim_err,
        "match": not problems,
        "problems": problems,
    }
    return rec


def _child_main(args_dict: Dict[str, Any], q) -> None:
    try:
        run_dir = Path(args_dict["run_dir"])
        steps = int(args_dict["steps"])
        prep = _prepare_plan(run_dir, steps)
        from research_config import (describe_research_devices,
                                     resolve_research_config,
                                     research_config_summary)
        cfg = resolve_research_config(seed=int(args_dict["seed"]))
        baseline = _physical_baseline(prep["preflight"], cfg)
        baseline.update({
            "artifact_hashes": prep["hashes"],
            "task_sha256_preflight": prep["preflight"].get("task_sha256"),
            "task_hash_match": True,
            "reference": prep["ref_info"],
            "reference_hash_match": True,
            "actions_total": prep["actions_total"],
            "actions_requested": steps,
            "n_devices": prep["n_dev"],
            "config_hash": cfg.get("config_hash"),
            "run_config_hash": cfg.get("run_config_hash"),
        })
        if args_dict["mode"] == "mock":
            scene = _MockScene(prep["preflight"], prep["plan"],
                               prep["n_dev"], args_dict["mock_case"])
        else:
            from research_config import build_research_scene
            scene = build_research_scene(cfg, seed=int(args_dict["seed"]))
        initial = _initial_check(scene, prep["preflight"],
                                 getattr(scene, "meta", None), prep["n_dev"])
        device_actual = (describe_research_devices(cfg)
                         if args_dict["mode"] == "physical" else None)
        q.put({"type": "init", "ok": True, "baseline": baseline,
               "initial": initial,
               "device_actual": device_actual,
               "config_summary": research_config_summary(cfg)})
        from reference_path import PathTracker
        trackers = [PathTracker(prep["ref"], window_mm=4.0)
                    for _ in range(prep["n_dev"])]
        for tr in trackers:
            tr.reset(0)
        completed = 0
        status, stop_reason, detail = "ok", "steps_completed", None
        for item in prep["plan"]:
            rec = _step_once(scene, cfg, item, trackers, prep["n_dev"])
            q.put({"type": "step", **rec})
            completed += 1
            if rec["simulation_error"]:
                status, stop_reason = "failed", "simulation_error"
                break
            if rec["safety_stopped"]:
                status, stop_reason = "failed", "safety_latch"
                break
            if not rec["match"]:
                status, stop_reason = "failed", "step_failure"
                detail = ";".join(rec["problems"])
                break
        if completed != steps and status == "ok":
            status, stop_reason = "failed", "incomplete_steps"
            detail = f"completed={completed} requested={steps}"
        q.put({"type": "final", "status": status,
               "stop_reason": stop_reason, "detail": detail,
               "steps_completed": completed})
        try:
            scene.sim.close()
        except Exception:  # noqa: BLE001
            pass
    except StrictFailure as exc:
        q.put({"type": "final", "status": "failed",
               "stop_reason": exc.code, "detail": exc.detail})
    except Exception as exc:  # noqa: BLE001
        q.put({"type": "final", "status": "failed",
               "stop_reason": "exception",
               "detail": f"{type(exc).__name__}: {exc}",
               "traceback_tail": traceback.format_exc()[-3000:]})


def _recv(q, timeout: float):
    try:
        return q.get(timeout=timeout)
    except queue.Empty:
        return None


def _kill(proc) -> None:
    try:
        if proc.is_alive():
            proc.kill()
        proc.join(10)
    except Exception:  # noqa: BLE001
        pass


def run_guarded(args, cfg, out: Path) -> int:
    result: Dict[str, Any] = {
        "schema": "physical_prefix_regression_v2",
        "evidence_kind": ("mock_offline" if args.mode == "mock"
                          else "current_physical_run"),
        "mode": args.mode,
        "run_dir": str(Path(args.run_dir)),
        "steps_requested": int(args.steps),
        "steps_completed": 0,
        "seed": int(args.seed),
        "tolerances": {
            "xtips_mm": XTIPS_TOL_MM, "tip_pos_mm": TIP_POS_TOL_MM,
            "tangent": TANGENT_TOL, "arc_mm": ARC_TOL_MM,
            "lateral_mm": LATERAL_TOL_MM,
            "initial_rotation_rad": INITIAL_ROT_TOL_RAD,
            "safety_gap_mm": SAFETY_GAP_TOL_MM,
        },
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "status": "initializing",
        "stop_reason": None,
        "error": None,
        "steps": [],
        "pass": 0, "fail": 0,
        "physical_config_hash": cfg.get("physical_config_hash"),
        "implementation_hash": cfg.get("implementation_hash"),
        "config_hash": cfg.get("config_hash"),
        "tool_sha256": _sha(Path(__file__)),
        "resolved_config_summary": None,
    }
    t0 = time.time()
    ctx = mp.get_context("fork")
    q = ctx.Queue()
    proc = ctx.Process(target=_child_main,
                       args=(dict(vars(args)), q), daemon=False)
    proc.start()
    result["child_pid"] = proc.pid
    init = _recv(q, args.init_timeout_s)
    stop_reason = None
    final = None
    reason = None
    try:
        if init is None:
            stop_reason, reason = "init_timeout", "no init message"
        elif init.get("type") == "final":
            final = init
        elif init.get("type") != "init":
            stop_reason, reason = "protocol_error", str(init)[:300]
        else:
            result["initial"] = init.get("initial")
            result["baseline"] = init.get("baseline")
            result["device_actual"] = init.get("device_actual")
            result["resolved_config_summary"] = init.get("config_summary")
            result["actions_total"] = (init.get("baseline") or {}).get(
                "actions_total")
            result["pass"] += 1
            budget_s = float(args.max_total_min) * 60.0
            for _ in range(int(args.steps)):
                if time.time() - t0 > budget_s:
                    stop_reason, reason = "total_budget", "max_total_min"
                    break
                msg = _recv(q, args.max_step_s)
                if msg is None:
                    stop_reason = "step_timeout"
                    reason = f"no message within {args.max_step_s}s"
                    break
                if msg.get("type") == "final":
                    final = msg
                    break
                if msg.get("type") != "step":
                    stop_reason, reason = "protocol_error", str(msg)[:300]
                    break
                result["steps"].append(msg)
                result["steps_completed"] = len(result["steps"])
                result["pass" if msg.get("match") else "fail"] += 1
                _atomic_write(out, result)
            if stop_reason is None and final is None:
                left = max(5.0, args.final_timeout_s)
                final = _recv(q, left)
                if final is None:
                    stop_reason = "missing_final"
                    reason = f"no final message within {left}s"
    finally:
        _kill(proc)

    if final is not None:
        result["child_final"] = {k: v for k, v in final.items()
                                 if k not in ("type", "traceback_tail")}
        if final.get("traceback_tail"):
            result["child_traceback_tail"] = final["traceback_tail"]
    if stop_reason is not None:
        result["stop_reason"] = stop_reason
        result["error"] = {"type": stop_reason, "message": reason}
        result["fail"] += 1
    elif final is not None:
        result["stop_reason"] = final.get("stop_reason")
        if final.get("detail"):
            result["error"] = {"type": final.get("stop_reason"),
                               "message": final.get("detail")}

    steps_done = result["steps"]
    all_steps_ok = bool(steps_done) and all(s.get("match") for s in steps_done)
    final_ok = (final is not None and final.get("status") == "ok"
                and final.get("stop_reason") == "steps_completed")
    completed = len(steps_done)
    result["steps_completed"] = completed
    result["steps_all_ok"] = all_steps_ok
    result["steps_completed_equals_requested"] = (
        completed == int(args.steps))
    ok = (final_ok and all_steps_ok and result["fail"] == 0
          and stop_reason is None and result["steps_completed_equals_requested"])
    if not result["steps_completed_equals_requested"]:
        extra = f"completed={completed} requested={args.steps}"
        result["error"] = result.get("error") or {
            "type": "steps_completed_mismatch", "message": extra}
        result["fail"] += 1
    result["status"] = "ok" if ok else "failed"
    result["finished_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    result["total_s"] = round(time.time() - t0, 1)
    _atomic_write(out, result)
    print(f"[status] {result['status']} pass={result['pass']} "
          f"fail={result['fail']} steps={completed}/{args.steps} "
          f"stop={result['stop_reason']} total={result['total_s']}s")
    return 0 if ok else 1


def validate_existing(path: Path, out: Path, steps: int) -> int:
    """只读复核一份物理回归结果。

    只相信可重算的事实：证据类型/执行模式、初始安全、完成步数、每步
    实际子步数与全部子步安全、以及 run_dir 中任务/路径/动作/基线文件
    的当前 SHA256。Mock（mock_offline / mode=mock）一律判 FAIL，
    不能作为真实物理门禁 PASS。
    """
    checks: List[Dict[str, Any]] = []

    def _chk(name, cond, detail=""):
        checks.append({"name": name, "ok": bool(cond), "detail": str(detail)})
        return bool(cond)

    data = None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        _chk("readable", False, f"{type(exc).__name__}: {exc}")
    if data is None:
        payload = {"schema": "physical_prefix_validation_v2",
                   "source": str(path), "checks": checks,
                   "status": "unverified", "freshness": "UNVERIFIED",
                   "failures": ["unreadable"]}
        _atomic_write(out, payload)
        return 2

    def _finite(value, name):
        try:
            arr = np.asarray(value, dtype=float)
        except (TypeError, ValueError):
            return _chk(name, False, f"not_numeric:{type(value).__name__}")
        return _chk(name, bool(np.all(np.isfinite(arr))),
                    f"shape={arr.shape}")

    src_schema = data.get("schema")
    kind = data.get("evidence_kind")
    mode = data.get("mode")
    mock = bool(kind == "mock_offline" or mode == "mock")
    _chk("schema_v2", src_schema == "physical_prefix_regression_v2",
         f"schema={src_schema}")
    _chk("mock_evidence_rejected", not mock,
         f"evidence_kind={kind!r} mode={mode!r}")
    _chk("evidence_kind_current", kind == "current_physical_run",
         f"evidence_kind={kind!r}")
    _chk("mode_physical", mode == "physical", f"mode={mode!r}")
    _chk("status_ok", data.get("status") == "ok",
         f"status={data.get('status')}")
    _chk("stop_reason_steps_completed",
         data.get("stop_reason") == "steps_completed",
         f"stop_reason={data.get('stop_reason')!r}")
    _chk("fail_zero", int(data.get("fail", 1)) == 0,
         f"fail={data.get('fail')}")
    _chk("error_none", not data.get("error"), str(data.get("error"))[:200])
    _chk("steps_requested_preserved",
         int(data.get("steps_requested", -1)) == int(steps),
         f"{data.get('steps_requested')} vs {steps}")
    _chk("steps_completed_equals_requested",
         int(data.get("steps_completed", -1)) == int(steps),
         f"completed={data.get('steps_completed')}")
    _chk("steps_all_ok", data.get("steps_all_ok") is True,
         str(data.get("steps_all_ok")))
    step_list = data.get("steps") or []
    _chk("step_count", len(step_list) == int(steps), f"n={len(step_list)}")

    initial = data.get("initial") or {}
    ic = initial.get("checks") or {}
    _chk("initial_match", initial.get("match") is True)
    _chk("initial_safety_ok",
         ic.get("initial_safety_ok") is True
         and (initial.get("safety") or {}).get("ok") is True,
         str(initial.get("safety"))[:200])
    _chk("initial_not_latched", ic.get("safety_not_latched") is True)
    _chk("initial_no_sim_error", ic.get("simulation_error_free") is True)

    cfg = None
    n_sub = None
    try:
        from research_config import resolve_research_config
        cfg = resolve_research_config(seed=int(data.get("seed") or 0))
        n_sub = int(cfg["action"]["n_substeps"])
        _chk("physical_config_hash_current",
             data.get("physical_config_hash") == cfg.get("physical_config_hash"),
             "recorded hash != current physical hash")
        _chk("implementation_hash_current",
             data.get("implementation_hash") == cfg.get("implementation_hash"),
             "recorded hash != current implementation hash")
        summary = data.get("resolved_config_summary") or {}
        _chk("summary_physical_hash",
             summary.get("physical_config_hash") == cfg.get("physical_config_hash"),
             str(summary.get("physical_config_hash")))
    except Exception as exc:  # noqa: BLE001
        _chk("physical_config_hash_current", False,
             f"{type(exc).__name__}: {exc}")
    _chk("tool_sha_current", data.get("tool_sha256") == _sha(Path(__file__)),
         f"{data.get('tool_sha256')} != current tool")

    bad_steps = []
    substeps_actual = set()
    for s in step_list:
        probs = []
        if s.get("match") is not True:
            probs.append("match")
        if s.get("safety_ok") is not True:
            probs.append("safety_ok")
        if s.get("all_substeps_safety_ok") is not True:
            probs.append("all_substeps_safety_ok")
        if s.get("safety_stopped") is not False:
            probs.append("safety_stopped")
        if s.get("simulation_error") is not False:
            probs.append("simulation_error")
        if s.get("first_bad_substep") is not None:
            probs.append("first_bad_substep")
        if s.get("problems"):
            probs.append(f"problems:{s.get('problems')}")
        n_actual = int(s.get("n_substeps", -1))
        substeps_actual.add(n_actual)
        if n_sub is not None and n_actual != n_sub:
            probs.append(f"n_substeps:{n_actual}!={n_sub}")
        if n_sub is not None and int(s.get("n_substeps_expected", -1)) != n_sub:
            probs.append("n_substeps_expected")
        if n_sub is not None and int(s.get("n_substeps_safety_ok", -1)) != n_sub:
            probs.append("n_substeps_safety_ok")
        for key in ("xtips_mm", "rotations_rad", "tip_pos_mm",
                    "expected_tip_pos_mm", "arc_mm", "lateral_mm",
                    "tip_pos_diff_mm", "tangent_abs_diff",
                    "xtips_abs_diff_mm"):
            try:
                arr = np.asarray(s.get(key), dtype=float)
            except (TypeError, ValueError):
                probs.append(f"{key}:not_numeric")
                continue
            if arr.size == 0 or not np.all(np.isfinite(arr)):
                probs.append(f"{key}:non_finite")
        if probs:
            bad_steps.append({"step": s.get("step"), "problems": probs})
    _chk("all_steps_strict", not bad_steps, str(bad_steps[:5]))
    _chk("substeps_expected_44",
         n_sub is not None and substeps_actual == {n_sub},
         f"expected={n_sub} actual={sorted(substeps_actual)}")

    base = data.get("baseline") or {}
    recorded = base.get("artifact_hashes") or {}
    _chk("baseline_hashes_present",
         bool(recorded.get("run_nav.json")) and bool(recorded.get("actions.csv")),
         "artifact_hashes missing")
    _chk("task_hash_match", base.get("task_hash_match") is True)
    _chk("reference_hash_match", base.get("reference_hash_match") is True)

    run_dir = Path(str(data.get("run_dir") or ""))
    _chk("run_dir_exists", run_dir.is_dir(), str(run_dir))
    if run_dir.is_dir():
        hashes_now = {}
        for name in ("preflight.json", "task_used.json", "run_nav.json",
                     "actions.csv"):
            p = run_dir / name
            if p.is_file():
                hashes_now[name] = _sha(p)
                _chk(f"artifact_hash:{name}",
                     recorded.get(name) == hashes_now[name],
                     f"{hashes_now[name][:12]} vs {str(recorded.get(name))[:12]}")
            else:
                _chk(f"artifact_present:{name}", False, str(p))
        try:
            pre = json.loads((run_dir / "preflight.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            pre = {}
        try:
            task = json.loads((run_dir / "task_used.json").read_text(encoding="utf-8"))
        except (OSError, ValueError):
            task = {}
        _chk("task_used_matches_preflight",
             bool(pre.get("task_sha256"))
             and hashes_now.get("task_used.json") == pre.get("task_sha256"),
             f"{str(hashes_now.get('task_used.json'))[:12]} vs "
             f"{str(pre.get('task_sha256'))[:12]}")
        rp = task.get("reference_path") or {}
        ref_rel = rp.get("file")
        ref = ROOT / str(ref_rel) if ref_rel else None
        ref_sha = _sha(ref) if ref is not None and ref.is_file() else None
        _chk("reference_present", ref is not None and ref.is_file(),
             str(ref))
        _chk("reference_hash_recomputed",
             ref_sha is not None and ref_sha == rp.get("sha256"),
             f"{str(ref_sha)[:12]} vs {str(rp.get('sha256'))[:12]}")
        ref_rec = base.get("reference") or {}
        _chk("baseline_reference_recorded",
             ref_rec.get("sha256_recorded") == rp.get("sha256"),
             str(ref_rec.get("sha256_recorded")))
        _chk("baseline_reference_actual",
             ref_rec.get("sha256_actual") == ref_sha,
             str(ref_rec.get("sha256_actual")))

    failures = [c["name"] for c in checks if not c["ok"]]
    if src_schema != "physical_prefix_regression_v2":
        status, freshness = "unverified", "UNVERIFIED"
    elif mock:
        status, freshness = "failed", "MOCK_EVIDENCE"
    elif failures:
        status, freshness = "failed", "STALE_OR_INVALID"
    else:
        status, freshness = "ok", "CURRENT"
    payload = {
        "schema": "physical_prefix_validation_v2",
        "source": str(path),
        "source_sha256": _sha(path) if path.is_file() else None,
        "source_schema": src_schema,
        "evidence_kind": ("validated_current_run" if status == "ok"
                          else "validated_existing"),
        "evidence_kind_actual": kind,
        "mode_actual": mode,
        "mock_evidence": mock,
        "current_version_regression": status == "ok",
        "status": status,
        "freshness": freshness,
        "substeps_expected": n_sub,
        "substeps_actual": sorted(substeps_actual),
        "checks": checks,
        "failures": failures,
        "checked_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
    }
    _atomic_write(out, payload)
    print(f"[validate] {status} ({freshness}) failures={failures}")
    return 0 if status == "ok" else (1 if status == "failed" else 2)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="physical",
                    choices=["physical", "mock", "validate-existing"])
    ap.add_argument("--mock-case", default="ok",
                    choices=["ok", "bad_substep", "latch", "sim_error",
                             "nonfinite", "hang", "short_completion",
                             "initial_bad"])
    ap.add_argument("--run-dir", default=str(
        CLOSURE / "archive/branch_137_D2_goal"))
    ap.add_argument("--existing", default=None)
    ap.add_argument("--steps", type=int, default=10)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--init-timeout-s", type=float, default=600.0)
    ap.add_argument("--max-step-s", type=float, default=180.0)
    ap.add_argument("--final-timeout-s", type=float, default=60.0)
    ap.add_argument("--max-total-min", type=float, default=25.0)
    ap.add_argument("--out", default=str(CLOSURE / "PHYSICAL_PREFIX_RESULT.json"))
    args = ap.parse_args(argv)
    out = Path(args.out)
    if args.mode == "validate-existing":
        if not args.existing:
            print("--mode validate-existing 需要 --existing", file=sys.stderr)
            return 1
        return validate_existing(Path(args.existing), out, args.steps)

    from research_config import research_config_summary, resolve_research_config
    cfg = resolve_research_config(seed=int(args.seed))
    print(f"[config] physical={cfg.get('physical_config_hash')} "
          f"impl={cfg.get('implementation_hash')}")
    print(json.dumps(research_config_summary(cfg), ensure_ascii=False))
    return run_guarded(args, cfg, out)


if __name__ == "__main__":
    raise SystemExit(main())
