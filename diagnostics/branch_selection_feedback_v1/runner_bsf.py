"""BSF 运行入口（分岔首次选支与双器械运动反馈实验）。

与 runner_v5.py 同构：
1. 以库方式导入 `unified_long_range_navigation_v1/runner_unified.py`；
2. 只替换模块级符号 `UnifiedController` → `BSFController`；
3. 注入真实基端旋转反馈（只读，同 C1）；
4. 运行结束后写 `bsf_versions.json`：父类（V5Controller/C1）、实际类
   （BSFController）、绝对路径、源码哈希、开关（BSF_MODULES）、G/F 参数、
   首次触发步、任务、前缀、物理配置全部绑定为唯一策略指纹。

环境变量
--------
- `RESEARCH_V5_INTERVENTION`：必须为 C1（父类字面标识，冻结）
- `BSF_MODULES`：none / G / F / GF / E（默认 none）
- `RESEARCH_PREFIX`：前缀 JSON（可选）
- `RESEARCH_OUTDIR`：由 `--outdir` 自动设置
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CTRL = HERE / "controller"
C1 = HERE.parent / "branch_recovery_research_c1"
ROOT = HERE.parents[1]
UNIFIED = ROOT / "diagnostics/unified_long_range_navigation_v1"
for _p in (CTRL, str(C1 / "controller"), UNIFIED):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import runner_unified as RU  # noqa: E402
from bsf_controller import BSFController, make_controller_class, _parse_modules  # noqa: E402
from bsf_policy_hash import (BSF_SOURCES,  # noqa: E402
                             compute_bsf_hashes)
from v5_controller import V5Controller  # noqa: E402
from v5_policy_hash import (N_SUBSTEPS, SOURCES as V5_SOURCES, STEP_DT_S,  # noqa: E402
                            algorithm_config_payload, canonical_hash)

_LAST_ROT = {"rot_w": None, "rot_c": None}


def _patch_record() -> None:
    if getattr(RU.MPNav, "_v5_record_patched", False):
        return
    orig = RU.MPNav._record

    def _record(self, *args, **kwargs):
        try:
            rots = RU.np.asarray(self.sim._rotations, float)
            _LAST_ROT["rot_w"] = float(rots[0])
            _LAST_ROT["rot_c"] = float(rots[1])
        except Exception:
            pass
        return orig(self, *args, **kwargs)

    RU.MPNav._record = _record
    RU.MPNav._v5_record_patched = True


def _patch_rotation_feedback(cls) -> None:
    if getattr(cls, "_v5_rot_patched", False):
        return
    orig = cls.step

    def step(self, st):
        if st.get("rot_w_actual") is None:
            st["rot_w_actual"] = _LAST_ROT["rot_w"]
        if st.get("rot_c_actual") is None:
            st["rot_c_actual"] = _LAST_ROT["rot_c"]
        return orig(self, st)

    cls.step = step
    cls._v5_rot_patched = True


def _sha(p: Path) -> str:
    try:
        return hashlib.sha256(Path(p).read_bytes()).hexdigest()
    except Exception:
        return ""


def _argv_value(argv, name):
    for i, a in enumerate(argv):
        if a == name and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith(name + "="):
            return a.split("=", 1)[1]
    return None


def _chain_shas() -> dict:
    endo = ROOT
    out = {}
    for name in RU.CONTROLLER_CHAIN:
        for d in RU.CHAIN_DIRS:
            p = endo / d / name
            if p.is_file():
                out[name] = {"path": str(p.relative_to(endo)),
                             "sha256": _sha(p)}
                break
    return out


def _v5_source_snapshot() -> dict:
    return {str(Path("c1") / rel): _sha(C1 / rel) for rel in V5_SOURCES}


def _bsf_source_snapshot() -> dict:
    return {str(Path("bsf") / rel): _sha(HERE / rel) for rel in BSF_SOURCES}


def _bsf_events(outdir: Path) -> dict:
    """从 v4_events.jsonl 提取 G/F 首次触发步与干预记录（运行结果，不入哈希）。"""
    out = {"g_first_trigger": {}, "f_first_intervene": {}}
    p = outdir / "v4_events.jsonl"
    if not p.is_file():
        return out
    for line in p.read_text(encoding="utf-8").splitlines():
        try:
            e = json.loads(line)
        except Exception:
            continue
        if e.get("event") == "bsf_g_trigger":
            j = str(e.get("junction") or "?")
            if j not in out["g_first_trigger"]:
                out["g_first_trigger"][j] = {
                    "control_step": e.get("control_step"),
                    "s_w": e.get("s_w"), "lead_mm": e.get("lead_mm"),
                    "competitor": e.get("competitor")}
        elif e.get("event") == "bsf_f_intervene":
            j = str(e.get("junction") or "?")
            if j not in out["f_first_intervene"]:
                out["f_first_intervene"][j] = {
                    "control_step": e.get("control_step"),
                    "s_w": e.get("s_w"),
                    "classification": e.get("classification")}
    return out


def _write_versions(outdir: Path, rc: int, modules: str,
                    v5_snap: dict, bsf_snap: dict) -> None:
    chain = _chain_shas()
    frozen = {
        "runner_unified.py": _sha(UNIFIED / "runner_unified.py"),
        "entry_eval.py": _sha(UNIFIED / "entry_eval.py"),
        "interface.py": _sha(UNIFIED / "interface.py"),
    }
    man = {}
    try:
        man = json.loads((outdir / "v4_manifest.json").read_text(encoding="utf-8"))
    except Exception:
        man = {}
    nav = {}
    try:
        nav = json.loads((outdir / "run_nav.json").read_text(encoding="utf-8"))
    except Exception:
        nav = {}
    summary = nav.get("summary") or {}
    phys = summary.get("research_fingerprints") or {}
    prefix_env = os.environ.get("RESEARCH_PREFIX")
    prefix_sha = _sha(Path(prefix_env)) if prefix_env else None
    ctrl_params = summary.get("controller_params") or {}
    action_interface = {
        "actuator": ctrl_params.get("actuator"),
        "cath_exposure_mm": ctrl_params.get("cath_exposure_mm"),
        "step_dt_s": STEP_DT_S,
        "n_substeps": N_SUBSTEPS,
    }
    # 父类口径（V5/C1 字面标识保留）
    parent_payload = algorithm_config_payload(
        "C1", (man or {}).get("effective_cfg"), (man or {}).get("recovery"),
        phys.get("physical_config_hash"), v5_snap, chain, frozen,
        V5Controller.__name__, action_interface)
    try:
        parent_alg_hash = canonical_hash(parent_payload)
    except Exception:
        parent_alg_hash = ""
    bsf_cfg = {}
    try:
        import bsf_controller as BC
        bsf_cfg = {k: (list(v) if isinstance(v, tuple) else v)
                   for k, v in BC.BSF_DEFAULTS.items()}
    except Exception:
        pass
    hashes = compute_bsf_hashes(
        parent_payload, bsf_snap, modules, bsf_cfg, BSFController.__name__,
        task_id=summary.get("task_id"), task_sha256=summary.get("task_sha256"),
        prefix=prefix_env, prefix_sha256=prefix_sha)
    payload = {
        "schema": "branch_selection_feedback_v1_versions",
        "parent_intervention": "C1",
        "parent_controller_class": V5Controller.__name__,
        "controller_class": BSFController.__name__,
        "bsf_modules": modules,
        "exit_code": int(rc),
        "research_sources": {**v5_snap, **bsf_snap},
        "frozen_chain": chain,
        "frozen_entry": frozen,
        "parent_algorithm_config_hash": parent_alg_hash,
        "algorithm_config_hash": hashes["algorithm_config_hash"],
        "policy_hash_bsf": hashes["policy_hash_bsf"],
        "bsf_cfg": bsf_cfg,
        "task_id": summary.get("task_id"),
        "task_sha256": summary.get("task_sha256"),
        "prefix": prefix_env,
        "prefix_sha256": prefix_sha,
        "effective_cfg": (man or {}).get("effective_cfg"),
        "recovery": (man or {}).get("recovery"),
        "physical_config_hash": phys.get("physical_config_hash"),
        "config_hash": phys.get("config_hash"),
        "implementation_hash": phys.get("implementation_hash"),
        "run_config_hash": phys.get("run_config_hash"),
        "action_interface": action_interface,
        "absolute_paths": {
            "bsf_dir": str(HERE),
            "bsf_controller": str(CTRL / "bsf_controller.py"),
            "bsf_signals": str(CTRL / "bsf_signals.py"),
            "c1_controller": str(C1 / "controller/v5_controller.py"),
        },
        "bsf_events": _bsf_events(outdir),
        "executed_substeps": int(summary.get("executed_substeps") or 0),
    }
    (outdir / "bsf_versions.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")


def main() -> int:
    argv = sys.argv[1:]
    outdir_s = _argv_value(argv, "--outdir")
    if not outdir_s:
        print("缺少 --outdir", file=sys.stderr)
        return 2
    outdir = Path(outdir_s).resolve()
    os.environ["RESEARCH_OUTDIR"] = str(outdir)
    os.environ.setdefault("PRAC_OUTDIR", str(outdir))
    intervention = str(os.environ.get("RESEARCH_V5_INTERVENTION", "C1")).upper()
    if intervention != "C1":
        print("[bsf] 父类干预必须为 C1", file=sys.stderr)
        return 2
    os.environ["RESEARCH_V5_INTERVENTION"] = intervention
    modules = _parse_modules()
    print(f"[bsf] modules={modules} outdir={outdir} "
          f"prefix={os.environ.get('RESEARCH_PREFIX')}", flush=True)
    _patch_record()
    v5_snap = _v5_source_snapshot()
    bsf_snap = _bsf_source_snapshot()
    cls = make_controller_class("BSF")
    _patch_rotation_feedback(cls)
    RU.UnifiedController = cls
    rc = RU.main(argv)
    try:
        _write_versions(outdir, rc, modules, v5_snap, bsf_snap)
        meta_p = outdir / "run_meta.json"
        if meta_p.is_file():
            meta = json.loads(meta_p.read_text(encoding="utf-8"))
            meta["controller_class"] = BSFController.__name__
            meta["frozen_controller_class"] = V5Controller.__name__
            meta["v5_intervention"] = "C1"
            meta["bsf_modules"] = modules
            meta["research_prefix"] = os.environ.get("RESEARCH_PREFIX")
            meta_p.write_text(json.dumps(meta, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    except Exception as exc:  # noqa: BLE001
        print(f"[bsf] 版本归档补充失败: {type(exc).__name__}: {exc}", flush=True)
    print(json.dumps({"modules": modules, "exit_code": int(rc)},
                     ensure_ascii=False), flush=True)
    return int(rc)


if __name__ == "__main__":
    raise SystemExit(main())
