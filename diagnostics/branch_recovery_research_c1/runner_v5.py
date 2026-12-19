"""V5 运行入口（不修改冻结 v9 的 runner / 物理 / 安全层）。

做法与 V3.1 相同：
1. 以库方式导入 `unified_long_range_navigation_v1/runner_unified.py`；
2. 只替换模块级符号 `UnifiedController` → `V5Controller`；
3. 注入真实基端旋转反馈（只读）；
4. 运行结束后写 `v4_versions.json`：把研究源码、冻结依赖源码、控制器类型、
   干预配置、全部生效参数、任务、前缀、物理配置绑定成唯一策略指纹。

环境变量
--------
- `RESEARCH_V5_INTERVENTION`：C0 / C1 / C2 / C3（默认 C3）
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
ROOT = HERE.parents[1]
UNIFIED = ROOT / "diagnostics/unified_long_range_navigation_v1"
for _p in (CTRL, UNIFIED):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import runner_unified as RU  # noqa: E402
from v5_controller import V5Controller, make_controller_class  # noqa: E402
from v5_policy_hash import (N_SUBSTEPS, SOURCES, STEP_DT_S,  # noqa: E402
                            compute_hashes)

_SOURCES = SOURCES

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


def _source_snapshot() -> dict:
    return {rel: _sha(HERE / rel) for rel in _SOURCES}


def _write_versions(outdir: Path, intervention: str, rc: int,
                    sources: dict = None) -> None:
    sources = dict(sources or _source_snapshot())
    chain = _chain_shas()
    frozen = {
        "runner_unified.py": _sha(UNIFIED / "runner_unified.py"),
        "entry_eval.py": _sha(UNIFIED / "entry_eval.py"),
        "interface.py": _sha(UNIFIED / "interface.py"),
    }
    man = {}
    try:
        man = json.loads((outdir / "v4_manifest.json").read_text(
            encoding="utf-8"))
    except Exception:
        man = {}
    nav = {}
    try:
        nav = json.loads((outdir / "run_nav.json").read_text(
            encoding="utf-8"))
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
        # 每动作子步数固定 44（物理冻结），禁止用累计子步（实验结果）
        "n_substeps": N_SUBSTEPS,
    }
    payload = {
        "schema": "branch_recovery_research_v5_versions",
        "intervention": intervention,
        "controller_class": V5Controller.__name__,
        "exit_code": int(rc),
        "research_sources": sources,
        "frozen_chain": chain,
        "frozen_entry": frozen,
        "task_sha256": summary.get("task_sha256"),
        "task_id": summary.get("task_id"),
        "prefix": prefix_env,
        "prefix_sha256": prefix_sha,
        "effective_cfg": (man or {}).get("effective_cfg"),
        "recovery": (man or {}).get("recovery"),
        "physical_config_hash": phys.get("physical_config_hash"),
        "config_hash": phys.get("config_hash"),
        "implementation_hash": phys.get("implementation_hash"),
        "run_config_hash": phys.get("run_config_hash"),
        "action_interface": action_interface,
        # 实验结果（不参与任何哈希构造）
        "executed_substeps": int(summary.get("executed_substeps") or 0),
    }
    hashes = compute_hashes(
        intervention, payload["effective_cfg"], payload["recovery"],
        payload["physical_config_hash"], sources, chain, frozen,
        V5Controller.__name__, action_interface,
        task_id=payload["task_id"], task_sha256=payload["task_sha256"],
        prefix=payload["prefix"], prefix_sha256=payload["prefix_sha256"])
    payload["algorithm_config_hash"] = hashes["algorithm_config_hash"]
    payload["policy_hash_v5"] = hashes["policy_hash_v5"]
    (outdir / "v4_versions.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=1), encoding="utf-8")
    (outdir / "v4_source_snapshot.json").write_text(
        json.dumps({"schema": "v4_source_snapshot", "sources": sources},
                   ensure_ascii=False, indent=1), encoding="utf-8")


def main() -> int:
    argv = sys.argv[1:]
    outdir_s = _argv_value(argv, "--outdir")
    if not outdir_s:
        print("缺少 --outdir", file=sys.stderr)
        return 2
    outdir = Path(outdir_s).resolve()
    os.environ["RESEARCH_OUTDIR"] = str(outdir)
    os.environ.setdefault("PRAC_OUTDIR", str(outdir))
    intervention = str(os.environ.get("RESEARCH_V5_INTERVENTION", "C3")).upper()
    os.environ["RESEARCH_V5_INTERVENTION"] = intervention
    print(f"[v5] intervention={intervention} outdir={outdir} "
          f"prefix={os.environ.get('RESEARCH_PREFIX')}", flush=True)
    _patch_record()
    # 运行前冻结研究源码指纹（避免运行期间源码变化导致错配）
    snapshot = _source_snapshot()
    cls = make_controller_class("V5")
    _patch_rotation_feedback(cls)
    RU.UnifiedController = cls
    rc = RU.main(argv)
    try:
        _write_versions(outdir, intervention, rc, snapshot)
        meta_p = outdir / "run_meta.json"
        if meta_p.is_file():
            meta = json.loads(meta_p.read_text(encoding="utf-8"))
            meta["controller_class"] = V5Controller.__name__
            meta["frozen_controller_class"] = "UnifiedController"
            meta["v5_intervention"] = intervention
            meta["research_prefix"] = os.environ.get("RESEARCH_PREFIX")
            meta_p.write_text(json.dumps(meta, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    except Exception as exc:  # noqa: BLE001
        print(f"[v5] 版本归档补充失败: {type(exc).__name__}: {exc}", flush=True)
    print(json.dumps({"intervention": intervention, "exit_code": int(rc)},
                     ensure_ascii=False), flush=True)
    return int(rc)


if __name__ == "__main__":
    raise SystemExit(main())
