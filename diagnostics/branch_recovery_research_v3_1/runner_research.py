"""研究版运行入口（不修改冻结 v9 的任何源文件）。

做法
----
1. 以库方式导入 `unified_long_range_navigation_v1/runner_unified.py`；
2. 仅替换模块级符号：
   - `UnifiedController` → 研究版控制器（M1/M2/M3）；
   - `evaluate_entry_log` → 研究版离线认证（E1–E4）；
3. 复用 runner 的场景构建、物理/安全、动作校验、资源守护、归档与
   `run_nav.json/actions.csv/safety_trace.csv` 证据格式；
4. 运行结束后写 `research_versions.json`，绑定研究源码、模式、前缀与阈值。

环境变量
--------
- `RESEARCH_MODE`：M1 / M2 / M3（默认 M1）
- `RESEARCH_PREFIX`：前缀 JSON（可选；缺省为整条任务从冷启动运行）
- `RESEARCH_OUTDIR`：由本入口从 `--outdir` 自动设置

命令行与 `runner_unified.py` 完全一致。
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
UNIFIED = ROOT / "diagnostics/unified_long_range_navigation_v1"
for _p in (HERE, UNIFIED):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import entry_eval_research as EE  # noqa: E402
import runner_unified as RU  # noqa: E402
from research_controller import make_controller_class  # noqa: E402

_SOURCES = ("research_controller.py", "research_monitor.py",
            "entry_eval_research.py", "runner_research.py")

# ----------------------------------------------------------------------
# D33 真实基端旋转反馈（只读观测注入；不修改冻结 runner/物理）
# `MPNav._record` 在每次执行后写入 self.sim._rotations；下一次控制步的
# 观测时刻正好是上一条记录的后执行状态，因此把最近一次记录的真实旋转
# 注入 `st`，控制器可用真实反馈而非仅命令积分。
# ----------------------------------------------------------------------
_LAST_ROT = {"rot_w": None, "rot_c": None}


def _patch_rotation_feedback(cls) -> None:
    if getattr(cls, "_v3_rot_patched", False):
        return
    orig_step = cls.step

    def step(self, st):
        try:
            if st.get("rot_w_actual") is None:
                st["rot_w_actual"] = _LAST_ROT["rot_w"]
            if st.get("rot_c_actual") is None:
                st["rot_c_actual"] = _LAST_ROT["rot_c"]
        except Exception:
            pass
        return orig_step(self, st)

    cls.step = step
    cls._v3_rot_patched = True


def _patch_record() -> None:
    if getattr(RU.MPNav, "_v3_record_patched", False):
        return
    orig_record = RU.MPNav._record

    def _record(self, *args, **kwargs):
        try:
            rots = RU.np.asarray(self.sim._rotations, float)
            _LAST_ROT["rot_w"] = float(rots[0])
            _LAST_ROT["rot_c"] = float(rots[1])
        except Exception:
            pass
        return orig_record(self, *args, **kwargs)

    RU.MPNav._record = _record
    RU.MPNav._v3_record_patched = True


def _sha(path: Path) -> str:
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except Exception:
        return ""


def _argv_value(argv, name):
    for i, a in enumerate(argv):
        if a == name and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith(name + "="):
            return a.split("=", 1)[1]
    return None


def _write_research_versions(outdir: Path, mode: str, rc: int) -> None:
    variant = str(os.environ.get("RESEARCH_VARIANT", mode)).upper()
    flip = (variant in ("M2R_FLIP", "M2_R_FLIP")
            or str(os.environ.get("RESEARCH_M2_FLIP", "0")) == "1")
    payload = {
        "schema": "branch_recovery_research_versions_v3_1",
        "mode": mode,
        "variant": variant,
        "intervention": str(os.environ.get(
            "RESEARCH_V3_INTERVENTION", "")).upper(),
        "compat_v2": str(os.environ.get("RESEARCH_V3_COMPAT_V2", "0")) == "1",
        "m2r_flip": bool(flip),
        "controller_class": make_controller_class(mode).__name__,
        "exit_code": int(rc),
        "research_sources": {n: _sha(HERE / n) for n in _SOURCES},
        "frozen_v9_sources": {
            "controller_unified.py": _sha(
                UNIFIED / "controller_unified.py"),
            "runner_unified.py": _sha(UNIFIED / "runner_unified.py"),
            "entry_eval.py": _sha(UNIFIED / "entry_eval.py"),
        },
        "prefix": os.environ.get("RESEARCH_PREFIX"),
        "prefix_sha256": (_sha(Path(os.environ["RESEARCH_PREFIX"]))
                          if os.environ.get("RESEARCH_PREFIX") else None),
        "env": {k: os.environ.get(k) for k in (
            "RESEARCH_MODE", "RESEARCH_VARIANT", "RESEARCH_M2_FLIP",
            "RESEARCH_V3_INTERVENTION", "RESEARCH_V3_COMPAT_V2",
            "RESEARCH_PREFIX", "OMP_NUM_THREADS",
            "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
            "NUMEXPR_NUM_THREADS", "DISPLAY")},
    }
    # 研究版策略哈希：研究源码 + 模式 + 前缀 + 生效 recovery 配置
    man = None
    try:
        man = json.loads((outdir / "research_manifest.json").read_text(
            encoding="utf-8"))
        payload["controller_manifest"] = man
    except Exception:
        payload["controller_manifest"] = None
    h = hashlib.sha256(json.dumps(
        {"sources": payload["research_sources"], "mode": mode,
         "variant": variant, "m2r_flip": bool(flip),
         "prefix": payload["prefix_sha256"],
         "recovery": (man or {}).get("recovery_effective")},
        sort_keys=True, ensure_ascii=False).encode("utf-8")).hexdigest()
    payload["research_policy_hash"] = h
    (outdir / "research_versions.json").write_text(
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
    mode = str(os.environ.get("RESEARCH_MODE", "M2R")).upper()
    os.environ["RESEARCH_MODE"] = mode
    variant = str(os.environ.get("RESEARCH_VARIANT", mode)).upper()
    print(f"[research] mode={mode} variant={variant} outdir={outdir} "
          f"prefix={os.environ.get('RESEARCH_PREFIX')}", flush=True)
    _patch_record()
    cls = make_controller_class(mode)
    _patch_rotation_feedback(cls)
    RU.UnifiedController = cls
    RU.evaluate_entry_log = EE.evaluate_entry_log
    rc = RU.main(argv)
    try:
        _write_research_versions(outdir, mode, rc)
        meta_p = outdir / "run_meta.json"
        if meta_p.is_file():
            meta = json.loads(meta_p.read_text(encoding="utf-8"))
            meta["controller_class"] = make_controller_class(mode).__name__
            meta["frozen_controller_class"] = "UnifiedController"
            meta["research_mode"] = mode
            meta["research_prefix"] = os.environ.get("RESEARCH_PREFIX")
            meta_p.write_text(json.dumps(meta, ensure_ascii=False, indent=1),
                              encoding="utf-8")
    except Exception as exc:  # noqa: BLE001
        print(f"[research] 版本归档补充失败: {type(exc).__name__}: {exc}",
              flush=True)
    print(json.dumps({"research_mode": mode, "exit_code": int(rc)},
                     ensure_ascii=False), flush=True)
    return int(rc)


if __name__ == "__main__":
    raise SystemExit(main())
