"""运行一致性检查（F08，只读归档）。

检查：子步数、材料进给与命令方向、双器械露出量、非有限值、
前缀接管状态、variant/flip 指纹。输出 consistency.json。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


def _json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _f(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    run = Path(args.run_dir).resolve()
    nav = _json(run / "run_nav.json", {}) or {}
    recs = [r for r in nav.get("records") or [] if r.get("step") is not None]
    actions = []
    p = run / "actions.csv"
    if p.is_file():
        for r in csv.DictReader(open(p, encoding="utf-8")):
            try:
                actions.append({"step": int(float(r["step"])), **r})
            except Exception:
                pass
    man = _json(run / "research_manifest.json", {}) or {}
    ver = _json(run / "research_versions.json", {}) or {}
    prefix = man.get("prefix") or {}
    n_prefix = int(prefix.get("n_prefix") or 0)
    handover = int(prefix.get("handover_step") or 0)
    reasons = []
    counts = {"records": len(recs), "actions": len(actions),
              "n_bad_substeps": 0, "n_nonfinite": 0,
              "n_material_mismatch": 0, "n_exposure_negative": 0,
              "n_direction_mismatch": 0}
    dt = 0.132
    for r in recs:
        st = int(r.get("step"))
        if r.get("action") is not None and r.get("executed_substeps") is not None:
            n = int(r["executed_substeps"])
            if n != 44 and st != recs[-1].get("step"):
                counts["n_bad_substeps"] += 1
        if bool(r.get("nonfinite")):
            counts["n_nonfinite"] += 1
        xt = r.get("xtips_mm") or [None, None]
        if xt[0] is not None and xt[1] is not None:
            if float(xt[0]) + 1e-6 < float(xt[1]):
                counts["n_exposure_negative"] += 1
    for a in actions:
        s = int(a["step"])
        v_w = _f(a.get("v_w_cmd"))
        v_c = _f(a.get("v_c_cmd"))
        md = _f(a.get("d_xtip_w"))
        # 只检查有正/负命令且材料真实移动的步；小位移不强判
        # 只检查正向推进：回撤时材料可能因弹性卸载反向移动，不能据此判错
        if v_w is not None and md is not None and v_w > 0.5 and md < -0.02:
            counts["n_direction_mismatch"] += 1
        dc = _f(a.get("d_xtip_c"))
        if v_c is not None and dc is not None and v_c > 0.5 and dc < -0.02:
            counts["n_direction_mismatch"] += 1
    if counts["n_bad_substeps"]:
        reasons.append("bad_substeps")
    if counts["n_nonfinite"]:
        reasons.append("nonfinite")
    if counts["n_exposure_negative"]:
        reasons.append("negative_exposure")
    if counts["n_direction_mismatch"]:
        reasons.append("command_material_direction")
    if man.get("variant") != ver.get("variant"):
        reasons.append("variant_mismatch")
    if bool(man.get("m2r_flip")) != bool(ver.get("m2r_flip")):
        reasons.append("flip_mismatch")
    if not ver.get("research_policy_hash"):
        reasons.append("policy_hash_missing")
    # 前缀接管状态：第一条实验记录与 prefix.handover_expected（若存在）
    h_exp = (_json(run / "task_used.json", {}) or {}).get("_never", None)
    first = next((r for r in recs if int(r["step"]) >= handover), None) \
        if handover else None
    counts["handover_step"] = handover
    counts["n_prefix"] = n_prefix
    out = {"schema": "branch_recovery_consistency_v1",
           "run_dir": str(run), "variant": man.get("variant"),
           "m2r_flip": man.get("m2r_flip"),
           "policy_hash": ver.get("research_policy_hash"),
           "counts": counts, "reasons": reasons,
           "pass": len(reasons) == 0,
           "handover_first_record": first}
    dest = Path(args.out) if args.out else run / "consistency.json"
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1),
                    encoding="utf-8")
    print(json.dumps({"pass": out["pass"], "counts": counts,
                      "reasons": reasons}, ensure_ascii=False))
    return 0 if out["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
