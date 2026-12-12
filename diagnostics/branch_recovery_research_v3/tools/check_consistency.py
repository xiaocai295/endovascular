"""V3 运行一致性检查（D38，只读归档）。

实际执行（不再声明未实现的计数）：
- 子步数、非有限值、露出量为负；
- 导丝/导管真实材料位移与命令一致性（d_xtip ≈ v·dt）；
- 基端旋转真实增量与命令一致性（rotation_delta ≈ w·dt）；
- 命令方向与材料位移方向；
- 前缀接管误差（弧长/材料/尖端位置 vs prefix.handover_expected）；
- 必要字段存在性；版本/策略指纹一致性。
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

DT = 0.132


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
              "n_material_mismatch": 0, "n_rotation_mismatch": 0,
              "n_exposure_negative": 0, "n_direction_mismatch": 0,
              "n_missing_fields": 0, "n_fingerprint_mismatch": 0}
    required_rec = ("step", "arc_mm", "xtips_mm", "action", "safety",
                    "branch", "controller")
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
        if int(r.get("step") or -1) >= handover:
            miss = [k for k in required_rec if k not in r]
            if miss:
                counts["n_missing_fields"] += 1
                if "missing_fields" not in reasons:
                    reasons.append("missing_record_fields")
    rec_by_step = {int(r["step"]): r for r in recs}
    for a in actions:
        v_w = _f(a.get("v_w_cmd"))
        v_c = _f(a.get("v_c_cmd"))
        w_w = _f(a.get("w_w_cmd"))
        w_c = _f(a.get("w_c_cmd"))
        md_w = _f(a.get("d_xtip_w"))
        md_c = _f(a.get("d_xtip_c"))
        s = int(a["step"])
        rec_s = rec_by_step.get(s) or {}
        rd_pair = (rec_s or {}).get("rotation_delta_rad") or [None, None]
        rd = _f(rd_pair[0]) if len(rd_pair) > 0 else None
        rdc = _f(rd_pair[1]) if len(rd_pair) > 1 else None
        # 材料位移 vs 命令（基端材料量应严格跟随验证后的动作）
        if v_w is not None and md_w is not None:
            exp = float(v_w) * DT
            if abs(float(md_w) - exp) > max(0.01, 0.02 * abs(exp)):
                counts["n_material_mismatch"] += 1
            if float(v_w) > 0.5 and float(md_w) < -0.02:
                counts["n_direction_mismatch"] += 1
        if v_c is not None and md_c is not None:
            exp = float(v_c) * DT
            if abs(float(md_c) - exp) > max(0.01, 0.02 * abs(exp)):
                counts["n_material_mismatch"] += 1
            if float(v_c) > 0.5 and float(md_c) < -0.02:
                counts["n_direction_mismatch"] += 1
        # 基端旋转 vs 命令（actions.csv 无旋转增量时用 run_nav 的记录核对）
        if w_w is not None and rd is not None:
            exp = float(w_w) * DT
            if abs(float(rd) - exp) > max(0.01, 0.05 * abs(exp)):
                counts["n_rotation_mismatch"] += 1
        if w_c is not None and rdc is not None:
            exp = float(w_c) * DT
            if abs(float(rdc) - exp) > max(0.01, 0.05 * abs(exp)):
                counts["n_rotation_mismatch"] += 1
    if counts["n_bad_substeps"]:
        reasons.append("bad_substeps")
    if counts["n_nonfinite"]:
        reasons.append("nonfinite")
    if counts["n_exposure_negative"]:
        reasons.append("negative_exposure")
    if counts["n_direction_mismatch"]:
        reasons.append("command_material_direction")
    if counts["n_material_mismatch"]:
        reasons.append("material_command_mismatch")
    if counts["n_rotation_mismatch"]:
        reasons.append("rotation_command_mismatch")
    if man.get("variant") != ver.get("variant"):
        counts["n_fingerprint_mismatch"] += 1
        reasons.append("variant_mismatch")
    if bool(man.get("m2r_flip")) != bool(ver.get("m2r_flip")):
        counts["n_fingerprint_mismatch"] += 1
        reasons.append("flip_mismatch")
    if (man.get("intervention") or "") != (ver.get("intervention") or ""):
        counts["n_fingerprint_mismatch"] += 1
        reasons.append("intervention_mismatch")
    if not ver.get("research_policy_hash"):
        reasons.append("policy_hash_missing")
    src_m = man.get("sources") or {}
    src_v = ver.get("research_sources") or {}
    if src_m and src_v and src_m != src_v:
        counts["n_fingerprint_mismatch"] += 1
        reasons.append("source_hash_mismatch")
    # 前缀接管误差：第一条 >= handover 的记录 vs prefix.handover_expected
    h_exp = (prefix.get("handover_expected")
             if isinstance(prefix.get("handover_expected"), dict) else None)
    first = next((r for r in recs if int(r["step"]) >= handover), None) \
        if handover else None
    counts["handover_step"] = handover
    counts["n_prefix"] = n_prefix
    counts["handover_arc_err_mm"] = None
    counts["handover_xtip_err_mm"] = None
    counts["handover_tip_err_mm"] = None
    if first is not None and h_exp is not None:
        try:
            if h_exp.get("arc_mm") is not None:
                counts["handover_arc_err_mm"] = abs(
                    float(first.get("arc_mm")) - float(h_exp["arc_mm"]))
            if h_exp.get("xtip_w") is not None:
                counts["handover_xtip_err_mm"] = abs(
                    float((first.get("xtips_mm") or [None])[0])
                    - float(h_exp["xtip_w"]))
            if h_exp.get("tip_pos_mm") is not None and first.get("tip_pos_mm"):
                counts["handover_tip_err_mm"] = float(
                    math.sqrt(sum((float(a) - float(b)) ** 2 for a, b in zip(
                        first["tip_pos_mm"], h_exp["tip_pos_mm"]))))
        except Exception:
            pass
        if (counts["handover_arc_err_mm"] or 0.0) > 0.05:
            reasons.append("handover_arc_mismatch")
        if (counts["handover_xtip_err_mm"] or 0.0) > 0.10:
            reasons.append("handover_xtip_mismatch")
        if (counts["handover_tip_err_mm"] or 0.0) > 0.10:
            reasons.append("handover_tip_mismatch")
    out = {"schema": "branch_recovery_consistency_v3",
           "run_dir": str(run), "variant": man.get("variant"),
           "intervention": man.get("intervention"),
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
