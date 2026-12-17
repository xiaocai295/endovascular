"""V4 运行一致性检查（只读归档）。

相对 v3.1 的修复（计划书 §10.2）：
1. 前缀声明存在但缺少 `handover_expected` / `handover.pre_action` → **FAIL**，
   不再以 null 误差静默 PASS；
2. 明确区分“动作执行前接管观测”（controller.s_w、record[N-1] 的物理量）与
   “动作执行后物理记录”（record[N]），分别计算误差，避免一步错位；
3. 无前缀运行显式标记 `prefix_status=NOT_APPLICABLE`；
4. 缺少策略指纹 / 源码哈希 → FAIL；
5. 候选生命周期（begin → eval/denied/interrupted/budget）一致性统计；
6. 统一账本内部一致性（累计 = 各分岔之和）。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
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


def _dist(a, b):
    if a is None or b is None or len(a) != len(b):
        return None
    return float(math.sqrt(sum((float(x) - float(y)) ** 2
                              for x, y in zip(a, b))))


def _events(run: Path):
    p = run / "v4_events.jsonl"
    out = []
    if p.is_file():
        for line in p.read_text(encoding="utf-8").splitlines():
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    run = Path(args.run_dir).resolve()
    nav = _json(run / "run_nav.json", {}) or {}
    recs = [r for r in nav.get("records") or [] if r.get("step") is not None]
    rec_by = {int(r["step"]): r for r in recs}
    actions = []
    if (run / "actions.csv").is_file():
        for r in csv.DictReader(open(run / "actions.csv", encoding="utf-8")):
            try:
                actions.append({"step": int(float(r["step"])), **r})
            except Exception:
                pass
    man = _json(run / "v4_manifest.json", {}) or {}
    ver = _json(run / "v4_versions.json", {}) or {}
    meta = _json(run / "run_meta.json", {}) or {}
    prefix = man.get("prefix") or {}
    n_prefix = int(prefix.get("n_prefix") or 0)
    # 前缀声明来源：manifest / versions / run_meta 任一存在即视为声明
    declared_prefix = bool(
        n_prefix > 0
        or ver.get("prefix") or ver.get("prefix_sha256")
        or meta.get("research_prefix"))
    handover = int(prefix.get("handover_step") or 0)
    reasons = []
    counts = {"records": len(recs), "actions": len(actions),
              "n_bad_substeps": 0, "n_nonfinite": 0,
              "n_material_mismatch": 0, "n_rotation_mismatch": 0,
              "n_exposure_negative": 0, "n_direction_mismatch": 0,
              "n_missing_fields": 0}
    required = ("step", "arc_mm", "xtips_mm", "action", "safety", "branch",
                "controller")
    for r in recs:
        st = int(r.get("step"))
        if r.get("action") is not None and r.get("executed_substeps") is not None:
            if int(r["executed_substeps"]) != 44 and st != recs[-1].get("step"):
                counts["n_bad_substeps"] += 1
        if bool(r.get("nonfinite")):
            counts["n_nonfinite"] += 1
        xt = r.get("xtips_mm") or [None, None]
        if xt[0] is not None and xt[1] is not None:
            if float(xt[0]) + 1e-6 < float(xt[1]):
                counts["n_exposure_negative"] += 1
        miss = [k for k in required if k not in r]
        if miss:
            counts["n_missing_fields"] += 1
    for a in actions:
        v_w, v_c = _f(a.get("v_w_cmd")), _f(a.get("v_c_cmd"))
        w_w, w_c = _f(a.get("w_w_cmd")), _f(a.get("w_c_cmd"))
        md_w, md_c = _f(a.get("d_xtip_w")), _f(a.get("d_xtip_c"))
        s = int(a["step"])
        rd = (rec_by.get(s) or {}).get("rotation_delta_rad") or [None, None]
        rdw = _f(rd[0]) if len(rd) > 0 else None
        rdc = _f(rd[1]) if len(rd) > 1 else None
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
        if w_w is not None and rdw is not None:
            exp = float(w_w) * DT
            if abs(float(rdw) - exp) > max(0.01, 0.05 * abs(exp)):
                counts["n_rotation_mismatch"] += 1
        if w_c is not None and rdc is not None:
            exp = float(w_c) * DT
            if abs(float(rdc) - exp) > max(0.01, 0.05 * abs(exp)):
                counts["n_rotation_mismatch"] += 1
    for k in ("n_bad_substeps", "n_nonfinite", "n_exposure_negative",
              "n_direction_mismatch", "n_material_mismatch",
              "n_rotation_mismatch", "n_missing_fields"):
        if counts[k]:
            reasons.append(k)

    # ---- 前缀接管（§10.2）----
    h = (prefix.get("handover") or {})
    pre = h.get("pre_action") or prefix.get("handover_expected")
    post = h.get("post_action")
    # 归档中的前缀文件（run_meta.research_prefix）是权威来源：
    # controller 的 v4_manifest 只记录 n/步数/动作哈希，不含 handover 期望状态。
    pfx_path = meta.get("research_prefix") or prefix.get("path")
    pfx = _json(Path(pfx_path), None) if pfx_path else None
    if isinstance(pfx, dict):
        hp = pfx.get("handover") or {}
        pre = pre or hp.get("pre_action") or pfx.get("handover_expected")
        post = post or hp.get("post_action")
    counts.update({"n_prefix": n_prefix, "handover_step": handover,
                   "prefix_status": ("NOT_APPLICABLE" if n_prefix <= 0
                                     else "CHECKED"),
                   "pre_arc_err_mm": None, "pre_xtip_err_mm": None,
                   "pre_tip_err_mm": None, "post_arc_err_mm": None,
                   "post_xtip_err_mm": None, "post_tip_err_mm": None})
    if declared_prefix and not man:
        counts["prefix_status"] = "MANIFEST_MISSING"
        reasons.append("v4_manifest_missing")
    if declared_prefix and n_prefix <= 0:
        counts["prefix_status"] = "MANIFEST_PREFIX_MISSING"
        reasons.append("prefix_manifest_missing")
    if n_prefix > 0:
        if pre is None:
            counts["prefix_status"] = "MISSING_EXPECTED"
            reasons.append("handover_expected_missing")
        else:
            first = rec_by.get(handover)
            prev = rec_by.get(handover - 1)
            if first is None:
                reasons.append("handover_record_missing")
            else:
                ctrl = first.get("controller") or {}
                if pre.get("arc_mm") is not None and ctrl.get("s_w") is not None:
                    counts["pre_arc_err_mm"] = abs(
                        float(ctrl["s_w"]) - float(pre["arc_mm"]))
                if (pre.get("xtip_w") is not None and prev is not None
                        and prev.get("xtips_mm")):
                    counts["pre_xtip_err_mm"] = abs(
                        float(prev["xtips_mm"][0]) - float(pre["xtip_w"]))
                if (pre.get("tip_pos_mm") is not None and prev is not None
                        and prev.get("tip_pos_mm")):
                    counts["pre_tip_err_mm"] = _dist(
                        prev["tip_pos_mm"], pre["tip_pos_mm"])
                if post is not None:
                    if post.get("arc_mm") is not None:
                        counts["post_arc_err_mm"] = abs(
                            float(first.get("arc_mm"))
                            - float(post["arc_mm"]))
                    if post.get("xtip_w") is not None and first.get(
                            "xtips_mm"):
                        counts["post_xtip_err_mm"] = abs(
                            float(first["xtips_mm"][0])
                            - float(post["xtip_w"]))
                    if post.get("tip_pos_mm") is not None and first.get(
                            "tip_pos_mm"):
                        counts["post_tip_err_mm"] = _dist(
                            first["tip_pos_mm"], post["tip_pos_mm"])
                tol = {"arc": 0.05, "xtip": 0.10, "tip": 0.10}
                for key, lim in (("arc", tol["arc"]), ("xtip", tol["xtip"]),
                                 ("tip", tol["tip"])):
                    v = counts.get(f"pre_{key}_err_mm")
                    if v is not None and float(v) > lim:
                        reasons.append(f"handover_pre_{key}_mismatch")
                    v = counts.get(f"post_{key}_err_mm")
                    if v is not None and float(v) > lim:
                        reasons.append(f"handover_post_{key}_mismatch")
                if post is None:
                    reasons.append("handover_post_action_missing")

    # ---- 指纹（§10.1）----
    snap = _json(run / "v4_source_snapshot.json", {}) or {}
    snap_src = snap.get("sources") or {}
    if snap_src and ver.get("research_sources") and (
            snap_src != ver.get("research_sources")):
        reasons.append("source_snapshot_mismatch")
        counts["source_snapshot_match"] = False
    elif snap_src:
        counts["source_snapshot_match"] = True
    fp_ok = bool(ver.get("policy_hash_v5")
                 and (ver.get("research_sources") or {})
                 and (ver.get("frozen_chain") or {}))
    counts["fingerprint_ok"] = fp_ok
    if not fp_ok:
        reasons.append("policy_fingerprint_missing")
    if (man.get("intervention") or "") != (ver.get("intervention") or ""):
        reasons.append("intervention_mismatch")
    msha = (man.get("prefix") or {}).get("sha256")
    if msha:
        # 语义：manifest 记录的是前缀“动作哈希”（前缀文件内部 sha256），
        # versions.prefix_sha256 是前缀“文件哈希”。两者必须按各自对象比较。
        if isinstance(pfx, dict) and pfx.get("sha256"):
            if msha != pfx.get("sha256"):
                reasons.append("prefix_action_hash_mismatch")
        elif not isinstance(pfx, dict) and ver.get("prefix_sha256"):
            if msha != ver.get("prefix_sha256"):
                reasons.append("prefix_hash_mismatch")
    if isinstance(pfx, dict) and ver.get("prefix_sha256") and pfx_path:
        try:
            file_sha = hashlib.sha256(
                Path(pfx_path).read_bytes()).hexdigest()
        except Exception:
            file_sha = None
        if file_sha and file_sha != ver.get("prefix_sha256"):
            reasons.append("prefix_hash_mismatch")

    # ---- 候选生命周期 ----
    ev = _events(run)
    begins = [e for e in ev if e.get("event") == "v4_candidate_begin"]
    evals = [e for e in ev if e.get("event") == "v4_candidate_eval"]
    denied = [e for e in ev if e.get("event") == "v4_roll_denied"]
    interrupted = [e for e in ev if e.get("event") in (
        "v4_candidate_interrupted", "v4_release_escalate")]
    stops = [e for e in ev if e.get("event") == "v4_stop"]
    counts["candidates"] = {
        "begun": len(begins), "evaluated": len(evals),
        "denied": len(denied), "interrupted": len(interrupted),
        "stop_events": len(stops),
        "started_without_eval": max(0, len(begins) - len(evals)
                                    - len(denied)),
    }
    # ---- 账本一致性 ----
    last_ledger = None
    for e in ev:
        if isinstance(e.get("ledger"), dict):
            last_ledger = e["ledger"]
    if last_ledger:
        cum = last_ledger.get("cum") or {}
        by = last_ledger.get("junction") or {}
        def _sum(key):
            return float(sum(float(v.get(key, 0.0)) for v in by.values()))
        checks = []
        for key in ("wire_retract_mm", "cath_retract_mm", "wire_roll_rad",
                    "cath_roll_rad", "steps", "support_steps",
                    "capture_wire_retract_mm", "capture_cath_retract_mm"):
            if key == "steps" or key == "support_steps":
                a, b = int(cum.get(key, 0)), int(_sum(key))
                checks.append(abs(a - b) <= 0)
            else:
                a, b = float(cum.get(key, 0.0)), _sum(key)
                checks.append(abs(a - b) <= 1e-9)
        counts["ledger_consistent"] = bool(all(checks))
        if not all(checks):
            reasons.append("ledger_inconsistent")
    out = {"schema": "branch_recovery_consistency_v4",
           "run_dir": str(run),
           "intervention": man.get("intervention"),
           "policy_hash_v5": ver.get("policy_hash_v5"),
           "algorithm_config_hash": ver.get("algorithm_config_hash"),
           "counts": counts, "reasons": reasons,
           "pass": len(reasons) == 0,
           "handover_first_record": None if n_prefix <= 0 else rec_by.get(
               handover)}
    dest = Path(args.out) if args.out else run / "consistency_v4.json"
    dest.write_text(json.dumps(out, ensure_ascii=False, indent=1,
                              default=str), encoding="utf-8")
    print(json.dumps({"pass": out["pass"], "counts": counts,
                      "reasons": reasons}, ensure_ascii=False, default=str))
    return 0 if out["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
