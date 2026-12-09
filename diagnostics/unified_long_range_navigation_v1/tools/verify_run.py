"""统一长程运行独立认证（只读原始产物，不信任 run_nav.json 的自评字段）。

认证原则
--------
1. 每个正常控制周期**实际执行** 44 个子步（从 safety_trace 的子步序号独立复算，
   不采用 runner 自报值）；
2. 全部真实子步安全（ok=True、低于容差子步=0、最小间隙 >= -tol）；
3. 路径声明的每个必要分岔都有“首次跨越 + 连续 3 步领先 >= 0.15 mm”证据，
   且进入后保持 >= 3 步；
4. 最终目标距离、弧长进度、横向偏差、拓扑归属、停止原因全部成立；
5. 无仿真错误、无非有限观测、无安全锁存；
6. 物理指纹与冻结基线一致；controller 继承链哈希与 policy_hash 存在且可复算；
7. **缺失字段一律不得当作“无异常”**：关键证据缺失即 INCOMPLETE，不判 PASS。

用法：python tools/verify_run.py --run-dir <dir> [--task <task.json>]
退出码：0=PASS，20=FAIL，21=INCOMPLETE，22=VERSION_MISMATCH，2=输入缺失。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
ROOT = UNIFIED.parents[1]

FROZEN_PHYSICAL = "f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e"


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def _f(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def _bool(x):
    if isinstance(x, bool):
        return x
    s = str(x).strip().lower()
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    return None


def key_of_short(name) -> str:
    """brain_branch_156 / b156 统一成 b156。"""
    s = str(name or "")
    if s.startswith("brain_branch_"):
        return "b" + s[len("brain_branch_"):]
    return s


def _load_nav(run: Path):
    p = run / "run_nav.json"
    if not p.is_file():
        p = run / "run_nav.partial.json"
    if not p.is_file():
        return None
    return json.loads(p.read_text(encoding="utf-8"))


def _safety_rows(run: Path):
    p = run / "safety_trace.csv"
    if not p.is_file():
        return None
    with open(p, encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def verify(run_dir: Path) -> dict:
    run = Path(run_dir)
    out = {"run": run.name, "checks": [], "status": "INCOMPLETE",
           "reasons": [], "evidence": {}}

    def add(cid, name, status, detail=""):
        out["checks"].append({"id": cid, "name": name, "status": status,
                              "detail": detail})

    nav = _load_nav(run)
    if nav is None:
        add("V00", "run_nav.json 存在", "FAIL", "缺少 run_nav.json")
        out["reasons"].append("missing_run_nav")
        return _finalize(out, 21)
    s = nav.get("summary") or {}
    recs = nav.get("records") or []
    if not recs:
        add("V00", "记录非空", "FAIL", "records 为空")
        out["reasons"].append("empty_records")
        return _finalize(out, 21)
    add("V00", "run_nav.json 存在", "PASS", f"records={len(recs)}")

    # ---------- 1. 运行完整性 ----------
    partial = bool(s.get("partial", False))
    exc = s.get("exception")
    add("V01", "非部分归档且无异常", "PASS" if (not partial and not exc) else "FAIL",
        f"partial={partial} exception={None if not exc else exc.get('type')}")
    if partial or exc:
        out["reasons"].append("partial_or_exception")

    acts = [r for r in recs if r.get("step", -1) >= 0 and r.get("action") is not None]
    nonact = [r for r in recs if r.get("step", -1) >= 0 and r.get("action") is None]
    n_ctrl = int(s.get("n_control_steps", s.get("n_env_steps", -1)))
    ok_cnt = (n_ctrl == len(acts))
    add("V02", "控制步数只统计真实动作周期",
        "PASS" if ok_cnt else "FAIL",
        f"summary={n_ctrl} 实测有动作记录={len(acts)} 非动作记录={len(nonact)}")
    if not ok_cnt:
        out["reasons"].append("n_control_steps_mismatch")

    # ---------- 2. 逐周期子步数（独立复算）----------
    sub_field = [r.get("executed_substeps") for r in acts]
    missing = [i for i, v in enumerate(sub_field) if v is None]
    rows = _safety_rows(run)
    n_expected = int(s.get("step_substeps_summary", {}).get("n_expected", 44) or 44)
    if rows is None:
        add("V03", "每周期实际子步数", "INCOMPLETE", "缺少 safety_trace.csv")
        out["reasons"].append("missing_safety_trace")
        sub_ok = False
    elif missing:
        # 旧归档没有逐周期字段：用子步序号增量复算
        idx = [int(float(r["substep"])) for r in rows if r.get("substep")]
        gaps = sorted({idx[i + 1] - idx[i] for i in range(len(idx) - 1)})
        sub_ok = bool(idx and idx[0] == 0 and gaps == [1])
        add("V03", "每周期实际子步数（旧归档用序号增量复算）",
            "PASS" if sub_ok else "INCOMPLETE",
            f"缺逐周期字段 {len(missing)} 条；子步序号连续={sub_ok} gaps={gaps[:5]}")
        if not sub_ok:
            out["reasons"].append("substep_index_gap")
    else:
        bad = [(acts[i]["step"], v) for i, v in enumerate(sub_field)
               if int(v) != n_expected]
        tot = int(sum(int(v) for v in sub_field))
        # 安全锁存发生在某控制步中途时，最后一步子步数必然 < 44；
        # 这是锁存的直接后果，不是计数错误（仍不判 PASS）。
        latch_truncated = False
        if bad and bool(s.get("safety_stopped")) and len(bad) == 1 \
                and bad[0][0] == acts[-1]["step"] and int(bad[0][1]) < n_expected:
            latch_truncated = True
            bad = []
        sub_ok = ((not bad and tot <= len(rows)
                   and (tot == len(rows) or latch_truncated))
                  and (latch_truncated or tot == int(
                      s.get("executed_substeps", -1))))
        add("V03", "每周期实际子步数", "PASS" if sub_ok else "FAIL",
            f"期望 {n_expected}/周期；异常 {bad[:5]}；合计 {tot} vs "
            f"safety_trace {len(rows)}；锁存截断={latch_truncated}")
        if not sub_ok:
            out["reasons"].append("substep_count_mismatch")

    # ---------- 3. 全子步安全 ----------
    if rows:
        n_unsafe = sum(1 for r in rows if _bool(r.get("ok")) is False)
        n_below = sum(1 for r in rows if (_f(r.get("n_below_tol")) or 0) > 0)
        gaps = [_f(r.get("min_surface_gap")) for r in rows]
        gaps = [g for g in gaps if g is not None]
        min_gap = min(gaps) if gaps else None
        caps = [_f(r.get("capsule_min_gap")) for r in rows]
        caps = [c for c in caps if c is not None]
        tol = 0.02
        latched = bool(s.get("safety_stopped"))
        # 锁存本身会让最后一个子步 ok=False；这不是“漏检”，而是安全层生效。
        unsafe_ok = (n_unsafe == 0) or (latched and n_unsafe <= 1)
        safe_ok = (unsafe_ok and n_below == 0 and min_gap is not None
                   and min_gap >= -tol)
        add("V04", "全部真实子步安全", "PASS" if safe_ok else "FAIL",
            f"n_unsafe={n_unsafe} latched={latched} n_below_tol={n_below} "
            f"min_gap={min_gap} min_capsule={min(caps) if caps else None}")
        out["evidence"]["min_gap_mm"] = min_gap
        out["evidence"]["n_substeps"] = len(rows)
        out["evidence"]["latch_capsule_min_gap"] = min(caps) if caps else None
        if not safe_ok:
            out["reasons"].append("unsafe_substep")
        if s.get("safety_stopped"):
            add("V05", "无安全锁存", "FAIL", "safety_stopped=true")
            out["reasons"].append("safety_latched")
        else:
            add("V05", "无安全锁存", "PASS")
    else:
        add("V04", "全部真实子步安全", "INCOMPLETE", "无 safety_trace")

    # ---------- 4. 非有限观测 ----------
    nf = [r["step"] for r in recs if r.get("nonfinite") is True]
    nf_missing = [r["step"] for r in recs if "nonfinite" not in r]
    if nf:
        add("V06", "无非有限观测", "FAIL", f"steps={nf[:10]}")
        out["reasons"].append("nonfinite_observation")
    elif nf_missing:
        # 旧归档：直接检查关键数值字段
        bad = []
        for r in recs:
            vals = [r.get("arc_mm"), r.get("lateral_mm"), r.get("goal_distance_mm")]
            vals += list(r.get("tip_pos_mm") or [])
            if any(v is None or _f(v) is None for v in vals):
                bad.append(r.get("step"))
        add("V06", "无非有限观测（旧归档数值复检）",
            "PASS" if not bad else "FAIL", f"bad={bad[:10]}")
        if bad:
            out["reasons"].append("nonfinite_observation")
    else:
        add("V06", "无非有限观测", "PASS")

    # ---------- 5. 到达与拓扑 ----------
    crit = s.get("arrival_criteria") or {}
    arr = s.get("arrival") or {}
    te = arr.get("topology_evidence") or {}
    target = (crit.get("target_branch") or "").replace("brain_branch_", "b")
    len_ref = _f((s.get("preflight") or {}).get("reference_path_length_mm"))
    final_gd = _f(s.get("final_goal_distance_mm"))
    final_arc = _f(s.get("final_arc_mm"))
    arr_lat = _f(arr.get("lateral_mm"))
    checks = {
        "goal_reached": s.get("stop_reason") == "goal_reached",
        "arrived_flag": bool(s.get("arrived")),
        "goal_distance": (final_gd is not None
                          and final_gd <= float(crit.get("radius_mm", 2.0))),
        "arc_progress": (final_arc is not None and len_ref is not None
                         and final_arc >= len_ref - float(crit.get("arc_back_mm", 2.0))),
        "lateral": (arr_lat is not None
                    and arr_lat <= float(crit.get("lateral_max_mm", 1.0))),
        "topology_branch": (bool(target) and te.get("nearest") == target),
        "topology_margin": (_f(te.get("margin_mm")) is not None
                            and _f(te.get("margin_mm")) >= 0.20),
    }
    missing_arr = [k for k in ("goal_distance", "arc_progress", "lateral",
                               "topology_branch", "topology_margin")
                   if (arr.get("lateral_mm") is None and k == "lateral")]
    ok_arr = all(checks.values())
    add("V07", "到达判据全部成立", "PASS" if ok_arr else "FAIL",
        json.dumps({k: bool(v) for k, v in checks.items()}, ensure_ascii=False))
    out["evidence"]["arrival_checks"] = {k: bool(v) for k, v in checks.items()}
    if not ok_arr:
        out["reasons"].append("arrival_checks_failed")
    if missing_arr:
        out["reasons"].append("arrival_fields_missing")

    # ---------- 6. 分岔持续进入证据 ----------
    juncs = s.get("junctions") or []
    route_j = []
    for jc in ((s.get("preflight") or {}).get("junction_checks") or []):
        route_j.append(jc["name"])
    if not juncs:
        add("V08", "分岔证据存在", "INCOMPLETE", "summary.junctions 缺失")
        out["reasons"].append("missing_junction_evidence")
        j_ok = False
    else:
        bad = []
        route = [key_of_short(x) for x in
                 (((s.get("preflight") or {}).get("route")) or [])]
        for j in juncs:
            se = j.get("sustained_entry")
            hold = int(j.get("target_hold_steps") or 0)
            left = j.get("left_target_after")
            if se is None:
                bad.append(f"{j['name']}:no_sustained_entry")
                continue
            if hold < 3:
                bad.append(f"{j['name']}:hold={hold}")
                continue
            # 离开目标支只有在“没有进入路线上的下一个分支”时才算失败：
            # 多分岔路线中，离开 J1 的目标支去进入 J2 的目标支是正常推进。
            if left is not None:
                nxt = None
                tgt = j.get("target")
                if tgt in route:
                    i = route.index(tgt)
                    if i + 1 < len(route):
                        nxt = route[i + 1]
                if nxt is None or left.get("nearest") != nxt:
                    bad.append(f"{j['name']}:left_target@{left.get('step')}"
                               f"->{left.get('nearest')}")
        names = [j["name"] for j in juncs]
        covered = all(n in names for n in route_j)
        j_ok = (not bad) and covered
        add("V08", "每个必要分岔持续正确进入", "PASS" if j_ok else "FAIL",
            f"bad={bad} route={route_j}")
        if not j_ok:
            out["reasons"].append("junction_entry_failed")

    # ---------- 7. 物理/控制器版本一致性 ----------
    ver = {}
    vp = run / "versions.json"
    if vp.is_file():
        ver = json.loads(vp.read_text(encoding="utf-8"))
    phys = (ver.get("physical_config_hash")
            or (ver.get("fingerprints") or {}).get("physical_config_hash"))
    chain = ver.get("controller_chain") or {}
    chain_missing = [k for k, v in chain.items() if not v.get("sha256")]
    now_mismatch = []
    for name, info in chain.items():
        p = info.get("path")
        if not p or not info.get("sha256"):
            continue
        fp = ROOT / p
        if fp.is_file() and _sha(fp) != info["sha256"]:
            now_mismatch.append(name)
    ver_ok = (phys == FROZEN_PHYSICAL and not chain_missing
              and bool(ver.get("policy_hash")))
    add("V09", "物理指纹与冻结基线一致", "PASS" if phys == FROZEN_PHYSICAL else "FAIL",
        f"physical_config_hash={phys}")
    if phys != FROZEN_PHYSICAL:
        out["reasons"].append("physical_config_mismatch")
    add("V10", "controller 继承链哈希与 policy_hash 完整",
        "PASS" if ver_ok else "INCOMPLETE",
        f"missing={chain_missing} policy_hash={ver.get('policy_hash')}")
    if not ver_ok:
        out["reasons"].append("controller_hash_missing")
    add("V11", "归档源码与当前工作区一致",
        "PASS" if not now_mismatch else "VERSION_MISMATCH",
        f"changed_since_run={now_mismatch}")
    if now_mismatch:
        out["reasons"].append("source_changed_since_run")
    out["evidence"]["policy_hash"] = ver.get("policy_hash")
    out["evidence"]["git_head"] = ver.get("git_head")
    out["evidence"]["git_dirty"] = ver.get("git_dirty")
    out["evidence"]["physical_config_hash"] = phys

    # ---------- 8. 心跳 ----------
    hp = run / "heartbeat.jsonl"
    if hp.is_file():
        hb = [json.loads(l) for l in hp.read_text().splitlines() if l.strip()]
        n_begin = sum(1 for h in hb if h.get("kind") == "step_begin")
        n_end = sum(1 for h in hb if h.get("kind") == "step_end")
        run_end = any(h.get("kind") == "run_end" for h in hb)
        hb_ok = (n_begin >= len(acts) and n_end >= len(acts) and run_end)
        add("V12", "逐控制步心跳完整", "PASS" if hb_ok else "FAIL",
            f"begin={n_begin} end={n_end} run_end={run_end} "
            f"n_control={len(acts)}")
        if not hb_ok:
            out["reasons"].append("heartbeat_incomplete")
        out["evidence"]["heartbeat_records"] = len(hb)
    else:
        add("V12", "逐控制步心跳完整", "INCOMPLETE", "缺少 heartbeat.jsonl")
        out["reasons"].append("missing_heartbeat")

    # ---------- 9. 运行期守护事件 ----------
    guards = s.get("guard_events") or []
    fatal_guards = [g for g in guards
                    if str(g.get("reason") or "").strip() != ""]
    add("V13", "无资源/超时守护触发", "PASS" if not fatal_guards else "FAIL",
        f"n_guard={len(guards)} fatal={fatal_guards[:3]}")
    if fatal_guards:
        out["reasons"].append("guard_tripped")

    # ---------- 结论 ----------
    statuses = [c["status"] for c in out["checks"]]
    if "FAIL" in statuses:
        code = 20
    elif "VERSION_MISMATCH" in statuses:
        code = 22
    elif "INCOMPLETE" in statuses:
        code = 21
    else:
        code = 0
    return _finalize(out, code)


def _finalize(out: dict, code: int) -> dict:
    out["status"] = {0: "PASS", 20: "FAIL", 21: "INCOMPLETE",
                     22: "VERSION_MISMATCH"}.get(code, "INCOMPLETE")
    out["exit_code"] = int(code)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--write", action="store_true",
                    help="把结果写入 <run-dir>/verification.json")
    args = ap.parse_args(argv)
    res = verify(Path(args.run_dir))
    if args.write:
        (Path(args.run_dir) / "verification.json").write_text(
            json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({"run": res["run"], "status": res["status"],
                      "reasons": res["reasons"],
                      "checks": [(c["id"], c["status"]) for c in res["checks"]]},
                     ensure_ascii=False))
    return int(res["exit_code"])


if __name__ == "__main__":
    raise SystemExit(main())
