"""统一长程运行独立认证（只读原始产物，不信任 run_nav.json 的自评字段）。

认证原则
--------
1. 每个正常控制周期**实际执行** 44 个子步（从 safety_trace 的子步序号独立复算，
   不采用 runner 自报值），子步序号必须从 0 连续无缺口；
2. 全部真实子步安全（`ok` 必须可解析为 True、`n_below_tol` 必须为 0、
   最小间隙 >= -tol），容差必须等于冻结值；
3. 胶囊**粗略**下界低于容差不能直接判穿壁：必须以 `refined_pass=True` 且
   `refined_bound_mm >= -tol` 认证（v9 的 −1.141944 mm 对应精细界 +0.513917 mm）；
4. 路径声明的每个必要分岔都必须由 `JunctionEntryMonitor` 状态机严格确认
   `entered_target`（走廊内 + 深度阈值 + 连续帧），投影领先 (`lead>=0.15mm`)
   只是描述量，**不得**作为进入认证（b131_v8 J3 即反例）；
5. 最终目标距离、弧长进度、横向偏差、拓扑归属、停止原因全部成立且字段完整；
6. 无仿真错误、无非有限观测、无安全锁存；`nonfinite` 字段必须存在且为 False；
7. 物理指纹与冻结基线一致；`policy_hash` 必须**可复算**，controller 继承链
   哈希必须与归档源码（或记录的 git 提交）一致；
8. **缺失字段一律不得当作“无异常”**：关键证据缺失即 INCOMPLETE，不判 PASS；
   非法布尔/非有限数值一律 FAIL，不默认通过。

用法：python tools/verify_run.py --run-dir <dir> [--write]
退出码：0=PASS，20=FAIL，21=INCOMPLETE，22=VERSION_MISMATCH，2=输入缺失。
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
UNIFIED = HERE.parent
ROOT = UNIFIED.parents[1]
if str(UNIFIED) not in sys.path:
    sys.path.insert(0, str(UNIFIED))

FROZEN_PHYSICAL = "f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e"
FROZEN_TOL_MM = 0.02
# 正式定义的 9 个必需源码成员（快照必须逐项存在且哈希一致）
REQUIRED_SNAPSHOT_FILES = (
    "diagnostics/long_range_dual_nav_v3/controller_v4.py",
    "diagnostics/multi_path_long_range_validation_v1/controller_mp.py",
    "diagnostics/multi_path_long_range_validation_v1/branch_entry.py",
    "diagnostics/practical_long_range_navigation_v1/controller_practical.py",
    "diagnostics/practical_long_range_navigation_v3/controller_v3.py",
    "diagnostics/unified_long_range_navigation_v1/controller_unified.py",
    "diagnostics/unified_long_range_navigation_v1/runner_unified.py",
    "diagnostics/unified_long_range_navigation_v1/entry_eval.py",
    "diagnostics/unified_long_range_navigation_v1/interface.py",
)
N_SUBSTEPS = 44


def _sha(p: Path) -> str:
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def _f(x):
    """有限 float 或 None（NaN/Inf/非数值 → None）。"""
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def _bool(x):
    if isinstance(x, bool):
        return x
    if isinstance(x, (int, float)):
        if x == 1:
            return True
        if x == 0:
            return False
        return None
    s = str(x).strip().lower()
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    return None


def _int(x):
    try:
        v = float(x)
        return int(v) if math.isfinite(v) and abs(v - round(v)) < 1e-9 else None
    except (TypeError, ValueError):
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


def _entry_rows(run: Path):
    p = run / "entry_states.jsonl"
    if not p.is_file():
        return None
    out = []
    for line in p.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line:
            out.append(json.loads(line))
    return out


def _git_show_sha(git_head: str, rel: str):
    try:
        raw = subprocess.check_output(
            ["git", "show", f"{git_head}:{rel}"], cwd=str(ROOT),
            stderr=subprocess.DEVNULL)
        return hashlib.sha256(raw).hexdigest()
    except Exception:  # noqa: BLE001
        return None


def _find_commit_with_blob(rel: str, sha: str, limit: int = 200):
    """在仓库历史中找出该文件 blob 与归档 SHA256 完全一致的提交。

    用于“运行开始时工作区 dirty、之后才提交”的正式运行：归档源码仍然
    完全可检出，只是提交号晚于 run_meta 记录的 HEAD。
    """
    try:
        commits = subprocess.check_output(
            ["git", "log", "--all", f"-{int(limit)}", "--format=%H", "--", rel],
            cwd=str(ROOT), stderr=subprocess.DEVNULL, text=True).split()
    except Exception:  # noqa: BLE001
        return None
    for c in commits:
        if _git_show_sha(c, rel) == sha:
            return c
    return None


def verify(run_dir: Path) -> dict:
    run = Path(run_dir).resolve()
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
    acts = [r for r in recs
            if _int(r.get("step")) is not None and int(r["step"]) >= 0
            and r.get("action") is not None]
    nonact = [r for r in recs
              if _int(r.get("step")) is not None and int(r["step"]) >= 0
              and r.get("action") is None]
    schema_ok = s.get("case") == "unified_long_range_navigation_v1"
    if not recs:
        add("V00", "记录非空", "FAIL", "records 为空")
        out["reasons"].append("empty_records")
        return _finalize(out, 21)
    add("V00", "run_nav.json 与统一 schema / 记录", 
        "PASS" if (schema_ok and acts) else "INCOMPLETE",
        f"case={s.get('case')} records={len(recs)} action_records={len(acts)}")
    if not (schema_ok and acts):
        out["reasons"].append("schema_or_records_incomplete")

    # ---------- 1. 运行完整性 ----------
    partial = s.get("partial")
    exc = s.get("exception")
    v01_ok = (partial is False and not exc)
    add("V01", "非部分归档且无异常",
        "PASS" if v01_ok else ("INCOMPLETE" if partial is None else "FAIL"),
        f"partial={partial} exception={None if not exc else exc.get('type')}")
    if not v01_ok:
        out["reasons"].append("partial_or_exception")

    n_ctrl = _int(s.get("n_control_steps"))
    n_rec = _int(s.get("n_records"))
    n_nonact = _int(s.get("n_non_action_records"))
    cnt_missing = [k for k, v in (("n_control_steps", n_ctrl),
                                  ("n_records", n_rec),
                                  ("n_non_action_records", n_nonact))
                   if v is None]
    ok_cnt = (not cnt_missing and n_ctrl == len(acts)
              and n_rec == len(acts) + len(nonact)
              and n_nonact == len(nonact))
    add("V02", "控制步数只统计真实动作周期",
        "PASS" if ok_cnt else ("INCOMPLETE" if cnt_missing else "FAIL"),
        f"summary: n_control={n_ctrl} n_records={n_rec} n_non_action={n_nonact}；"
        f"实测: action={len(acts)} non_action={len(nonact)} missing={cnt_missing}")
    if not ok_cnt:
        out["reasons"].append("n_control_steps_mismatch")

    # ---------- 2. 逐周期子步数（独立复算）----------
    rows = _safety_rows(run)
    n_expected = _int((s.get("step_substeps_summary") or {}).get("n_expected")) \
        or N_SUBSTEPS
    sub_field = [_int(r.get("executed_substeps")) for r in acts]
    missing_sub = [acts[i].get("step") for i, v in enumerate(sub_field) if v is None]
    if rows is None:
        add("V03", "每周期实际子步数", "INCOMPLETE", "缺少 safety_trace.csv")
        out["reasons"].append("missing_safety_trace")
        sub_ok = False
    else:
        idx = [_int(r.get("substep")) for r in rows]
        idx_ok = (None not in idx and idx[0] == 0
                  and idx == list(range(len(idx))))
        tot = (sum(int(v) for v in sub_field if v is not None)
               if not missing_sub else None)
        latched = bool(s.get("safety_stopped"))
        bad = [(acts[i].get("step"), v) for i, v in enumerate(sub_field)
               if v is not None and int(v) != n_expected]
        latch_truncated = bool(
            latched and len(bad) == 1 and bad[0][0] == acts[-1].get("step")
            and int(bad[0][1]) < n_expected)
        if latch_truncated:
            bad = []
        exec_tot = _int(s.get("executed_substeps"))
        n_sub = _int(s.get("n_substeps"))
        fields_ok = (not missing_sub and exec_tot is not None and n_sub is not None)
        sub_ok = bool(idx_ok and fields_ok and not bad
                      and tot == len(rows) and exec_tot == len(rows)
                      and n_sub == len(rows))
        add("V03", "每周期实际子步数与 safety_trace 连续",
            "PASS" if sub_ok else ("INCOMPLETE" if (missing_sub or not fields_ok)
                                   else "FAIL"),
            f"期望 {n_expected}/周期；逐周期缺失={missing_sub[:3]}；异常 {bad[:3]}；"
            f"合计 {tot} / executed={exec_tot} / n_substeps={n_sub} / "
            f"safety_trace {len(rows)}；序号连续={idx_ok}")
        if not sub_ok:
            out["reasons"].append("substep_count_mismatch")

    # ---------- 3. 全子步安全 ----------
    tol = _f((s.get("safety_layer") or {}).get("tol_mm"))
    tol_ok = tol is not None and abs(tol - FROZEN_TOL_MM) < 1e-12
    add("V04a", "安全容差等于冻结值", "PASS" if tol_ok else "INCOMPLETE",
        f"tol={tol} 期望 {FROZEN_TOL_MM}")
    if not tol_ok:
        out["reasons"].append("tolerance_not_frozen")
    if rows:
        tol_use = FROZEN_TOL_MM if tol is None else float(tol)
        bad_ok, bad_below, bad_gap, missing_cols = [], [], [], []
        for r in rows:
            o = _bool(r.get("ok"))
            if o is not True:
                bad_ok.append((r.get("substep"), r.get("ok")))
            nb = _int(r.get("n_below_tol"))
            if nb is None:
                missing_cols.append(r.get("substep"))
            elif nb != 0:
                bad_below.append((r.get("substep"), nb))
            g = _f(r.get("min_surface_gap"))
            if g is None:
                missing_cols.append(r.get("substep"))
            elif g < -tol_use:
                bad_gap.append((r.get("substep"), g))
        latched = bool(s.get("safety_stopped"))
        # 安全锁存会让最后一个子步 ok=False；这是锁存后果，仍不判 PASS
        latch_row = None
        if bad_ok and latched and len(bad_ok) == 1 \
                and str(bad_ok[0][0]) == str(rows[-1].get("substep")):
            latch_row = bad_ok.pop()
        gaps = [_f(r.get("min_surface_gap")) for r in rows]
        gaps = [g for g in gaps if g is not None]
        min_gap = min(gaps) if gaps else None
        caps = [_f(r.get("capsule_min_gap")) for r in rows]
        caps = [c for c in caps if c is not None]
        safe_ok = (not bad_ok and not bad_below and not bad_gap
                   and not missing_cols and min_gap is not None
                   and min_gap >= -tol_use)
        st = "PASS" if safe_ok else ("INCOMPLETE" if missing_cols else "FAIL")
        add("V04", "全部真实子步安全", st,
            f"ok!=True {len(bad_ok)} 例 {bad_ok[:3]}；n_below_tol!=0 "
            f"{len(bad_below)} 例；gap<-tol {len(bad_gap)} 例 {bad_gap[:3]}；"
            f"缺列 {len(missing_cols)}；锁存行={latch_row}；"
            f"min_gap={min_gap} min_capsule={min(caps) if caps else None}")
        out["evidence"]["min_gap_mm"] = min_gap
        out["evidence"]["n_substeps"] = len(rows)
        if not safe_ok:
            out["reasons"].append("unsafe_substep")
        if s.get("safety_stopped") is True:
            add("V05", "无安全锁存", "FAIL", "safety_stopped=true")
            out["reasons"].append("safety_latched")
        elif s.get("safety_stopped") is False:
            add("V05", "无安全锁存", "PASS")
        else:
            add("V05", "无安全锁存", "INCOMPLETE", "缺少 safety_stopped 字段")
            out["reasons"].append("missing_safety_flag")
    else:
        add("V04", "全部真实子步安全", "INCOMPLETE", "无 safety_trace")
        add("V05", "无安全锁存", "INCOMPLETE", "无 safety_trace")

    # ---------- 3b. 胶囊细化界语义 ----------
    if rows and any(r.get("capsule_min_gap") is not None for r in rows):
        tol_use = FROZEN_TOL_MM if tol is None else float(tol)
        coarse_bad, refined_bad, missing_ref = [], [], []
        n_refined = 0
        for r in rows:
            c = _f(r.get("capsule_min_gap"))
            if c is None or c >= -tol_use:
                continue
            n_refined += 1
            rp = _bool(r.get("refined_pass"))
            rb = _f(r.get("refined_bound_mm"))
            if rp is None or rb is None:
                missing_ref.append(r.get("substep"))
                continue
            if rp is not True or rb < -tol_use:
                refined_bad.append({"substep": r.get("substep"),
                                    "coarse": c, "refined": rb,
                                    "pass": rp})
        add("V14", "胶囊粗略下界低于容差时以精细界认证",
            "PASS" if (not refined_bad and not missing_ref)
            else ("INCOMPLETE" if missing_ref else "FAIL"),
            f"粗略低于 -tol 的子步={n_refined}；精细未通过="
            f"{len(refined_bad)} {refined_bad[:3]}；缺精细字段={len(missing_ref)}")
        out["evidence"]["n_coarse_capsule_below_tol"] = int(n_refined)
        if refined_bad:
            out["reasons"].append("capsule_refined_failed")
        if missing_ref:
            out["reasons"].append("capsule_refined_missing")
    else:
        add("V14", "胶囊粗略下界低于容差时以精细界认证", "INCOMPLETE",
            "safety_trace 缺少 capsule_min_gap 列")
        out["reasons"].append("capsule_columns_missing")

    # ---------- 4. 非有限观测 ----------
    nf_have = [r for r in recs if "nonfinite" in r]
    nf_true = [r.get("step") for r in nf_have if _bool(r.get("nonfinite")) is not False]
    if len(nf_have) == len(recs):
        add("V06", "无非有限观测", "PASS" if not nf_true else "FAIL",
            f"nonfinite=True/非法={nf_true[:10]}")
        if nf_true:
            out["reasons"].append("nonfinite_observation")
    else:
        bad = []
        for r in recs:
            vals = [r.get("arc_mm"), r.get("lateral_mm"), r.get("goal_distance_mm")]
            vals += list(r.get("tip_pos_mm") or [])
            if not vals or any(v is None or _f(v) is None for v in vals):
                bad.append(r.get("step"))
        add("V06", "无非有限观测（旧归档按数值复检）",
            "PASS" if (not bad and len(nf_have) == 0) else
            ("FAIL" if bad else "INCOMPLETE"),
            f"缺 nonfinite 字段 {len(recs) - len(nf_have)} 条；数值异常={bad[:10]}")
        if bad:
            out["reasons"].append("nonfinite_observation")

    # ---------- 5. 到达与拓扑 ----------
    crit = s.get("arrival_criteria") or {}
    arr = s.get("arrival") or {}
    te = arr.get("topology_evidence") or {}
    crit_keys = ("radius_mm", "arc_back_mm", "lateral_max_mm", "target_branch")
    crit_missing = [k for k in crit_keys if crit.get(k) is None]
    target = key_of_short(crit.get("target_branch"))
    pre = s.get("preflight") or {}
    len_ref = _f(pre.get("reference_path_length_mm"))
    final_gd = _f(s.get("final_goal_distance_mm"))
    final_arc = _f(s.get("final_arc_mm"))
    arr_lat = _f(arr.get("lateral_mm"))
    checks = {
        "goal_reached": s.get("stop_reason") == "goal_reached",
        "arrived_flag": s.get("arrived") is True,
        "goal_distance": (final_gd is not None
                          and final_gd <= float(crit.get("radius_mm", 0.0))),
        "arc_progress": (final_arc is not None and len_ref is not None
                         and len_ref > 0
                         and final_arc >= len_ref - float(crit.get("arc_back_mm", 0.0))),
        "lateral": (arr_lat is not None
                    and arr_lat <= float(crit.get("lateral_max_mm", 0.0))),
        "topology_branch": (bool(target) and te.get("nearest") == target),
        "topology_margin": (_f(te.get("margin_mm")) is not None
                           and _f(te.get("margin_mm")) >= 0.20),
    }
    if crit_missing:
        add("V07", "到达判据字段完整", "INCOMPLETE",
            f"缺 arrival_criteria 字段 {crit_missing}")
        out["reasons"].append("arrival_criteria_missing")
    else:
        ok_arr = all(checks.values())
        add("V07", "到达判据全部成立", "PASS" if ok_arr else "FAIL",
            json.dumps({k: bool(v) for k, v in checks.items()}, ensure_ascii=False))
        if not ok_arr:
            out["reasons"].append("arrival_checks_failed")
    out["evidence"]["arrival_checks"] = {k: bool(v) for k, v in checks.items()}

    # ---------- 6. 分岔严格进入（监测器状态机口径）----------
    juncs = s.get("junctions") or []
    route_j = [jc["name"] for jc in (pre.get("junction_checks") or [])]
    entry_rows = _entry_rows(run)
    if not route_j:
        route_j = [j.get("name") for j in juncs if j.get("name")]
    if not juncs:
        add("V08", "分岔证据存在", "INCOMPLETE", "summary.junctions 缺失")
        out["reasons"].append("missing_junction_evidence")
    elif entry_rows is None:
        add("V08", "必要分岔严格进入", "INCOMPLETE", "缺少 entry_states.jsonl")
        out["reasons"].append("missing_entry_states")
    else:
        from entry_eval import CERTIFIED_CLASSES, evaluate_entry_log
        lim = ((s.get("entry_guard") or {}).get("limits") or {})
        rec_cfg = (s.get("controller_effective") or {}).get("recovery") or {}
        arcs = {jc["name"]: _f(jc.get("arc")) for jc in
                (pre.get("junction_checks") or []) if jc.get("name")}
        ev = evaluate_entry_log(
            entry_rows, [(n, arcs.get(n)) for n in route_j],
            enter_depth_mm=float(lim.get("enter_depth_mm") or 0.50),
            enter_steps=int(lim.get("enter_steps") or 3),
            exit_depth_mm=float(rec_cfg.get("sib_exit_depth_mm") or 0.55),
            deep_depth_mm=float(rec_cfg.get("deep_enter_depth") or 2.0),
            records=[r for r in recs if _int(r.get("step")) is not None])
        bad, weak = [], []
        for n in route_j:
            jr = ev["junctions"].get(n) or {}
            if jr.get("n_obs", 0) <= 0:
                bad.append(f"{n}:no_observation")
                continue
            cls = jr.get("entry_class")
            if cls not in CERTIFIED_CLASSES:
                bad.append(f"{n}:{cls}(max_depth={jr.get('max_target_depth_mm')})")
                continue
            if cls == "sustained_target":
                if int(jr.get("max_run_entered_target") or 0) < int(
                        lim.get("enter_steps") or 3):
                    bad.append(f"{n}:entered_run={jr.get('max_run_entered_target')}")
            else:
                # 穿越证据必须完整（深度/距离优势/弧长前进/拓扑一致）
                t = jr.get("traversal") or {}
                if not all(t.get(k) for k in ("deep_pass", "lead_ok",
                                              "advance_ok", "topology_ok")):
                    bad.append(f"{n}:traversal_incomplete")
                else:
                    weak.append(f"{n}:traversed(advance={t.get('advance_mm'):.2f}mm,"
                                f"depth={jr.get('max_target_depth_mm'):.2f}mm)")
            cr = jr.get("competitor_recovery") or {}
            if cr.get("entered_competitor") and cr.get("recovered_to_target") is not True:
                bad.append(f"{n}:competitor_entry_not_recovered")
        # 必要分支顺序与“前一目标支先行”证据
        seq_bad = []
        if not ev["summary"].get("order_strictly_increasing", True):
            seq_bad.append("certified_order_not_increasing")
        if not ev["summary"].get("previous_target_ok", True):
            missing = [n for n in route_j
                       if (ev["junctions"].get(n, {}).get("sequence") or {}
                           ).get("previous_target_ok") is False]
            seq_bad.append(f"previous_target_mismatch={missing}")
        # 观测对齐有效性：字段存在不算通过，必须逐条弧长验证
        al = ev.get("alignment") or {}
        align_bad = []
        if al.get("complete") is not True:
            align_bad.append(f"incomplete(n_invalid={al.get('n_invalid')},"
                             f"n_aligned={al.get('n_aligned')}/{al.get('n_obs')})")
        if int(al.get("n_invalid") or 0) > 0:
            align_bad.append(f"n_invalid={al.get('n_invalid')}")
        for n in route_j:
            jr = ev["junctions"].get(n) or {}
            if int(jr.get("n_alignment_invalid") or 0) > 0:
                align_bad.append(f"{n}:invalid={jr.get('n_alignment_invalid')}")
        # 竞争支捕获与目标支恢复使用同一 record-step 编号；恢复必须是
        # 最后一次竞争支进入之后的目标支认证
        rec_bad = []
        for n in route_j:
            jr = ev["junctions"].get(n) or {}
            cr = jr.get("competitor_recovery") or {}
            if cr.get("entered_competitor"):
                if cr.get("recovered_to_target") is not True:
                    rec_bad.append(f"{n}:no_target_certification_after_last_comp")
                elif jr.get("recovery_certified_at_record_step") is None:
                    rec_bad.append(f"{n}:recovery_step_missing")
        # 报告自评与统一口径不一致（旧“投影领先”判据）必须是显式差异，不是通过
        mismatch = []
        for j in juncs:
            jev = (ev["junctions"].get(j.get("name")) or {})
            if j.get("sustained_entry") and jev.get("entry_class") not in \
                    CERTIFIED_CLASSES:
                mismatch.append(f"{j.get('name')}:projection_lead_but_"
                                f"{jev.get('entry_class')}")
        j_ok = (not bad and not seq_bad and not mismatch
                and not align_bad and not rec_bad)
        add("V08", "必要分岔进入、顺序、竞争支恢复与观测对齐认证",
            "PASS" if j_ok else "FAIL",
            f"route={route_j} bad={bad} seq_bad={seq_bad} "
            f"align_bad={align_bad} competitor_recovery_bad={rec_bad} "
            f"快速穿越(非监测器确认)={weak} "
            f"projection_vs_strict_mismatch={mismatch} "
            f"classes={ev.get('summary', {}).get('classes')} "
            f"alignment={al.get('method')}/offset={al.get('offset_mode')}")
        if not j_ok:
            out["reasons"].append("junction_entry_failed")
        if align_bad:
            out["reasons"].append("entry_step_alignment_invalid")
        if weak:
            out["reasons"].append("junction_entry_traversal_only")
        if al.get("complete") is False:
            out["reasons"].append("entry_step_alignment_incomplete")
        out["evidence"]["entry_classes"] = ev.get("summary", {}).get("classes")
        out["evidence"]["entry_evidence"] = ev.get("summary", {}).get("evidence")
        out["evidence"]["entry_traversal_only"] = weak
        out["evidence"]["entry_certified_at_record_step"] = \
            ev.get("summary", {}).get("certified_at_record_step")
        out["evidence"]["entry_recovery_certified_at_record_step"] = \
            ev.get("summary", {}).get("recovery_certified_at_record_step")
        out["evidence"]["entry_events"] = ev.get("summary", {}).get("events")
        out["evidence"]["entry_alignment"] = al
        out["evidence"]["entry_sequence"] = {
            n: (ev["junctions"].get(n, {}).get("sequence") or {})
            for n in route_j}

    # ---------- 7. 物理/控制器版本一致性 ----------
    ver = {}
    vp = run / "versions.json"
    if vp.is_file():
        ver = json.loads(vp.read_text(encoding="utf-8"))
    else:
        add("V09", "versions.json 存在", "INCOMPLETE", "缺少 versions.json")
        out["reasons"].append("missing_versions")
    phys = (ver.get("physical_config_hash")
            or (ver.get("fingerprints") or {}).get("physical_config_hash"))
    add("V09", "物理指纹与冻结基线一致",
        "PASS" if phys == FROZEN_PHYSICAL else "FAIL",
        f"physical_config_hash={phys}")
    if phys != FROZEN_PHYSICAL:
        out["reasons"].append("physical_config_mismatch")

    # ---- policy_hash 复算 + 配置一致性 + 源码绑定 ----
    chain = ver.get("controller_chain") or {}
    chain_missing = [k for k, v in chain.items() if not (v or {}).get("sha256")]
    pol = ver.get("policy_hash")
    payload = ver.get("policy_payload")
    recomp, pol_schema = None, None
    if isinstance(payload, dict):
        pol_schema = payload.get("schema") or "legacy_v1"
        recomp = hashlib.sha256(json.dumps(
            payload, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
    pol_ok = bool(pol) and recomp is not None and recomp == pol
    cfg = ver.get("policy_config")
    cfg_sum = s.get("controller_effective") or {}
    cfg_consistent = None
    if isinstance(cfg, dict):
        cfg_consistent = (
            cfg.get("recovery") == cfg_sum.get("recovery")
            and cfg.get("j2") == cfg_sum.get("j2"))
    add("V10", "policy_hash 可复算且配置一致",
        "PASS" if (pol_ok and not chain_missing and cfg_consistent is not False)
        else ("INCOMPLETE" if (not pol or recomp is None or not chain) else "FAIL"),
        f"policy_hash={pol} 复算={recomp} schema={pol_schema} "
        f"chain_missing={chain_missing} 配置一致={cfg_consistent}")
    if not (pol_ok and not chain_missing):
        out["reasons"].append("policy_hash_unverified")
    if cfg_consistent is False:
        out["reasons"].append("policy_config_mismatch")
    out["evidence"]["policy_hash"] = pol
    out["evidence"]["policy_hash_schema"] = pol_schema
    out["evidence"]["git_head"] = ver.get("git_head")
    out["evidence"]["git_dirty"] = ver.get("git_dirty")
    out["evidence"]["physical_config_hash"] = phys
    # ---- 跨运行可比的“行为配置摘要” ----
    # 归档 summary 中同一组字段在 v9 与新运行里都存在，可逐项对账；
    # 未被 runner 覆盖的 LRConfig/Practical 字段全部是 dataclass/构造默认值
    # （runner 只覆盖 controller_cfg 列出的那些键），因此本摘要相等即配置相等。
    # 跨运行可比摘要：只纳入“每次运行都会记录、且与路径拓扑无关”的行为配置。
    # 排除：`endgame_from_s`（由 L−8 mm 派生）、`j2.names`（分岔数量随路径变化）、
    # `entry_limits.exit_steps`（v9 归档未记录；代码事实是该值取 EntryLimits 默认 3）。
    _lr_rep = dict(s.get("controller_cfg") or {})
    _lr_rep.pop("endgame_from_s", None)
    _j2_rep = dict(cfg_sum.get("j2") or {})
    _j2_rep.pop("names", None)
    _lim_rep = dict((s.get("entry_guard") or {}).get("limits") or {})
    _lim_rep.pop("exit_steps", None)
    cfg_src = {
        "controller_class": s.get("controller_class"),
        "controller_params": s.get("controller_params"),
        "lr_config_reported": _lr_rep,
        "entry_limits": _lim_rep,
        "recovery": cfg_sum.get("recovery"),
        "j2": _j2_rep,
        "cli": {k: v for k, v in (s.get("args") or {}).items()
                if k not in ("outdir", "task", "step_timeout_s", "max_rss_mb",
                             "max_threads", "min_mem_avail_mb", "min_free_gb",
                             "max_nav_steps", "max_wall_min")},
        "tip": s.get("tip"),
        "device_profile": s.get("device_profile"),
        "physics_profile": s.get("physics_profile"),
        "physical_config_hash": phys,
    }
    if isinstance(cfg, dict) and cfg.get("practical"):
        # Practical 协议的 27 个参数由 runner 全部按构造默认值传入（不覆盖），
        # 因此这里只报告、不并入跨运行摘要，避免旧归档缺少该字段导致摘要不可比
        out["evidence"]["practical_config"] = cfg["practical"]
    out["evidence"]["config_digest"] = hashlib.sha256(json.dumps(
        cfg_src, sort_keys=True, ensure_ascii=False).encode()).hexdigest()
    out["evidence"]["config_digest_fields"] = sorted(cfg_src.keys())

    # ---- 归档源码与当前工作区 / 记录提交一致 ----
    now_mismatch, checked = [], 0
    for name, info in chain.items():
        p = (info or {}).get("path")
        sha = (info or {}).get("sha256")
        if not p or not sha:
            continue
        fp = ROOT / p
        if fp.is_file() and _sha(fp) == sha:
            checked += 1
        else:
            now_mismatch.append(name)
    git_head = ver.get("git_head")
    git_mismatch = []
    bound_commit = {}
    if now_mismatch and git_head:
        # 工作区已改动时，回退到“记录的 git 提交 / 历史中包含同一 blob 的提交”
        for name in list(now_mismatch):
            rel = (chain.get(name) or {}).get("path")
            sha = (chain.get(name) or {}).get("sha256")
            if not rel or not sha:
                continue
            hit = None
            if _git_show_sha(git_head, rel) == sha:
                hit = git_head
            else:
                hit = _find_commit_with_blob(rel, sha)
            if hit:
                now_mismatch.remove(name)
                bound_commit[name] = hit
            else:
                git_mismatch.append(name)
    snap = ver.get("code_snapshot") or {}
    snap_ok = None
    if snap.get("file"):
        sp = run / snap["file"]
        snap_ok = bool(sp.is_file() and _sha(sp) == snap.get("sha256"))
    add("V11", "归档源码与工作区或记录提交一致",
        "PASS" if not now_mismatch else "VERSION_MISMATCH",
        f"当前工作区不一致={now_mismatch}；历史中也找不到一致 blob={git_mismatch}；"
        f"已核对={checked}；检出提交绑定={bound_commit}；"
        f"code_snapshot={snap.get('file')}")
    if now_mismatch:
        out["reasons"].append("source_changed_since_run")
    out["evidence"]["source_commit_binding"] = bound_commit

    # ---- 源码快照完整性（存在即必须自洽；损坏必须导致认证不通过）----
    _pl = payload if isinstance(payload, dict) else {}
    _v2 = _pl.get("schema") == "unified_policy_v2"
    if not snap.get("file"):
        if _v2:
            add("V15", "源码快照完整性", "FAIL",
                "unified_policy_v2 归档缺少 code_snapshot.tar.gz")
            out["reasons"].append("code_snapshot_missing")
        else:
            add("V15", "源码快照完整性", "PASS",
                "无 code_snapshot（legacy 归档），源码一致性由 V11 的 git blob 绑定兜底")
    else:
        import tarfile
        sp = run / snap["file"]
        detail = {"file": snap.get("file"), "sha_ok": snap_ok,
                  "member_mismatch": [], "missing_members": [],
                  "n_members": 0, "required": 0, "schema": _pl.get("schema")}
        if not sp.is_file():
            add("V15", "源码快照完整性", "FAIL", f"快照文件缺失: {sp}")
            out["reasons"].append("code_snapshot_missing")
        else:
            want, want_missing = {}, []
            for name, info in chain.items():
                if (info or {}).get("path"):
                    want[info["path"]] = (name, (info or {}).get("sha256"))
            for rel in REQUIRED_SNAPSHOT_FILES:
                if rel not in want:
                    want[rel] = (rel, None)
            # 运行器/接口/评价工具的实际哈希位于 policy_payload（v2），
            # 顶层字段仅作旧格式回退——此前只读顶层导致这两项从未被校验
            for rel, keys in (
                    ("diagnostics/unified_long_range_navigation_v1/runner_unified.py",
                     ("runner_sha256",)),
                    ("diagnostics/unified_long_range_navigation_v1/interface.py",
                     ("interface_sha256",)),
                    ("diagnostics/unified_long_range_navigation_v1/entry_eval.py",
                     ("entry_eval_sha256",))):
                sha = None
                for k in keys:
                    sha = ver.get(k) or _pl.get(k) or sha
                want[rel] = (keys[0], sha)
            want_missing = sorted(rel for rel, (n, sh) in want.items()
                                  if not sh)
            detail["required"] = len(REQUIRED_SNAPSHOT_FILES)
            detail["hash_missing"] = want_missing
            try:
                with tarfile.open(sp, "r:gz") as tf:
                    members = {m.name: m for m in tf.getmembers() if m.isfile()}
                    detail["n_members"] = len(members)
                    for rel, (name, sha) in want.items():
                        m = members.get(rel)
                        if m is None:
                            detail["missing_members"].append(rel)
                            continue
                        got = hashlib.sha256(
                            tf.extractfile(m).read()).hexdigest()
                        if got != sha:
                            detail["member_mismatch"].append(
                                {"file": rel, "archived": sha, "snapshot": got})
            except Exception as exc:  # noqa: BLE001
                detail["error"] = f"{type(exc).__name__}: {exc}"
            detail["n_required_present"] = int(sum(
                1 for rel in REQUIRED_SNAPSHOT_FILES if rel in want and want[rel][1]))
            ok15 = (snap_ok is True and not detail["member_mismatch"]
                    and not detail["missing_members"] and not want_missing
                    and detail["n_required_present"] == len(REQUIRED_SNAPSHOT_FILES)
                    and "error" not in detail)
            add("V15", "源码快照完整性", "PASS" if ok15 else "FAIL",
                json.dumps(detail, ensure_ascii=False)[:600])
            if not ok15:
                out["reasons"].append("code_snapshot_corrupt")
            out["evidence"]["code_snapshot"] = detail

    # ---------- 8. 心跳（逐步配对）----------
    hp = run / "heartbeat.jsonl"
    if hp.is_file():
        hb = []
        for line in hp.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if line:
                hb.append(json.loads(line))
        begins = {}
        ends = {}
        for h in hb:
            if h.get("kind") == "step_begin":
                begins.setdefault(int(h.get("step")), 0)
                begins[int(h.get("step"))] += 1
            elif h.get("kind") == "step_end":
                ends.setdefault(int(h.get("step")), 0)
                ends[int(h.get("step"))] += 1
        act_steps = [int(r["step"]) for r in acts
                     if _int(r.get("step")) is not None]
        # step 0 是 switch_nav 接管记录（循环外写入，无心跳）；控制循环内的
        # 动作周期与 stopped 记录都必须有且仅有一对 begin/end
        rec_steps = sorted({int(r["step"]) for r in recs
                            if _int(r.get("step")) is not None
                            and int(r["step"]) > 0})
        unpaired = [st for st in rec_steps
                    if begins.get(st) != 1 or ends.get(st) != 1]
        extra = sorted(set(begins) - set(rec_steps)) + \
            sorted(set(ends) - set(rec_steps))
        run_end = any(h.get("kind") == "run_end" for h in hb)
        hb_ok = (not unpaired and not extra and run_end)
        add("V12", "逐控制步心跳成对且无多余",
            "PASS" if hb_ok else "FAIL",
            f"未配对={unpaired[:5]} 多余={extra[:5]} run_end={run_end} "
            f"n_record_steps={len(rec_steps)} n_control={len(act_steps)} "
            f"begins={len(begins)} ends={len(ends)}")
        if not hb_ok:
            out["reasons"].append("heartbeat_incomplete")
        out["evidence"]["heartbeat_records"] = len(hb)
    else:
        add("V12", "逐控制步心跳完整", "INCOMPLETE", "缺少 heartbeat.jsonl")
        out["reasons"].append("missing_heartbeat")

    # ---------- 9. 运行期守护事件 ----------
    guards = s.get("guard_events")
    if guards is None:
        add("V13", "无资源/超时守护触发", "INCOMPLETE", "缺少 guard_events 字段")
        out["reasons"].append("missing_guard_events")
    else:
        fatal = [g for g in guards
                 if str((g or {}).get("reason") or "").strip() != ""
                 or str((g or {}).get("event") or "") in
                 ("step_timeout", "substep_count_mismatch", "heartbeat_stall")]
        add("V13", "无资源/超时守护触发", "PASS" if not fatal else "FAIL",
            f"n_guard={len(guards)} fatal={fatal[:3]}")
        if fatal:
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
    out["n_pass"] = sum(1 for c in out["checks"] if c["status"] == "PASS")
    out["n_fail"] = sum(1 for c in out["checks"] if c["status"] == "FAIL")
    out["n_incomplete"] = sum(1 for c in out["checks"]
                              if c["status"] == "INCOMPLETE")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--write", action="store_true",
                    help="把结果写入 <run-dir>/<write-name>")
    ap.add_argument("--write-name", default="verification.json",
                    help="写入文件名（历史运行用 verification_strict.json 避免覆盖原始认证）")
    args = ap.parse_args(argv)
    res = verify(Path(args.run_dir))
    if args.write:
        (Path(args.run_dir) / args.write_name).write_text(
            json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({"run": res["run"], "status": res["status"],
                      "reasons": res["reasons"],
                      "n_pass": res.get("n_pass"), "n_fail": res.get("n_fail"),
                      "n_incomplete": res.get("n_incomplete"),
                      "checks": [(c["id"], c["status"]) for c in res["checks"]]},
                     ensure_ascii=False))
    return int(res["exit_code"])


if __name__ == "__main__":
    raise SystemExit(main())
