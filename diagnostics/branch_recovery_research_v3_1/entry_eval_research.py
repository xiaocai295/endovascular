"""分岔进入的统一评价（只读，不参与控制决策）。

问题
----
同一份运行里曾同时存在两套“进入”口径：

1. runner `_junction_report` 的**投影领先**判据：最近分支距离
   `d_target <= d_sibling - 0.15 mm` 连续 3 步；
2. `JunctionEntryMonitor` 的**严格进入**判据：目标支走廊内
   （`target_inside`）且局部进入深度 `>= enter_depth_mm` 连续
   `enter_steps` 步（带滞回），状态机输出 `entered_target`。

两者不等价。真实反例：`final_b131_v8` 的 J3 有 219 条分岔观测、216 条
`transition`，`entered_target=0`、`target_inside=0`、最大目标深度仅 0.999 mm，
但投影领先判据在 0.1588 mm 处给出“持续进入”。因此投影判据只能描述
“尖端更靠近目标支”，不能作为“已进入目标支”的认证。

进入分级（六级）
----------------
- `sustained_target`：状态机至少一次确认 `entered_target`；
- `traversed_target`：状态机因**帧率滞回**未确认，但存在完整穿越证据：
  目标支深度 ≥ `deep_depth_mm`（默认 2.0，即控制器既有 `deep_enter_depth`）、
  同帧离目标支比任何竞争支近 ≥`lead_mm`、沿参考越过分岔
  ≥`traversal_min_advance_mm`、**当步拓扑归属为目标支**（拓扑证据缺失即不通过）；
- `competitor_only`：只确认过 `entered_competitor`；
- `shallow_target`：深度越过 `enter_depth_mm`，但既未确认进入也未达穿越深度；
- `transition_only`：只在分岔窗口内停留；
- `no_observation`：无监测观测。

步号口径（2026-12-10 修正）
--------------------------
`JunctionEntryMonitor` 记录的 `step` 是控制器内部计数（从 -1 起、每次
`ctrl.step` 加一），而 `run_nav.json` 的 `step` 是 runner 控制步。两者相差
1（滚转标定步会再多差 1），实测 branch_75 有 272/276 条观测满足
`record_step = entry_step + 1`。因此本模块统一以**物理状态**对齐：

- 新运行：runner 在观测里写入 `control_step`（真实控制步），直接采用；
- 历史运行：用参考弧长 `s_w` 与 `records.arc_mm` 做单调精确匹配
  （容差 `ALIGN_TOL_MM`），得到 `control_step`；
- 对齐不完整时如实报告 `alignment.complete=False`，且不把缺失拓扑当成通过。
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Optional

SCHEMA = "junction_entry_eval_research_v3"

# 研究版离线认证修复（任务 §4）：
# - E1 三帧确认时间戳：认证时间取**第 enter_steps 帧**，不是第一帧；
# - E2 最后一次竞争支捕获后的目标支重进入：不得用整条轨迹的首次认证；
# - E3 逐步正向材料进给：恢复窗口内每一步 feed>0.05 且 ds>0，禁止用净和掩盖负步；
# - E4 竞争支观测完整性：任一帧缺竞争支或深度非有限，不得认证退出/清空。
# - V3-D37：进入事件与持续恢复分离（sustained_progress），进入不自动等于恢复成功。
RESEARCH_EVAL_FIXES = ("E1_confirmation_timestamp", "E2_reentry_after_last",
                       "E3_stepwise_positive_feed",
                       "E4_competitor_observation_complete",
                       "V3_D37_sustained_progress_separate")

ENTRY_CLASSES = ("sustained_target", "traversed_target", "competitor_only",
                 "shallow_target", "transition_only", "no_observation")

# 可被认证为“已进入目标支”的类别（其余为未进入）
CERTIFIED_CLASSES = ("sustained_target", "traversed_target")

ALIGN_TOL_MM = 1e-6
# 严格事件判据（本轮修正）：退出需多帧且拓扑一致；推进恢复需正向进给
EXIT_CONFIRM_FRAMES = 3
RESUME_WIN = 3
RESUME_MIN_FEED_MM = 0.15
RESUME_MIN_ADVANCE_MM = 0.20
RESUME_MIN_TRANSMISSION = 0.30
PROBE_MIN_FEED_MM = 0.05


def _finite(x) -> Optional[float]:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if v == v and abs(v) != float("inf") else None


def _max_run(flags: Iterable[bool]) -> int:
    best = cur = 0
    for f in flags:
        cur = cur + 1 if f else 0
        best = max(best, cur)
    return best


def _comp_depths(obs: Dict) -> List[Optional[float]]:
    comps = obs.get("competitors") or {}
    return [_finite(v.get("depth_mm")) for v in comps.values()]


def _comp_distances(obs: Dict) -> List[Optional[float]]:
    comps = obs.get("competitors") or {}
    return [_finite(v.get("d_mm")) for v in comps.values()]


def _records_by_step(records) -> Dict[int, Dict]:
    out = {}
    for r in records or []:
        st = _finite(r.get("step"))
        if st is not None and int(st) >= 0:
            out[int(st)] = r
    return out


def align_control_steps(entry_rows: List[Dict], records,
                        tol_mm: float = ALIGN_TOL_MM) -> Dict:
    """把监测观测按**物理状态**对齐到 run_nav 记录步，并给出四种编号。

    语义（2026-12-10 修正）
    ----------------------
    - `decision_step`：做出该决策的控制步 s（观测在**执行动作前**采样）；
    - `observation_id_before`：采样时刻已执行的物理子步数（= 记录 s−1 的累计子步）；
    - `observation_id_after`：执行动作 s 之后的累计子步数；
    - `aligned_record_step`：与该观测状态**弧长精确匹配**的 run_nav 记录步，
      即 s−1（后执行状态）。

    关键：声明字段只作为候选，**必须**用 `s_w` 与 `records[*].arc_mm` 在
    容差内验证；验证失败计入 `n_invalid`，不得因字段存在而认证。
    实测 branch_116：269 条观测中 266 条与 `control_step` 不一致、
    269 条与 `control_step−1` 一致；branch_22 为 295/297 与 297/297。
    """
    recs = _records_by_step(records)
    steps = sorted(recs)
    arc = {s: _finite(recs[s].get("arc_mm")) for s in steps}
    cum, tot = {}, 0
    for s in steps:
        ex = _finite(recs[s].get("executed_substeps"))
        tot += int(ex) if ex is not None else 0
        cum[s] = tot
    info = {"n_obs": len(entry_rows), "n_aligned": 0, "n_invalid": 0,
            "n_unmatched": 0, "offset_mode": None, "complete": False,
            "tol_mm": float(tol_mm), "method": None,
            "n_declared_decision": 0, "n_declared_control": 0,
            "expected_offset": -1}
    offsets: Dict[int, int] = {}
    cursor = 0

    def _arc_hit(s_w, start=0):
        if s_w is None:
            return None, start
        i = start
        while i < len(steps):
            a = arc[steps[i]]
            if a is not None and abs(a - s_w) <= tol_mm:
                return steps[i], i
            if a is not None and a > s_w + tol_mm:
                return None, i
            i += 1
        return None, i

    for o in entry_rows:
        s_w = _finite(o.get("s_w"))
        dec = _finite(o.get("decision_step"))
        ctl = _finite(o.get("control_step"))
        if dec is not None:
            info["n_declared_decision"] += 1
        if ctl is not None:
            info["n_declared_control"] += 1
        declared = int(dec) if dec is not None else (
            int(ctl) if ctl is not None else None)
        hit, method = None, None
        oid = _finite(o.get("observation_id_before"))
        if oid is not None:
            # 优先：真实物理子步编号 → 唯一对应“已执行子步数 == oid”的记录
            cands = [st for st in steps if cum.get(st) == int(oid)]
            for cand in cands:
                r = recs.get(cand)
                a = _finite(r.get("arc_mm")) if r else None
                if a is not None and s_w is not None and abs(a - s_w) <= tol_mm:
                    hit, method = cand, "substep_id_validated"
                    break
            if hit is None:
                # 子步编号存在但无法与任何记录的状态一致 → 明确判无效
                info["n_unmatched"] += 1
                info["n_invalid"] += 1
                o["alignment_valid"] = False
                o["alignment_method"] = "substep_id_mismatch"
                continue
        if hit is None and declared is not None:
            # 观测在动作执行前采样 → 对应 decision_step−1 的后执行状态
            for cand, m in ((declared - 1, "declared_decision_minus_1"),
                            (declared, "declared_decision")):
                r = recs.get(cand)
                a = _finite(r.get("arc_mm")) if r else None
                if a is not None and s_w is not None and abs(a - s_w) <= tol_mm:
                    hit, method = cand, m
                    break
        if hit is None:
            hit, cursor = _arc_hit(s_w, cursor)
            method = "arc_state_monotone"
        if hit is None:
            info["n_unmatched"] += 1
            info["n_invalid"] += 1
            o["alignment_valid"] = False
            continue
        cb = int(cum.get(hit, 0))
        ca = int(cum.get(hit + 1, cb))
        bad_id = []
        if oid is not None and int(oid) != cb:
            bad_id.append(f"before {int(oid)}!={cb}")
        oid_after = _finite(o.get("observation_id_after"))
        if oid_after is not None and int(oid_after) != ca:
            bad_id.append(f"after {int(oid_after)}!={ca}")
        o["decision_step"] = declared
        o["aligned_record_step"] = int(hit)
        o["observation_id_before"] = cb
        o["observation_id_after"] = ca
        o["alignment_method"] = method
        if bad_id:
            o["alignment_valid"] = False
            o["alignment_id_mismatch"] = "; ".join(bad_id)
            info["n_unmatched"] += 1
            info["n_invalid"] += 1
            continue
        o["alignment_valid"] = True
        if declared is not None:
            offsets[int(hit) - declared] = offsets.get(int(hit) - declared, 0) + 1
        info["n_aligned"] += 1
        if method == "arc_state_monotone":
            cursor = steps.index(hit) + 1
    if offsets:
        info["offset_mode"] = max(offsets.items(), key=lambda kv: kv[1])[0]
    info["complete"] = bool(entry_rows) and info["n_invalid"] == 0 \
        and info["n_aligned"] == info["n_obs"]
    info["method"] = ("declared_validated"
                      if (info["n_declared_decision"] + info["n_declared_control"]
                          == info["n_obs"] and info["n_obs"] > 0)
                      else "mixed_validated")
    return info


def evaluate_entry_log(entry_log: List[Dict], junctions,
                       enter_depth_mm: float = 0.50, enter_steps: int = 3,
                       exit_depth_mm: float = 0.40,
                       recovery_window: int = 40,
                       deep_depth_mm: float = 2.0,
                       traversal_min_advance_mm: float = 1.0,
                       lead_mm: float = 0.05,
                       records: Optional[List[Dict]] = None) -> Dict:
    """按分岔汇总监测观测，输出统一进入分级、顺序证据与退出后恢复情况。"""
    names, arcs = [], {}
    for j in junctions:
        if isinstance(j, (tuple, list)) and len(j) >= 2:
            names.append(j[0])
            arcs[j[0]] = _finite(j[1])
        else:
            names.append(str(j))
    recs = _records_by_step(records)
    rows_all = [dict(o) for o in (entry_log or [])]
    align = align_control_steps(rows_all, records)
    nearest_at = {s: (r.get("branch") or {}).get("nearest")
                  for s, r in recs.items()}

    by: Dict[str, List[Dict]] = {n: [] for n in names}
    for obs in rows_all:
        n = obs.get("junction")
        if n in by:
            by[n].append(obs)

    out = {"schema": SCHEMA,
           "alignment": align,
           "criteria": {
               "enter_depth_mm": float(enter_depth_mm),
               "enter_steps": int(enter_steps),
               "exit_depth_mm": float(exit_depth_mm),
               "deep_depth_mm": float(deep_depth_mm),
               "traversal_min_advance_mm": float(traversal_min_advance_mm),
               "traversal_lead_mm": float(lead_mm),
               "strict_source": "JunctionEntryMonitor.state == entered_target",
               "traversal_rule": ("depth_target_mm >= deep_depth_mm 且同帧离目标支"
                                  "比任何竞争支近 >= lead_mm 且弧长越过分岔 "
                                  ">= traversal_min_advance_mm 且当步拓扑归属为目标支"),
               "topology_rule": "拓扑证据缺失（无 records 或未对齐）时不得以穿越证据认证",
               "shallow_rule": "depth_target_mm >= enter_depth_mm 但既未确认 entered_target 也未达到穿越深度",
               "projection_lead_rule": "runner 旧判据 lead>=0.15mm x3（仅描述投影，不作进入认证）",
               "competitor_rule": "进入竞争支本身不算失败；必须记录其后是否退出并最终认证目标支",
               "research_fixes": list(RESEARCH_EVAL_FIXES),
               "confirmation_timestamp_rule": (
                   "E1：sustained_target 的 certified_at_* 取连续 enter_steps 帧的"
                   "最后一帧；exit_confirmed_* 取连续 EXIT_CONFIRM_FRAMES 帧的最后一帧"),
               "reentry_rule": ("E2：reenter_record_step 必须晚于最后一次"
                                "entered_competitor 的记录步，整条轨迹的首次认证无效"),
               "resume_rule": ("E3：恢复窗口内每一步必须 v>0.05、feed>0.05、ds>0，"
                               "再检查累计量与传递率"),
               "observation_completeness_rule": (
                   "E4：退出候选/确认帧必须包含全部竞争支且深度有限，"
                   "缺失即不认证"),
           },
           "junctions": {}}

    def _key(o):
        # 时序必须按监测器内部计数（单调），不能用对齐后的 record step：
        # 尖端在口部振荡时 record step 会非单调，排序会打乱事件顺序
        st = o.get("step")
        return (int(st) if st is not None else 10 ** 9, 0)

    for name in names:
        rows = sorted(by[name], key=_key)
        rec = {"junction": name, "n_obs": len(rows),
               "target": None, "arc_mm": arcs.get(name),
               "n_approach": 0, "n_transition": 0, "n_entered_target": 0,
               "n_entered_competitor": 0,
               "first_step": None, "last_step": None,
               "first_record_step": None, "last_record_step": None,
               "first_decision_step": None, "last_decision_step": None,
               "first_transition_step": None,
               "first_entered_target_step": None,
               "first_entered_target_record_step": None,
               "first_entered_competitor_step": None,
               "last_entered_competitor_step": None,
               "last_entered_competitor_record_step": None,
               "max_target_depth_mm": None, "max_competitor_depth_mm": None,
               "n_target_inside": 0, "n_depth_ge_enter": 0,
               "max_run_target_inside_depth": 0,
               "max_run_depth_ge_enter": 0,
               "max_run_entered_target": 0,
               "n_alignment_invalid": 0,
               "entry_class": "no_observation",
               "entry_evidence": None,
               "certified": False,
               "certified_at_step": None,
               "certified_at_record_step": None,
               "recovery_certified_at_record_step": None,
               "events": None,
               "traversal": None,
               "exit_recovery": None,
               "competitor_recovery": None,
               "sequence": {"order_index": None, "previous_target_ok": None}}
        if not rows:
            out["junctions"][name] = rec
            continue
        cs = [o.get("aligned_record_step") for o in rows]
        rec["target"] = rows[0].get("target")
        rec["first_step"] = int(rows[0]["step"])
        rec["last_step"] = int(rows[-1]["step"])
        rec["n_alignment_invalid"] = int(sum(
            1 for o in rows if o.get("alignment_valid") is not True))
        if cs[0] is not None:
            rec["first_record_step"] = int(cs[0])
            rec["last_record_step"] = int(cs[-1])
        ds = [o.get("decision_step") for o in rows if o.get("decision_step") is not None]
        if ds:
            rec["first_decision_step"] = int(min(ds))
            rec["last_decision_step"] = int(max(ds))
        depth = [_finite(o.get("depth_target_mm")) for o in rows]
        inside = [bool(o.get("target_inside")) for o in rows]
        states = [str(o.get("state") or "") for o in rows]
        comp_names = set()
        for o in rows:
            comp_names |= set((o.get("competitors") or {}).keys())

        def _comp_complete(o) -> bool:
            comps = o.get("competitors") or {}
            if not comp_names.issubset(set(comps.keys())):
                return False
            return all(_finite(v.get("depth_mm")) is not None
                       for v in comps.values())

        comp_max = [
            (max([v for v in _comp_depths(o) if v is not None], default=None)
             if _comp_complete(o) else None)
            for i, o in enumerate(rows)]
        for i, o in enumerate(rows):
            stt = states[i]
            rstep = o.get("aligned_record_step")
            if stt == "approach":
                rec["n_approach"] += 1
            elif stt == "transition":
                rec["n_transition"] += 1
                if rec["first_transition_step"] is None:
                    rec["first_transition_step"] = int(o["step"])
            elif stt == "entered_target":
                rec["n_entered_target"] += 1
                if rec["first_entered_target_step"] is None:
                    rec["first_entered_target_step"] = int(o["step"])
                if rec["first_entered_target_record_step"] is None \
                        and rstep is not None:
                    rec["first_entered_target_record_step"] = int(rstep)
            elif stt == "entered_competitor":
                rec["n_entered_competitor"] += 1
                if rec["first_entered_competitor_step"] is None:
                    rec["first_entered_competitor_step"] = int(o["step"])
                rec["last_entered_competitor_step"] = int(o["step"])
                if rstep is not None:
                    rec["last_entered_competitor_record_step"] = int(rstep)
            if inside[i]:
                rec["n_target_inside"] += 1
            d = depth[i]
            if d is not None and d >= float(enter_depth_mm):
                rec["n_depth_ge_enter"] += 1
        known_d = [d for d in depth if d is not None]
        rec["max_target_depth_mm"] = max(known_d) if known_d else None
        known_c = [c for c in comp_max if c is not None]
        rec["max_competitor_depth_mm"] = max(known_c) if known_c else None
        rec["max_run_target_inside_depth"] = _max_run(
            bool(inside[i] and depth[i] is not None
                 and depth[i] >= float(enter_depth_mm))
            for i in range(len(rows)))
        rec["max_run_depth_ge_enter"] = _max_run(
            bool(depth[i] is not None and depth[i] >= float(enter_depth_mm))
            for i in range(len(rows)))
        rec["max_run_entered_target"] = _max_run(states[i] == "entered_target"
                                                 for i in range(len(rows)))

        # ---- 穿越证据（快速穿越；拓扑缺失即不通过）----
        trav = {"deep_depth_mm": float(deep_depth_mm),
                "min_advance_mm": float(traversal_min_advance_mm),
                "lead_mm": float(lead_mm), "deep_pass": False,
                "lead_ok": False, "advance_mm": None,
                "nearest_at_max_depth": None, "advance_ok": False,
                "topology_ok": False, "decision_step": None,
                "record_step": None, "step_at_max_depth": None,
                "d_target_at_max_depth_mm": None,
                "competitor_min_d_at_max_depth_mm": None}
        imax = None
        for i in range(len(rows)):
            if depth[i] is None:
                continue
            if imax is None or depth[i] > depth[imax]:
                imax = i
        if imax is not None:
            o = rows[imax]
            stp = int(o["step"])
            trav["step_at_max_depth"] = stp
            trav["decision_step"] = o.get("decision_step")
            trav["record_step"] = o.get("aligned_record_step")
            dmax = depth[imax]
            comp_d = [v for v in _comp_distances(o) if v is not None]
            cmin = min(comp_d) if comp_d else None
            trav["d_target_at_max_depth_mm"] = _finite(o.get("d_target_mm"))
            trav["competitor_min_d_at_max_depth_mm"] = cmin
            rstep = o.get("aligned_record_step")
            trav["nearest_at_max_depth"] = (
                None if rstep is None else nearest_at.get(int(rstep)))
            trav["deep_pass"] = bool(dmax is not None
                                     and dmax >= float(deep_depth_mm))
            dT = trav["d_target_at_max_depth_mm"]
            trav["lead_ok"] = bool(
                dT is not None and cmin is not None
                and dT <= cmin - float(lead_mm))
            arc = arcs.get(name)
            s_w = _finite(o.get("s_w"))
            if arc is not None and s_w is not None:
                trav["advance_mm"] = float(s_w) - float(arc)
                trav["advance_ok"] = bool(
                    trav["advance_mm"] >= float(traversal_min_advance_mm))
            tgt = o.get("target")
            near = trav["nearest_at_max_depth"]
            # 拓扑证据必须存在且与目标支一致；缺失不得默认通过
            trav["topology_ok"] = bool(near is not None and tgt is not None
                                       and str(near) == str(tgt))
            trav["traversed"] = bool(
                trav["deep_pass"] and trav["lead_ok"] and trav["advance_ok"]
                and trav["topology_ok"] and o.get("alignment_valid") is True)
        rec["traversal"] = trav

        if rec["n_entered_target"] > 0:
            rec["entry_class"] = "sustained_target"
            rec["entry_evidence"] = "monitor"
            rec["certified"] = True
            # E1：确认时间戳 = 连续 enter_steps 帧中的第 enter_steps 帧。
            need = max(1, int(enter_steps))
            run = 0
            conf_i = None
            for i in range(len(rows)):
                if states[i] == "entered_target":
                    run += 1
                    if run >= need:
                        conf_i = i
                        break
                else:
                    run = 0
            if conf_i is None:
                # 历史归档或日志尾部截断：状态机确认后写入的帧数可能不足 need，
                # 取最后一个 entered_target 帧，并显式记录实际帧数。
                conf_i = max(i for i in range(len(rows))
                             if states[i] == "entered_target")
                rec["confirmation_frames"] = int(run)
            else:
                rec["confirmation_frames"] = int(need)
            rec["confirmation_index"] = int(conf_i)
            rec["certified_at_record_step"] = rows[conf_i].get(
                "aligned_record_step")
            rec["certified_at_step"] = rows[conf_i].get("decision_step")
        elif trav.get("traversed"):
            rec["entry_class"] = "traversed_target"
            rec["entry_evidence"] = "traversal"
            rec["certified"] = True
            rec["certified_at_record_step"] = trav.get("record_step")
            rec["certified_at_step"] = trav.get("decision_step")
        elif rec["n_entered_competitor"] > 0:
            rec["entry_class"] = "competitor_only"
        elif rec["n_depth_ge_enter"] > 0:
            rec["entry_class"] = "shallow_target"
        elif rec["n_transition"] > 0:
            rec["entry_class"] = "transition_only"

        # ---- 严格事件：深度清空候选 / 拓扑一致退出 / 松弛 / 有效推进 / 重进入 ----
        last_c = rec["last_entered_competitor_step"]
        last_c_rec = rec["last_entered_competitor_record_step"]
        comp_names = set((rows[0].get("competitors") or {}).keys())

        def _near(rs):
            return None if rs is None else nearest_at.get(int(rs))

        def _act(r):
            a = r.get("action") or []
            md = r.get("material_delta_mm") or [None, None]
            ad = r.get("arc_delta_mm") or [None, None]
            v = _finite(a[0]) if len(a) > 1 else None
            f = _finite(md[0]) if len(md) > 1 else None
            d = _finite(ad[0]) if len(ad) > 1 else None
            return v, f, d

        ev = {"last_competitor_record_step": last_c_rec,
              "exit_confirm_frames": int(EXIT_CONFIRM_FRAMES),
              "depth_clear_candidate_record_step": None,
              "exit_confirmed_record_step": None,
              "exit_topology": None,
              "relaxation": None, "resume_probe": None,
              "resume_confirmed_record_step": None,
              "resume_confirmed_evidence": None,
              "reenter_record_step": None,
              "resumed": None, "reentered": None, "reasons": []}
        if last_c is not None:
            idx = next(i for i, o in enumerate(rows) if int(o["step"]) == int(last_c))
            cand_i = next((i for i in range(idx + 1, len(rows))
                           if comp_max[i] is not None
                           and comp_max[i] < float(exit_depth_mm)), None)
            if cand_i is None:
                ev["reasons"].append("competitor_depth_never_below_exit")
            else:
                ev["depth_clear_candidate_record_step"] = \
                    rows[cand_i].get("aligned_record_step")
                conf_i = None
                for i in range(cand_i, len(rows) - EXIT_CONFIRM_FRAMES + 1):
                    if any(comp_max[j] is None
                           or comp_max[j] >= float(exit_depth_mm)
                           for j in range(i, i + EXIT_CONFIRM_FRAMES)):
                        continue
                    nears = [_near(rows[j].get("aligned_record_step"))
                             for j in range(i, i + EXIT_CONFIRM_FRAMES)]
                    if any(n is None or str(n) in comp_names for n in nears):
                        continue
                    conf_i = i
                    break
                if conf_i is None:
                    ev["reasons"].append("exit_topology_not_consistent")
                else:
                    # E1：退出确认时间戳取 3 帧窗口的第 3 帧（不是第 1 帧）
                    last_i = conf_i + EXIT_CONFIRM_FRAMES - 1
                    exit_rec = rows[last_i].get("aligned_record_step")
                    ev["exit_confirmed_record_step"] = exit_rec
                    ev["exit_confirmed_decision_step"] = rows[last_i].get(
                        "decision_step")
                    ev["exit_confirm_frames"] = EXIT_CONFIRM_FRAMES
                    ev["exit_topology"] = {
                        "nearest": [_near(rows[j].get("aligned_record_step"))
                                    for j in range(conf_i,
                                                   conf_i + EXIT_CONFIRM_FRAMES)]}
                    after = [recs[st] for st in sorted(recs)
                             if exit_rec is not None and st > int(exit_rec)]
                    for r in after:
                        v, f, d = _act(r)
                        if d is None:
                            continue
                        positive = bool(v is not None and v > 0.05
                                        and f is not None and f > 0.05)
                        # 松弛/惯性：弧长回升但没有正向进给（零动作或回撤）
                        if ev["relaxation"] is None and d >= RESUME_MIN_ADVANCE_MM \
                                and not positive:
                            ev["relaxation"] = {"record_step": int(r["step"]),
                                                "v_w": v, "feed_mm": f, "ds_mm": d}
                        # 细分证据：回撤中的弧长回升 / 零动作下的弧长回升
                        if ev.get("arc_gain_under_retraction") is None \
                                and v is not None and v < -0.05 and d > 0.02:
                            ev["arc_gain_under_retraction"] = {
                                "record_step": int(r["step"]), "v_w": v,
                                "feed_mm": f, "ds_mm": d}
                        if ev.get("arc_gain_under_zero_action") is None \
                                and v is not None and abs(v) <= 0.05 and d > 0.02:
                            ev["arc_gain_under_zero_action"] = {
                                "record_step": int(r["step"]), "v_w": v,
                                "feed_mm": f, "ds_mm": d}
                        # 正向试探（即使未达有效推进也要如实记录）
                        if ev["resume_probe"] is None and positive:
                            ev["resume_probe"] = {
                                "record_step": int(r["step"]), "v_w": v,
                                "feed_mm": f, "ds_mm": d,
                                "transmission": (d / f) if (d is not None and f > 1e-9) else None}
                    seq = [(_act(r), int(r["step"])) for r in after]
                    for k in range(len(seq) - RESUME_WIN + 1):
                        w = seq[k:k + RESUME_WIN]
                        vs = [x[0][0] for x in w]
                        fs = [x[0][1] for x in w]
                        ds = [x[0][2] for x in w]
                        if any(x is None for x in vs + fs + ds):
                            continue
                        if not all(v > 0.05 for v in vs):
                            continue
                        # E3：逐步正向材料进给与逐步正向弧长，禁止用净和掩盖负步
                        if not all(f > PROBE_MIN_FEED_MM for f in fs):
                            continue
                        if not all(d > 0.0 for d in ds):
                            continue
                        tf = sum(fs)
                        td = sum(ds)
                        if tf < RESUME_MIN_FEED_MM or td < RESUME_MIN_ADVANCE_MM:
                            continue
                        if td / tf < RESUME_MIN_TRANSMISSION:
                            continue
                        ev["resume_confirmed_record_step"] = w[-1][1]
                        ev["resume_confirmed_evidence"] = {
                            "record_steps": [x[1] for x in w], "feed_mm": tf,
                            "ds_mm": td, "transmission": td / tf}
                        break
            # E2：重进入必须发生在**最后一次竞争支捕获之后**。
            # 旧实现取整条轨迹的首次认证（可能在捕获之前），会把未恢复误判为恢复。
            re_rec = None
            re_dec = None
            if last_c_rec is not None:
                run = 0
                for i in range(len(rows)):
                    rs = rows[i].get("aligned_record_step")
                    if rs is None or int(rs) <= int(last_c_rec):
                        run = 0
                        continue
                    if states[i] == "entered_target":
                        run += 1
                        if run >= max(1, int(enter_steps)):
                            re_rec = int(rs)
                            re_dec = rows[i].get("decision_step")
                            break
                    else:
                        run = 0
                if (re_rec is None and trav.get("traversed")
                        and trav.get("record_step") is not None
                        and int(trav["record_step"]) > int(last_c_rec)):
                    re_rec = int(trav["record_step"])
                    re_dec = trav.get("decision_step")
            # F08：重进入必须建立在**完整退出证据**之上；仅有“最后一次
            # 竞争支捕获”不足以认证重进入。
            exit_rec = ev["exit_confirmed_record_step"]
            if re_rec is not None and (
                    exit_rec is None or int(re_rec) <= int(exit_rec)):
                ev["reasons"].append("reentry_without_confirmed_exit")
                re_rec = None
                re_dec = None
            ev["reenter_record_step"] = re_rec
            ev["reenter_decision_step"] = re_dec
            ev["reentry_after_last_competitor"] = bool(re_rec is not None)
            ev["reentry_requires_exit_evidence"] = True
            base = exit_rec if exit_rec is not None else last_c_rec
            ev["reentry_base_record_step"] = base
            ev["resumed"] = ev["resume_confirmed_record_step"] is not None
            ev["reentered"] = ev["reenter_record_step"] is not None
            rec["recovery_certified_at_record_step"] = ev["reenter_record_step"]
        rec["events"] = ev
        cr = {"entered_competitor": bool(rec["n_entered_competitor"] > 0),
              "last_entered_competitor_step": last_c,
              "last_entered_competitor_record_step": last_c_rec,
              "recovered_to_target": (None if last_c is None
                                      else bool(ev["reentered"])),
              "events": ev}
        rec["competitor_recovery"] = cr

        # ---- D37：目标支进入 ≠ 持续恢复成功 ----------------------------
        # 独立评价进入后的真实正向推进：正进给、正弧长、拓扑仍非竞争支、
        # 安全通过、推进传递效率。历史 `reentered` 字段保持不变。
        entry_rec = ev.get("reenter_record_step")
        if entry_rec is None and rec.get("certified"):
            entry_rec = rec.get("certified_at_record_step")
        sp = {"entry_record_step": entry_rec, "window_steps": 20,
              "positive_steps": 0, "max_positive_run": 0,
              "arc_gain_mm": None, "feed_mm": None, "transmission": None,
              "topology_ok": None, "safe_all": None,
              "last_nearest": None, "sustained_recovery": False,
              "reasons": []}
        if entry_rec is not None:
            win = [recs[st] for st in sorted(recs)
                   if int(st) > int(entry_rec)][:int(sp["window_steps"])]
            if len(win) < 2:
                sp["reasons"].append("insufficient_post_entry_records")
            else:
                pos = []
                arc_gain = 0.0
                feed_sum = 0.0
                safe_all = True
                for r in win:
                    a = r.get("action") or []
                    md = r.get("material_delta_mm") or [None, None]
                    ad = r.get("arc_delta_mm") or [None, None]
                    v = _finite(a[0]) if len(a) > 1 else None
                    f = _finite(md[0]) if len(md) > 1 else None
                    d = _finite(ad[0]) if len(ad) > 1 else None
                    ok = bool(v is not None and float(v) > 0.05
                              and f is not None and float(f) > 0.02
                              and d is not None and float(d) > 0.0)
                    pos.append(ok)
                    if f is not None:
                        feed_sum += float(f)
                    if d is not None:
                        arc_gain += float(d)
                    safe_all = bool(safe_all and (
                        (r.get("safety") or {}).get("ok") is True))
                run = best = 0
                for x in pos:
                    run = run + 1 if x else 0
                    best = max(best, run)
                last = win[-1]
                near_last = nearest_at.get(int(last["step"]))
                topo_ok = bool(near_last is not None
                               and str(near_last) not in comp_names)
                trans = (arc_gain / feed_sum) if feed_sum > 1e-9 else None
                sp.update({
                    "positive_steps": int(sum(pos)),
                    "max_positive_run": int(best),
                    "arc_gain_mm": float(arc_gain),
                    "feed_mm": float(feed_sum),
                    "transmission": trans,
                    "topology_ok": topo_ok,
                    "safe_all": bool(safe_all),
                    "last_nearest": near_last,
                })
                if best < 5:
                    sp["reasons"].append("positive_run_lt_5")
                if arc_gain < 0.50:
                    sp["reasons"].append("arc_gain_lt_0.5mm")
                if feed_sum < 0.40:
                    sp["reasons"].append("feed_lt_0.4mm")
                if trans is None or trans < 0.30:
                    sp["reasons"].append("transmission_lt_0.30")
                if not topo_ok:
                    sp["reasons"].append("topology_not_target")
                if not safe_all:
                    sp["reasons"].append("safety_not_ok")
                sp["sustained_recovery"] = bool(not sp["reasons"])
        rec["sustained_progress"] = sp

        # ---- 深度清空候选后的窗口统计（仅诊断，不再等同于“退出”）----
        if last_c is not None and ev["depth_clear_candidate_record_step"] is not None:
            ci = next(i for i, o in enumerate(rows)
                      if o.get("aligned_record_step")
                      == ev["depth_clear_candidate_record_step"])
            win = rows[ci:ci + int(recovery_window)]
            d_win = [_finite(o.get("depth_target_mm")) for o in win]
            s_win = [_finite(o.get("s_w")) for o in win]
            rec["exit_recovery"] = {
                "depth_clear_only": True,
                "clear_record_step": rows[ci].get("aligned_record_step"),
                "clear_step": int(rows[ci]["step"]),
                "topology_exit_record_step": ev["exit_confirmed_record_step"],
                "s_w_at_clear_mm": _finite(rows[ci].get("s_w")),
                "max_target_depth_after_clear_mm":
                    max([d for d in d_win if d is not None], default=None),
                "n_target_inside_after_clear": int(sum(
                    1 for o in win if o.get("target_inside"))),
                "s_w_max_after_clear_mm":
                    max([s for s in s_win if s is not None], default=None),
                "s_w_progress_after_clear_mm": (
                    (max([s for s in s_win if s is not None])
                     - _finite(rows[ci].get("s_w")))
                    if any(s is not None for s in s_win)
                    and _finite(rows[ci].get("s_w")) is not None else None),
                "window_steps": len(win),
            }
            er = rec["exit_recovery"]
            er["target_recovered"] = bool(
                (er["max_target_depth_after_clear_mm"] or 0.0)
                >= float(enter_depth_mm))
        out["junctions"][name] = rec

    # ---- 必要分支顺序：认证步必须严格递增，且前一分岔目标支先于后一分岔出现 ----
    order_steps = []
    for n in names:
        r = out["junctions"][n]
        order_steps.append(r["certified_at_record_step"] if r["certified"] else None)
    strictly_increasing = all(
        order_steps[i] is not None and order_steps[i + 1] is not None
        and order_steps[i] < order_steps[i + 1]
        for i in range(len(order_steps) - 1))
    prev_ok = []
    for i, n in enumerate(names):
        r = out["junctions"][n]
        r["sequence"]["order_index"] = i
        if i == 0:
            r["sequence"]["previous_target_ok"] = True
            continue
        prev = names[i - 1]
        prev_target = out["junctions"][prev].get("target")
        probe_arc = arcs.get(n)
        near = None
        if probe_arc is not None:
            # 到达本分岔前 1.0 mm 处，最近分支应为上一分岔的目标支
            for st in sorted(recs):
                a = _finite(recs[st].get("arc_mm"))
                if a is not None and a >= probe_arc - 1.0:
                    near = nearest_at.get(st)
                    break
        r["sequence"]["near_before_junction"] = near
        r["sequence"]["expected_previous_target"] = prev_target
        r["sequence"]["previous_target_ok"] = bool(
            near is not None and prev_target is not None
            and str(near) == str(prev_target))
        prev_ok.append(r["sequence"]["previous_target_ok"])
    certified = [n for n in names if out["junctions"][n]["certified"]]
    for idx, n in enumerate(certified):
        out["junctions"][n]["sequence"]["certified_order"] = idx

    out["summary"] = {
        "n_junctions": len(names),
        "classes": {n: out["junctions"][n]["entry_class"] for n in names},
        "evidence": {n: out["junctions"][n]["entry_evidence"] for n in names},
        "certified_at_record_step": {
            n: out["junctions"][n]["certified_at_record_step"] for n in names},
        "certified_at_step": {n: out["junctions"][n]["certified_at_step"]
                              for n in names},
        "recovery_certified_at_record_step": {
            n: out["junctions"][n]["recovery_certified_at_record_step"]
            for n in names},
        "alignment_complete": bool(align.get("complete")),
        "n_alignment_invalid": int(align.get("n_invalid") or 0),
        "n_sustained": sum(1 for n in names
                           if out["junctions"][n]["entry_class"] == "sustained_target"),
        "n_traversed": sum(1 for n in names
                           if out["junctions"][n]["entry_class"] == "traversed_target"),
        "n_certified": len(certified),
        "n_not_certified": len(names) - len(certified),
        "order_strictly_increasing": bool(strictly_increasing) if len(names) > 1 else True,
        "previous_target_ok": bool(all(prev_ok)) if prev_ok else True,
        "competitor_recovery_ok": all(
            (out["junctions"][n]["competitor_recovery"] or {}).get(
                "recovered_to_target") is not False for n in names),
        "events": {n: (out["junctions"][n].get("events") or {}) for n in names},
    }
    return out
