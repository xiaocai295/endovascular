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

SCHEMA = "junction_entry_eval_v2"

ENTRY_CLASSES = ("sustained_target", "traversed_target", "competitor_only",
                 "shallow_target", "transition_only", "no_observation")

# 可被认证为“已进入目标支”的类别（其余为未进入）
CERTIFIED_CLASSES = ("sustained_target", "traversed_target")

ALIGN_TOL_MM = 1e-6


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
    """把监测观测映射到 runner 控制步（按物理状态单调对齐）。

    优先使用观测内已有的 `control_step`（新运行由 runner 写入）；否则用
    `s_w` 与 `records[*].arc_mm` 精确单调匹配。返回对齐元数据，并就地写入
    `control_step`。
    """
    recs = _records_by_step(records)
    declared = sum(1 for o in entry_rows if _finite(o.get("control_step")) is not None)
    info = {"method": None, "n_obs": len(entry_rows), "n_aligned": 0,
            "n_unmatched": 0, "offset_mode": None, "complete": False,
            "tol_mm": float(tol_mm), "n_declared": declared}
    if declared == len(entry_rows) and entry_rows:
        for o in entry_rows:
            o["control_step"] = int(float(o["control_step"]))
        info.update({"method": "declared_control_step", "n_aligned": len(entry_rows),
                     "complete": True})
        return info
    steps = sorted(recs)
    arc = {s: _finite(recs[s].get("arc_mm")) for s in steps}
    cursor = 0
    offsets: Dict[int, int] = {}
    for o in entry_rows:
        s_w = _finite(o.get("s_w"))
        hit = None
        if s_w is not None:
            i = cursor
            while i < len(steps):
                a = arc[steps[i]]
                if a is not None and abs(a - s_w) <= tol_mm:
                    hit = steps[i]
                    break
                if a is not None and a > s_w + tol_mm:
                    break
                i += 1
        if hit is None:
            # 回退：全量搜索最近的记录步（仅用于报告，不越过容差放宽判据）
            best, bd = None, None
            if s_w is not None:
                for s in steps:
                    a = arc[s]
                    if a is None:
                        continue
                    d = abs(a - s_w)
                    if bd is None or d < bd:
                        best, bd = s, d
            if best is not None and bd is not None and bd <= tol_mm:
                hit = best
        if hit is None:
            info["n_unmatched"] += 1
            continue
        o["control_step"] = int(hit)
        offsets[int(hit) - int(o.get("step", 0))] = \
            offsets.get(int(hit) - int(o.get("step", 0)), 0) + 1
        info["n_aligned"] += 1
        cursor = steps.index(hit) + 1
    info["method"] = "arc_state_monotone"
    if offsets:
        info["offset_mode"] = max(offsets.items(), key=lambda kv: kv[1])[0]
    info["complete"] = (info["n_unmatched"] == 0 and info["n_aligned"] > 0)
    return info


def evaluate_entry_log(entry_log: List[Dict], junctions,
                       enter_depth_mm: float = 0.50, enter_steps: int = 3,
                       exit_depth_mm: float = 0.55,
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
           },
           "junctions": {}}

    def _key(o):
        cs = o.get("control_step")
        return (int(cs) if cs is not None else 10 ** 9,
                int(o.get("step") or 0))

    for name in names:
        rows = sorted(by[name], key=_key)
        rec = {"junction": name, "n_obs": len(rows),
               "target": None, "arc_mm": arcs.get(name),
               "n_approach": 0, "n_transition": 0, "n_entered_target": 0,
               "n_entered_competitor": 0,
               "first_step": None, "last_step": None,
               "first_control_step": None, "last_control_step": None,
               "first_transition_step": None,
               "first_entered_target_step": None,
               "first_entered_competitor_step": None,
               "last_entered_competitor_step": None,
               "max_target_depth_mm": None, "max_competitor_depth_mm": None,
               "n_target_inside": 0, "n_depth_ge_enter": 0,
               "max_run_target_inside_depth": 0,
               "max_run_depth_ge_enter": 0,
               "max_run_entered_target": 0,
               "entry_class": "no_observation",
               "entry_evidence": None,
               "certified": False,
               "certified_at_step": None,
               "traversal": None,
               "exit_recovery": None,
               "competitor_recovery": None,
               "sequence": {"order_index": None, "previous_target_ok": None}}
        if not rows:
            out["junctions"][name] = rec
            continue
        cs = [o.get("control_step") for o in rows]
        rec["target"] = rows[0].get("target")
        rec["first_step"] = int(rows[0]["step"])
        rec["last_step"] = int(rows[-1]["step"])
        if cs[0] is not None:
            rec["first_control_step"] = int(cs[0])
            rec["last_control_step"] = int(cs[-1])
        depth = [_finite(o.get("depth_target_mm")) for o in rows]
        inside = [bool(o.get("target_inside")) for o in rows]
        states = [str(o.get("state") or "") for o in rows]
        comp_max = [max([v for v in _comp_depths(o) if v is not None], default=None)
                    for o in rows]
        for i, o in enumerate(rows):
            stt = states[i]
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
            elif stt == "entered_competitor":
                rec["n_entered_competitor"] += 1
                if rec["first_entered_competitor_step"] is None:
                    rec["first_entered_competitor_step"] = int(o["step"])
                rec["last_entered_competitor_step"] = int(o["step"])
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
                "topology_ok": False, "control_step": None,
                "step_at_max_depth": None, "d_target_at_max_depth_mm": None,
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
            trav["control_step"] = o.get("control_step")
            dmax = depth[imax]
            comp_d = [v for v in _comp_distances(o) if v is not None]
            cmin = min(comp_d) if comp_d else None
            trav["d_target_at_max_depth_mm"] = _finite(o.get("d_target_mm"))
            trav["competitor_min_d_at_max_depth_mm"] = cmin
            cstep = o.get("control_step")
            trav["nearest_at_max_depth"] = (
                None if cstep is None else nearest_at.get(int(cstep)))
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
                and trav["topology_ok"])
        rec["traversal"] = trav

        if rec["n_entered_target"] > 0:
            rec["entry_class"] = "sustained_target"
            rec["entry_evidence"] = "monitor"
            rec["certified"] = True
            steps_t = [int(rows[i].get("control_step") or 0)
                       for i in range(len(rows)) if states[i] == "entered_target"]
            rec["certified_at_step"] = min(steps_t) if steps_t else None
        elif trav.get("traversed"):
            rec["entry_class"] = "traversed_target"
            rec["entry_evidence"] = "traversal"
            rec["certified"] = True
            cstep = trav.get("control_step")
            rec["certified_at_step"] = None if cstep is None else int(cstep)
        elif rec["n_entered_competitor"] > 0:
            rec["entry_class"] = "competitor_only"
        elif rec["n_depth_ge_enter"] > 0:
            rec["entry_class"] = "shallow_target"
        elif rec["n_transition"] > 0:
            rec["entry_class"] = "transition_only"

        # ---- 竞争支进入后的恢复（进入本身合法，但必须最终认证目标支）----
        last_c = rec["last_entered_competitor_step"]
        cr = {"entered_competitor": bool(rec["n_entered_competitor"] > 0),
              "last_entered_competitor_step": last_c,
              "recovered_to_target": None}
        if last_c is not None:
            cert = rec["certified_at_step"]
            cr["recovered_to_target"] = bool(
                rec["certified"] and cert is not None and cert > last_c)
        rec["competitor_recovery"] = cr

        # ---- 竞争支退出后的恢复（区分“未退出”与“退出后未恢复推进”）----
        if last_c is not None:
            idx = next(i for i, o in enumerate(rows) if int(o["step"]) == last_c)
            clear_i = None
            for i in range(idx + 1, len(rows)):
                cm = comp_max[i]
                if cm is not None and cm < float(exit_depth_mm):
                    clear_i = i
                    break
            if clear_i is None:
                rec["exit_recovery"] = {"competitor_cleared": False,
                                        "note": "最后一次竞争支进入之后未再观测到全部竞争支深度 < 退出阈值"}
            else:
                win = rows[clear_i:clear_i + int(recovery_window)]
                d_win = [_finite(o.get("depth_target_mm")) for o in win]
                s_win = [_finite(o.get("s_w")) for o in win]
                rec["exit_recovery"] = {
                    "competitor_cleared": True,
                    "clear_step": int(rows[clear_i]["step"]),
                    "s_w_at_clear_mm": _finite(rows[clear_i].get("s_w")),
                    "max_target_depth_after_clear_mm":
                        max([d for d in d_win if d is not None], default=None),
                    "n_target_inside_after_clear": int(sum(
                        1 for o in win if o.get("target_inside"))),
                    "s_w_max_after_clear_mm":
                        max([s for s in s_win if s is not None], default=None),
                    "s_w_progress_after_clear_mm": (
                        (max([s for s in s_win if s is not None])
                         - _finite(rows[clear_i].get("s_w")))
                        if any(s is not None for s in s_win)
                        and _finite(rows[clear_i].get("s_w")) is not None else None),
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
        order_steps.append(r["certified_at_step"] if r["certified"] else None)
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
        "certified_at_step": {n: out["junctions"][n]["certified_at_step"]
                              for n in names},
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
    }
    return out
