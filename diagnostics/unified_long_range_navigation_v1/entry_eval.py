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

本模块把进入分级为六类，供 runner、verify_run 与离线复核共用：

- `sustained_target`：状态机至少一次确认 `entered_target`（严格进入）；
- `traversed_target`：状态机因**帧率滞回**未确认，但存在物理穿越证据：
  目标支深度达到 `deep_depth_mm`（默认 2.0 mm，即控制器既有的
  `deep_enter_depth`）、同帧离目标支中心线比任何竞争支近 ≥`lead_mm`、
  且尖端沿参考弧长越过该分岔 ≥`traversal_min_advance_mm`。
  典型来源是**快速穿越**：深度在一个控制步内从 0.5 跳到 1.4 mm，
  `inside_corridor`（d ≤ R）在口部来回翻转，3 帧计数器被重置；
- `competitor_only`：只确认过 `entered_competitor`，目标支从未严格进入；
- `shallow_target`：目标支深度曾越过 `enter_depth_mm`，但从未满足
  “走廊内 + 连续 enter_steps 步”，也未达到穿越深度；
- `transition_only`：只在分岔窗口内停留，深度从未越过阈值；
- `no_observation`：该分岔没有任何监测观测。

注意：`traversed_target` **不是**放宽阈值。它复用冻结参数
`deep_enter_depth=2.0 mm` 与既有的 0.05 mm 距离优势规则，只把
“控制帧计数”替换为“物理穿越”证据；对 b131_v8 的 J3（最大深度
0.9985 mm）与 b49_v8 的 J1（0.223 mm）仍然判不通过。

另外给出竞争支退出后的恢复情况（`exit_recovery`），用于区分
“未退出竞争支”与“退出竞争支后未恢复有效推进”两种不同失败。
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Optional

SCHEMA = "junction_entry_eval_v1"

ENTRY_CLASSES = ("sustained_target", "traversed_target", "competitor_only",
                 "shallow_target", "transition_only", "no_observation")

# 可被认证为“已进入目标支”的类别（其余为未进入）
CERTIFIED_CLASSES = ("sustained_target", "traversed_target")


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


def evaluate_entry_log(entry_log: List[Dict], junctions,
                       enter_depth_mm: float = 0.50, enter_steps: int = 3,
                       exit_depth_mm: float = 0.55,
                       recovery_window: int = 40,
                       deep_depth_mm: float = 2.0,
                       traversal_min_advance_mm: float = 1.0,
                       lead_mm: float = 0.05,
                       records: Optional[List[Dict]] = None) -> Dict:
    """按分岔汇总监测观测，输出统一进入分级与退出后恢复情况。

    `records`（可选，run_nav 的 records）用于取每一步的最近分支归属，
    以判定“穿越证据”中的拓扑一致性。
    """
    names, arcs = [], {}
    for j in junctions:
        if isinstance(j, (tuple, list)) and len(j) >= 2:
            names.append(j[0])
            arcs[j[0]] = _finite(j[1])
        else:
            names.append(str(j))
    nearest_at = {}
    for r in records or []:
        st = _finite(r.get("step"))
        if st is None:
            continue
        nearest_at[int(st)] = (r.get("branch") or {}).get("nearest")
    by: Dict[str, List[Dict]] = {n: [] for n in names}
    for obs in entry_log or []:
        n = obs.get("junction")
        if n in by:
            by[n].append(obs)
    out = {"schema": SCHEMA,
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
                                  ">= traversal_min_advance_mm（快速穿越）"),
               "shallow_rule": "depth_target_mm >= enter_depth_mm 但既未确认 entered_target 也未达到穿越深度",
               "projection_lead_rule": "runner 旧判据 lead>=0.15mm x3（仅描述投影，不作进入认证）",
           },
           "junctions": {}}
    for name in names:
        rows = sorted(by[name], key=lambda o: int(o.get("step", -1)))
        rec = {"junction": name, "n_obs": len(rows),
               "n_approach": 0, "n_transition": 0, "n_entered_target": 0,
               "n_entered_competitor": 0,
               "first_step": None, "last_step": None,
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
               "traversal": None,
               "exit_recovery": None}
        if not rows:
            out["junctions"][name] = rec
            continue
        rec["first_step"] = int(rows[0]["step"])
        rec["last_step"] = int(rows[-1]["step"])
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
        # ---- 穿越证据（快速穿越；复用冻结的 deep_depth 与距离优势规则）----
        trav = {"deep_depth_mm": float(deep_depth_mm),
                "min_advance_mm": float(traversal_min_advance_mm),
                "lead_mm": float(lead_mm), "deep_pass": False,
                "lead_ok": False, "advance_mm": None,
                "nearest_at_max_depth": None, "advance_ok": False,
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
            dmax = depth[imax]
            comps = o.get("competitors") or {}
            comp_d = [v for v in (_finite(c.get("d_mm")) for c in comps.values())
                      if v is not None]
            cmin = min(comp_d) if comp_d else None
            trav["step_at_max_depth"] = stp
            trav["d_target_at_max_depth_mm"] = _finite(o.get("d_target_mm"))
            trav["competitor_min_d_at_max_depth_mm"] = cmin
            trav["nearest_at_max_depth"] = nearest_at.get(stp)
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
            trav["topology_ok"] = bool(
                near is None or tgt is None or str(near) == str(tgt))
            trav["traversed"] = bool(
                trav["deep_pass"] and trav["lead_ok"] and trav["advance_ok"]
                and trav["topology_ok"])
        rec["traversal"] = trav
        if rec["n_entered_target"] > 0:
            rec["entry_class"] = "sustained_target"
            rec["entry_evidence"] = "monitor"
        elif trav.get("traversed"):
            rec["entry_class"] = "traversed_target"
            rec["entry_evidence"] = "traversal"
        elif rec["n_entered_competitor"] > 0:
            rec["entry_class"] = "competitor_only"
        elif rec["n_depth_ge_enter"] > 0:
            rec["entry_class"] = "shallow_target"
        elif rec["n_transition"] > 0:
            rec["entry_class"] = "transition_only"
        # ---- 竞争支退出后的恢复（区分“未退出”与“退出后未恢复推进”）----
        last_c = rec["last_entered_competitor_step"]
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
    out["summary"] = {
        "n_junctions": len(names),
        "classes": {n: out["junctions"][n]["entry_class"] for n in names},
        "evidence": {n: out["junctions"][n]["entry_evidence"] for n in names},
        "n_sustained": sum(1 for n in names
                           if out["junctions"][n]["entry_class"] == "sustained_target"),
        "n_traversed": sum(1 for n in names
                           if out["junctions"][n]["entry_class"] == "traversed_target"),
        "n_certified": sum(1 for n in names
                           if out["junctions"][n]["entry_class"] in CERTIFIED_CLASSES),
        "n_not_certified": sum(1 for n in names
                               if out["junctions"][n]["entry_class"]
                               not in CERTIFIED_CLASSES),
    }
    return out
