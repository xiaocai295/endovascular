"""G/F 信号纯函数库（bsf_signals）：控制器与离线回放共用同一口径。

本模块不 import 任何控制器/runner，只依赖 numpy 与冻结的分岔几何
（branch_entry.BranchGeom）。任何改动必须同步跑 tests/test_bsf_signals.py。

G（分岔前几何引导）
--------------------
- 每竞争出口 c_i 构造相对法向 n_i = normalize[(I - t t^T)(d_t - d_ci)]；
- x_i = (p_w - pJ)·n_i / R，R 为目标支分叉端半径（仅作归一化，R<=0 时 None）；
- 窗口位移投影 Δx_i（最近 W 个已完成动作的 p_w 序列，同相段）；
- 尖端方向点积 dotT/dotC/ddot；弯头/轴向侧分量（bend·n_i / axis·n_i，live only）；
- 目标深度 dep 与竞争深度及窗口变化。

F（双器械实际运动反馈）
-----------------------
- 每器械独立窗口：实际正向材料进给、参考弧长净增量、尖端净位移、折线长度、
  最大偏移、导丝导管相对位移；η = Δs / Σ max(Δxtip, 0)；
- 窗口有效性：连续同相段、足够正向输入、无回撤、无纯滚转、无投影跳变；
- 导管无指令（Σ|v_cmd_c| < eps）时导管窗口标记 no_command，不判故障。

三值约定：None = 缺失/不可用；任何不可用输入都不得触发干预。
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import numpy as np

G_FEATURE_SCHEMA = "bsf_g_features_v1"
F_WINDOW_SCHEMA = "bsf_f_window_v1"

# G 相位组（窗口趋势只用同相段）
G_PHASE_PUSH = {"prac", "approach", "reapproach", "transition", "probe"}
F_PHASE_PUSH = {"prac_creep", "approach", "reapproach", "transition"}


def _unit(v) -> Optional[np.ndarray]:
    a = np.asarray(v, float)
    n = float(np.linalg.norm(a))
    if n < 1e-12 or not np.isfinite(n):
        return None
    return a / n


def _finite(x) -> Optional[float]:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if np.isfinite(v) else None


def exit_tangent(geom, length_mm: float = 1.5) -> Optional[np.ndarray]:
    """出口切向：自分岔点起 length_mm 弧长区间的平均切向。

    过滤重叠段与退化方向：区间内可用切向少于 2 个时退回端点切向；
    端点切向本身退化（不可求）时返回 None。
    """
    try:
        m = np.asarray(geom.s, float) <= float(length_mm)
        if int(np.sum(m)) >= 2:
            u = np.mean(np.asarray(geom.T, float)[m], axis=0)
            out = _unit(u)
            if out is not None:
                return out
        return _unit(np.asarray(geom.T, float)[0])
    except Exception:
        return None


def mother_tangent(ref_tangents, ref_s, arc: float,
                   back: float = 2.5, fwd: float = 0.3) -> Optional[np.ndarray]:
    """参考路径 [arc-back, arc-fwd] 区间的平均切向（母支局部切向）。"""
    try:
        sel = [t for s, t in zip(np.asarray(ref_s, float),
                                 np.asarray(ref_tangents, float))
               if float(arc) - float(back) <= float(s) <= float(arc) - float(fwd)]
        if not sel:
            return None
        return _unit(np.mean(np.asarray(sel, float), axis=0))
    except Exception:
        return None


def g_features(junction: Dict, grp: Dict, p_w, tan_w, bend=None, axis=None,
               t_mother: Optional[np.ndarray] = None,
               exit_len_mm: float = 1.5) -> Dict:
    """单步 G 特征（与回放同口径）。junction 字段：name/arc/point_mm/
    target/competitors。缺失一律 None，不得发明数值。"""
    p = None
    if p_w is not None:
        try:
            pp = np.asarray(p_w, float).reshape(3)
            if np.all(np.isfinite(pp)):
                p = pp
        except Exception:
            p = None
    u = _unit(np.asarray(tan_w, float)) if tan_w is not None else None
    b = _unit(np.asarray(bend, float)) if bend is not None else None
    a = _unit(np.asarray(axis, float)) if axis is not None else None
    out = {"schema": G_FEATURE_SCHEMA, "junction": junction.get("name"),
           "arc_mm": junction.get("arc"), "pJ": np.asarray(
               junction.get("point_mm"), float).tolist(),
           "t_mother": None if t_mother is None else t_mother.tolist(),
           "tip_dir": None if u is None else u.tolist(),
           "bend": None if b is None else b.tolist(),
           "axis": None if a is None else a.tolist(),
           "competitors": {}}
    if t_mother is None:
        return out
    if not np.all(np.isfinite(t_mother)):
        return out
    I = np.eye(3)
    g_t = grp.get(junction["target"])
    if g_t is None:
        return out
    R = (_finite(g_t.R[0]) if (g_t.R is not None and len(g_t.R) > 0) else None)
    R = R if (R is not None and R > 1e-6) else None
    for cname in junction.get("competitors") or []:
        g_c = grp.get(cname)
        if g_c is None:
            out["competitors"][str(cname)] = {"error": "geom_missing"}
            continue
        d_t = exit_tangent(g_t, exit_len_mm)
        d_c = exit_tangent(g_c, exit_len_mm)
        if d_t is None or d_c is None:
            out["competitors"][str(cname)] = {"error": "degenerate_exit_tangent"}
            continue
        e = {"d_target": d_t.tolist(), "d_comp": d_c.tolist(), "R_mm": R,
             "x": None, "dot_t": None, "dot_c": None, "dot_diff": None,
             "bend_side": None, "axis_side": None}
        n_raw = (I - np.outer(t_mother, t_mother)) @ (d_t - d_c)
        n = None
        if float(np.linalg.norm(n_raw)) >= 0.05:   # 近共线退化 → 方向不可靠
            n = _unit(n_raw)
        e["n"] = None if n is None else n.tolist()
        if n is not None and R is not None and p is not None:
            e["x"] = float(np.dot(p - np.asarray(junction["point_mm"], float), n) / R)
        if u is not None:
            e["dot_t"] = float(np.dot(u, d_t))
            e["dot_c"] = float(np.dot(u, d_c))
            e["dot_diff"] = float(np.dot(u, d_t - d_c))
        if b is not None and n is not None:
            e["bend_side"] = float(np.dot(b, n))
        if a is not None and n is not None:
            e["axis_side"] = float(np.dot(a, n))
        out["competitors"][str(cname)] = e
    return out


def g_eval(history: List[Dict], cfg: Dict) -> Optional[Dict]:
    """对最近 K 帧特征序列评估是否武装 G 干预（纯函数，不产生动作）。

    规则（全部满足才武装；任一观测缺失即不武装）：
    1. K=cfg[g_debounce_frames] 连续帧，最差竞争支 m = argmin x_i，
       x_m < -x_min 持续成立；
    2. 趋势：最近 W=cfg[g_trend_window] 帧窗口 x_m 变化 Δx ≤ cfg[g_trend_max_dx]
       （无足够改善；同相段由调用方保证连续）；
    3. 提前量：由调用方（控制器）检查 lead/tip_junction；
    4. 弯头方向证据（live）：bend·n_m < -g_bend_side_min 或 axis·n_m <
       -g_axis_side_min 二者至少一个成立（方向朝竞争支侧才干预；bend/axis
       缺失 → 不武装，方向无法判定不盲转）。
       依据（v1c→v1d 回滚）：L2B_b137_j2_G 在 x=−0.66 但 bend_side=+0.24/
       axis_side=+0.27（弯头朝目标侧）时误触发，把保护样本 b137 J2 的
       成功首入破坏为首次误入竞争支——弯头侧分量是位置路径的判别量，
       必须保留为门控。
    返回武装证据 dict 或 None。
    """
    K = int(cfg.get("g_debounce_frames", 3))
    W = int(cfg.get("g_trend_window", 5))
    x_min = float(cfg.get("g_x_min", -0.30))
    ddx = float(cfg.get("g_trend_max_dx", 0.10))
    if history is None or len(history) < K:
        return None
    h = history[-K:]
    names = set()
    for f in h:
        names.update((f.get("competitors") or {}).keys())
    if not names:
        return None
    names = sorted(names)
    x_of = []
    for f in h:
        row = {}
        for n in names:
            e = (f.get("competitors") or {}).get(n) or {}
            row[n] = e.get("x")
        x_of.append(row)
    # 1) 最差竞争支持续超阈
    m = None
    for n in names:
        xs = [r[n] for r in x_of]
        if any(x is None for x in xs):
            continue
        if all(x < x_min for x in xs) and (m is None or min(xs) < min(
                [r[m] for r in x_of])):
            m = n
    if m is None:
        return None
    xs_m = [r[m] for r in x_of]
    # 2) 趋势窗口（不足 W 帧视为数据不足 → 不武装）
    if len(history) < W:
        return None
    hw = history[-W:]
    xw = [((f.get("competitors") or {}).get(m) or {}).get("x") for f in hw]
    if any(x is None for x in xw):
        return None
    if float(xw[-1]) - float(xw[0]) > ddx:
        return None
    # 4) 弯头/轴向方向证据（live；缺失或朝目标侧 → 不武装）
    last = h[-1]
    e_m = (last.get("competitors") or {}).get(m) or {}
    bend_side = e_m.get("bend_side")
    axis_side = e_m.get("axis_side")
    b_min = float(cfg.get("g_bend_side_min", -0.15))
    a_min = float(cfg.get("g_axis_side_min", -0.15))
    if bend_side is None and axis_side is None:
        return None
    if not ((bend_side is not None and bend_side < b_min)
            or (axis_side is not None and axis_side < a_min)):
        return None
    n_m = e_m.get("n")
    if n_m is None:
        return None
    return {"competitor": m, "x": float(xs_m[-1]), "x_trend": float(xw[-1]) - float(xw[0]),
            "n": n_m, "bend_side": bend_side, "axis_side": axis_side,
            "dot_diff": e_m.get("dot_diff"), "frames": K}


def g_roll_direction(ev: Dict, axis, bend, roll_sign: float) -> Optional[Dict]:
    """由武装证据计算一次有界滚转：把弯头转向 +n（目标侧）。

    角度 θ = atan2(cross(bend, n)·axis, bend·n)（绕 axis 从 bend 到 n 的有向角），
    物理角速度方向 = -sign(θ)·omega；命令 = 物理 / roll_sign。
    bend/axis 缺失或退化 → None（不盲转）。
    """
    n = np.asarray(ev.get("n"), float)
    b = _unit(np.asarray(bend, float)) if bend is not None else None
    a = _unit(np.asarray(axis, float)) if axis is not None else None
    if b is None or a is None or np.linalg.norm(n) < 1e-9:
        return None
    cross = np.cross(b, n)
    dot_axis = float(np.dot(cross, a))
    dot_bn = float(np.clip(np.dot(b, n), -1.0, 1.0))
    theta = float(np.arctan2(dot_axis, dot_bn))
    if abs(theta) < 0.02:
        return None  # 已基本对准：无需滚转
    sign = float(roll_sign) if abs(float(roll_sign)) > 1e-9 else 1.0
    w_phys = -math.copysign(1.0, theta)
    return {"theta_rad": theta, "w_phys_sign": float(w_phys),
            "w_cmd_sign": float(w_phys / sign), "axis": a.tolist(),
            "bend": b.tolist(), "n": n.tolist()}


import math  # noqa: E402


def f_window_metrics(entries: List[Dict], cfg: Dict) -> Dict:
    """对已完成动作窗口计算双器械指标。

    条目字段：step, phase_group, s_w, s_c, xtip_w, xtip_c, tip_w, tip_c,
    v_cmd_w, v_cmd_c。窗口只取连续同相段（F_PHASE_PUSH）。
    """
    out = {"schema": F_WINDOW_SCHEMA, "n": 0, "valid": False, "why": "",
           "wire": None, "cath": None}
    if not entries:
        out["why"] = "empty"
        return out
    W = int(cfg.get("f_window", 8))
    win = entries[-W:]
    # 连续性（按 step 严格 +1）
    steps = [int(e["step"]) for e in win]
    if any(steps[i + 1] != steps[i] + 1 for i in range(len(steps) - 1)):
        out["why"] = "non_consecutive_steps"
        return out
    # 同相段
    groups = set(e.get("phase_group") for e in win)
    if len(groups) != 1 or next(iter(groups)) not in F_PHASE_PUSH:
        out["why"] = f"mixed_phase:{sorted(groups)}"
        return out
    jump = float(cfg.get("f_proj_jump_mm", 1.0))
    wire_feed = sum(max(float(e["xtip_w"]) - float(win[i - 1]["xtip_w"]), 0.0)
                    for i, e in enumerate(win[1:], 1))
    # 纯滚转（v==0 且 w!=0）或回撤（v<0）出现在窗口 → 无效
    for e in win:
        v = _finite(e.get("v_cmd_w"))
        w = _finite(e.get("w_cmd_w"))
        if v is not None and v < -1e-9:
            out["why"] = "retraction_in_window"
            return out
        if (v is None or abs(v) <= 1e-9) and w is not None and abs(w) > 1e-9:
            out["why"] = "pure_roll_in_window"
            return out
    if abs(float(win[-1]["s_w"]) - float(win[0]["s_w"])) > jump:
        out["why"] = "projection_jump"
        return out
    out["n"] = len(win)
    out["steps"] = [steps[0], steps[-1]]
    out["wire"] = _instrument_metrics(win, "w", wire_feed)
    cath_cmd = sum(abs(_finite(e.get("v_cmd_c")) or 0.0) for e in win)
    if cath_cmd < float(cfg.get("f_cath_cmd_min", 0.05)):
        out["cath"] = {"no_command": True}
    else:
        out["cath"] = _instrument_metrics(win, "c", None)
    # 导丝导管相对位移（基于材料长度）
    rel0 = float(win[0]["xtip_w"]) - float(win[0]["xtip_c"])
    rel1 = float(win[-1]["xtip_w"]) - float(win[-1]["xtip_c"])
    out["wire_cath_rel_disp_mm"] = rel1 - rel0
    fmin = float(cfg.get("f_min_feed_mm", 0.30))
    ok = wire_feed >= fmin
    out["valid"] = bool(ok)
    if not ok:
        out["why"] = "insufficient_positive_feed"
    return out


def _instrument_metrics(win: List[Dict], tag: str, feed) -> Dict:
    k = {"w": ("xtip_w", "s_w", "tip_w"), "c": ("xtip_c", "s_c", "tip_c")}[tag]
    mat, arc, pos = k
    ps = [np.asarray(e[pos], float) for e in win]
    mats = [float(e[mat]) for e in win]
    arcs = [float(e[arc]) for e in win]
    if feed is None:
        feed = sum(max(mats[i] - mats[i - 1], 0.0) for i in range(1, len(win)))
    disp = float(np.linalg.norm(ps[-1] - ps[0]))
    poly = sum(float(np.linalg.norm(ps[i] - ps[i - 1]))
               for i in range(1, len(win)))
    exc = max(float(np.linalg.norm(ps[i] - ps[0])) for i in range(len(win)))
    ds = arcs[-1] - arcs[0]
    eta = (ds / feed) if feed > 1e-9 else None
    return {"feed_pos_mm": feed, "arc_net_mm": ds, "tip_net_disp_mm": disp,
            "polyline_mm": poly, "max_excursion_mm": exc, "eta": eta}


def f_classify(metrics: Dict, obs: Dict, cfg: Dict) -> Dict:
    """把窗口指标分类为可行动作（不产生动作）。

    obs 提供当前决策时点信息：depth_target、capture_flag、phase、
    competitor 深度、wire_bias_mm、cath_support（导管响应佐证）。
    分类：
    - in_target_progress：目标深度 > 0 且窗口内目标深度净增 ≥ f_depth_gain → 不干预
    - known_exit：capture==TRUE 或 phase 为退出类 → 窗口作废
    - biased：运动充分且尖端窗口位移偏向竞争支（投影 < -f_bias_min）
    - inefficient：正向进给 ≥ f_min 且 η ≤ f_eta_max 且深度 ≤ f_depth_max
    - insufficient：其余
    """
    m = metrics or {}
    out = {"classification": "unknown", "action": None, "why": "",
           "cath_support": bool(obs.get("cath_support"))}
    dep = _finite(obs.get("depth_target"))
    cap = obs.get("capture_flag")
    phase = str(obs.get("phase") or "")
    if cap in (True, "TRUE", "UNKNOWN"):
        out.update({"classification": "known_exit", "why": "capture_pending"})
        return out
    if phase in ("RELEASE", "PREALIGN", "COMPETITOR_CAPTURED", "REALIGN",
                 "PROBE", "JAMMED", "TARGET_VERIFY"):
        out.update({"classification": "known_phase_hold",
                    "why": f"phase={phase}"})
        return out
    if not m.get("valid"):
        out.update({"classification": "insufficient",
                    "why": m.get("why") or "invalid_window"})
        return out
    w = m.get("wire") or {}
    feed = _finite(w.get("feed_pos_mm"))
    eta = _finite(w.get("eta"))
    if dep is not None and float(dep) > 0.0 and _finite(obs.get("d_depth_win")) is not None \
            and float(obs["d_depth_win"]) >= float(cfg.get("f_depth_gain_mm", 0.10)):
        out.update({"classification": "in_target_progress",
                    "why": "target_depth_gaining"})
        return out
    bias = _finite(obs.get("wire_bias_mm"))
    if (feed is not None and float(feed) >= float(cfg.get("f_min_feed_mm", 0.30))
            and bias is not None and bias <= -float(cfg.get("f_bias_min_mm", 0.10))
            and (dep is None or float(dep) <= float(cfg.get("f_depth_max_mm", 0.15)))):
        out.update({"classification": "biased_competitor",
                    "why": f"bias={bias:.3f}mm"})
        return out
    if (feed is not None and float(feed) >= float(cfg.get("f_min_feed_mm", 0.30))
            and eta is not None and float(eta) <= float(cfg.get("f_eta_max", 0.12))
            and (dep is None or float(dep) <= float(cfg.get("f_depth_max_mm", 0.15)))):
        out.update({"classification": "inefficient_mother",
                    "why": f"eta={eta:.3f}"})
        return out
    out.update({"classification": "sufficient", "why": "progress_ok"})
    return out


def cath_support(metrics: Dict, cfg: Dict) -> bool:
    """导管响应佐证：导管窗口有效（有指令）且其进给同样低效
    （feed ≥ f_min 且 η_c ≤ f_eta_max）→ True；否则 False（含 no_command）。"""
    c = (metrics or {}).get("cath") or {}
    if c.get("no_command"):
        return False
    feed = _finite(c.get("feed_pos_mm"))
    eta = _finite(c.get("eta"))
    if feed is None or eta is None:
        return False
    return bool(float(feed) >= float(cfg.get("f_min_feed_mm", 0.30))
                and float(eta) <= float(cfg.get("f_eta_max", 0.12)))


def wire_bias_mm(metrics: Dict, ev_g: Dict) -> Optional[float]:
    """窗口内尖端净位移在 G 法向 n 上的投影（mm）。ev_g 来自 g_features
    的当前帧（含每竞争支 n）。取最差（最负）值。"""
    w = (metrics or {}).get("wire") or {}
    disp = _finite(w.get("tip_net_disp_mm"))
    if disp is None or disp <= 0.0:
        return None
    best = None
    for e in ((ev_g or {}).get("competitors") or {}).values():
        n = e.get("n")
        if n is None:
            continue
        # 窗口位移方向用折线首尾近似；严格口径下由控制器传入位移向量
        v = float(np.dot(np.asarray(e.get("_disp_vec", [0, 0, 0]), float),
                         np.asarray(n, float)))
        if best is None or v < best:
            best = v
    return best
