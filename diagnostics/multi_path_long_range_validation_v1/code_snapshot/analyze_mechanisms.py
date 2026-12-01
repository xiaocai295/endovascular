"""历史运行（v1–v5）离线机制分析：只读既有记录，不启动任何 SOFA 任务。

三个问题（与正式运行并行开展，互不干扰）：
1. 导管促进或抑制导丝推进：按“正向输入窗口”定义 eta_w = Δs_w / Δu_w，
   在 76 / 82.8 / 83–85 mm 及后续正常推进段分组统计，并按导管状态
   （前推/保持/回撤）分层；同时记录伸出量、空间尖端间距、局部曲率、净空。
2. 回撤、滚转和保持为何恢复推进：对 v5 的 E0 周期（s_w=91.49 mm）与 L1 受阻
   （s_w=55.65 mm）逐块统计真实远端响应、构型压缩释放、接触状态与方向改善。
3. 目标分支、受限构型与错误进入识别：对历史 J1/J2/J3 成功与失败案例逐 step
   计算（最近支、目标/兄弟支距离、持续领先、短窗口位移、运动方向、净空），
   用显式规则分类，并检验哪些状态量能区分“真实误入”与“标签歧义”。

输出：`mechanism_analysis.json` 与 `mechanism_tables.md`（供 MECHANISM_ANALYSIS.md 引用）。
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DIAG = HERE.parent
ENDO = HERE.parents[1]

DATASETS = {
    "v1_run1_J3_latch": DIAG / "long_range_dual_nav_v1/run1/run_nav.json",
    "v2_runA_J2": DIAG / "long_range_dual_nav_v2/runA/progress.json",
    "v2_runB_J3": DIAG / "long_range_dual_nav_v2/runB/progress.json",
    "v3_goal_sign_latch": DIAG / "long_range_dual_nav_v3/run_goal/run_nav.json",
    "v4_goal_budget_stop": DIAG / "long_range_dual_nav_v4/run_goal/run_nav.json",
    "v5_goal_success": DIAG / "long_range_dual_nav_v5/run_goal/run_nav.json",
}
JUNCTIONS = {"J1": 66.6819157380075, "J2": 71.96803623199908, "J3": 77.94823244753584}
WINDOWS = {
    "74_78mm": (74.0, 78.0),
    "81_84p5mm": (81.0, 84.5),
    "83_85mm": (83.0, 85.0),
    "88_92mm": (88.0, 92.0),
    "94_97p84mm": (94.0, 97.84),
    "all": (0.0, 1e9),
}
FWD_DU_MIN_MM = 0.02      # 正向输入的最小材料进给
ZERO_DU_MM = 0.02         # 判定“导管保持”的容差


# ------------------------------------------------------------------ 载入
def load_records(path: Path) -> list:
    d = json.loads(path.read_text())
    recs = d.get("records") or []
    return [r for r in recs if int(r.get("step", -1)) >= 0]


def arr(recs, key, default=np.nan):
    out = []
    for r in recs:
        v = r.get(key, default)
        if isinstance(v, (list, tuple)):
            out.append(np.asarray(v, float))
        elif isinstance(v, (int, float)) and v is not None:
            out.append(float(v))
        else:
            out.append(default)
    return np.asarray(out)


def branch_series(recs, key):
    out = []
    for r in recs:
        b = r.get("branch") or {}
        d = b.get("distances_mm") or {}
        out.append(d.get(key, np.nan))
    return np.asarray(out, float)


def free_metric(recs, key):
    out = []
    for r in recs:
        fs = r.get("free_segment") or {}
        v = fs.get(key)
        out.append(float(v) if isinstance(v, (int, float)) else np.nan)
    return np.asarray(out, float)


def safety_metric(recs, key):
    out = []
    for r in recs:
        s = r.get("safety") or {}
        v = s.get(key)
        out.append(float(v) if isinstance(v, (int, float)) else np.nan)
    return np.asarray(out, float)


def action_series(recs):
    A = []
    for r in recs:
        a = r.get("action")
        if a is None:
            A.append([np.nan] * 4)
        else:
            v = np.asarray(a, float).reshape(-1)
            A.append(list(v[:4]) + [np.nan] * (4 - len(v)))
    return np.asarray(A, float)


def table(recs):
    T = {
        "step": arr(recs, "step").astype(int),
        "arc": arr(recs, "arc_mm"),
        "cath_arc": arr(recs, "cath_arc_mm"),
        "mat": arr(recs, "material_mm"),
        "cmat": arr(recs, "cath_material_mm"),
        "exposure": arr(recs, "exposure_material_mm"),
        "spatial": arr(recs, "tip_spatial_distance_mm"),
        "kappa": arr(recs, "curvature_1_per_mm"),
        "lateral": arr(recs, "lateral_mm"),
        "gap": safety_metric(recs, "min_surface_gap"),
        "n_active": safety_metric(recs, "n_active"),
        "tip_angle": arr(recs, "tip_angle_vs_path_deg"),
        "free_rest": free_metric(recs, "free_rest_mm"),
        "free_arc": free_metric(recs, "free_arc_mm"),
        "free_minus": free_metric(recs, "free_arc_minus_rest_mm"),
        "free_turn": free_metric(recs, "free_turn_total_deg"),
        "mode": np.array([str(r.get("mode")) for r in recs]),
        "act": action_series(recs),
        "motion_deg": np.array([
            (r.get("tip_motion") or {}).get("tip_motion_angle_vs_path_deg")
            if (r.get("tip_motion") or {}).get("tip_motion_angle_vs_path_deg") is not None
            else np.nan for r in recs], float),
        "motion_mm": np.array([
            (r.get("tip_motion") or {}).get("tip_motion_mm")
            if (r.get("tip_motion") or {}).get("tip_motion_mm") is not None
            else np.nan for r in recs], float),
    }
    T["du_w"] = np.diff(T["mat"], prepend=np.nan)
    T["du_c"] = np.diff(T["cmat"], prepend=np.nan)
    T["ds_w"] = np.diff(T["arc"], prepend=np.nan)
    T["ds_c"] = np.diff(T["cath_arc"], prepend=np.nan)
    T["fwd_w"] = (T["du_w"] > FWD_DU_MIN_MM) & np.isfinite(T["du_w"])
    T["eta_w"] = np.where(T["fwd_w"], T["ds_w"] / np.where(T["fwd_w"], T["du_w"], np.nan),
                          np.nan)
    T["cath_state"] = np.where(T["du_c"] > ZERO_DU_MM, "advancing",
                               np.where(T["du_c"] < -ZERO_DU_MM, "retracting", "held"))
    T["cath_state"] = np.where(np.isfinite(T["du_c"]), T["cath_state"], "n/a")
    return T


def summarize(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    if len(x) == 0:
        return {"n": 0}
    return {"n": int(len(x)), "median": float(np.median(x)),
            "p25": float(np.percentile(x, 25)), "p75": float(np.percentile(x, 75)),
            "mean": float(np.mean(x)), "min": float(np.min(x)), "max": float(np.max(x))}


# ------------------------------------------------------- 1. 导管协进/抑制
def catheter_analysis(data):
    out = {}
    for name, T in data.items():
        rows = []
        for wname, (lo, hi) in WINDOWS.items():
            m = (T["arc"] >= lo) & (T["arc"] < hi) & T["fwd_w"]
            if not np.any(m):
                continue
            for cstate in ("advancing", "held", "retracting"):
                mm = m & (T["cath_state"] == cstate)
                if not np.any(mm):
                    continue
                rows.append({
                    "window": wname, "cath_state": cstate,
                    "n": int(mm.sum()),
                    "eta_w": summarize(T["eta_w"][mm]),
                    "ds_w_mean_mm": float(np.nanmean(T["ds_w"][mm])),
                    "du_w_mean_mm": float(np.nanmean(T["du_w"][mm])),
                    "du_c_mean_mm": float(np.nanmean(T["du_c"][mm])),
                    "exposure_mean_mm": float(np.nanmean(T["exposure"][mm])),
                    "spatial_mean_mm": summarize(T["spatial"][mm]),
                    "free_minus_median": (float(np.nanmedian(T["free_minus"][mm]))
                                          if np.any(np.isfinite(T["free_minus"][mm]))
                                          else None),
                    "kappa_mean": float(np.nanmean(T["kappa"][mm])),
                    "gap_median_mm": float(np.nanmedian(T["gap"][mm])),
                    "n_active_median": float(np.nanmedian(T["n_active"][mm])),
                })
        out[name] = rows
    # 相关性（v5 前推窗口内）：eta vs 伸出量/曲率/净空/间距
    corr = {}
    for name, T in data.items():
        m = T["fwd_w"] & np.isfinite(T["eta_w"])
        if int(m.sum()) < 20:
            continue
        d = {}
        for k in ("exposure", "kappa", "gap", "spatial", "lateral", "free_minus"):
            x = T[k][m]
            y = T["eta_w"][m]
            mm = np.isfinite(x) & np.isfinite(y)
            if int(mm.sum()) < 20:
                continue
            rx = np.argsort(np.argsort(x[mm]))
            ry = np.argsort(np.argsort(y[mm]))
            d[k] = float(np.corrcoef(rx, ry)[0, 1])
        corr[name] = {"n": int(m.sum()), "spearman_eta_vs": d}
    return {"by_window_state": out, "spearman": corr}


def catheter_transition_analysis(data):
    """导管动作变化前后的导丝响应（advancing↔held 切换前后 2 步）。

    这是“相关证据”而不是干预实验：控制器本身按导丝增益门控导管，切换点并不随机。
    """
    out = {}
    for name, T in data.items():
        cs = T["cath_state"]
        rows = []
        for i in range(2, len(cs) - 2):
            if cs[i - 1] == cs[i]:
                continue
            pre = slice(max(0, i - 2), i)
            post = slice(i, min(len(cs), i + 2))
            if not np.all(np.isfinite(T["du_w"][pre])) or \
                    not np.all(np.isfinite(T["du_w"][post])):
                continue
            du_pre = float(np.nansum(T["du_w"][pre]))
            du_post = float(np.nansum(T["du_w"][post]))
            if du_pre < 0.10 or du_post < 0.10:
                continue
            rows.append({
                "step": int(T["step"][i]), "arc": float(T["arc"][i]),
                "from": str(cs[i - 1]), "to": str(cs[i]),
                "eta_pre": float(np.nansum(T["ds_w"][pre]) / max(du_pre, 1e-9)),
                "eta_post": float(np.nansum(T["ds_w"][post]) / max(du_post, 1e-9)),
                "du_pre": du_pre, "du_post": du_post,
                "exposure": float(T["exposure"][i]),
                "kappa": float(T["kappa"][i]),
                "gap": (float(T["gap"][i]) if np.isfinite(T["gap"][i]) else None)})
        if rows:
            grp = {}
            for tag, sel in (("to_advancing", [r for r in rows if r["to"] == "advancing"]),
                             ("to_held", [r for r in rows if r["to"] == "held"])):
                if not sel:
                    continue
                d = [r["eta_post"] - r["eta_pre"] for r in sel]
                grp[tag] = {"n": len(sel),
                            "delta_eta_median": float(np.median(d)),
                            "n_improved": int(sum(x > 0 for x in d))}
            out[name] = {"n": len(rows), "groups": grp, "events": rows}
    return out


# ---------------------------------------------- 2. 回撤/滚转/保持恢复机制
def recovery_analysis(T):
    modes = T["mode"]
    # 连续同模式块
    blocks = []
    i = 0
    while i < len(modes):
        j = i
        while j + 1 < len(modes) and modes[j + 1] == modes[i]:
            j += 1
        blocks.append((i, j))
        i = j + 1
    rows = []
    for i, j in blocks:
        m = modes[i]
        if not any(k in m for k in ("recover", "ego", "stall", "settle")):
            continue
        s0 = T["arc"][i - 1] if i > 0 else T["arc"][i]
        s1 = T["arc"][j]
        rows.append({
            "mode": m, "i0": int(i), "i1": int(j),
            "step0": int(T["step"][i]), "step1": int(T["step"][j]),
            "n": int(j - i + 1),
            "s_before": float(s0), "s_after": float(s1),
            "ds_w_mm": float(s1 - s0),
            "du_w_mm": float(np.nansum(T["du_w"][i:j + 1])),
            "du_c_mm": float(np.nansum(T["du_c"][i:j + 1])),
            "exposure_before": float(T["exposure"][i - 1]) if i > 0 else None,
            "exposure_after": float(T["exposure"][j]),
            "free_minus_before": (float(T["free_minus"][i - 1])
                                  if i > 0 and np.isfinite(T["free_minus"][i - 1]) else None),
            "free_minus_after": (float(T["free_minus"][j])
                                 if np.isfinite(T["free_minus"][j]) else None),
            "free_turn_before": (float(T["free_turn"][i - 1])
                                 if i > 0 and np.isfinite(T["free_turn"][i - 1]) else None),
            "free_turn_after": (float(T["free_turn"][j])
                                if np.isfinite(T["free_turn"][j]) else None),
            "tip_angle_before": (float(T["tip_angle"][i - 1])
                                 if i > 0 and np.isfinite(T["tip_angle"][i - 1]) else None),
            "tip_angle_after": (float(T["tip_angle"][j])
                                if np.isfinite(T["tip_angle"][j]) else None),
            "motion_deg_after": (float(T["motion_deg"][j])
                                 if np.isfinite(T["motion_deg"][j]) else None),
            "gap_before": (float(T["gap"][i - 1])
                           if i > 0 and np.isfinite(T["gap"][i - 1]) else None),
            "gap_after": (float(T["gap"][j]) if np.isfinite(T["gap"][j]) else None),
            "n_active_before": (float(T["n_active"][i - 1])
                                if i > 0 and np.isfinite(T["n_active"][i - 1]) else None),
            "n_active_after": (float(T["n_active"][j])
                               if np.isfinite(T["n_active"][j]) else None),
        })
    # 恢复块之后的常规推进（3 步）与受阻前（3 步）对比
    post = []
    for r in rows:
        j = r["i1"]
        if j + 3 >= len(T["arc"]):
            continue
        post.append({"mode": r["mode"],
                     "ds_next3_mm": float(T["arc"][j + 3] - T["arc"][j]),
                     "du_next3_mm": float(np.nansum(T["du_w"][j + 1:j + 4])),
                     "eta_next3": float((T["arc"][j + 3] - T["arc"][j])
                                        / max(np.nansum(T["du_w"][j + 1:j + 4]), 1e-9))})
    return {"blocks": rows, "post_blocks": post}


# ------------------------------------- 3. 分叉、受限构型与错误进入识别
JUNC_ORDER = list(JUNCTIONS.items())          # J1, J2, J3（按弧长升序）


def junction_windows():
    """互不重叠的分叉窗口：相邻分叉以中点分界，末个分叉向后取 8 mm。"""
    out = []
    for i, (jn, a) in enumerate(JUNC_ORDER):
        lo = ((JUNC_ORDER[i - 1][1] + a) / 2.0) if i > 0 else a - 3.5
        hi = ((a + JUNC_ORDER[i + 1][1]) / 2.0) if i < len(JUNC_ORDER) - 1 else a + 8.0
        out.append((jn, a, lo, hi))
    return out


def step_features(T):
    ds3 = np.full(len(T["arc"]), np.nan)
    du3 = np.full(len(T["arc"]), np.nan)
    for i in range(3, len(T["arc"])):
        ds3[i] = T["arc"][i] - T["arc"][i - 3]
        du3[i] = np.nansum(T["du_w"][i - 2:i + 1])
    return ds3, du3


def classify_steps(T, idx, ds3, du3, a, tgt, sib, d_tgt, d_sib, nearest):
    """按“进入前 / 进入后”分别标注状态，避免把分叉前的几何接近误判成误入。"""
    rows = []
    for i in idx:
        s = float(T["arc"][i])
        gap = T["gap"][i]
        lateral = T["lateral"][i]
        dt, ds = d_tgt[i], d_sib[i]
        margin = (ds - dt) if (np.isfinite(dt) and np.isfinite(ds)) else np.nan
        nb = nearest[i]
        lbl = "unknown"
        if np.isfinite(gap) and gap < -0.02:
            lbl = "safety_stop"
        elif s < a + 0.30:
            if np.isfinite(margin) and margin < 0.15 and lateral > 0.45:
                lbl = "pre_entry_direction_unclear"
            else:
                lbl = "pre_entry_approach"
        else:
            if nb == tgt:
                if np.isfinite(ds3[i]) and abs(ds3[i]) < 0.05 and np.isfinite(gap) \
                        and gap < 0.05:
                    lbl = "constrained_in_correct_branch"
                elif np.isfinite(ds3[i]) and ds3[i] > 0 and np.isfinite(du3[i]) \
                        and du3[i] > 0.10 and ds3[i] / max(du3[i], 1e-9) < 0.30:
                    lbl = "low_efficiency_advance"
                else:
                    lbl = "normal_advance"
            elif nb == sib:
                if np.isfinite(margin) and margin < -0.30:
                    lbl = "real_wrong_entry_candidate"
                elif np.isfinite(margin) and abs(margin) < 0.10:
                    lbl = "projection_label_ambiguity"
                else:
                    lbl = "post_junction_unclear"
            else:
                lbl = "other_branch"
        rows.append({"i": int(i), "step": int(T["step"][i]), "arc": s, "label": lbl,
                     "nearest": nb, "d_tgt": dt, "d_sib": ds, "margin": margin,
                     "lateral": float(lateral),
                     "ds3": (float(ds3[i]) if np.isfinite(ds3[i]) else None),
                     "du3": (float(du3[i]) if np.isfinite(du3[i]) else None),
                     "gap": (float(gap) if np.isfinite(gap) else None),
                     "motion_deg": (float(T["motion_deg"][i])
                                    if np.isfinite(T["motion_deg"][i]) else None)})
    run = 0
    for r in rows:
        run = run + 1 if (r["label"] == "real_wrong_entry_candidate") else 0
        r["sustained_wrong"] = bool(run >= 3)
    return rows


def junction_analysis(data):
    out = {}
    all_steps = []
    pre_steps = []
    for name, T in data.items():
        per = {}
        ds3, du3 = step_features(T)
        for jn, a, lo, hi in junction_windows():
            tgt, sib = {"J1": ("b155", "b156"), "J2": ("b154", "b96"),
                        "J3": ("b131", "b141")}[jn]
            idx = np.flatnonzero((T["arc"] >= lo) & (T["arc"] <= hi))
            if len(idx) == 0:
                continue
            d_tgt = np.full(len(T["arc"]), np.nan)
            d_sib = np.full(len(T["arc"]), np.nan)
            for i in idx:
                d_tgt[i] = _bd(T, i, tgt)
                d_sib[i] = _bd(T, i, sib)
            nearest = T["_nearest"]
            rows = classify_steps(T, idx, ds3, du3, a, tgt, sib, d_tgt, d_sib, nearest)
            counts = {}
            for r in rows:
                counts[r["label"]] = counts.get(r["label"], 0) + 1
            # 持续误入事件（>=3 步）的起始
            episodes, in_ep = [], False
            for r in rows:
                if r["sustained_wrong"] and not in_ep:
                    episodes.append(r)
                    in_ep = True
                elif not r["sustained_wrong"]:
                    in_ep = False
            episode_info = []
            for e in episodes:
                i0 = e["i"]
                pre = [rows[k] for k in range(max(0, rows.index(e) - 3), rows.index(e))]
                episode_info.append({
                    "onset_step": e["step"], "onset_arc": e["arc"],
                    "pre_margin": [p["margin"] for p in pre],
                    "pre_lateral": [p["lateral"] for p in pre],
                    "pre_abs_ds3": [abs(p["ds3"]) if p["ds3"] is not None else None
                                    for p in pre],
                    "pre_gap": [p["gap"] for p in pre],
                    "onset_margin": e["margin"]})
            per[jn] = {"target": tgt, "sibling": sib, "arc": a, "window": [lo, hi],
                       "n_steps": len(rows), "counts": counts,
                       "sustained_wrong_steps": int(sum(r["sustained_wrong"]
                                                        for r in rows)),
                       "episodes": episode_info}
            for r in rows:
                r["dataset"] = name
                r["junction"] = jn
                all_steps.append(r)
                if r["label"].startswith("pre_entry"):
                    pre_steps.append(r)
        out[name] = per
    # ---- 特征可分性（正类=持续误入）----
    feats = {
        "margin(定义量)": lambda r: r["margin"],
        "lateral_mm": lambda r: r["lateral"],
        "abs_ds3_mm": lambda r: abs(r["ds3"]) if r["ds3"] is not None else None,
        "gap_mm": lambda r: r["gap"],
        "motion_deg": lambda r: r["motion_deg"],
    }
    sep = {}
    y = np.array([1 if r["sustained_wrong"] else 0 for r in all_steps], int)
    for k, fn in feats.items():
        x = [fn(r) if fn(r) is not None else np.nan for r in all_steps]
        sep[k] = {"auc_sustained_wrong": auc(x, y),
                  "n_pos": int(np.nansum(y)), "n_total": int(len(y)),
                  "pos_median": (float(np.nanmedian([v for v, yy in zip(x, y) if yy == 1]))
                                 if np.nansum(y) else None),
                  "neg_median": (float(np.nanmedian([v for v, yy in zip(x, y) if yy == 0]))
                                 if np.nansum(1 - y) else None)}
    # ---- 进入前的早期信号（与同分叉正常接近步对照）----
    early = {}
    for name, per in out.items():
        for jn, d in per.items():
            ep = d["episodes"]
            if not ep:
                continue
            early[f"{name}:{jn}"] = {
                "episodes": len(ep),
                "pre3_margin": ep[0]["pre_margin"],
                "pre3_lateral": ep[0]["pre_lateral"],
                "pre3_abs_ds3": ep[0]["pre_abs_ds3"],
                "pre3_gap": ep[0]["pre_gap"]}
    return {"by_dataset": out, "separability": sep, "early_warning": early,
            "n_steps_total": len(all_steps), "junc_windows": junction_windows()}


def _bd(T, i, key):
    # 记录级分支距离：在 table() 里按需存取会破坏结构，这里直接查缓存的数组
    return T["_branch"].get(key, np.full(len(T["arc"]), np.nan))[i]


def auc(x, y):
    """Mann-Whitney AUC：x 为特征，y 为 0/1 标签。"""
    x = np.asarray(x, float)
    y = np.asarray(y, int)
    m = np.isfinite(x)
    x, y = x[m], y[m]
    if len(np.unique(y)) < 2:
        return None
    pos, neg = x[y == 1], x[y == 0]
    if len(pos) == 0 or len(neg) == 0:
        return None
    r = np.argsort(np.argsort(np.concatenate([pos, neg]))) + 1
    return float((r[:len(pos)].sum() - len(pos) * (len(pos) + 1) / 2)
                 / (len(pos) * len(neg)))


def attach_branch(T, recs):
    keys = set()
    for r in recs:
        keys.update(((r.get("branch") or {}).get("distances_mm") or {}).keys())
    T["_branch"] = {k: branch_series(recs, k) for k in sorted(keys)}
    T["_nearest"] = np.array([str((r.get("branch") or {}).get("nearest") or "")
                              for r in recs])
    return T


def main():
    data, used = {}, {}
    for name, path in DATASETS.items():
        if not path.exists():
            print(f"[skip] {name}: {path} 不存在")
            continue
        recs = load_records(path)
        if not recs:
            print(f"[skip] {name}: 无记录")
            continue
        T = attach_branch(table(recs), recs)
        data[name] = T
        used[name] = {"path": str(path), "n_steps": len(recs),
                      "arc_first": float(T["arc"][0]), "arc_last": float(T["arc"][-1])}
        print(f"[load] {name}: {len(recs)} steps, arc {T['arc'][0]:.2f}→{T['arc'][-1]:.2f}")

    res = {
        "datasets": used,
        "windows_mm": {k: list(v) for k, v in WINDOWS.items()},
        "catheter": catheter_analysis(data),
        "catheter_transitions": catheter_transition_analysis(data),
        "recovery_v5": recovery_analysis(data["v5_goal_success"]),
        "recovery_v4": recovery_analysis(data["v4_goal_budget_stop"])
        if "v4_goal_budget_stop" in data else None,
        "junctions": junction_analysis(data),
    }
    (HERE / "mechanism_analysis.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")

    # ---- 表格 ----
    lines = ["# 历史运行机制分析表（v1–v5，离线只读）", ""]
    lines.append("## 1. 导丝推进效率 eta_w = Δs_w/Δu_w（按弧长窗口 × 导管状态）")
    lines.append("")
    lines.append("| 运行 | 窗口 | 导管状态 | n | eta 中位 | eta IQR | ds_w 均值 | du_w 均值 | du_c 均值 | 伸出量 | 曲率 | 净空中位 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for name, rows in res["catheter"]["by_window_state"].items():
        for r in rows:
            e = r["eta_w"]
            iqr = (f"{e['p25']:.3f}–{e['p75']:.3f}" if e.get("n") else "—")
            lines.append(
                f"| {name} | {r['window']} | {r['cath_state']} | {r['n']} | "
                f"{e.get('median', float('nan')):.3f} | {iqr} | "
                f"{r['ds_w_mean_mm']:.3f} | {r['du_w_mean_mm']:.3f} | "
                f"{r['du_c_mean_mm']:.3f} | {r['exposure_mean_mm']:.2f} | "
                f"{r['kappa_mean']:.2f} | {r['gap_median_mm']:.3f} |")
    lines.append("")
    lines.append("Spearman(eta_w, ·)，仅正向输入窗口：")
    lines.append("")
    lines.append("| 运行 | n | exposure | kappa | gap | spatial | lateral | free_minus |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for name, c in res["catheter"]["spearman"].items():
        d = c["spearman_eta_vs"]
        lines.append(f"| {name} | {c['n']} | " + " | ".join(
            f"{d.get(k, float('nan')):.3f}" if k in d else "—"
            for k in ("exposure", "kappa", "gap", "spatial", "lateral", "free_minus")) + " |")
    lines.append("")
    lines.append("## 1b. 导管动作切换前后 2 步的导丝效率变化（相关证据，非干预）")
    lines.append("")
    lines.append("| 运行 | 切换→前推 (n / Δeta 中位 / 变好) | 切换→保持 (n / Δeta 中位 / 变好) |")
    lines.append("|---|---|---|")
    for name, d in res["catheter_transitions"].items():
        g = d["groups"]
        def cell(k):
            if k not in g:
                return "—"
            x = g[k]
            return f"{x['n']} / {x['delta_eta_median']:+.3f} / {x['n_improved']}"
        lines.append(f"| {name} | {cell('to_advancing')} | {cell('to_held')} |")
    lines.append("")
    lines.append("典型事件（v5，前 8 条）：")
    lines.append("")
    lines.append("| step | 弧长 | from→to | eta 前→后 | 伸出量 | 曲率 |")
    lines.append("|---|---|---|---|---|---|")
    for e in res["catheter_transitions"].get("v5_goal_success", {}).get("events", [])[:8]:
        lines.append(f"| {e['step']} | {e['arc']:.2f} | {e['from']}→{e['to']} | "
                     f"{e['eta_pre']:.3f}→{e['eta_post']:.3f} | {e['exposure']:.2f} | "
                     f"{e['kappa']:.2f} |")
    lines.append("")
    lines.append("## 2. 恢复块逐段真实响应")
    lines.append("")
    lines.append("| 运行 | 模式 | n | s 前→后 | Δs_w | Δu_w | Δu_c | 伸出量前→后 | 自由段压缩前→后 | 尖端夹角前→后 | 净空前→后 | n_active 前→后 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for tag in ("recovery_v5", "recovery_v4"):
        rec = res.get(tag)
        if not rec:
            continue
        for b in rec["blocks"]:
            lines.append(
                f"| {tag} | {b['mode']} | {b['n']} | {b['s_before']:.2f}→{b['s_after']:.2f} | "
                f"{b['ds_w_mm']:+.3f} | {b['du_w_mm']:+.3f} | {b['du_c_mm']:+.3f} | "
                f"{_fmt(b['exposure_before'])}→{_fmt(b['exposure_after'])} | "
                f"{_fmt(b['free_minus_before'])}→{_fmt(b['free_minus_after'])} | "
                f"{_fmt(b['tip_angle_before'])}→{_fmt(b['tip_angle_after'])} | "
                f"{_fmt(b['gap_before'])}→{_fmt(b['gap_after'])} | "
                f"{_fmt(b['n_active_before'], 0)}→{_fmt(b['n_active_after'], 0)} |")
    lines.append("")
    lines.append("## 3. 分叉状态分类计数（互不重叠窗口：相邻分叉中点分界）")
    lines.append("")
    lines.append("| 运行 | 分叉 | 目标/竞争 | 窗口mm | n | 进入前接近 | 进入前方向不确定 | "
                 "正常推进 | 低效推进 | 支内受阻 | 标签歧义 | 真实误入候选 | 持续误入步 | 误入事件 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for name, per in res["junctions"]["by_dataset"].items():
        for jn, d in per.items():
            c = d["counts"]
            lines.append(
                f"| {name} | {jn} | {d['target']}/{d['sibling']} | "
                f"{d['window'][0]:.1f}–{d['window'][1]:.1f} | {d['n_steps']} | "
                f"{c.get('pre_entry_approach', 0)} | "
                f"{c.get('pre_entry_direction_unclear', 0)} | "
                f"{c.get('normal_advance', 0)} | {c.get('low_efficiency_advance', 0)} | "
                f"{c.get('constrained_in_correct_branch', 0)} | "
                f"{c.get('projection_label_ambiguity', 0)} | "
                f"{c.get('real_wrong_entry_candidate', 0)} | "
                f"{d['sustained_wrong_steps']} | {len(d['episodes'])} |")
    lines.append("")
    lines.append("### 特征可分性（正类=持续误入 ≥3 步）")
    lines.append("")
    lines.append("| 特征 | 正类中位 | 负类中位 | AUC | 正类步数 / 总步数 |")
    lines.append("|---|---|---|---|---|")
    for k, s in res["junctions"]["separability"].items():
        lines.append(f"| {k} | {_fmt(s['pos_median'])} | {_fmt(s['neg_median'])} | "
                     f"{_fmt(s['auc_sustained_wrong'])} | {s['n_pos']} / {s['n_total']} |")
    lines.append("")
    lines.append("### 误入事件前 3 步的早期信号")
    lines.append("")
    lines.append("| 运行:分叉 | 事件数 | 前3步 margin | 前3步 lateral | 前3步 |Δs3| | 前3步 gap |")
    lines.append("|---|---|---|---|---|---|")
    for k, e in res["junctions"]["early_warning"].items():
        lines.append(f"| {k} | {e['episodes']} | "
                     f"{[None if v is None else round(v, 3) for v in e['pre3_margin']]} | "
                     f"{[None if v is None else round(v, 2) for v in e['pre3_lateral']]} | "
                     f"{[None if v is None else round(v, 3) for v in e['pre3_abs_ds3']]} | "
                     f"{[None if v is None else round(v, 3) for v in e['pre3_gap']]} |")
    lines.append("")
    (HERE / "mechanism_tables.md").write_text("\n".join(lines), encoding="utf-8")
    print("\n".join(lines[:40]))
    print(f"\n[write] mechanism_analysis.json / mechanism_tables.md")


def _fmt(v, nd=3):
    if v is None:
        return "—"
    try:
        if not np.isfinite(v):
            return "—"
    except Exception:
        return str(v)
    return f"{float(v):.{nd}f}"


if __name__ == "__main__":
    main()
