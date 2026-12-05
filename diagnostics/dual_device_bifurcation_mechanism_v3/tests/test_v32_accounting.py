"""v3.2 四类记账/顺序缺陷的强断言（P0 验收）。

F1 分段回撤计数：`adjust_end` 后段内计数必须重置；`seg_done` 独立；
   `rel_steps_total` 只统计回撤步（不把调整步算进 `exit_steps_max`）。
F2/F3 预算与材料统计：主预算用**实际材料位移**（`xtip_w` 变化），
   指令积分只作 `cum_cmd_mm` 参考；材料未动时不得视为预算已消耗。
F4 退出认证顺序：段末零动作评价步**先**认证，避免
   "window_exit 已满足却因 d_dep 小/预算先到而 fail"。

同场景下 v3.1 的行为作为对照（F1/F4 必须出现差异，且差异方向正确）。
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import test_v3_regression as T                        # noqa: E402
from tal_controller_v31 import TALControllerV31       # noqa: E402
from tal_controller_v32 import TALControllerV32       # noqa: E402

RES = {"pass": 0, "fail": 0, "failures": []}


def check(name: str, cond: bool, detail: str = "") -> None:
    if cond:
        RES["pass"] += 1
        print(f"[PASS] {name} {detail}")
    else:
        RES["fail"] += 1
        RES["failures"].append(f"{name}: {detail}")
        print(f"[FAIL] {name} {detail}")


BASE = {
    "exit_seg_material_mm": 0.66,
    "exit_seg_steps_max": 2,
    "exit_adjust_max": 1,
    "exit_frames": 3,
    "exit_depth_max_mm": 0.55,
    "exit_response_mm": 0.15,
    "exit_material_max_mm": 10.0,
    "exit_steps_max": 48,
    "exit_segments_max": 4,
    "cath_support_v": 4.0,
    "cath_support_steps": 3,
    "cath_support_max_mm": 1.8,
    "comp_frames": 3,
    "err_enter_depth_mm": 0.55,
    "release_v": -2.5,
    "keep_expo": 3.2,
}


def build(cls, mode="roll", **over):
    T.TALControllerV3 = cls
    c, task, ref, _ = T.build_ctrl(T.TAL_WRONG)
    cfg = dict(BASE)
    cfg["exit_adjust_mode"] = mode
    cfg.update(over)
    c.tal_cfg.update(cfg)
    c.progress["J1"] = "COMPLETED"
    c.progress["J2"] = "APPROACHING"
    return c, task, ref


def enter(c, task, ref, depth=0.62, d=0.30, R=0.43):
    js0 = T.mkjs(step=100, state=T.COMPETITOR, depth_t=0.0, d_t=1.5,
                 cid="b48", comps={"b48": T.comp(d, depth, R)})
    js0["expo"] = 2.0
    st = T.make_st(None, ref, task, 78.6, xtip_w=138.6)
    c._step_idx = 100
    c._tal_begin(st, js0, "competitor_entry", t_enter_comp=100)
    return js0


def seq(depth0=0.62, d0=0.30, dep_step=-0.25, d_step=0.20, n=8,
        material=True, expo=2.0):
    """构造连续观测；xtip_w 通过 st_fn 随步递减（material=True）。"""
    out = []
    for k in range(n):
        js = T.mkjs(step=101 + k, state=T.COMPETITOR, depth_t=0.0, d_t=1.5,
                    cid="b48",
                    comps={"b48": T.comp(d0 + d_step * k,
                                         max(depth0 + dep_step * k, 0.0), 0.43,
                                         inside=(d0 + d_step * k) <= 0.43)})
        js["expo"] = expo
        js["_k"] = k
        out.append(js)
    return out


def drive_x(c, frames, material=True, x0=138.6, s_w=78.6, action_consistent=False):
    """驱动时让 st['xtip_w'] 随步数变化，模拟真实材料位移。

    action_consistent=False（历史用例）：xtip 随**观测帧**固定下降，用于验证
    "cum_material 取实际 xtip 而不是指令积分"。

    action_consistent=True：xtip 只随控制器**实际下发的导丝平移速度**变化，
    零动作步（观察/滚转/调整）材料不动。这是真实物理的记账方式，涉及单段
    回撤预算的用例必须使用该模式；否则零动作帧会伪造材料位移、把单段预算
    在没有任何回撤动作的情况下提前耗尽。
    """
    def st_fn(js):
        k = int(js.get("_k", 0))
        x = x0 - (0.33 * k if material else 0.0)
        return T.make_st(None, c.ref, T.load_task(), s_w, xtip_w=x)
    if not action_consistent:
        return T.drive(c, frames, st_fn)

    outs = []
    x = float(x0)
    for js in frames:
        c._step_idx = int(js["step"])
        st = T.make_st(None, c.ref, T.load_task(), s_w, xtip_w=x)
        c._eval = lambda _st, _name, _js=js: _js
        out = c._prac_step(st)
        outs.append(out)
        if out is None or out.get("action") is None:
            break
        a = np.asarray(out["action"], float)
        x += float(a[0, 0]) * float(c.step_dt)
    return outs


def evs(c, name):
    return [e for e in c.tal_events if e.get("event") == name]


# ------------------------------------------------------------------ F1
def t32_f1_seg_accounting():
    c, task, ref = build(TALControllerV32, "roll")
    enter(c, task, ref)
    # 2 步回撤 → seg_eval（d_dep 只有 0.02 < 0.15）→ 触发 1 次调整（4 步）
    outs = drive_x(c, seq(depth0=0.60, dep_step=-0.01, n=12))
    tal = c.tal
    adj_end = [o for o in outs if isinstance(o, dict)
               and (o.get("log") or {}).get("fsm_substate") == "adjust_end"]
    rel_after_adj = None
    if adj_end and tal is not None:
        rel_after_adj = tal.get("rel_steps")
    # 调整结束后段内回撤步必须为 0，seg_done 必须为 1
    seg_done = (tal or {}).get("seg_done")
    rel_total = (tal or {}).get("rel_steps_total")
    check("T32-F1 adjust_end 后段内 rel_steps 重置为 0（v3.1 缺陷）",
          rel_after_adj == 0 and seg_done == 1,
          f"rel_steps={rel_after_adj} seg_done={seg_done}")
    check("T32-F1b rel_steps_total 只统计回撤步（≤ 回撤步数，不含调整步）",
          rel_total is not None and rel_total <= 12,
          f"rel_steps_total={rel_total}")


# ------------------------------------------------------------------ F2/F3
def t32_f2_material_no_motion():
    """指令回撤但材料不动 → 实际材料 0，不得视为预算已用。"""
    c, task, ref = build(TALControllerV32, "roll")
    enter(c, task, ref)
    ev0 = []
    outs = drive_x(c, seq(depth0=0.60, dep_step=-0.01, n=10), material=False)
    tal = c.tal
    cum = float((tal or {}).get("cum_material_mm", -1))
    cmd = float((tal or {}).get("cum_retract_mm", -1))
    budget = evs(c, "exit_budget_end")
    check("T32-F2 材料未动时 cum_material=0 而 cum_cmd>0（不误耗预算）",
          abs(cum) < 1e-9 and cmd > 0 and not budget,
          f"cum_material={cum:.4f} cum_cmd={cmd:.3f} budget_events={len(budget)}")


def t32_f3_material_stats():
    """cum_material 必须等于实际 xtip 变化（不是指令积分），且事件并列输出。"""
    c, task, ref = build(TALControllerV32, "roll")
    enter(c, task, ref)
    n = 8
    drive_x(c, seq(depth0=0.60, dep_step=-0.01, n=n))
    tal = c.tal or {}
    cum = float(tal.get("cum_material_mm", -1))
    cmd = float(tal.get("cum_retract_mm", -1))
    expect = 0.33 * (n - 1)                 # st_fn 的 xtip 实际变化
    ev = evs(c, "exit_seg_eval")
    has_both = bool(ev) and all(("cum_material_mm" in e and "cum_cmd_mm" in e)
                                for e in ev)
    check("T32-F3 cum_material=实际 xtip 变化（非指令积分），事件并列两列",
          abs(cum - expect) < 1e-6 and cmd > 0 and has_both,
          f"cum_material={cum:.4f} expect={expect:.4f} cum_cmd={cmd:.3f} "
          f"both_cols={has_both}")


# ------------------------------------------------------------------ F4
def _shallow_exit_case(cls):
    """浅层进入；第 4 帧的窗口已全部在走廊外，但 d_dep 很小。"""
    c, task, ref = build(cls, "roll", exit_material_max_mm=1.32,
                         exit_adjust_max=0,
                         exit_seg_steps_max=3, exit_seg_material_mm=1.0)
    enter(c, task, ref, depth=0.56, d=0.30)
    # 帧 0 在走廊内（进入态）；帧 1..5 全在走廊外（d=0.70 > R0.43+tol0.10）
    # depth 0.545→0.52（d_dep 仅 0.03 < exit_response 0.15）
    frames = []
    for k in range(6):
        dd = 0.30 if k == 0 else 0.70
        frames.append(T.mkjs(step=101 + k, state=T.JUNCTION_UNKNOWN,
                             depth_t=0.0, d_t=1.5, cid="b48",
                             comps={"b48": T.comp(dd, 0.545 - 0.005 * k, 0.43,
                                                 inside=dd <= 0.43)}))
        frames[-1]["expo"] = 2.0
        frames[-1]["_k"] = k
    return c, task, ref, frames


def t32_f4_exit_order():
    c2, task, ref, frames = _shallow_exit_case(TALControllerV32)
    drive_x(c2, frames)
    ok2 = bool(evs(c2, "competitor_exited"))
    c1, _, _, frames1 = _shallow_exit_case(TALControllerV31)
    drive_x(c1, frames1)
    ok1 = bool(evs(c1, "competitor_exited"))
    why1 = (c1.done.get("J2") or {}).get("why")
    why2 = (c2.done.get("J2") or {}).get("why")
    check("T32-F4 段末窗口满足时先认证（v3.2 成功，v3.1 同场景失败）",
          ok2 and not ok1 and why1 == "competitor_exit_no_response"
          and why2 is None,
          f"v32_exit={ok2} v31_exit={ok1} v31_why={why1} v32_why={why2}")


# ------------------------------------------------------------------ F2b
def t32_f2b_budget_by_material():
    """材料不动时：不应因指令积分到上限而 timeout；段步数上限仍生效。"""
    c, task, ref = build(TALControllerV32, "roll",
                         exit_material_max_mm=0.66, exit_seg_steps_max=2,
                         exit_seg_material_mm=0.66, exit_adjust_max=0)
    enter(c, task, ref, depth=0.90)
    drive_x(c, seq(depth0=0.90, dep_step=0.0, n=40), material=False)
    budget = evs(c, "exit_budget_end")
    why = (c.done.get("J2") or {}).get("why")
    seg_ev = evs(c, "exit_seg_eval")
    check("T32-F2b 材料不动：预算不因指令积分提前耗尽（段步数仍限幅）",
          not budget and why in ("competitor_exit_no_response",
                                 "competitor_exit_timeout")
          and len(seg_ev) >= 1,
          f"budget={len(budget)} why={why} seg_evals={len(seg_ev)}")


def t32_f1c_seg_len_fixed():
    """每段回撤步数必须恰好等于 exit_seg_steps_max（不被调整步污染）。

    v3.1 的 `adjust_end` 不重置 `rel_steps`，导致调整后的下一段"少走一步"；
    本断言用两段（每段 2 步）验证总回撤步 = 6（而非 v3.1 的 4）。

    材料位移必须 action-consistent：零动作的调整/观察步不得移动 xtip，
    否则单段预算会被零动作伪造的位移提前耗尽（v3.2 起单段预算硬限幅）。
    """
    res = {}
    seg_ok = {}
    for cls, tag in ((TALControllerV31, "v31"), (TALControllerV32, "v32")):
        c, task, ref = build(cls, "roll", exit_adjust_max=2)
        enter(c, task, ref, depth=0.90)          # depth 恒定 → 不会提前认证
        outs = drive_x(c, seq(depth0=0.90, dep_step=0.0, n=40),
                       action_consistent=True)
        subs = [str((o.get("log") or {}).get("fsm_substate")) for o in outs]
        # 单段实际材料位移必须 ≤ exit_seg_material_mm（0.66 mm）。
        # v3.1 的 exit_seg_eval 事件没有 cum_material_mm 字段，只对 v3.2 强断言。
        seg_cum = [e.get("cum_material_mm") for e in evs(c, "exit_seg_eval")]
        if seg_cum and all(v is not None for v in seg_cum):
            vals = [float(v) for v in seg_cum]
            deltas = [vals[0]] + [b - a for a, b in zip(vals[:-1], vals[1:])]
            seg_ok[tag] = all(d <= 0.66 + 1e-6 for d in deltas)
        else:
            seg_ok[tag] = None
        res[tag] = {
            "retract": sum(1 for s in subs if s.startswith("retract")),
            "adjust": sum(1 for s in subs if s == "adjust_roll"),
            "adj_end": sum(1 for s in subs if s == "adjust_end"),
            "seg_deltas": ([round(d, 4) for d in deltas]
                           if seg_ok[tag] is not None else None),
        }
    check("T32-F1c 每段回撤步数=2（v3.1 因 rel_steps 未重置而少走，v3.2 修正）",
          res["v32"]["retract"] == 6 and res["v31"]["retract"] == 4
          and res["v32"]["adjust"] == 8 and res["v32"]["adj_end"] == 2,
          f"v31={res['v31']} v32={res['v32']}")
    check("T32-F1d 单段实际材料位移严格 ≤ exit_seg_material_mm",
          seg_ok["v32"] is True,
          f"v31={res['v31']['seg_deltas']} v32={res['v32']['seg_deltas']}")


def main():
    for fn in (t32_f1_seg_accounting, t32_f1c_seg_len_fixed,
               t32_f2_material_no_motion,
               t32_f3_material_stats, t32_f4_exit_order,
               t32_f2b_budget_by_material):
        try:
            fn()
        except Exception as exc:                     # noqa: BLE001
            import traceback
            traceback.print_exc()
            RES["fail"] += 1
            RES["failures"].append(f"{fn.__name__}: EXC {exc}")
    print(f"\n== v3.2 accounting/order: {RES['pass']} PASS / {RES['fail']} FAIL ==")
    for f in RES["failures"]:
        print(" -", f)
    raise SystemExit(0 if RES["fail"] == 0 else 1)


if __name__ == "__main__":
    main()
