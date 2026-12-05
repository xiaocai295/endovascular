"""v3.1 单因素退出调整（exit_adjust_mode=cath_support）离线强断言。

背景（A2 实证）：错误支内 expo≈3.9 mm > keep_expo 3.2 mm，纯导丝回撤被
自由段折叠吸收；2.64/3.96 mm 回撤对应 b48 深度 +1.046/+0.485 mm，两次
滚转调整均无响应。

本测试只验证 v3.1 的**退出调整动作**与预算，不放宽任何判据：
  A  roll 模式与 v3 逐位一致（同一观测序列 → 动作数组完全相同），
     且无响应时 2 次调整后 fail competitor_exit_no_response。
  B  cath_support 模式：调整动作为纯导管前进（v_c=+4.0, v_w=0, w=0），
     3 步，累计 ≤1.8 mm（末步裁剪），随后回撤 v_c=v_w。
  C  cath_support 不改变退出判据与材料预算（cum_retract 只按 |v_w| 计）。
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import test_v3_regression as T                        # noqa: E402
from tal_controller_v3 import TALControllerV3         # noqa: E402
from tal_controller_v31 import TALControllerV31       # noqa: E402

RES = {"pass": 0, "fail": 0, "failures": []}


def check(name: str, cond: bool, detail: str = "") -> None:
    if cond:
        RES["pass"] += 1
        print(f"[PASS] {name} {detail}")
    else:
        RES["fail"] += 1
        RES["failures"].append(f"{name}: {detail}")
        print(f"[FAIL] {name} {detail}")


OVERRIDES = {
    "exit_seg_material_mm": 0.66,   # 2 步
    "exit_seg_steps_max": 2,
    "exit_adjust_max": 2,
    "exit_frames": 3,
    "exit_depth_max_mm": 0.55,
    "exit_response_mm": 0.15,
    "cath_support_v": 4.0,
    "cath_support_steps": 3,
    "cath_support_max_mm": 1.8,
    "comp_frames": 3,
    "err_enter_depth_mm": 2.0,
}


def build(cls, mode: str):
    T.TALControllerV3 = cls          # build_ctrl 内部使用模块级名字
    c, task, ref, geoms = T.build_ctrl(T.TAL_WRONG)
    c.tal_cfg.update(OVERRIDES)
    c.tal_cfg["exit_adjust_mode"] = mode
    c.progress["J1"] = "COMPLETED"
    c.progress["J2"] = "APPROACHING"
    return c, task, ref


def start(c, task, ref, dep0=2.5):
    js0 = T.mkjs(step=100, state=T.COMPETITOR, depth_t=0.0, d_t=2.49,
                 cid="b48", comps={"b48": T.comp(0.40, dep0, 0.8)})
    js0["expo"] = 3.9
    st = T.make_st(c, ref, task, 78.6)
    c._step_idx = 100
    c._tal_begin(st, js0, "competitor_entry", t_enter_comp=100)
    return js0


def frames(dep0=2.5, n=60, expo=3.9, inside=True):
    out = []
    for k in range(n):
        js = T.mkjs(step=101 + k, state=T.COMPETITOR, depth_t=0.0, d_t=2.49,
                    cid="b48",
                    comps={"b48": T.comp(0.40, dep0 + 0.05 * k, 0.8,
                                         inside=inside)})
        js["expo"] = expo
        out.append(js)
    return out


def acts(outs):
    return [np.asarray(o["action"], float).tolist()
            for o in outs if isinstance(o, dict) and o.get("action") is not None]


def evs(c, name):
    return [e for e in c.tal_events if e.get("event") == name]


# ------------------------------------------------------------------ A
def t31_a_roll_parity():
    c3, task, ref = build(TALControllerV3, "roll")
    c31, _, _ = build(TALControllerV31, "roll")
    start(c3, task, ref)
    start(c31, task, ref)
    fr = frames()
    o3 = T.drive(c3, fr)
    o31 = T.drive(c31, fr)
    a3, a31 = acts(o3), acts(o31)
    same = (len(a3) == len(a31) and all(
        np.allclose(x, y, atol=0.0, rtol=0.0) for x, y in zip(a3, a31)))
    adj3 = evs(c3, "exit_no_response_adjust")
    adj31 = evs(c31, "exit_no_response_adjust")
    fails = c31.done.get("J2", {})
    check("T31-A roll 模式与 v3 动作逐位一致 + 无响应失败语义一致",
          same and len(adj3) == len(adj31) == 2
          and all(e.get("mode") == "roll" for e in adj31)
          and fails.get("ok") is False
          and fails.get("why") == "competitor_exit_no_response",
          f"n_act={len(a3)}/{len(a31)} adj={len(adj3)}/{len(adj31)} "
          f"why={fails.get('why')}")
    # 无响应诊断保持真实：每次调整前 depth 确实未下降
    neg = [e["d_depth"] for e in adj31]
    check("T31-A2 无响应证据（d_depth < 0，回撤反而增深）",
          len(neg) == 2 and all(float(x) < 0 for x in neg),
          f"d_depth={[round(x, 3) for x in neg]}")


# ------------------------------------------------------------------ B
def t31_b_cath_support():
    c, task, ref = build(TALControllerV31, "cath_support")
    start(c, task, ref)
    outs = T.drive(c, frames())
    adj = evs(c, "exit_no_response_adjust")
    sup = [o for o in outs if isinstance(o, dict)
           and (o.get("log") or {}).get("fsm_substate") == "adjust_cath_support"]
    av = [np.asarray(o["action"], float) for o in sup]
    pure_cath = bool(av) and all(abs(a[0, 0]) < 1e-12 and abs(a[0, 1]) < 1e-12
                                 and a[1, 0] >= -1e-12 for a in av) and \
        sum(1 for a in av if a[1, 0] > 0) >= 4
    check("T31-B cath_support 调整=纯导管前进（v_c>0, v_w=w=0）",
          bool(adj) and adj[0].get("mode") == "cath_support" and pure_cath
          and len(av) == 6,
          f"adj={len(adj)} mode={adj[0].get('mode') if adj else None} "
          f"steps={len(av)}")
    # 每次 3 步：第一次 1.584 mm（上限内），第二次仅剩 0.216 mm（末步裁剪）
    d = [float(a[1, 0]) * 0.132 for a in av]
    d1, d2 = sum(d[:3]), sum(d[3:6])
    check("T31-B2 导管前进累计硬上限 1.8 mm（第二次被裁剪）",
          abs(d1 - 1.584) < 0.01 and abs(d2 - 0.216) < 0.01
          and d1 + d2 <= 1.8 + 1e-6 and all(x <= 4.0 * 0.132 + 1e-9 for x in d),
          f"per_step={[round(x, 3) for x in d]} d1={round(d1, 3)} d2={round(d2, 3)}")


# ------------------------------------------------------------------ C
def t31_c_co_retract_and_budget():
    c, task, ref = build(TALControllerV31, "cath_support")
    start(c, task, ref)
    outs = T.drive(c, frames())
    retr = [np.asarray(o["action"], float) for o in outs
            if isinstance(o, dict)
            and str((o.get("log") or {}).get("fsm_substate", "")).startswith("retract")]
    co = [a for a in retr if abs(a[1, 0] - a[0, 0]) < 1e-9 and a[0, 0] < 0]
    co_after = bool(co) and len(co) >= 2
    # 材料预算：cum_retract 只按 |v_w| 计，导管前进不抵扣
    cum = float(c.done.get("J2", {}).get("cum_retract_mm") or 0.0)
    check("T31-C co_retract 后回撤为导管+导丝协同（v_c=v_w<0）",
          co_after and bool(retr),
          f"retract_steps={len(retr)} co_steps={len(co)}")
    check("T31-C2 材料预算只计 |v_w|（导管前进不计入回撤）",
          cum <= float(c.tal_cfg["exit_material_max_mm"]) + 1e-9 and cum > 0,
          f"cum_retract={cum:.3f} max={c.tal_cfg['exit_material_max_mm']}")


# ------------------------------------------------------------------ D
def t31_d_judgement_unchanged():
    c, task, ref = build(TALControllerV31, "cath_support")
    start(c, task, ref)
    # depth 仍高（2.5+）→ 即便 d/inside 已离开，window_exit 仍必须拒绝
    fr = frames(dep0=2.5, n=6, inside=False)
    fr = [dict(x, state=T.JUNCTION_UNKNOWN) for x in fr]
    T.drive(c, fr)
    ok = (not any(e.get("event") == "competitor_exited" for e in c.tal_events)
          and c.done.get("J2") is None)
    check("T31-D 退出判据未放宽（depth≥0.55 不得认证退出）", ok,
          f"done={c.done.get('J2')} events={[e['event'] for e in c.tal_events][-4:]}")


def main():
    for fn in (t31_a_roll_parity, t31_b_cath_support,
               t31_c_co_retract_and_budget, t31_d_judgement_unchanged):
        try:
            fn()
        except Exception as exc:                     # noqa: BLE001
            import traceback
            traceback.print_exc()
            RES["fail"] += 1
            RES["failures"].append(f"{fn.__name__}: EXC {exc}")
    print(f"\n== v3.1 exit-adjust: {RES['pass']} PASS / {RES['fail']} FAIL ==")
    if RES["failures"]:
        for f in RES["failures"]:
            print(" -", f)
    raise SystemExit(0 if RES["fail"] == 0 else 1)


if __name__ == "__main__":
    main()
